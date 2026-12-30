using System.Numerics;

namespace PointCloudConverter.Core.Coloring;

/// <summary>
/// 点の色だけから、色調が急に変わる境目（撮影日の違いなど）を見つけ、まとまりごとの補正量を求める。
/// 1. 上から見た平均色の格子で、東西・南北の直線に沿って色が一斉にずれる所を探す
/// 2. 直線に沿って細かく測り、写真の傾きに合わせて直線を少し傾ける（EdgeStrips）
/// 3. 直線で区切った長方形を、境目の段差が小さい順にまとめる（田畑や道路の縁は、延長すると段差がなくなるので消える）
/// 4. 隣り合うまとまりの段差が打ち消し合う補正量を、全体で一度に解く
/// 平均の色は比べない。比べると、森と街のように中身の違う場所まで同じ色になってしまう。
/// </summary>
public static class ToneAnalyzer
{
    private const int Band = 3;               // 境目の両側で平均する格子の数
    private const float MinStep = 0.08f;      // 境目の候補とみなす段差（対数。約 8%）
    private const float MergeStep = 0.07f;    // これより小さい段差のまとまりは 1 つにする
    private const float SameTone = 0.07f;     // 補正量の差がこれより小さい隣どうしは 1 つにする
    private const double MinArea = 200_000;    // まとまりとみなす広さ（m²）
    private const int MaxLines = 40;

    internal sealed class Grid
    {
        public int W, H;
        public float Cell, X0, Z0;
        public Vector3[] Log = [];  // 平均色の対数
        public bool[] Has = [];
        public float[] Green = [];
        public (float X0, float Z0, float X1, float Z1)[] Bounds = []; // ブロックごとの範囲
        public int At(int x, int z) => z * W + x;
    }

    /// <summary>色調のまとまりと、写真の継ぎ目の両方を探す。どちらもなければ null（そろえる必要がない）</summary>
    public static ToneModel? Analyze(Vector3[] positions, uint[] colors, IReadOnlyList<(int Start, int Count)> blocks,
        float spacing, CancellationToken cancel)
    {
        var model = FindRegions(positions, colors, blocks, spacing, cancel);
        // まとまりの差をならしてから、残った継ぎ目を探す
        var first = model == null ? null : new ToneTransform(model, new ToneSettings { Strength = 100 });
        if (SeamFinder.Find(positions, colors, blocks, spacing, first, cancel) is not { } seams) return model;
        model ??= new ToneModel { RegionOf = [0], Area = [1], Vegetation = new float[3], Other = new float[3] };
        model.Seams = seams;
        return model;
    }

    /// <summary>まとまりが 1 つしかなければ null</summary>
    private static ToneModel? FindRegions(Vector3[] positions, uint[] colors, IReadOnlyList<(int Start, int Count)> blocks,
        float spacing, CancellationToken cancel)
    {
        var g = BuildGrid(positions, colors, blocks, spacing, cancel);
        var lx = FindLines(g, true, cancel);
        var lz = FindLines(g, false, cancel);
        if (lx.Count + lz.Count == 0) return null;

        // 直線の周りを細かく測り、写真の傾きに合わせる
        var strips = EdgeStrips.Build(g, lx, lz, positions, colors, blocks, cancel);
        int seg = Math.Max(12, (int)(75 / g.Cell));
        var ex = Trace(strips.Where(s => s.Vertical), g.W, seg, 150 / g.Cell);
        var ez = Trace(strips.Where(s => !s.Vertical), g.H, seg, 150 / g.Cell);
        if (!ex.Concat(ez).Any(e => e.Edge.Any(v => v.X != 0 && !float.IsNaN(v.X)))) return null;
        int nx = ex.Count + 1, nz = ez.Count + 1;
        var map = new Cells(g, ex, ez);
        var unit = new int[nx * nz];
        for (int i = 0; i < unit.Length; i++) unit[i] = i;
        var cells = new double[unit.Length];
        for (int k = 0; k < g.Has.Length; k++) if (g.Has[k]) cells[map.Row[k] * nx + map.Col[k]]++;
        Merge(g, ex, ez, nx, unit, cells, cancel);

        // 番号を詰める。点のない長方形は、ひとまずいちばん広いまとまりに入れる
        List<int> roots;
        int[] region;
        while (true)
        {
            roots = Enumerable.Range(0, unit.Length).Where(i => unit[i] == i && cells[i] > 0).OrderByDescending(i => cells[i]).ToList();
            if (roots.Count < 2) return null;
            var number = new Dictionary<int, int>();
            foreach (int r in roots) number[r] = number.Count;
            region = unit.Select(u => number.GetValueOrDefault(u, 0)).ToArray();
            // 補正量がほとんど同じで隣り合うまとまりは、分ける意味がないので 1 つにする。
            // 植生とそれ以外の平均で比べる（逆向きの補正になるのは、写真ではなく地面の違い）
            var trial = new ToneModel { RegionOf = region, Area = new double[roots.Count] };
            Solve(g, trial, map, nx);
            float Apart(int a, int b)
            {
                Vector3 Gain(float[] v, int r) => new(v[3 * r], v[3 * r + 1], v[3 * r + 2]);
                Vector3 veg = Gain(trial.Vegetation, a) - Gain(trial.Vegetation, b), other = Gain(trial.Other, a) - Gain(trial.Other, b);
                return Strongest((veg + other) / 2, out _);
            }
            var near = Enumerable.Range(0, region.Length)
                .SelectMany(i => new[] { (i, i % nx + 1 < nx ? i + 1 : i), (i, i + nx < region.Length ? i + nx : i) })
                .Where(p => cells[unit[p.Item1]] > 0 && cells[unit[p.Item2]] > 0 && region[p.Item1] != region[p.Item2])
                .Select(p => (A: region[p.Item1], B: region[p.Item2])).Distinct().OrderBy(p => Apart(p.A, p.B)).FirstOrDefault((A: -1, B: -1));
            if (near.A < 0 || Apart(near.A, near.B) >= SameTone) break;
            var (keep, drop) = near.A < near.B ? (roots[near.A], roots[near.B]) : (roots[near.B], roots[near.A]);
            for (int i = 0; i < unit.Length; i++) if (unit[i] == drop) unit[i] = keep;
            cells[keep] += cells[drop];
            cells[drop] = 0;
        }

        // どちら側も同じまとまりになった直線は要らない
        var table = DropLines(region.Select((r, i) => cells[unit[i]] > 0 ? r : -1).Chunk(nx).ToList(), ez);
        table = Transpose(DropLines(Transpose(table), ex));
        var model = new ToneModel
        {
            RegionOf = table.SelectMany(r => r).Select(r => Math.Max(r, 0)).ToArray(),
            Area = roots.Select(r => cells[r] * g.Cell * g.Cell).ToArray(),
        };
        // 実際に境目になっている区間だけを使って、線の位置と傾きを求め直す
        foreach (var e in ex) e.Fit(Rows(e, ex, ez, model.RegionOf));
        foreach (var e in ez) e.Fit(Rows(e, ex, ez, model.RegionOf));
        Solve(g, model, new Cells(g, ex, ez), ex.Count + 1);
        (model.LinesX, model.TiltX) = Lines(ex, g.X0, g.Z0, g.Cell);
        (model.LinesZ, model.TiltZ) = Lines(ez, g.Z0, g.X0, g.Cell);
        return model;
    }

    /// <summary>どちら側も同じまとまり（または点がない）の直線を除く。rows[行][列] は番号で、点がなければ -1</summary>
    private static List<int[]> DropLines(List<int[]> rows, List<EdgeStrips> lines)
    {
        for (int i = 0; i + 1 < rows.Count;)
        {
            int[] a = rows[i], b = rows[i + 1];
            if (a.Zip(b).Any(p => p.First >= 0 && p.Second >= 0 && p.First != p.Second)) { i++; continue; }
            rows[i] = a.Zip(b, Math.Max).ToArray();
            rows.RemoveAt(i + 1);
            lines.RemoveAt(i);
        }
        return rows;
    }

    private static List<int[]> Transpose(List<int[]> rows) => Enumerable.Range(0, rows[0].Length).Select(c => rows.Select(r => r[c]).ToArray()).ToList();

    private static (float[] At, float[] Tilt) Lines(List<EdgeStrips> e, float u0, float v0, float cell) =>
        (e.Select(s => u0 + s.Pos * cell - s.Slope * v0).ToArray(), e.Select(s => s.Slope).ToArray());

    /// <summary>格子の各マスが、東西・南北のそれぞれ何番目の帯にあるか</summary>
    private sealed class Cells
    {
        public readonly int[] Col, Row;

        public Cells(Grid g, List<EdgeStrips> ex, List<EdgeStrips> ez)
        {
            Col = new int[g.W * g.H];
            Row = new int[g.W * g.H];
            Parallel.For(0, g.H, z =>
            {
                for (int x = 0; x < g.W; x++) { Col[g.At(x, z)] = Count(ex, x + 0.5f, z + 0.5f); Row[g.At(x, z)] = Count(ez, z + 0.5f, x + 0.5f); }
            });
        }
    }

    /// <summary>位置 (u, v) の手前にある線の数</summary>
    private static int Count(List<EdgeStrips> e, float u, float v)
    {
        int n = 0;
        foreach (var s in e) if (u >= s.At(v)) n++;
        return n;
    }

    /// <summary>線を写真の傾きに合わせ、行ごとの段差を求める。同じ境目に重なった線は 1 本にする</summary>
    private static List<EdgeStrips> Trace(IEnumerable<EdgeStrips> strips, int size, int seg, float band)
    {
        var list = new List<EdgeStrips>();
        var all = strips.ToList();
        Parallel.ForEach(all, s => { s.Fit(null); s.FindEdge(seg); });
        foreach (var s in all.OrderByDescending(s => s.Weight))
            if (s.At(0) > 0 && s.At(0) < size && list.All(o => Math.Max(Math.Abs(s.At(0) - o.At(0)), Math.Abs(s.At(s.Rows) - o.At(s.Rows))) > 2)) list.Add(s);
        for (int i = 0; i < list.Count; i++)
            for (int j = i + 1; j < list.Count; j++) list[i].CancelBand(list[j], band);
        return list.OrderBy(s => s.At(s.Rows / 2f)).ToList();
    }

    /// <summary>線に沿った各行が、違うまとまりの境目になっているか</summary>
    private static bool[] Rows(EdgeStrips e, List<EdgeStrips> ex, List<EdgeStrips> ez, int[] region)
    {
        int nx = ex.Count + 1, l = (e.Vertical ? ex : ez).IndexOf(e);
        return Enumerable.Range(0, e.Rows).Select(t =>
        {
            int a = Count(e.Vertical ? ez : ex, t + 0.5f, e.At(t + 0.5f));
            return e.Vertical ? region[a * nx + l] != region[a * nx + l + 1] : region[l * nx + a] != region[(l + 1) * nx + a];
        }).ToArray();
    }

    internal static Vector3 ToVector(uint c) => new((byte)(c >> 16), (byte)(c >> 8), (byte)c);
    internal static Vector3 Log(Vector3 c) => new(MathF.Log(Math.Max(c.X, 4)), MathF.Log(Math.Max(c.Y, 4)), MathF.Log(Math.Max(c.Z, 4)));

    private static Grid BuildGrid(Vector3[] pos, uint[] col, IReadOnlyList<(int Start, int Count)> blocks, float spacing, CancellationToken cancel)
    {
        float x0 = float.MaxValue, z0 = float.MaxValue, x1 = float.MinValue, z1 = float.MinValue;
        object gate = new();
        var bounds = new (float X0, float Z0, float X1, float Z1)[blocks.Count];
        Parallel.For(0, blocks.Count, new ParallelOptions { CancellationToken = cancel }, q =>
        {
            var b = blocks[q];
            float ax = float.MaxValue, az = float.MaxValue, bx = float.MinValue, bz = float.MinValue;
            for (int i = b.Start; i < b.Start + b.Count; i++)
            {
                var p = pos[i];
                if (p.X < ax) ax = p.X; if (p.X > bx) bx = p.X; if (p.Z < az) az = p.Z; if (p.Z > bz) bz = p.Z;
            }
            bounds[q] = (ax, az, bx, bz);
            lock (gate) { x0 = Math.Min(x0, ax); z0 = Math.Min(z0, az); x1 = Math.Max(x1, bx); z1 = Math.Max(z1, bz); }
        });
        double box = Math.Max(1, (double)(x1 - x0) * (z1 - z0));
        // 点の少ない格子ばかりにならない細かさで、100 万個ほどに収める
        float cell = (float)Math.Max(Math.Max(1, spacing * 3), Math.Sqrt(box / 1_500_000));
        x0 = MathF.Floor(x0 / cell) * cell; z0 = MathF.Floor(z0 / cell) * cell;
        var g = new Grid { Cell = cell, X0 = x0, Z0 = z0, W = (int)((x1 - x0) / cell) + 1, H = (int)((z1 - z0) / cell) + 1, Bounds = bounds };
        int n = g.W * g.H;
        var sum = new int[3 * n];
        var count = new int[n];
        Parallel.ForEach(blocks, new ParallelOptions { CancellationToken = cancel }, b =>
        {
            // ブロックの中はシャッフル済みなので、先頭だけでも一様な標本になる
            for (int i = b.Start, e = b.Start + Math.Min(b.Count, 60_000); i < e; i++)
            {
                int k = g.At(Math.Clamp((int)((pos[i].X - g.X0) / cell), 0, g.W - 1), Math.Clamp((int)((pos[i].Z - g.Z0) / cell), 0, g.H - 1));
                uint c = col[i];
                Interlocked.Add(ref sum[3 * k], (byte)(c >> 16));
                Interlocked.Add(ref sum[3 * k + 1], (byte)(c >> 8));
                Interlocked.Add(ref sum[3 * k + 2], (byte)c);
                Interlocked.Increment(ref count[k]);
            }
        });
        g.Log = new Vector3[n]; g.Has = new bool[n]; g.Green = new float[n];
        Parallel.For(0, n, k =>
        {
            if (count[k] == 0) return;
            var c = new Vector3(sum[3 * k], sum[3 * k + 1], sum[3 * k + 2]) / count[k];
            g.Has[k] = true; g.Log[k] = Log(c); g.Green[k] = ToneTransform.Greenness(c);
        });
        return g;
    }

    /// <summary>位置 i（i-1 と i の間）の両側 Band 個ずつの平均の差</summary>
    private static bool Step(Grid g, bool vertical, int i, int j, out Vector3 d)
    {
        d = default;
        int n = vertical ? g.W : g.H;
        if (i < Band || i + Band > n) return false;
        Vector3 a = default, b = default;
        int na = 0, nb = 0;
        for (int k = 0; k < Band; k++)
        {
            int p = vertical ? g.At(i - 1 - k, j) : g.At(j, i - 1 - k), q = vertical ? g.At(i + k, j) : g.At(j, i + k);
            if (g.Has[p]) { a += g.Log[p]; na++; }
            if (g.Has[q]) { b += g.Log[q]; nb++; }
        }
        if (na < 2 || nb < 2) return false;
        d = b / nb - a / na;
        return true;
    }

    internal static float Median(List<float> v)
    {
        if (v.Count == 0) return 0;
        v.Sort();
        return v[v.Count / 2];
    }

    private static Vector3 Median(List<Vector3> v) =>
        new(Median(v.Select(c => c.X).ToList()), Median(v.Select(c => c.Y).ToList()), Median(v.Select(c => c.Z).ToList()));

    private static float Strongest(Vector3 d, out int channel)
    {
        channel = Math.Abs(d.X) >= Math.Abs(d.Y) ? (Math.Abs(d.X) >= Math.Abs(d.Z) ? 0 : 2) : Math.Abs(d.Y) >= Math.Abs(d.Z) ? 1 : 2;
        return Math.Abs(d[channel]);
    }

    /// <summary>そろって同じ向きに色がずれる直線を探す。返すのは格子の番号（その格子から右・上が別の色調）</summary>
    private static List<int> FindLines(Grid g, bool vertical, CancellationToken cancel)
    {
        int n = vertical ? g.W : g.H, m = vertical ? g.H : g.W;
        int seg = Math.Max(16, (int)(250 / g.Cell)), stride = Math.Max(1, seg / 2);
        var starts = Enumerable.Range(0, Math.Max(1, (m - 1) / stride)).Select(k => k * stride).Where(s => s + seg / 2 < m).ToArray();
        var step = new Vector3[starts.Length, n];
        var agree = new float[starts.Length, n];
        Parallel.For(0, starts.Length, new ParallelOptions { CancellationToken = cancel }, s =>
        {
            var list = new List<Vector3>();
            for (int i = Band; i + Band <= n; i++)
            {
                list.Clear();
                int end = Math.Min(m, starts[s] + seg);
                for (int j = starts[s]; j < end; j++) if (Step(g, vertical, i, j, out var d)) list.Add(d);
                if (list.Count < seg * 0.7) continue;
                var med = Median(list);
                Strongest(med, out int c);
                step[s, i] = med;
                agree[s, i] = list.Count(d => Math.Sign(d[c]) == Math.Sign(med[c])) / (float)list.Count;
            }
        });
        // 区間ごとに、そこだけで急に変わる位置を選ぶ（なだらかな変化は除く）
        var hit = new float[starts.Length, n];
        for (int s = 0; s < starts.Length; s++)
            for (int i = 2 * Band; i + 2 * Band <= n; i++)
            {
                float p = Strongest(step[s, i], out int c);
                if (p < MinStep || agree[s, i] < 0.72f) continue;
                float sign = Math.Sign(step[s, i][c]);
                if (sign * step[s, i - Band][c] > 0.6f * p || sign * step[s, i + Band][c] > 0.6f * p) continue;
                bool peak = true;
                for (int k = -2; k <= 2 && peak; k++) if (Math.Abs(step[s, i + k][c]) > p) peak = false;
                if (peak) hit[s, i] = p;
            }
        // 同じ向きの段差が、約 500 m 以上（段差がはっきりしていれば約 375 m 以上）まっすぐ続くものだけを境目とみなす（田畑や工場の縁を除く）
        int need = Math.Min(3, starts.Length);
        const float clear = 0.16f;
        var score = new float[n];
        for (int i = 1; i < n - 1; i++)
        {
            int run = 0;
            float total = 0;
            Vector3 last = default;
            for (int s = 0; s < starts.Length; s++)
            {
                int k = Enumerable.Range(i - 1, 3).MaxBy(k => hit[s, k]);
                if (hit[s, k] > 0 && (run == 0 || Vector3.Dot(step[s, k], last) > 0)) { run++; total += hit[s, k]; last = step[s, k]; }
                else { run = 0; total = 0; }
                if (run >= need || (run == need - 1 && total >= clear * run)) score[i] = Math.Max(score[i], total + (hit[s, i] > 0 ? 1e-3f : 0));
            }
        }
        var picked = new List<int>();
        foreach (int i in Enumerable.Range(0, n).Where(i => score[i] > 0).OrderByDescending(i => score[i]))
        {
            if (picked.Count >= MaxLines) break;
            if (picked.All(q => Math.Abs(q - i) > 2 * Band)) picked.Add(i);
        }
        // データの外周のまっすぐな縁は、撮影の区切りの延長であることが多いので候補に加える（違いがなければ、あとでまとめて消える）
        for (int i = 1; i < n; i++)
        {
            int edge = 0;
            for (int j = 0; j < m; j++)
                if (g.Has[vertical ? g.At(i - 1, j) : g.At(j, i - 1)] != g.Has[vertical ? g.At(i, j) : g.At(j, i)]) edge++;
            if (edge * g.Cell >= 1000 && picked.Count < 2 * MaxLines && picked.All(q => Math.Abs(q - i) > 1)) picked.Add(i);
        }
        picked.Sort();
        return picked;
    }

    /// <summary>まとまりの違う所をまたぐ境目を順に渡す</summary>
    private static void Borders(Grid g, Cells map, int[] region, Action<int, int, bool, int, int, Vector3> visit)
    {
        for (int z = 0; z < g.H; z++)
            for (int x = 0; x < g.W; x++)
            {
                int k = g.At(x, z), r = region[k];
                if (x > 0 && map.Col[k] != map.Col[k - 1] && region[k - 1] != r && Step(g, true, x, z, out var d)) visit(region[k - 1], r, true, x, z, d);
                if (z > 0 && map.Row[k] != map.Row[k - g.W] && region[k - g.W] != r && Step(g, false, z, x, out d)) visit(region[k - g.W], r, false, z, x, d);
            }
    }

    /// <summary>
    /// 同じ写真の長方形どうしをまとめる。境目の行ごとに、段差があれば「違う」、なければ「同じ」と数え、「同じ」の長さが最も勝る組から順にまとめる。
    /// 段差は大きさだけを見る（同じ境目でも、森では暗く畑では明るくなることがあり、向きをそろえて平均すると打ち消し合う）。
    /// 長さで比べるので、境目の一部で段差が弱くても、そこから隣の写真とつながることはない
    /// </summary>
    private static void Merge(Grid g, List<EdgeStrips> ex, List<EdgeStrips> ez, int nx, int[] unit, double[] cells, CancellationToken cancel)
    {
        const double different = 0.4, same = -0.6; // 違う写真とみなすのは、段差のある行が 6 割を超えるとき
        var pairs = new Dictionary<(int, int), (double Sum, int N)>();
        void Add(int a, int b, double sum, int n)
        {
            var k = (Math.Min(a, b), Math.Max(a, b));
            pairs.TryGetValue(k, out var p);
            pairs[k] = (p.Sum + sum, p.N + n);
        }
        bool Has(EdgeStrips e, int t, int offset)
        {
            int u = (int)MathF.Round(e.At(t + 0.5f)) + offset;
            return u >= 0 && u < (e.Vertical ? g.W : g.H) && g.Has[e.Vertical ? g.At(u, t) : g.At(t, u)];
        }
        foreach (var e in ex.Concat(ez))
        {
            int l = (e.Vertical ? ex : ez).IndexOf(e);
            for (int t = 0; t < e.Rows; t++)
            {
                // 測れない所でも、両側に点があれば、弱く「同じ」とみなしてつなぐ
                bool unknown = float.IsNaN(e.Edge[t].X);
                if (unknown && !(Has(e, t, -2) && Has(e, t, 1))) continue;
                int a = Count(e.Vertical ? ez : ex, t + 0.5f, e.At(t + 0.5f));
                double v = unknown ? 0.1 * same : Strongest(e.Edge[t], out _) >= MergeStep ? different : same;
                if (e.Vertical) Add(a * nx + l, a * nx + l + 1, v, 1); else Add(l * nx + a, (l + 1) * nx + a, v, 1);
            }
        }
        void Join(int a, int b)
        {
            pairs.Remove((Math.Min(a, b), Math.Max(a, b)));
            foreach (var (k, v) in pairs.Where(p => p.Key.Item1 == b || p.Key.Item2 == b).ToList())
            {
                pairs.Remove(k);
                Add(a, k.Item1 == b ? k.Item2 : k.Item1, v.Sum, v.N);
            }
            for (int i = 0; i < unit.Length; i++) if (unit[i] == b) unit[i] = a;
            cells[a] += cells[b];
            cells[b] = 0;
        }
        while (pairs.Count > 0)
        {
            cancel.ThrowIfCancellationRequested();
            var best = pairs.MinBy(p => p.Value.Sum);
            if (best.Value.Sum >= 0) break;
            Join(best.Key.Item1, best.Key.Item2);
        }
        // 狭すぎるものは撮影の違いではなく地面の違いとみなし、段差のある割合がいちばん小さい隣に入れる
        double small = Math.Max(MinArea / (g.Cell * g.Cell), cells.Sum() * 0.01);
        while (true)
        {
            int s = Enumerable.Range(0, cells.Length).Where(i => cells[i] > 0 && cells[i] < small && pairs.Keys.Any(k => k.Item1 == i || k.Item2 == i))
                .OrderBy(i => cells[i]).FirstOrDefault(-1);
            if (s < 0) break;
            var (k, _) = pairs.Where(p => p.Key.Item1 == s || p.Key.Item2 == s).MinBy(p => p.Value.Sum / p.Value.N);
            Join(k.Item1 == s ? k.Item2 : k.Item1, s);
        }
        // 色を比べられる隣のない切れ端は、並んでいる長方形のうち、いちばん広いまとまりに入れる
        int nz = unit.Length / nx;
        for (bool changed = true; changed;)
        {
            changed = false;
            for (int i = 0; i < unit.Length && !changed; i++)
            {
                int u = unit[i], x = i % nx, z = i / nx;
                if (cells[u] <= 0 || cells[u] >= small) continue;
                int to = new[] { (x - 1, z), (x + 1, z), (x, z - 1), (x, z + 1) }
                    .Where(p => p.Item1 >= 0 && p.Item1 < nx && p.Item2 >= 0 && p.Item2 < nz)
                    .Select(p => unit[p.Item2 * nx + p.Item1]).Where(t => t != u && cells[t] > 0)
                    .OrderByDescending(t => cells[t]).FirstOrDefault(-1);
                if (to < 0) continue;
                Join(to, u);
                changed = true;
            }
        }
    }

    private sealed class Pair
    {
        public readonly List<Vector3> All = [], Green = [];
        // 境目から離れた所まで含めた、植生の平均と、植生以外の平均（すぐ両側に植生が並ぶ所が少ないときや、季節が違うときに使う）
        public Vector3 WideA, WideB, OtherA, OtherB;
        public double NA, NB, MA, MB;
    }

    private static void Solve(Grid g, ToneModel model, Cells map, int nx)
    {
        var region = new int[g.W * g.H];
        for (int k = 0; k < region.Length; k++) region[k] = model.RegionOf[map.Row[k] * nx + map.Col[k]];
        var pairs = new Dictionary<(int, int), Pair>();
        int wide = (int)(1000 / g.Cell);
        Borders(g, map, region, (a, b, vertical, i, j, d) =>
        {
            float s = 1;
            bool swap = a > b;
            if (swap) { (a, b) = (b, a); s = -1; }
            if (!pairs.TryGetValue((a, b), out var p)) pairs[(a, b)] = p = new Pair();
            p.All.Add(d * s);
            int Cell(int k) => vertical ? g.At(k, j) : g.At(j, k);
            int Region(int k) => region[Cell(k)];
            if (g.Green[Cell(i - 1)] > 0.7f && g.Green[Cell(i)] > 0.7f) p.Green.Add(d * s);
            int n = vertical ? g.W : g.H, step = Math.Max(1, wide / 40);
            for (int side = 0; side < 2; side++)
            {
                int k = side == 0 ? i - 1 : i, dir = side == 0 ? -step : step, r = Region(k);
                for (int t = 0; t < 40 && k >= 0 && k < n && Region(k) == r; t++, k += dir)
                {
                    int c = Cell(k);
                    if (!g.Has[c]) continue;
                    bool first = (side == 0) != swap;
                    if (g.Green[c] > 0.7f) { if (first) { p.WideA += g.Log[c]; p.NA++; } else { p.WideB += g.Log[c]; p.NB++; } }
                    else if (g.Green[c] < 0.2f) { if (first) { p.OtherA += g.Log[c]; p.MA++; } else { p.OtherB += g.Log[c]; p.MB++; } }
                }
            }
        });

        int m = model.Regions;
        var veg = new List<(int A, int B, Vector3 D, double W)>();
        var other = new List<(int A, int B, Vector3 D, double W)>();
        foreach (var ((a, b), p) in pairs)
        {
            var all = Median(p.All);
            // 境目のどこでも同じずれ方なら撮影条件の違い（全部の点に同じ補正）、緑みのずれがばらつくなら季節の違い（植生だけ色を寄せる）
            var tint = p.All.Select(d => d.Y - (d.X + d.Z) / 2).Order().ToArray();
            float spread = tint[tint.Length * 3 / 4] - tint[tint.Length / 4];
            float photo = Math.Clamp((0.09f - spread) / 0.04f, 0, 1);
            // 季節が違うときの、植生以外の明るさの差。中身の違いも混ざるので控えめにする
            float light = p.MA > 100 && p.MB > 100
                ? Vector3.Dot(p.OtherB / (float)p.MB - p.OtherA / (float)p.MA, new Vector3(0.299f, 0.587f, 0.114f)) : 0;
            light = Math.Clamp(light, -0.2f, 0.2f);
            const double prior = 30;
            var green = Median(p.Green) * p.Green.Count;
            double gw = p.Green.Count;
            if (p.NA > 100 && p.NB > 100) { green += (p.WideB / (float)p.NB - p.WideA / (float)p.NA) * (float)prior; gw += prior; }
            green = gw > 10 ? green / (float)gw : new Vector3(light);
            // 撮影条件の違いでも、植生どうしが境目に多く並んでいれば、その差を優先する（暗い森ほど差が大きく出る）
            var near = Vector3.Lerp(all, Median(p.Green), p.Green.Count / (p.Green.Count + 100f));
            veg.Add((a, b, Vector3.Lerp(green, near, photo), p.All.Count));
            other.Add((a, b, Vector3.Lerp(new Vector3(light), all, photo), p.All.Count));
        }
        model.Vegetation = LeastSquares(veg, m);
        model.Other = LeastSquares(other, m);
    }

    /// <summary>補正量 g を、g[b] - g[a] = -段差 にできるだけ近づける（重みは境目の長さ）</summary>
    private static float[] LeastSquares(List<(int A, int B, Vector3 D, double W)> e, int n)
    {
        var q = new double[n, n + 3];
        for (int i = 0; i < n; i++) q[i, i] = 1e-3;
        foreach (var (a, b, d, w) in e)
        {
            q[a, a] += w; q[b, b] += w; q[a, b] -= w; q[b, a] -= w;
            for (int c = 0; c < 3; c++) { q[a, n + c] += w * d[c]; q[b, n + c] -= w * d[c]; }
        }
        for (int i = 0; i < n; i++) // 対称で正定値なので、軸の選び直しは要らない
            for (int r = 0; r < n; r++)
            {
                if (r == i) continue;
                double f = q[r, i] / q[i, i];
                if (f != 0) for (int c = i; c < n + 3; c++) q[r, c] -= f * q[i, c];
            }
        var g = new float[3 * n];
        for (int i = 0; i < n; i++) for (int c = 0; c < 3; c++) g[3 * i + c] = (float)Math.Clamp(q[i, n + c] / q[i, i], -1, 1);
        return g;
    }
}
