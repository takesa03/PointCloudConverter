namespace PointCloudConverter.Core.Processing;

/// <summary>
/// 水域の補完。レーザーは水面でほとんど返ってこないため、川・池・海は点が抜けて穴になる。
/// 周りの点から水面の高さを求め、穴に水面の点を敷く。
///
/// 穴の見つけ方: 上から見た格子で点の密度が周りより極端に低い所を探し、データの範囲の外（もともと点がない所）を除く。
/// 高さ: 穴のふちと中に残った点の低い方を、場所ごとに読み取ってなめらかにつなぐ。差が小さければ 1 枚の水平な面にする。
/// 色はここでは付けない（呼び出し側が航空写真などから付ける）。
/// </summary>
public static class WaterCompleter
{
    /// <summary>格子の一辺（m）。点の粗いデータでは自動で大きくする</summary>
    private const double BaseCell = 0.5;
    private const long MaxCells = 160_000_000;
    /// <summary>密度を測る窓の半径（格子）。窓は 5×5</summary>
    private const int Win = 2;
    /// <summary>ふつうの密度に対して、これより少なければ穴とみなす</summary>
    private const double GapRatio = 0.4;
    /// <summary>これより少なければ、隣が水面のときに限って水域に含める</summary>
    private const double ThinRatio = 0.75;
    /// <summary>外につながる切れ込みを、この半径（m）までは中とみなす（データの端まで続く川のため）</summary>
    private const double CloseRadius = 60;
    private const double MinArea = 15;
    /// <summary>高さを読み取る区画（格子の数）</summary>
    private const int LevelCells = 16;
    /// <summary>橋や木に隠れた水面を、この半径（m）まで埋める</summary>
    private const double CoverRadius = 8;
    /// <summary>敷く点の密度の上限（点/m²）</summary>
    private const double MaxDensity = 25;

    /// <param name="Covered">Buckets と同じ並びで、橋や木の下にある点（真上からの写真の色が使えない）</param>
    public sealed record Result(List<BucketPoints> Buckets, List<bool[]> Covered, long Points, int Bodies, double Area, IReadOnlyList<Body> Found);

    /// <summary>見つかった穴 1 つ。Reason が空なら水域として補った</summary>
    public sealed record Body(double X, double Y, double Area, double Low, double High, double Bank, double Wall, double Drop, double Open, double Rough, int Samples, string Reason);

    public static Result Run(IReadOnlyList<CloudPoint[]> src, int parallelism, Action<double>? progress, CancellationToken cancel,
        Action<int, int, double, double, double, int[], byte[]>? debug = null)
    {
        var po = new ParallelOptions { CancellationToken = cancel, MaxDegreeOfParallelism = parallelism > 0 ? parallelism : -1 };
        var blocks = src.Where(b => b.Length > 0).ToArray();
        if (blocks.Length == 0) return new([], [], 0, 0, 0, []);

        // 1. 格子に、点の数と最も低い高さを入れる
        float x0 = float.MaxValue, y0 = float.MaxValue, x1 = float.MinValue, y1 = float.MinValue;
        object gate = new();
        Parallel.ForEach(blocks, po, b =>
        {
            float ax = float.MaxValue, ay = float.MaxValue, bx = float.MinValue, by = float.MinValue;
            foreach (ref readonly var p in b.AsSpan()) { ax = Math.Min(ax, p.X); ay = Math.Min(ay, p.Y); bx = Math.Max(bx, p.X); by = Math.Max(by, p.Y); }
            lock (gate) { x0 = Math.Min(x0, ax); y0 = Math.Min(y0, ay); x1 = Math.Max(x1, bx); y1 = Math.Max(y1, by); }
        });
        double cs = Math.Max(BaseCell, Math.Sqrt((double)(x1 - x0) * (y1 - y0) / MaxCells));
        int nx, ny; ushort[] count; float[] low; double typical;
        while (true)
        {
            nx = (int)((x1 - x0) / cs) + 1; ny = (int)((y1 - y0) / cs) + 1;
            count = new ushort[(long)nx * ny]; low = new float[(long)nx * ny];
            Rasterize(blocks, x0, y0, cs, nx, count, low, po);
            typical = Typical(count);
            if (typical >= 1.3 || cs > 20) break; // 1 マスに平均 1.3 点もなければ、すき間と穴を見分けられない
            cs *= Math.Clamp(Math.Sqrt(1.6 / Math.Max(typical, 0.05)), 1.2, 3);
        }
        progress?.Invoke(0.25);

        // 2. 密度の低い所から、データの範囲の外を除く
        var gap = new byte[count.Length]; // 0 = 点がある、1 = 穴、2 = 薄い
        Density(count, nx, ny, typical, gap, po);
        var inside = Inside(count, nx, ny, cs, po);
        progress?.Invoke(0.45);

        // 3. ひとつながりの穴ごとに、水面の高さを求める
        var label = new int[count.Length];
        var found = new List<Body>();
        var work = new List<(int Id, Water Water)>();
        var stack = new Stack<int>();
        int next = 0, minCells = (int)Math.Ceiling(MinArea / (cs * cs));
        for (int s = 0; s < gap.Length; s++)
        {
            if (gap[s] != 1 || label[s] != 0 || !inside(s)) continue;
            cancel.ThrowIfCancellationRequested();
            var cells = new List<int>();
            label[s] = ++next; stack.Push(s);
            while (stack.Count > 0)
            {
                int c = stack.Pop(), cx = c % nx; cells.Add(c);
                if (cx > 0) Visit(c - 1); if (cx < nx - 1) Visit(c + 1); if (c >= nx) Visit(c - nx); if (c < gap.Length - nx) Visit(c + nx);
            }
            void Visit(int c) { if (gap[c] == 1 && label[c] == 0 && inside(c)) { label[c] = next; stack.Push(c); } }
            if (cells.Count < minCells) { foreach (int c in cells) label[c] = 0; continue; }
            var w = Water.Measure(cells, next, label, count, low, inside, nx, ny, cs);
            found.Add(w.Body with { X = x0 + w.Body.X * cs, Y = y0 + w.Body.Y * cs });
            if (w.Body.Reason == "") work.Add((next, w)); else foreach (int c in cells) label[c] = -next;
        }
        progress?.Invoke(0.6);

        if (work.Count == 0) { debug?.Invoke(nx, ny, x0, y0, cs, label, gap); return new([], [], 0, 0, 0, found); }

        // 4. 水域を、周りの点の薄い所と、橋や木に隠れた所へ広げる
        var water = work.ToDictionary(w => w.Id, w => w.Water);
        var hidden = Grow(label, gap, count, low, water, nx, ny, cs, po);
        progress?.Invoke(0.8);
        debug?.Invoke(nx, ny, x0, y0, cs, label, gap);

        // 5. 水面に点を敷く。残っている点と合わせて、陸と同じくらいの密度にする
        double density = Math.Min(typical / (cs * cs), MaxDensity), step = 1 / Math.Sqrt(density), target = density * cs * cs;
        int block = (int)Math.Ceiling(50 / cs), bx = nx / block + 1, by = ny / block + 1;
        var parts = new (CloudPoint[] Points, bool[] Hidden)[bx * by];
        Parallel.For(0, parts.Length, po, b =>
        {
            var pts = new List<CloudPoint>(); var cov = new List<bool>();
            var rng = new Random(b * 7919 + 17);
            int cx0 = b % bx * block, cy0 = b / bx * block, cx1 = Math.Min(nx, cx0 + block), cy1 = Math.Min(ny, cy0 + block);
            // 点の並びが区画の境目でずれないよう、全体で共通の升目に置く
            for (long j = (long)Math.Floor(cy0 * cs / step); j * step < cy1 * cs; j++)
                for (long i = (long)Math.Floor(cx0 * cs / step); i * step < cx1 * cs; i++)
                {
                    double px = (i + rng.NextDouble()) * step / cs, py = (j + rng.NextDouble()) * step / cs;
                    if (px < cx0 || py < cy0 || px >= cx1 || py >= cy1) continue;
                    int c = (int)py * nx + (int)px;
                    if (label[c] <= 0) continue;
                    float z = water[label[c]].At(px, py);
                    if (!hidden[c])
                    {
                        int have = 0, seen = 0; bool floating = false;
                        for (int v = Math.Max(0, (int)py - 1); v <= Math.Min(ny - 1, (int)py + 1); v++)
                            for (int u = Math.Max(0, (int)px - 1); u <= Math.Min(nx - 1, (int)px + 1); u++)
                            { seen++; if (low[v * nx + u] < z + 0.5f) have += count[v * nx + u]; floating |= low[v * nx + u] < z - 1; }
                        if (floating) continue; // 実測の点より上に浮いた水面は作らない
                        if (rng.NextDouble() < have / (seen * target)) continue;
                    }
                    pts.Add(new CloudPoint((float)(x0 + px * cs), (float)(y0 + py * cs), z, 0, 0, 0)); cov.Add(hidden[c]);
                }
            parts[b] = (pts.ToArray(), cov.ToArray());
        });
        var kept = parts.Where(p => p.Points.Length > 0).ToList();
        progress?.Invoke(1);
        return new(kept.Select(p => new BucketPoints { Points = p.Points }).ToList(), kept.Select(p => p.Hidden).ToList(),
            kept.Sum(p => (long)p.Points.Length), work.Count, label.AsParallel().Count(l => l > 0) * cs * cs, found);
    }

    /// <summary>
    /// 橋で途切れた川などをつないだまとまりごとに、水面の高さを整える。
    /// 両岸が護岸で水面の点が 1 つも残っていない区間は、岸の高さを水面と読み違える。水は下流ほど低いので、
    /// 最も低い区画を出口とし、そこへ向かう途中の高さが、それより奥の高さを超えないようにする。
    /// </summary>
    private static void Settle(int[] label, Dictionary<int, Water> water, int nx, int ny)
    {
        var parent = water.Keys.ToDictionary(k => k, k => k);
        int Find(int a) { while (parent[a] != a) a = parent[a] = parent[parent[a]]; return a; }
        var used = new Dictionary<int, HashSet<(int, int)>>();
        for (int y = 0; y < ny; y++)
            for (int x = 0; x < nx; x++)
            {
                int id = label[y * nx + x];
                if (id <= 0) continue;
                if (!used.TryGetValue(id, out var set)) used[id] = set = [];
                set.Add((x / LevelCells, y / LevelCells));
                int right = x < nx - 1 ? label[y * nx + x + 1] : 0, down = y < ny - 1 ? label[(y + 1) * nx + x] : 0;
                if (right > 0 && right != id) parent[Find(id)] = Find(right);
                if (down > 0 && down != id) parent[Find(id)] = Find(down);
            }
        foreach (var group in used.Keys.GroupBy(Find).Select(g => g.ToList()).ToList())
        {
            var keys = new HashSet<(int X, int Y)>(); var level = new Dictionary<(int X, int Y), float>();
            foreach (int id in group)
            {
                keys.UnionWith(used[id]);
                foreach (var (k, v) in water[id].Level) if (!level.TryGetValue(k, out float old) || v < old) level[k] = v;
            }
            foreach (var k in level.Keys.Where(k => !keys.Contains(k)).ToList()) level.Remove(k);
            if (level.Count == 0) continue;
            level = Water.Smooth(level, keys, 0);

            // 川と用水路が輪になっていると、木はその途中で切れて、切れ目の高さが残る。離れた低い所からもう一度たどる
            float bottom = level.Values.Min();
            var far = Drain(level, keys, level.MinBy(k => k.Value).Key).Last(k => level[k] < bottom + 0.15f);
            Drain(level, keys, far);
            var sorted = level.Values.Order().ToArray();
            if (sorted[sorted.Length * 9 / 10] - sorted[sorted.Length / 10] < 0.3f) foreach (var k in keys) level[k] = sorted[sorted.Length / 2];
            else level = Water.Smooth(level, keys, 2);
            foreach (int id in group) water[id].Level = level;
        }
    }

    /// <summary>出口 root から広さ優先でたどった木の上で、奥の最も低い高さを手前へ伝える。たどった順（近い順）を返す</summary>
    private static List<(int X, int Y)> Drain(Dictionary<(int X, int Y), float> level, HashSet<(int X, int Y)> keys, (int X, int Y) root)
    {
        var order = new List<(int X, int Y)>(keys.Count);
        var from = new Dictionary<(int, int), (int, int)>(keys.Count); var depth = new Dictionary<(int, int), int>(keys.Count); // depth = 奥行き、steps = 出口からの遠さ
        var steps = new Dictionary<(int, int), int>(keys.Count);
        var q = new Queue<(int X, int Y)>();
        foreach (var start in keys.OrderBy(k => k == root ? float.MinValue : level[k]).ToList())
        {
            if (!from.TryAdd(start, start)) continue;
            q.Enqueue(start); steps[start] = 0;
            while (q.Count > 0)
            {
                var (x, y) = q.Dequeue(); order.Add((x, y));
                for (int j = -1; j <= 1; j++)
                    for (int i = -1; i <= 1; i++)
                        if (keys.Contains((x + i, y + j)) && from.TryAdd((x + i, y + j), (x, y))) { q.Enqueue((x + i, y + j)); steps[(x + i, y + j)] = steps[(x, y)] + 1; }
            }
        }
        // 出口から同じ遠さで隣り合う区画は、川の横断面。横断面の中では水平なので、低い方にそろえる（崖ぎわの読みすぎを除く）
        var seen = new HashSet<(int, int)>(keys.Count); var section = new List<(int X, int Y)>();
        foreach (var start in order)
        {
            if (!seen.Add(start)) continue;
            section.Clear(); section.Add(start);
            for (int n = 0; n < section.Count; n++)
                for (int j = -1; j <= 1; j++)
                    for (int i = -1; i <= 1; i++)
                    {
                        var k = (section[n].X + i, section[n].Y + j);
                        if (keys.Contains(k) && steps[k] == steps[start] && seen.Add(k)) section.Add(k);
                    }
            float z = section.Select(k => level[k]).Order().ElementAt(section.Count / 5);
            foreach (var k in section) if (level[k] < z + 4) level[k] = z; // 大きな段差はダムや堰なので残す
        }
        for (int i = order.Count - 1; i >= 0; i--)
        {
            var up = from[order[i]];
            if (up == order[i]) continue;
            level[up] = Math.Min(level[up], level[order[i]]);
            depth[up] = Math.Max(depth.GetValueOrDefault(up), depth.GetValueOrDefault(order[i]) + 1);
        }
        // 奥行きのない入り江だけが高いのは、岸を読んだもの
        foreach (var k in order)
            if (from[k] != k && depth.GetValueOrDefault(k) < 3) level[k] = Math.Min(level[k], level[from[k]] + 0.03f);
        return order;
    }

    /// <summary>水域を、水面の高さに点が薄く残る所と、橋や木の下へ広げる（label を書き換える）</summary>
    /// <returns>橋や木に隠れたマス</returns>
    private static bool[] Grow(int[] label, byte[] gap, ushort[] count, float[] low, Dictionary<int, Water> water, int nx, int ny, double cs, ParallelOptions po)
    {
        var q = new Queue<int>();
        void Spread(Func<int, int, int, int, bool> accept)
        {
            for (int c = 0; c < label.Length; c++) if (label[c] > 0) q.Enqueue(c);
            while (q.Count > 0)
            {
                int c = q.Dequeue(), x = c % nx, y = c / nx, id = label[c];
                if (x > 0) Try(c - 1, x - 1, y); if (x < nx - 1) Try(c + 1, x + 1, y); if (y > 0) Try(c - nx, x, y - 1); if (y < ny - 1) Try(c + nx, x, y + 1);
                void Try(int o, int ox, int oy) { if (label[o] <= 0 && accept(o, ox, oy, id)) { label[o] = id; q.Enqueue(o); } }
            }
        }
        for (int c = 0; c < label.Length; c++) if (label[c] < 0 || label[c] > 0 && !water.ContainsKey(label[c])) label[c] = 0;
        Spread((c, x, y, id) => gap[c] != 0 && count[c] > 0 && Math.Abs(low[c] - water[id].At(x + 0.5, y + 0.5)) < 0.15f);

        var dry = new bool[label.Length];
        Parallel.For(0, ny, po, y => { for (int c = y * nx; c < (y + 1) * nx; c++) dry[c] = label[c] <= 0; });
        double r = CoverRadius / cs;
        var far = Distance(dry, nx, ny, po);
        Parallel.For(0, ny, po, y => { for (int c = y * nx; c < (y + 1) * nx; c++) dry[c] = far[c] <= r; });
        var back = Distance(dry, nx, ny, po);
        for (int c = 0; c < label.Length; c++) dry[c] = back[c] > r && label[c] <= 0; // すき間（橋・木・堤防・細い切れ込み）

        // すき間が 2 つの水域をつなぐとき、川幅くらいの長さで接していれば橋。長く並んでいれば堤防なので、つながない
        var size = new Dictionary<int, (int Area, int Edge)>();
        for (int c = 0; c < label.Length; c++)
        {
            int id = label[c];
            if (id <= 0) continue;
            int x = c % nx;
            bool edge = x == 0 || x == nx - 1 || c < nx || c >= label.Length - nx || label[c - 1] != id || label[c + 1] != id || label[c - nx] != id || label[c + nx] != id;
            var (a, e) = size.GetValueOrDefault(id);
            size[id] = (a + 1, e + (edge ? 1 : 0));
        }
        var hidden = new bool[label.Length];
        var stack = new Stack<int>(); var part = new List<int>(); var touch = new Dictionary<int, int>();
        for (int s = 0; s < dry.Length; s++)
        {
            if (!dry[s]) continue;
            part.Clear(); touch.Clear(); dry[s] = false; stack.Push(s);
            while (stack.Count > 0)
            {
                int c = stack.Pop(), x = c % nx; part.Add(c);
                if (x > 0) See(c - 1); if (x < nx - 1) See(c + 1); if (c >= nx) See(c - nx); if (c < dry.Length - nx) See(c + nx);
            }
            void See(int o)
            {
                if (label[o] > 0) touch[label[o]] = touch.GetValueOrDefault(label[o]) + 1;
                else if (dry[o]) { dry[o] = false; stack.Push(o); }
            }
            if (touch.Count == 0) continue;
            if (touch.Count > 1 && touch.Values.Max() > Math.Max(40 / cs, 3 * touch.Keys.Min(id => 2.0 * size[id].Area / size[id].Edge))) continue;
            foreach (int c in part) hidden[c] = true;
        }
        Spread((c, x, y, id) => hidden[c]);
        Settle(label, water, nx, ny);
        // 水面より上に何もない所（岸の地面など）は、水域に入れない
        Parallel.For(0, ny, po, y =>
        {
            for (int x = 0; x < nx; x++)
            {
                int c = y * nx + x;
                if (!hidden[c] || label[c] <= 0) continue;
                float z = water[label[c]].At(x + 0.5, y + 0.5);
                if (count[c] == 0) hidden[c] = false; else if (low[c] < z + 0.5f) { hidden[c] = false; label[c] = 0; }
            }
        });
        return hidden;
    }

    private static void Rasterize(CloudPoint[][] blocks, float x0, float y0, double cs, int nx, ushort[] count, float[] low, ParallelOptions po)
    {
        Array.Fill(low, float.MaxValue);
        double inv = 1 / cs;
        // ブロックの境目のマスは、隣のブロックと同時に書くことがある
        Parallel.ForEach(blocks, po, b =>
        {
            foreach (ref readonly var p in b.AsSpan())
            {
                int i = (int)((p.Y - y0) * inv) * nx + (int)((p.X - x0) * inv);
                ref ushort n = ref count[i];
                ushort seen = Volatile.Read(ref n);
                while (seen < ushort.MaxValue) { ushort was = Interlocked.CompareExchange(ref n, (ushort)(seen + 1), seen); if (was == seen) break; seen = was; }
                ref float z = ref low[i];
                float old = Volatile.Read(ref z);
                while (p.Z < old) { float was = Interlocked.CompareExchange(ref z, p.Z, old); if (was == old) break; old = was; }
            }
        });
    }

    /// <summary>点のあるマスの、ふつうの点の数（5×5 の平均の中央値）</summary>
    private static double Typical(ushort[] count)
    {
        // 点のあるマスだけの中央値では、粗いデータで空のマスを数え落とす。64 マスずつの平均から求める
        var h = new long[4096];
        for (int i = 0; i + 64 <= count.Length; i += 64)
        {
            int sum = 0, used = 0;
            for (int k = i; k < i + 64; k++) { sum += count[k]; if (count[k] > 0) used++; }
            if (used >= 16) h[Math.Min(h.Length - 1, sum / 8)]++;
        }
        long half = h.Sum() / 2, acc = 0;
        for (int i = 0; i < h.Length; i++) if ((acc += h[i]) > half) return i / 8.0;
        return 0;
    }

    private static void Density(ushort[] count, int nx, int ny, double typical, byte[] gap, ParallelOptions po)
    {
        int full = (2 * Win + 1) * (2 * Win + 1);
        double t1 = GapRatio * typical * full, t2 = ThinRatio * typical * full;
        int cap = (int)Math.Ceiling(typical * 3); // 木や建物の縁の点の集まりが、隣の穴を隠さないように
        Parallel.For(0, ny, po, () => new int[nx + 2 * Win + 1], (y, _, col) =>
        {
            Array.Clear(col);
            for (int k = Math.Max(0, y - Win); k <= Math.Min(ny - 1, y + Win); k++)
                for (int x = 0; x < nx; x++) col[x + Win] += Math.Min(count[k * nx + x], cap);
            int sum = 0;
            for (int x = 0; x < 2 * Win; x++) sum += col[x];
            for (int x = 0; x < nx; x++)
            {
                sum += col[x + 2 * Win];
                gap[y * nx + x] = (byte)(sum < t1 ? 1 : sum < t2 ? 2 : 0);
                sum -= col[x];
            }
            return col;
        }, _ => { });
    }

    /// <summary>データの範囲の中か。点のある所を CloseRadius だけふくらませて縮めた範囲と、外につながらない穴</summary>
    private static Func<int, bool> Inside(ushort[] count, int nx, int ny, double cs, ParallelOptions po)
    {
        int f = Math.Max(1, (int)Math.Round(4 / cs)), r = (int)Math.Ceiling(CloseRadius / (f * cs)), pad = r + 2;
        int w = nx / f + 1 + 2 * pad, h = ny / f + 1 + 2 * pad;
        var empty = new bool[w * h];
        Array.Fill(empty, true);
        Parallel.For(0, ny / f + 1, po, by =>
        {
            for (int y = by * f; y < Math.Min(ny, (by + 1) * f); y++)
                for (int x = 0; x < nx; x++) if (count[y * nx + x] > 0) empty[(by + pad) * w + x / f + pad] = false;
        });
        var far = Distance(empty, w, h, po);                    // 点のある所からの距離
        for (int i = 0; i < far.Length; i++) empty[i] = far[i] <= r;
        var back = Distance(empty, w, h, po);                   // ふくらませた範囲の外からの距離
        var outside = new bool[w * h];
        var q = new Queue<int>();
        outside[0] = true; q.Enqueue(0);
        while (q.Count > 0)
        {
            int c = q.Dequeue(), x = c % w;
            if (x > 0) Go(c - 1); if (x < w - 1) Go(c + 1); if (c >= w) Go(c - w); if (c < outside.Length - w) Go(c + w);
        }
        void Go(int c) { if (!outside[c] && back[c] <= r) { outside[c] = true; q.Enqueue(c); } }
        return i => !outside[(i / nx / f + pad) * w + i % nx / f + pad];
    }

    /// <summary>true のマスについて、最も近い false のマスまでの距離（マス）</summary>
    private static float[] Distance(bool[] on, int w, int h, ParallelOptions po)
    {
        const float Far = 1e12f;
        var d = new float[on.Length];
        for (int i = 0; i < d.Length; i++) d[i] = on[i] ? Far : 0;
        Parallel.For(0, w, po, x => Line(d, x, w, h));
        Parallel.For(0, h, po, y => Line(d, y * w, 1, w));
        Parallel.For(0, h, po, y => { for (int i = y * w; i < (y + 1) * w; i++) d[i] = MathF.Sqrt(d[i]); });
        return d;

        static void Line(float[] d, int start, int step, int n)
        {
            var f = new double[n]; var v = new int[n]; var z = new double[n + 1];
            for (int i = 0; i < n; i++) f[i] = d[start + i * step];
            int k = 0; z[0] = double.NegativeInfinity; z[1] = double.PositiveInfinity;
            for (int q = 1; q < n; q++)
            {
                double s;
                while (true)
                {
                    int p = v[k];
                    s = (f[q] + (double)q * q - f[p] - (double)p * p) / (2.0 * (q - p));
                    if (s > z[k] || k == 0) break;
                    k--;
                }
                if (s <= z[k]) { v[k] = q; z[k + 1] = double.PositiveInfinity; continue; }
                v[++k] = q; z[k] = s; z[k + 1] = double.PositiveInfinity;
            }
            k = 0;
            for (int q = 0; q < n; q++) { while (z[k + 1] < q) k++; d[start + q * step] = (float)Math.Min(1e12, f[v[k]] + (double)(q - v[k]) * (q - v[k])); }
        }
    }

    /// <summary>ひとつながりの水域の、水面の高さ</summary>
    private sealed class Water
    {
        /// <summary>隣の区画とこれより高さが違えば、ダムや堰の段差とみなす</summary>
        private const float Step = 1.5f;
        public required Body Body;
        public Dictionary<(int, int), float> Level = [];

        public static Water Measure(List<int> cells, int id, int[] label, ushort[] count, float[] low, Func<int, bool> inside, int nx, int ny, double cs)
        {
            // 穴の中に残った点と、ふちから 1.5 m までの点の高さを、区画ごとに集める
            var samples = new Dictionary<(int, int), List<float>>();
            var ring = new HashSet<int>();
            int reach = Math.Max(1, (int)Math.Round(1.5 / cs)), outer = Math.Max(2, (int)Math.Round(4 / cs));
            long sx = 0, sy = 0; int total = 0, edges = 0, bank = 0, wall = 0, drop = 0, open = 0;
            var rim = new List<int>();
            void Take(int c)
            {
                var key = (c % nx / LevelCells, c / nx / LevelCells);
                if (!samples.TryGetValue(key, out var l)) samples[key] = l = [];
                l.Add(low[c]); total++;
            }
            foreach (int c in cells)
            {
                int x = c % nx, y = c / nx; sx += x; sy += y;
                if (count[c] > 0) Take(c);
                bool edge = x > 0 && label[c - 1] != id || x < nx - 1 && label[c + 1] != id || y > 0 && label[c - nx] != id || y < ny - 1 && label[c + nx] != id;
                if (!edge) continue;
                rim.Add(c);
                for (int j = Math.Max(0, y - reach); j <= Math.Min(ny - 1, y + reach); j++)
                    for (int i = Math.Max(0, x - reach); i <= Math.Min(nx - 1, x + reach); i++)
                    {
                        int o = j * nx + i;
                        if (label[o] != id && count[o] > 0 && ring.Add(o)) Take(o);
                    }
            }
            double area = cells.Count * cs * cs, mx = (double)sx / cells.Count, my = (double)sy / cells.Count;
            var w = new Water { Body = new(mx, my, area, 0, 0, 0, 0, 0, 0, 0, total, "点がない") };
            if (total < 8) return w;

            // 区画ごとの低い方の高さ。点が足りなければ周りの区画まで広げる
            var keys = cells.Select(c => (c % nx / LevelCells, c / nx / LevelCells)).ToHashSet();
            var level = new Dictionary<(int X, int Y), float>();
            var rough = new List<float>();
            var pool = new List<float>();
            foreach (var (kx, ky) in keys)
            {
                for (int r = 1; r <= 3; r++)
                {
                    pool.Clear();
                    for (int j = -r; j <= r; j++) for (int i = -r; i <= r; i++) if (samples.TryGetValue((kx + i, ky + j), out var l)) pool.AddRange(l);
                    if (pool.Count >= 40) break;
                }
                if (pool.Count < 8) continue;
                pool.Sort();
                level[(kx, ky)] = pool[pool.Count / 10];
                rough.Add(pool[pool.Count / 2] - pool[pool.Count / 10]);
            }
            if (level.Count == 0) return w;
            var sorted = level.Values.Order().ToArray(); rough.Sort();
            float a = sorted[sorted.Length / 10], b = sorted[sorted.Length * 9 / 10];
            if (b - a < 0.3f) { float m = sorted[sorted.Length / 2]; foreach (var k in keys) level[k] = m; }
            else level = Smooth(level, keys, 6);
            w.Level = level;

            // ふちの外側が高くなっているか（岸）、すぐ隣が高くそびえているか（建物や崖の陰）
            foreach (int c in rim)
            {
                int x = c % nx, y = c / nx;
                float z = level[(x / LevelCells, y / LevelCells)];
                foreach (var (dx, dy) in Around)
                {
                    int px = x + dx, py = y + dy;
                    if ((uint)px >= nx || (uint)py >= ny || label[py * nx + px] == id) continue;
                    edges++;
                    if (!inside(py * nx + px)) { open++; continue; }
                    float hi = float.MinValue, lo = float.MaxValue, near = float.MaxValue;
                    for (int t = 1; t <= 2 * outer; t++)
                    {
                        int qx = x + dx * t, qy = y + dy * t;
                        if ((uint)qx >= nx || (uint)qy >= ny) break;
                        float l = low[qy * nx + qx];
                        if (l == float.MaxValue || label[qy * nx + qx] == id) continue;
                        hi = Math.Max(hi, l); lo = Math.Min(lo, l); if (t <= reach) near = Math.Min(near, l);
                    }
                    if (hi > z + 0.3f) bank++;
                    if (lo != float.MaxValue && lo < z - 1.5f) drop++;
                    if (near != float.MaxValue && near > z + 2.5f) wall++;
                }
            }
            double all = Math.Max(1, edges), length = cs * LevelCells * Math.Sqrt(Math.Pow(keys.Max(k => k.Item1) - keys.Min(k => k.Item1), 2) + Math.Pow(keys.Max(k => k.Item2) - keys.Min(k => k.Item2), 2));
            var body = new Body(mx, my, area, a, b, bank / all, wall / all, drop / all, open / all, rough[rough.Count / 2], total, "");
            w.Body = body with { Reason = Reject(body, Math.Max(length, Math.Sqrt(area))) };
            return w;
        }

        /// <summary>水面とは考えにくい理由。なければ空</summary>
        private static string Reject(Body b, double length)
        {
            if (b.High - b.Low > Math.Max(0.5, 0.06 * length)) return "平らでない";
            if (b.Open > 0.25) return "データの端";
            if (b.Drop > 0.3 && b.Area < 2000) return "周りより高い";
            if (b.Area < 150 ? b.Wall > 0.3 || b.Rough > 1.5 : b.Wall > 0.7) return "建物や崖の陰";
            return "";
        }

        /// <summary>マスの座標での水面の高さ。区画の中心どうしの間は補間する</summary>
        public float At(double x, double y)
        {
            double fx = x / LevelCells - 0.5, fy = y / LevelCells - 0.5;
            int ix = (int)Math.Floor(fx), iy = (int)Math.Floor(fy);
            // ダムや堰の段差をまたぐときは、坂にせず近い方の区画に合わせる
            bool step = Level.TryGetValue(((int)x / LevelCells, (int)y / LevelCells), out float here);
            double sum = 0, weight = 0;
            for (int j = 0; j <= 1; j++)
                for (int i = 0; i <= 1; i++)
                    if (Level.TryGetValue((ix + i, iy + j), out float v) && (!step || Math.Abs(v - here) < Step))
                    {
                        double k = (i == 0 ? 1 - (fx - ix) : fx - ix) * (j == 0 ? 1 - (fy - iy) : fy - iy) + 1e-6;
                        sum += v * k; weight += k;
                    }
            if (weight > 0) return (float)(sum / weight);
            double best = double.MaxValue; float z = 0;
            for (int j = -3; j <= 4; j++)
                for (int i = -3; i <= 4; i++)
                    if (Level.TryGetValue((ix + i, iy + j), out float v) && (i - 0.5) * (i - 0.5) + (j - 0.5) * (j - 0.5) is var d && d < best) { best = d; z = v; }
            return best < double.MaxValue ? z : Level.Values.First();
        }

        private static readonly (int, int)[] Around = [(1, 0), (-1, 0), (0, 1), (0, -1)];

        /// <summary>区画ごとの高さを、つながっている隣どうしでならす。読み取れなかった区画は周りから埋める</summary>
        public static Dictionary<(int X, int Y), float> Smooth(Dictionary<(int X, int Y), float> level, HashSet<(int, int)> keys, int passes)
        {
            var known = level;
            for (int pass = 0; pass < 400; pass++)
            {
                var next = new Dictionary<(int X, int Y), float>(keys.Count);
                foreach (var (x, y) in keys)
                {
                    float sum = 0; int n = 0; bool own = level.TryGetValue((x, y), out float mine);
                    for (int j = -1; j <= 1; j++) for (int i = -1; i <= 1; i++)
                            if (level.TryGetValue((x + i, y + j), out float v) && (!own || Math.Abs(v - mine) < Step)) { sum += v; n++; }
                    if (n > 0) next[(x, y)] = sum / n;
                }
                bool full = next.Count == keys.Count;
                level = next;
                if (full && pass >= passes) break;
            }
            foreach (var k in keys) level.TryAdd(k, known.Values.Min());
            return level;
        }
    }
}
