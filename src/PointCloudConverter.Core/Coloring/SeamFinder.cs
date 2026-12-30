using System.Numerics;

namespace PointCloudConverter.Core.Coloring;

/// <summary>
/// 航空写真を 1 枚ずつつなぎ合わせた継ぎ目（数百 m の網目）を、点の色から探す。向きは問わない。
/// 道路や建物の縁と違い、継ぎ目では模様が左右で続いていて、線の両側で明るさだけが同じ割合でずれる。
/// 1. 粗い格子を少しずつ回し、線に沿って同じ向きの段差が続く所を候補にする
/// 2. 細かい格子で、段差がその 1 本だけで起きているか、色味が変わらないかを 1 本ずつ確かめ、位置を合わせる
/// 3. 継ぎ目の向きはそろっているので、確かな線の向きを調べ、それに合う線だけを残す
/// </summary>
public static class SeamFinder
{
    private const float MaxCell = 1;       // これより粗い点群では、継ぎ目と地面の模様を見分けられない
    private const int TileCells = 4500;    // 一度に調べる格子の大きさ
    private const float Overlap = 150;     // 隣の区画と重ねて調べる幅（m）
    private const int Half = 7;            // 線の左右に見る格子の数
    private static readonly int[] Offsets = [-5, -4, -3, 0, 3, 4, 5]; // 段差を測る位置。0 が線の上、ほかは比べるための隣

    private sealed class Grid
    {
        public int W, H;
        public float Cell, X0, Z0;
        public Vector3[] Log = [];
        public bool[] Has = [];

        /// <summary>2 × 2 個ずつまとめた明るさ。点のない所は NaN</summary>
        public float[] HalfGray(out int w, out int h)
        {
            int hw = w = (W + 1) / 2, hh = h = (H + 1) / 2;
            var gray = new float[hw * hh];
            Parallel.For(0, hh, z =>
            {
                for (int x = 0; x < hw; x++)
                {
                    float sum = 0;
                    int n = 0;
                    for (int k = 0; k < 4; k++)
                    {
                        int i = 2 * x + (k & 1), j = 2 * z + (k >> 1);
                        if (i >= W || j >= H || !Has[j * W + i]) continue;
                        sum += Mean(Log[j * W + i]);
                        n++;
                    }
                    gray[z * hw + x] = n > 0 ? sum / n : float.NaN;
                }
            });
            return gray;
        }
    }

    /// <summary>線分と、その両側の色の差を測った結果</summary>
    private record struct Line(float X0, float Z0, float X1, float Z1)
    {
        public float Step, Spread;       // 段差の中央値とばらつき
        public float Side, SideSpread;   // すぐ隣で測った段差の最大とばらつき
        public float Agree, Chroma, Score;
        public bool Crosses;             // 明るさの違う素材（舗装と芝生など）をまたいでも、同じように段差がある
        public readonly float Length => MathF.Sqrt((X1 - X0) * (X1 - X0) + (Z1 - Z0) * (Z1 - Z0));
        public readonly float Size => MathF.Abs(Step);
        public readonly double Angle => (Math.Atan2(X1 - X0, Z1 - Z0) * 180 / Math.PI + 360) % 180;

        /// <summary>これだけで継ぎ目と言えるほど、はっきりしている</summary>
        public readonly bool Clear => Length > 45 && Size is > 0.03f and < 0.4f && Score > 11 && Agree > 0.82f
            && Side < 0.15f * Size + 0.003f && Chroma < 0.12f * Size + 0.004f && Spread < 1.35f * SideSpread + 0.005f;
        /// <summary>はっきりした継ぎ目につながっていれば、継ぎ目とみなす</summary>
        public readonly bool Likely => Length > 28 && Size is > 0.025f and < 0.45f && Score > 8 && Agree > 0.76f
            && Side < 0.3f * Size + 0.004f && Chroma < 0.2f * Size + 0.006f && Spread < 1.5f * SideSpread + 0.01f;
        public readonly bool Possible => Size is > 0.02f and < 0.45f && Score > 8 && Agree > 0.72f
            && Side < 0.3f * Size + 0.005f && Chroma < 0.3f * Size + 0.01f && Spread < 1.5f * SideSpread + 0.01f;
    }

    private static float Mean(Vector3 v) => (v.X + v.Y + v.Z) / 3;

    /// <param name="first">先にかけておく補正（まとまりごとの色調）。残った継ぎ目だけを探す</param>
    /// <returns>継ぎ目がないか、点が粗すぎて探せなければ null</returns>
    public static SeamModel? Find(Vector3[] positions, uint[] colors, IReadOnlyList<(int Start, int Count)> blocks, float spacing,
        ToneTransform? first, CancellationToken cancel)
    {
        float cell = Math.Max(0.4f, spacing * 1.3f);
        if (cell > MaxCell) return null;
        var options = new ParallelOptions { CancellationToken = cancel };
        var box = new (Vector2 Min, Vector2 Max)[blocks.Count];
        Parallel.For(0, box.Length, options, b =>
        {
            Vector2 lo = new(float.MaxValue), hi = new(float.MinValue);
            for (int i = blocks[b].Start; i < blocks[b].Start + blocks[b].Count; i++)
            {
                var p = new Vector2(positions[i].X, positions[i].Z);
                lo = Vector2.Min(lo, p); hi = Vector2.Max(hi, p);
            }
            box[b] = (lo, hi);
        });
        Vector2 min = box.Select(b => b.Min).Aggregate(Vector2.Min), max = box.Select(b => b.Max).Aggregate(Vector2.Max);

        float tile = TileCells * cell, stride = tile - Overlap;
        var lines = new List<Line>();
        var parts = new List<(Vector2 Lo, Vector2 Hi, List<Line> Lines)>();
        for (float z = min.Y; z == min.Y || z < max.Y - Overlap; z += stride)
            for (float x = min.X; x == min.X || x < max.X - Overlap; x += stride)
            {
                cancel.ThrowIfCancellationRequested();
                Vector2 lo = new(x, z), hi = Vector2.Min(new(x + tile, z + tile), max);
                var inside = Enumerable.Range(0, box.Length).Where(b => blocks[b].Count > 0 && box[b].Max.X >= lo.X && box[b].Min.X <= hi.X
                                                                       && box[b].Max.Y >= lo.Y && box[b].Min.Y <= hi.Y).ToList();
                if (inside.Count == 0) continue;
                var g = BuildGrid(positions, colors, blocks, inside, lo, hi, cell, first, options);
                foreach (var l in Search(g, options)) Merge(lines, l);
            }

        var seams = Select(lines);
        if (seams.Count == 0) return null;
        Join(seams);
        var result = Measure(positions, colors, blocks, box, seams, cell, first, options);
        return result.Length == 0 ? null : SeamModel.Create(result, min.X, min.Y, max.X, max.Y, cancel);
    }

    private static Grid BuildGrid(Vector3[] pos, uint[] col, IReadOnlyList<(int Start, int Count)> blocks, List<int> inside, Vector2 lo, Vector2 hi,
        float cell, ToneTransform? first, ParallelOptions options)
    {
        var g = new Grid { Cell = cell, X0 = lo.X, Z0 = lo.Y, W = (int)((hi.X - lo.X) / cell) + 1, H = (int)((hi.Y - lo.Y) / cell) + 1 };
        int n = g.W * g.H;
        var sum = new int[3 * n];
        var count = new int[n];
        Parallel.ForEach(inside, options, b =>
        {
            // ブロックの中はシャッフル済みなので、先頭だけで足りる
            for (int i = blocks[b].Start, e = i + Math.Min(blocks[b].Count, 500_000); i < e; i++)
            {
                int x = (int)MathF.Floor((pos[i].X - lo.X) / cell), z = (int)MathF.Floor((pos[i].Z - lo.Y) / cell);
                if ((uint)x >= (uint)g.W || (uint)z >= (uint)g.H) continue;
                int k = z * g.W + x;
                uint c = first?.Apply(pos[i].X, pos[i].Z, col[i]) ?? col[i];
                Interlocked.Add(ref sum[3 * k], (byte)(c >> 16));
                Interlocked.Add(ref sum[3 * k + 1], (byte)(c >> 8));
                Interlocked.Add(ref sum[3 * k + 2], (byte)c);
                Interlocked.Increment(ref count[k]);
            }
        });
        g.Log = new Vector3[n];
        g.Has = new bool[n];
        Parallel.For(0, n, k =>
        {
            if (count[k] == 0) return;
            g.Has[k] = true;
            float L(int c) => MathF.Log(Math.Max(6, sum[3 * k + c] / (float)count[k]));
            g.Log[k] = new Vector3(L(0), L(1), L(2));
        });
        return g;
    }

    private static List<Line> Search(Grid g, ParallelOptions options)
    {
        var candidates = Candidates(g, options);
        var found = new List<Line>();
        Parallel.ForEach(candidates, options, c =>
        {
            if (Refine(g, c) is { } l && l.Possible) lock (found) found.Add(l);
        });
        var result = new List<Line>();
        foreach (var l in found.OrderByDescending(l => l.Score).ThenBy(l => l.X0).ThenBy(l => l.Z0))
        {
            options.CancellationToken.ThrowIfCancellationRequested();
            if (!result.Any(r => Overlaps(l, r))) Merge(result, WithCrossing(g, Extend(g, l)));
        }
        return result;
    }

    private static void Merge(List<Line> list, Line l)
    {
        list.RemoveAll(r => r.Score <= l.Score && Overlaps(r, l));
        if (!list.Any(r => Overlaps(l, r))) list.Add(l);
    }

    /// <summary>a が b とほとんど同じ所にあるか</summary>
    private static bool Overlaps(Line a, Line b)
    {
        float l = b.Length, dx = (b.X1 - b.X0) / l, dz = (b.Z1 - b.Z0) / l;
        float Across(float x, float z) => MathF.Abs((x - b.X0) * dz - (z - b.Z0) * dx);
        float Along(float x, float z) => (x - b.X0) * dx + (z - b.Z0) * dz;
        float v0 = Along(a.X0, a.Z0), v1 = Along(a.X1, a.Z1);
        if (v0 > v1) (v0, v1) = (v1, v0);
        if (MathF.Min(v1, l) - MathF.Max(v0, 0) < 0.4f * a.Length) return false;
        return Across((a.X0 + a.X1) / 2, (a.Z0 + a.Z1) / 2) < 5 && (Across(a.X0, a.Z0) < 8 || Across(a.X1, a.Z1) < 8);
    }

    // ---------------------------------------------------------------- 1. 候補
    private static List<Line> Candidates(Grid g, ParallelOptions options)
    {
        const int angles = 90, ring = 16;
        float cell = 2 * g.Cell;
        var gray = g.HalfGray(out int w, out int h);
        int reach = Math.Max(10, (int)(20 / cell)), minRun = (int)(12 / cell), maxGap = (int)(6 / cell);
        var all = new List<Line>();
        Parallel.For(0, angles, options, angle =>
        {
            // u = 線を横切る向き、v = 線に沿う向き
            double th = angle * Math.PI / angles;
            float dx = (float)Math.Sin(th), dz = (float)Math.Cos(th);
            float[] us = [0, w * dz, -h * dx, w * dz - h * dx], vs = [0, w * dx, h * dz, w * dx + h * dz];
            int u0 = (int)MathF.Floor(us.Min()), v0 = (int)MathF.Floor(vs.Min()), nu = (int)us.Max() - u0 + 2, nv = (int)vs.Max() - v0 + 2;
            float[][] New() => Enumerable.Range(0, ring).Select(_ => new float[nv]).ToArray();
            float[][] value = New(), step = New(), noise = New(), quality = New();
            var local = new List<Line>();
            for (int u = 0; u < nu + 8; u++)
            {
                var row = value[u % ring];
                for (int v = 0; v < nv; v++)
                {
                    float a = u0 + u + 0.5f, b = v0 + v + 0.5f;
                    int x = (int)MathF.Floor(a * dz + b * dx), z = (int)MathF.Floor(b * dz - a * dx);
                    row[v] = (uint)x < (uint)w && (uint)z < (uint)h ? gray[z * w + x] : float.NaN;
                }
                if (u >= 4) Steps(value[(u - 4) % ring], value[(u - 3) % ring], value[(u - 1) % ring], value[u % ring], step[(u - 2) % ring], noise[(u - 2) % ring]);
                if (u >= 8)
                {
                    float[] s = step[(u - 5) % ring], l = step[(u - 8) % ring], r = step[(u - 2) % ring], e = noise[(u - 5) % ring], q = quality[(u - 5) % ring];
                    for (int v = 0; v < nv; v++)
                    {
                        float size = MathF.Abs(s[v]);
                        q[v] = size < 0.025f || Math.Max(Math.Abs(l[v]), Math.Abs(r[v])) > 0.5f * size ? 0 : size / e[v];
                    }
                }
                if (u >= 10) Runs(u - 7);
            }
            lock (all) all.AddRange(local);

            // 左 2 列と右 2 列の差の、線に沿った平均とばらつき。まん中の列は両側の色が混ざるので使わない
            void Steps(float[] a, float[] b, float[] c, float[] d, float[] mean, float[] spread)
            {
                double sum = 0, square = 0;
                int n = 0, sign = 0;
                void Add(int v, int k)
                {
                    float t = (c[v] + d[v] - a[v] - b[v]) / 2;
                    if (!(MathF.Abs(t) < 0.45f)) return;
                    sum += k * t; square += k * t * t; n += k;
                    sign += t > 0.01f ? k : t < -0.01f ? -k : 0;
                }
                for (int v = -reach; v < nv; v++)
                {
                    if (v + reach < nv) Add(v + reach, 1);
                    if (v - reach - 1 >= 0) Add(v - reach - 1, -1);
                    if (v < 0) continue;
                    float m = n > 0 ? (float)(sum / n) : 0, s2 = n > 0 ? (float)(square / n) - m * m : 1;
                    bool ok = n > reach * 1.3f && Math.Abs(sign) > 0.35f * n && s2 < 0.04f;
                    mean[v] = n > reach * 0.5f ? m : 0;
                    spread[v] = ok ? MathF.Sqrt(Math.Max(0, s2) + 1e-4f) : float.PositiveInfinity;
                }
            }

            void Runs(int u)
            {
                float[] q = quality[u % ring], a = quality[(u - 1) % ring], b = quality[(u + 1) % ring], a2 = quality[(u - 2 + ring) % ring], b2 = quality[(u + 2) % ring], s = step[u % ring];
                int start = -1, last = 0;
                for (int v = 0; v <= nv; v++)
                {
                    bool on = v < nv && q[v] > 0 && q[v] >= a[v] && q[v] >= b[v] && q[v] >= 0.98f * a2[v] && q[v] >= 0.98f * b2[v] && (start < 0 || s[v] * s[start] > 0);
                    if (on) { if (start < 0) start = v; last = v; continue; }
                    if (start < 0 || (v < nv && v - last <= maxGap)) continue;
                    if (last - start >= minRun)
                    {
                        float c = u0 + u + 0.5f, p = v0 + start - reach * 0.5f, e = v0 + last + reach * 0.5f;
                        local.Add(new Line((c * dz + p * dx) * cell + g.X0, (p * dz - c * dx) * cell + g.Z0, (c * dz + e * dx) * cell + g.X0, (e * dz - c * dx) * cell + g.Z0));
                    }
                    start = -1;
                }
            }
        });
        return all;
    }

    // ---------------------------------------------------------------- 2. 確認
    [ThreadStatic] private static float[][]? _buffers;

    private static float Median(float[] a, int n)
    {
        if (n == 0) return 0;
        Array.Sort(a, 0, n);
        return a[n / 2];
    }

    private static bool Test(Grid g, float x0, float z0, float x1, float z1, out Line line)
    {
        line = new Line(x0, z0, x1, z1);
        float length = line.Length;
        int n = (int)(length / g.Cell);
        if (n < 24) return false;
        float dx = (x1 - x0) / length, dz = (z1 - z0) / length;
        if (_buffers == null || _buffers[0].Length < n) _buffers = Enumerable.Range(0, 10).Select(_ => new float[2 * n]).ToArray();
        var buf = _buffers;
        Span<int> count = stackalloc int[7];
        Span<Vector3> v = stackalloc Vector3[2 * Half + 1];
        Span<bool> has = stackalloc bool[2 * Half + 1];
        for (int i = 0; i < n; i++)
        {
            Sample(g, line, dx, dz, i, v, has);
            for (int o = 0; o < Offsets.Length; o++)
            {
                int k = Half + Offsets[o];
                if (!Difference(v, has, k, out var d)) continue;
                float m = Mean(d);
                if (Offsets[o] == 0) { buf[7][count[o]] = d.X - m; buf[8][count[o]] = d.Z - m; }
                buf[o][count[o]++] = m;
            }
        }
        const int center = 3;
        int nc = count[center];
        if (nc < 24) return false;
        float Spread(float[] a, int c, float med)
        {
            for (int i = 0; i < c; i++) buf[9][i] = MathF.Abs(a[i] - med);
            return Median(buf[9], c) * 1.48f;
        }
        line.Step = Median(buf[center], nc);
        line.Spread = Spread(buf[center], nc, line.Step);
        int same = 0, sides = 0;
        for (int i = 0; i < nc; i++) if (buf[center][i] * line.Step > 0) same++;
        for (int o = 0; o < Offsets.Length; o++)
        {
            if (o == center || count[o] < 20) continue;
            float m = Median(buf[o], count[o]);
            line.Side = Math.Max(line.Side, MathF.Abs(m));
            line.SideSpread += Spread(buf[o], count[o], m);
            sides++;
        }
        if (sides == 0) return false;
        line.SideSpread /= sides;
        line.Chroma = Math.Max(MathF.Abs(Median(buf[7], nc)), MathF.Abs(Median(buf[8], nc)));
        line.Agree = same / (float)nc;
        line.Score = (2 * line.Agree - 1) * line.Size / (line.Spread + 0.002f) * MathF.Sqrt(nc);
        return true;
    }

    private static bool Difference(ReadOnlySpan<Vector3> v, ReadOnlySpan<bool> has, int k, out Vector3 d)
    {
        Vector3 a = default, b = default;
        int na = 0, nb = 0;
        for (int t = 1; t <= 2; t++)
        {
            if (has[k - t]) { a += v[k - t]; na++; }
            if (has[k + t]) { b += v[k + t]; nb++; }
        }
        d = na > 0 && nb > 0 ? b / nb - a / na : default;
        return na > 0 && nb > 0;
    }

    /// <summary>両端を少しずつ左右に動かして、いちばんはっきりする位置に合わせる</summary>
    private static Line? Refine(Grid g, Line c)
    {
        if (!Test(g, c.X0, c.Z0, c.X1, c.Z1, out var best) || best.Agree < 0.65f || best.Size < 0.02f || best.Score < 4
            || best.Chroma > 0.3f * best.Size + 0.015f || best.Side > 0.5f * best.Size + 0.01f) return null;
        float l = c.Length, nx = (c.Z1 - c.Z0) / l, nz = -(c.X1 - c.X0) / l;
        foreach (float h in (ReadOnlySpan<float>)[2.5f * g.Cell, 1.25f * g.Cell, 0.6f * g.Cell])
        {
            var b = best;
            for (int i = -1; i <= 1; i++)
                for (int j = -1; j <= 1; j++)
                    if ((i != 0 || j != 0) && Test(g, b.X0 + i * h * nx, b.Z0 + i * h * nz, b.X1 + j * h * nx, b.Z1 + j * h * nz, out var t) && t.Score > best.Score) best = t;
        }
        return best;
    }

    /// <summary>同じ向きの段差が続くかぎり、線を両側へ延ばす</summary>
    private static Line Extend(Grid g, Line s)
    {
        const float piece = 24;
        for (int end = 0; end < 2; end++)
            for (int it = 0; it < 60; it++)
            {
                float l = s.Length, dx = (s.X1 - s.X0) / l, dz = (s.Z1 - s.Z0) / l;
                float ax = end == 0 ? s.X1 : s.X0 - piece * dx, az = end == 0 ? s.Z1 : s.Z0 - piece * dz;
                if (!Test(g, ax, az, ax + piece * dx, az + piece * dz, out var p) || p.Step * s.Step <= 0 || p.Agree < 0.62f
                    || p.Size < 0.3f * s.Size || p.Side > 0.6f * p.Size + 0.01f) break;
                Line best = default;
                foreach (float h in (ReadOnlySpan<float>)[0, g.Cell, -g.Cell, 2 * g.Cell, -2 * g.Cell])
                {
                    var (x0, z0, x1, z1) = end == 0 ? (s.X0, s.Z0, s.X1 + piece * dx + h * dz, s.Z1 + piece * dz - h * dx)
                        : (s.X0 - piece * dx + h * dz, s.Z0 - piece * dz - h * dx, s.X1, s.Z1);
                    if (Test(g, x0, z0, x1, z1, out var t) && t.Score > best.Score) best = t;
                }
                if (best.Score < 0.98f * s.Score) break;
                s = best;
            }
        return s;
    }

    /// <summary>線の両側の明るさが途中で大きく変わり、暗い所でも明るい所でも同じ向きの段差があるかを調べる</summary>
    private static Line WithCrossing(Grid g, Line l)
    {
        float length = l.Length, dx = (l.X1 - l.X0) / length, dz = (l.Z1 - l.Z0) / length;
        var samples = new List<(float Level, float Step)>();
        Span<Vector3> v = stackalloc Vector3[2 * Half + 1];
        Span<bool> has = stackalloc bool[2 * Half + 1];
        for (int i = 0; i < (int)(length / g.Cell); i++)
        {
            Sample(g, l, dx, dz, i, v, has);
            if (!Difference(v, has, Half, out var d)) continue;
            float sum = 0;
            int n = 0;
            for (int k = 0; k < v.Length; k++) if (has[k]) { sum += Mean(v[k]); n++; }
            samples.Add((sum / n, Mean(d)));
        }
        if (samples.Count < 40) return l;
        samples.Sort((a, b) => a.Level.CompareTo(b.Level));
        int part = samples.Count / 5; // 暗いほうと明るいほうの 2 割ずつ
        float Level(int from) => samples.Skip(from).Take(part).Average(s => s.Level);
        float Step(int from) => Median(samples.Skip(from).Take(part).Select(s => s.Step).ToArray(), part) / l.Step;
        int top = samples.Count - part;
        l.Crosses = Level(top) - Level(0) > 0.3f && Step(0) is > 0.4f and < 2 && Step(top) is > 0.4f and < 2;
        return l;
    }

    private static void Sample(Grid g, Line l, float dx, float dz, int i, Span<Vector3> v, Span<bool> has)
    {
        float px = (l.X0 - g.X0) / g.Cell + (i + 0.5f) * dx, pz = (l.Z0 - g.Z0) / g.Cell + (i + 0.5f) * dz;
        for (int k = 0; k < v.Length; k++)
        {
            int x = (int)MathF.Floor(px + (k - Half) * dz), z = (int)MathF.Floor(pz - (k - Half) * dx);
            has[k] = (uint)x < (uint)g.W && (uint)z < (uint)g.H && g.Has[z * g.W + x];
            if (has[k]) v[k] = g.Log[z * g.W + x];
        }
    }

    // ---------------------------------------------------------------- 3. 選別と測定
    private static List<Line> Select(List<Line> lines)
    {
        var clear = lines.Where(l => l.Clear).ToList();
        // 継ぎ目は、ほぼ直交する 2 つの向きにそろう。確かな線がいちばん集まる向きを求める
        static double Off(double angle, double axis) => Math.Abs(((angle - axis) % 90 + 135) % 90 - 45);
        double axis = Enumerable.Range(0, 90).MaxBy(t => clear.Where(l => Off(l.Angle, t) < 7).Sum(l => l.Length));
        double aligned = clear.Where(l => Off(l.Angle, axis) < 14).Sum(l => l.Length);
        // 向きがばらばらなら、たまたま条件に合った地面の模様とみなす
        if (aligned < 200 || aligned < 0.6 * clear.Sum(l => l.Length)) return [];
        // 舗装の目地や塗り分けは 1 つの素材の中だけにある。素材をまたいで続く線が十分になければ、継ぎ目ではない
        double crossing = clear.Where(l => l.Crosses && Off(l.Angle, axis) < 14).Sum(l => l.Length);
        if (crossing < 200 || crossing < 0.3 * aligned) return [];
        var seams = clear.Where(l => Off(l.Angle, axis) < 14).ToList();
        var rest = lines.Where(l => !l.Clear && l.Likely && Off(l.Angle, axis) < 12).ToList();
        for (bool added = true; added;)
        {
            added = false;
            for (int i = rest.Count - 1; i >= 0; i--)
                if (seams.Any(s => Touches(rest[i], s) || Touches(s, rest[i]))) { seams.Add(rest[i]); rest.RemoveAt(i); added = true; }
        }
        return seams;
    }

    /// <summary>a のどちらかの端が、b の線（少し延ばしたものを含む）の近くにあるか</summary>
    private static bool Touches(Line a, Line b) => Near(a.X0, a.Z0, b) || Near(a.X1, a.Z1, b);

    private static bool Near(float x, float z, Line b)
    {
        float l = b.Length, dx = (b.X1 - b.X0) / l, dz = (b.Z1 - b.Z0) / l;
        float v = Math.Clamp((x - b.X0) * dx + (z - b.Z0) * dz, -20, l + 20);
        return Vector2.Distance(new(x, z), new(b.X0 + v * dx, b.Z0 + v * dz)) < 15;
    }

    /// <summary>少し手前で途切れた端を、突き当たる継ぎ目まで延ばす（はみ出した端は、突き当たる所で止める）</summary>
    private static void Join(List<Line> seams)
    {
        for (int i = 0; i < seams.Count; i++)
        {
            var s = seams[i];
            float l = s.Length, dx = (s.X1 - s.X0) / l, dz = (s.Z1 - s.Z0) / l;
            float head = 0, tail = 0, bestHead = 25, bestTail = 25;
            for (int k = 0; k < seams.Count; k++)
            {
                if (k == i) continue;
                var o = seams[k];
                float ox = o.X1 - o.X0, oz = o.Z1 - o.Z0, det = dx * oz - dz * ox;
                if (Math.Abs(det) < 0.4f * o.Length) continue; // ほぼ平行
                float t = ((o.X0 - s.X0) * oz - (o.Z0 - s.Z0) * ox) / det, u = ((o.X0 - s.X0) * dz - (o.Z0 - s.Z0) * dx) / det;
                float margin = 20 / o.Length;
                if (u < -margin || u > 1 + margin) continue;
                if (Math.Abs(t) < bestHead) { bestHead = Math.Abs(t); head = t; }
                if (Math.Abs(t - l) < bestTail) { bestTail = Math.Abs(t - l); tail = t - l; }
            }
            seams[i] = s with { X0 = s.X0 + head * dx, Z0 = s.Z0 + head * dz, X1 = s.X1 + tail * dx, Z1 = s.Z1 + tail * dz };
        }
        seams.RemoveAll(s => s.Length < 10);
    }

    /// <summary>継ぎ目に沿って約 20 m ごとに、両側の色の差を測る（1 本の中でも差は変わる）</summary>
    private static Seam[] Measure(Vector3[] pos, uint[] col, IReadOnlyList<(int Start, int Count)> blocks, (Vector2 Min, Vector2 Max)[] box,
        List<Line> lines, float cell, ToneTransform? first, ParallelOptions options)
    {
        var result = new Seam?[lines.Count];
        Parallel.For(0, lines.Count, options, index =>
        {
            var l = lines[index];
            Vector2 a = new(l.X0, l.Z0), b = new(l.X1, l.Z1), margin = new(6);
            var inside = Enumerable.Range(0, box.Length).Where(k => box[k].Max.X >= Math.Min(a.X, b.X) - 6 && box[k].Min.X <= Math.Max(a.X, b.X) + 6
                                                                   && box[k].Max.Y >= Math.Min(a.Y, b.Y) - 6 && box[k].Min.Y <= Math.Max(a.Y, b.Y) + 6).ToList();
            var g = BuildGrid(pos, col, blocks, inside, Vector2.Min(a, b) - margin, Vector2.Max(a, b) + margin, cell, first,
                new ParallelOptions { CancellationToken = options.CancellationToken, MaxDegreeOfParallelism = 1 });
            float length = l.Length, dx = (l.X1 - l.X0) / length, dz = (l.Z1 - l.Z0) / length;
            int n = (int)(length / cell);
            var d = new Vector3[n];
            var ok = new bool[n];
            Span<Vector3> v = stackalloc Vector3[2 * Half + 1];
            Span<bool> has = stackalloc bool[2 * Half + 1];
            for (int i = 0; i < n; i++)
            {
                Sample(g, l, dx, dz, i, v, has);
                ok[i] = Difference(v, has, Half, out d[i]);
            }
            var tmp = new float[n];
            (float Mid, float Spread, int N) Stat(int from, int to, int c)
            {
                int m = 0;
                for (int i = Math.Max(0, from); i < Math.Min(n, to); i++) if (ok[i]) tmp[m++] = d[i][c];
                if (m == 0) return (0, 1, 0);
                float mid = Median(tmp, m);
                for (int i = 0; i < m; i++) tmp[i] = MathF.Abs(tmp[i] - mid);
                return (mid, Median(tmp, m) * 1.48f + 0.003f, m);
            }
            int parts = Math.Max(1, (int)MathF.Round(length / 20)), window = Math.Max(1, (int)(18 / cell));
            var steps = new float[3 * (parts + 1)];
            for (int c = 0; c < 3; c++)
            {
                var whole = Stat(0, n, c);
                if (whole.N < 20) return;
                float prior = MathF.Pow(0.4f * whole.Mid, 2) + 1e-5f;
                for (int p = 0; p <= parts; p++)
                {
                    // 短い区間の値は不確かなので、ばらつきが大きいほど全体の値に寄せる
                    int at = (int)((float)p / parts * n);
                    var here = Stat(at - window, at + window, c);
                    float doubt = here.N == 0 ? 1 : here.Spread * here.Spread / Math.Max(1, here.N / 4f);
                    steps[3 * p + c] = Math.Clamp((here.Mid * prior + whole.Mid * doubt) / (prior + doubt), -0.5f, 0.5f);
                }
            }
            result[index] = new Seam { X0 = l.X0, Z0 = l.Z0, X1 = l.X1, Z1 = l.Z1, Steps = steps };
        });
        return result.OfType<Seam>().ToArray();
    }
}
