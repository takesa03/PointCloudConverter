namespace PointCloudConverter.Core.Processing;

/// <summary>
/// 航空レーザーで抜ける垂直の壁を、点で補う。
///
/// 真上から測ると壁にはほとんど点が当たらない。そこで、平らな屋根の縁で高さが急に変わる所を垂直の壁とみなし、
/// 屋根の縁から下の面までを点で埋める。色は、壁の近くにある実測の点から取る。
/// 広い範囲でもメモリを使いすぎないよう、余白を付けたタイルに分けて処理する。
/// 座標はシフト後（X = 東、Y = 北、Z = 高さ）。
/// </summary>
public sealed class WallCompleter
{
    private const float Cs = 0.5f;            // 高さの格子の一辺（m）
    private const int TileCells = 400;        // タイルの一辺（200 m）
    private const int GroundRadius = 50;      // 地面とみなす高さを求める範囲（25 m）
    private const int WideRadius = 30;        // 大きな建物の下の地面を求める範囲（2 m の格子で 60 m）
    private const float WideCs = 2f;
    private const float LargeRoofArea = 1500; // 上の範囲で調べ直す平らな面の、最小の面積（m2）
    private const int Margin = 2 * GroundRadius + 8;
    private const float MinHeight = 2.5f;     // 地面からこれより高い平らな面を屋根とみなす（m）
    private const float LowRoofHeight = 2f;   // 高い屋根に接した低い屋根（1 階の屋根など）とみなす、地面からの高さ（m）
    private const float MinDrop = 1.5f;       // 隣との段差がこれより大きい所を壁とみなす（m）
    private const float MaxResidual = 0.3f;   // 屋根とみなす面の凹凸（m）
    private const float MinRoofArea = 12f;    // 屋根とみなす最小の面積（m2）
    // 屋根のうち、平らな所の割合の下限（木を除く）。「細かい平らさ」は 1.5 m 四方、「広い平らさ」は 2.5 m 四方で測る。
    // 実データでは、細かい平らさは屋根が 0.7 以上、木が 0.6 以下に集まる。棟や谷の多い家では広い平らさは低くなる
    private const float MinFine = 0.7f, MinFineIfPlanar = 0.5f, MinPlanar = 0.3f;
    private const float MinPlanarGreen = 0.5f; // 緑色のときの、広い平らさの下限（葉の茂った木は上面が滑らかなので、色も使って除く）
    private const float MaxGreen = 0.1f;      // 緑色とみなす (2G-R-B)/(R+G+B)。実データでは木が 0.12 以上、屋根は 0.05 前後
    private const float MaxOpen = 0.5f;       // 屋根の下に地面が見える割合の上限（柱だけの建物を除く）
    private const float EaveSlope = 0.18f;    // 屋根の傾き（高さ / 水平距離）がこれ以上なら庇があるとみなす。実データではビルが 0.1 未満、住宅が 0.25～0.5
    private const float RoofThickness = 0.15f; // 庇の下の壁は、屋根の面からこれだけ下で止める（m）
    private const float MinFree = 0.45f, MinFreeIrregular = 0.8f; // まわりのうち段差になっている割合の下限（形の整った屋根、入り組んだ屋根）
    // 色は真上からの写真なので、壁も屋根や地面の色になる。色味を弱めて暗くし、日陰の壁に見せる
    private const float WallShade = 0.7f;      // 壁の明るさ（元の色に対する割合）
    // 点ごとの明暗がないと、ぼやけて見える。元の明るさの点を混ぜ、残りを日陰の色にする
    private const float BrightShare = 0.3f;    // 元の明るさのままにする点の割合
    private const int GrainSamples = 512;     // 屋根ごとに写し取る、実測の点の明暗の数
    private const float WallTint = 0.5f;      // 元の色味を残す割合
    private const float EaveShade = 0.3f;     // 庇のすぐ下をさらに暗くする割合（1 m 下で消える）
    private const float NorthShade = 0.1f;    // 北向きを暗く、南向きを明るくする割合（角が見分けやすくなる）
    private const float MinPartArea = 4f;     // 壁を付ける屋根のまとまりの最小の面積（m2。煙突や設備を除く）
    private const float MinSpacing = 0.05f, MaxSpacing = 0.8f; // 補う点の間隔の範囲（m）。間隔は屋根ごとに元の点の密度から決める
    private const double MinDensity = 2;      // これより点が少ない（点/m2）所では、壁の位置を決められない

    public sealed record Result(List<BucketPoints> Buckets, long Points, int Roofs, int OpenRoofs, int SparseTiles, int Tiles);

    private readonly record struct Box(float X0, float Y0, float X1, float Y1);

    /// <param name="buckets">元の点（かたまりごとの配列）。変更しない</param>
    public static Result Run(IReadOnlyList<CloudPoint[]> buckets, int maxParallelism, Action<double>? progress, CancellationToken cancel)
    {
        var src = buckets.Where(b => b.Length > 0).ToArray();
        if (src.Length == 0) return new(new(), 0, 0, 0, 0, 0);
        var boxes = new Box[src.Length];
        var po = new ParallelOptions { MaxDegreeOfParallelism = maxParallelism, CancellationToken = cancel };
        Parallel.For(0, src.Length, po, i =>
        {
            float x0 = float.MaxValue, y0 = float.MaxValue, x1 = float.MinValue, y1 = float.MinValue;
            foreach (ref readonly var p in src[i].AsSpan())
            {
                if (p.X < x0) x0 = p.X; if (p.X > x1) x1 = p.X;
                if (p.Y < y0) y0 = p.Y; if (p.Y > y1) y1 = p.Y;
            }
            boxes[i] = new(x0, y0, x1, y1);
        });
        double ox = Math.Floor(boxes.Min(b => b.X0)), oy = Math.Floor(boxes.Min(b => b.Y0));
        double tile = TileCells * Cs, margin = Margin * Cs;
        int nx = (int)((boxes.Max(b => b.X1) - ox) / tile) + 1, ny = (int)((boxes.Max(b => b.Y1) - oy) / tile) + 1;

        // 点のあるタイルだけを処理する
        var tiles = new List<(int X, int Y)>();
        for (int y = 0; y < ny; y++)
            for (int x = 0; x < nx; x++)
            {
                double x0 = ox + x * tile, y0 = oy + y * tile;
                if (boxes.Any(b => b.X1 >= x0 && b.X0 < x0 + tile && b.Y1 >= y0 && b.Y0 < y0 + tile)) tiles.Add((x, y));
            }

        var wide = WideGround.Build(src, ox, oy, boxes.Max(b => b.X1), boxes.Max(b => b.Y1), po);
        cancel.ThrowIfCancellationRequested();

        var results = new TileResult[tiles.Count];
        int done = 0;
        Parallel.For(0, tiles.Count, po, t =>
        {
            double x0 = ox + tiles[t].X * tile - margin, y0 = oy + tiles[t].Y * tile - margin, size = tile + 2 * margin;
            var near = new List<CloudPoint[]>();
            for (int i = 0; i < src.Length; i++)
                if (boxes[i].X1 >= x0 && boxes[i].X0 < x0 + size && boxes[i].Y1 >= y0 && boxes[i].Y0 < y0 + size) near.Add(src[i]);
            results[t] = new Tile(near, x0, y0, tiles[t].Y * 7919 + tiles[t].X, wide).Run(cancel);
            progress?.Invoke((double)Interlocked.Increment(ref done) / tiles.Count);
        });
        var list = results.Where(r => r.Points.Length > 0).Select(r => new BucketPoints { Points = r.Points }).ToList();
        return new(list, list.Sum(b => (long)b.Count), results.Sum(r => r.Roofs), results.Sum(r => r.Open), results.Count(r => r.Sparse), tiles.Count);
    }

    private readonly record struct TileResult(CloudPoint[] Points, int Roofs, int Open, bool Sparse);

    /// <summary>
    /// 広い範囲（一辺約 120 m）の最低から求めた地面。大きな工場の屋根は、25 m の範囲では屋根そのものが地面に見えるため、これを使う。
    /// 丘の上も「地面より高い」ことになるので、これだけで屋根とは判断しない。
    /// </summary>
    private sealed class WideGround
    {
        private const float Empty = float.MaxValue;
        private int _nx, _ny; private double _ox, _oy; private float[] _z = Array.Empty<float>();

        public static WideGround? Build(CloudPoint[][] src, double ox, double oy, double x1, double y1, ParallelOptions po)
        {
            long nx = (long)((x1 - ox) / WideCs) + 1, ny = (long)((y1 - oy) / WideCs) + 1;
            if (nx * ny > 200_000_000) return null; // 離れた所に点があるなど、格子が大きくなりすぎるとき
            var g = new WideGround { _nx = (int)nx, _ny = (int)ny, _ox = ox, _oy = oy };
            var z = new float[nx * ny];
            Array.Fill(z, Empty);
            Parallel.ForEach(src, po, pts =>
            {
                foreach (ref readonly var p in pts.AsSpan())
                {
                    ref float cell = ref z[(int)((p.Y - oy) / WideCs) * nx + (int)((p.X - ox) / WideCs)];
                    float old = Volatile.Read(ref cell);
                    while (p.Z < old) { float seen = Interlocked.CompareExchange(ref cell, p.Z, old); if (seen == old) break; old = seen; }
                }
            });
            g.Slide(z, true, po);
            Parallel.For(0, z.Length / 65536 + 1, po, b => { for (int i = b * 65536; i < Math.Min(z.Length, (b + 1) * 65536); i++) if (z[i] == Empty) z[i] = float.MinValue; });
            g.Slide(z, false, po);
            g._z = z;
            return g;
        }

        private void Slide(float[] z, bool min, ParallelOptions po)
        {
            Parallel.For(0, _ny, po, y => Line(z, (long)y * _nx, 1, _nx, min));
            Parallel.For(0, _nx, po, x => Line(z, x, _nx, _ny, min));
        }

        private static void Line(float[] z, long start, int step, int n, bool min)
        {
            var a = new float[n]; var q = new int[n];
            for (int i = 0; i < n; i++) a[i] = z[start + (long)i * step];
            int head = 0, tail = 0;
            for (int i = 0; i < n + WideRadius; i++)
            {
                if (i < n)
                {
                    while (tail > head && (min ? a[q[tail - 1]] >= a[i] : a[q[tail - 1]] <= a[i])) tail--;
                    q[tail++] = i;
                }
                int o = i - WideRadius;
                if (o < 0) continue;
                while (q[head] < o - WideRadius) head++;
                z[start + (long)o * step] = a[q[head]];
            }
        }

        /// <summary>地面の高さ。データの外なら float.MaxValue</summary>
        public float At(double x, double y)
        {
            int cx = (int)Math.Floor((x - _ox) / WideCs), cy = (int)Math.Floor((y - _oy) / WideCs);
            return (uint)cx < _nx && (uint)cy < _ny && _z[(long)cy * _nx + cx] != float.MinValue ? _z[(long)cy * _nx + cx] : Empty;
        }
    }

    private sealed class Tile(List<CloudPoint[]> src, double x0, double y0, int seed, WideGround? wide)
    {
        private const int N = TileCells + 2 * Margin;
        private const float None = float.MinValue;
        private readonly float[] _hi = new float[N * N], _lo = new float[N * N];
        private readonly float[] _green = new float[N * N], _blue = new float[N * N], _bright = new float[N * N]; // 2G-R-B、B-G、R+G+B の合計
        private readonly int[] _count = new int[N * N];
        private readonly float[] _slope = new float[N * N]; // 平らな所の傾き（高さ / 水平距離）
        private float[] _ground = Array.Empty<float>();
        private bool _dense;
        private readonly Random _rng = new(seed);

        private bool CellOf(in CloudPoint p, out int cell)
        {
            int cx = (int)Math.Floor((p.X - x0) / Cs), cy = (int)Math.Floor((p.Y - y0) / Cs);
            cell = cy * N + cx;
            return (uint)cx < N && (uint)cy < N;
        }

        private static bool InCore(int cell)
        {
            int x = cell % N - Margin, y = cell / N - Margin;
            return (uint)x < TileCells && (uint)y < TileCells;
        }

        public TileResult Run(CancellationToken cancel)
        {
            // 1. セルごとの最高・最低
            Array.Fill(_hi, None); Array.Fill(_lo, float.MaxValue);
            long count = 0;
            foreach (var pts in src)
                foreach (ref readonly var p in pts.AsSpan())
                {
                    if (!CellOf(p, out int c)) continue;
                    if (p.Z > _hi[c]) _hi[c] = p.Z;
                    if (p.Z < _lo[c]) _lo[c] = p.Z;
                    _green[c] += 2 * p.G - p.R - p.B;
                    _blue[c] += p.B - p.G;
                    _bright[c] += p.R + p.G + p.B;
                    _count[c]++;
                    count++;
                }
            int filled = 0;
            foreach (float h in _hi) if (h != None) filled++;
            if (filled == 0) return new(Array.Empty<CloudPoint>(), 0, 0, false);
            // 点のあるセルと、その間のすき間を合わせた広さで密度を測る
            FillHoles(4);
            int area = 0;
            foreach (float h in _hi) if (h != None) area++;
            _dense = count / (area * (double)Cs * Cs) >= 14; // どのセルにもほぼ点がある
            if (count / (area * (double)Cs * Cs) < MinDensity) return new(Array.Empty<CloudPoint>(), 0, 0, true);
            cancel.ThrowIfCancellationRequested();

            // 2. 地面：広い範囲の最低を取り、広げ戻す（それより小さい建物や木は消える）
            _ground = Slide(Slide(_lo, GroundRadius, min: true), GroundRadius, min: false);

            LowerGroundUnderLargeRoofs();
            cancel.ThrowIfCancellationRequested();

            // 3. 平らな屋根
            var roof = FindRoofs(out int roofs, out int open);
            cancel.ThrowIfCancellationRequested();
            if (!Array.Exists(roof, r => r)) return new(Array.Empty<CloudPoint>(), roofs, open, false);

            // 4. 屋根の輪郭のうち、外側が低い所 → 壁
            return new(Generate(roof), roofs, open, false);
        }

        /// <summary>
        /// 一辺が 50 m を超える建物は、屋根が地面とみなされて消える。広い範囲の地面より高い、大きく平らな面のうち、
        /// まわりの多くが切り立っているものを建物とみなし、その下の地面を下げておく（丘や台地は斜面で周囲に続くので外れる）。
        /// </summary>
        private void LowerGroundUnderLargeRoofs()
        {
            if (wide == null) return;
            var low = new float[N * N];
            var mask = new bool[N * N];
            int missed = 0, need = (int)(LargeRoofArea / (Cs * Cs));
            for (int c = 0; c < mask.Length; c++)
            {
                if (_hi[c] == None) continue;
                low[c] = wide.At(x0 + (c % N + 0.5) * Cs, y0 + (c / N + 0.5) * Cs);
                mask[c] = low[c] != float.MaxValue && _hi[c] - low[c] > MinHeight;
                if (mask[c] && _hi[c] - _ground[c] <= MinHeight) missed++;
            }
            if (missed < need) return;

            var mark = new byte[N * N]; // 1 = 調べ終わった、2 = 今の面、3 = 今の面の外側
            var stack = new Stack<int>(); var part = new List<int>();
            for (int i = 0; i < mask.Length; i++)
            {
                if (!mask[i] || mark[i] != 0) continue;
                part.Clear(); stack.Push(i); mark[i] = 2;
                bool any = false;
                while (stack.TryPop(out int c))
                {
                    part.Add(c);
                    any |= _hi[c] - _ground[c] <= MinHeight;
                    int x = c % N, y = c / N;
                    if (x > 0) Visit(c - 1); if (x < N - 1) Visit(c + 1);
                    if (y > 0) Visit(c - N); if (y < N - 1) Visit(c + N);
                    void Visit(int d)
                    {
                        if (!mask[d] || mark[d] != 0 || Math.Abs(_hi[d] - _hi[c]) >= 0.6f) return;
                        mark[d] = 2; stack.Push(d);
                    }
                }
                if (any && part.Count >= need && IsCliff(mark, stack))
                    foreach (int c in part)
                        for (int dy = -3; dy <= 3; dy++)
                            for (int dx = -3; dx <= 3; dx++)
                            {
                                int x = c % N + dx, y = c / N + dy, d = y * N + x;
                                if ((uint)x < N && (uint)y < N && _hi[d] != None && low[d] != float.MaxValue) _ground[d] = Math.Min(_ground[d], low[d]);
                            }
                foreach (int c in part) mark[c] = 1;
            }
        }

        /// <summary>印 2 の面の外周のうち、すぐ外側が低い所が多いか（屋上の設備などの内側の縁は数えない）</summary>
        private bool IsCliff(byte[] mark, Stack<int> stack)
        {
            var saved = new List<(int Cell, byte Mark)>();
            for (int k = 0; k < N; k++) { Enter(k); Enter((N - 1) * N + k); Enter(k * N); Enter(k * N + N - 1); }
            int edge = 0, low = 0, high = 0;
            Span<int> step = [-1, 1, -N, N];
            while (stack.TryPop(out int c))
            {
                int x = c % N, y = c / N;
                if (x > 0) Enter(c - 1); if (x < N - 1) Enter(c + 1);
                if (y > 0) Enter(c - N); if (y < N - 1) Enter(c + N);
                if (x < 6 || y < 6 || x >= N - 6 || y >= N - 6) continue;
                foreach (int s in step)
                {
                    if (mark[c - s] != 2) continue; // c - s が面の縁、s が外向き
                    edge++;
                    float h = _hi[c - s];
                    bool l = false, u = false;
                    for (int k = 0; k < 6; k++)
                    {
                        float v = _hi[c + s * k];
                        if (v == None) continue;
                        if (h - v > MinDrop) { l = true; break; }
                        if (v - h > MinDrop) u = true;
                    }
                    if (l) low++; else if (u) high++;
                }
            }
            foreach (var (cell, m) in saved) mark[cell] = m;
            return low >= (edge - high) * 0.6f && low >= edge * 0.35f && low > 0;

            void Enter(int d)
            {
                if (mark[d] >= 2) return;
                saved.Add((d, mark[d])); mark[d] = 3; stack.Push(d);
            }
        }

        private void FillHoles(int times)
        {
            for (int t = 0; t < times; t++)
            {
                var h = (float[])_hi.Clone(); var l = (float[])_lo.Clone();
                for (int y = 1; y < N - 1; y++)
                    for (int x = 1; x < N - 1; x++)
                    {
                        int c = y * N + x;
                        if (h[c] != None) continue;
                        float hi = None, lo = float.MaxValue;
                        for (int dy = -N; dy <= N; dy += N)
                            for (int dx = -1; dx <= 1; dx++) { hi = Math.Max(hi, h[c + dy + dx]); lo = Math.Min(lo, l[c + dy + dx]); }
                        _hi[c] = hi; _lo[c] = lo;
                    }
            }
        }

        /// <summary>一辺 2r+1 の正方形の中の最小・最大（縦横に分け、両端キューで求める）</summary>
        private static float[] Slide(float[] a, int r, bool min)
        {
            var tmp = new float[N * N]; var dst = new float[N * N];
            var q = new int[N];
            void Line(float[] from, float[] to, int start, int step)
            {
                int head = 0, tail = 0;
                for (int i = 0; i < N + r; i++)
                {
                    if (i < N)
                    {
                        float v = from[start + i * step];
                        while (tail > head && (min ? from[start + q[tail - 1] * step] >= v : from[start + q[tail - 1] * step] <= v)) tail--;
                        q[tail++] = i;
                    }
                    int o = i - r;
                    if (o < 0) continue;
                    while (q[head] < o - r) head++;
                    to[start + o * step] = from[start + q[head] * step];
                }
            }
            for (int y = 0; y < N; y++) Line(a, tmp, y * N, 1);
            for (int x = 0; x < N; x++) Line(tmp, dst, x, N);
            return dst;
        }

        private static bool[] Morph(bool[] a, int r, bool dilate)
        {
            var f = new float[a.Length];
            for (int i = 0; i < f.Length; i++) f[i] = a[i] ? 1 : 0;
            f = Slide(f, r, !dilate);
            var b = new bool[a.Length];
            for (int i = 0; i < f.Length; i++) b[i] = f[i] > 0.5f;
            return b;
        }

        private bool[] FindRoofs(out int roofs, out int open)
        {
            const int r = 2;
            // まわり 5×5 セルに平面を当てはめ、残差の小さい所を平らとみなす
            var core = new bool[N * N];
            const double xx = 2.0; // -2..2 の二乗平均
            for (int y = r; y < N - r; y++)
                for (int x = r; x < N - r; x++)
                {
                    int c = y * N + x;
                    float h = _hi[c];
                    if (h == None || h - _ground[c] <= MinHeight) continue;
                    double s = 0, s2 = 0, sx = 0, sy = 0;
                    bool ok = true;
                    for (int dy = -r; dy <= r && ok; dy++)
                        for (int dx = -r; dx <= r; dx++)
                        {
                            float v = _hi[c + dy * N + dx];
                            if (v == None) { ok = false; break; }
                            double d = v - h;
                            s += d; s2 += d * d; sx += d * dx; sy += d * dy;
                        }
                    if (!ok) continue;
                    s /= 25; s2 /= 25; sx /= 25; sy /= 25;
                    core[c] = s2 - s * s - (sx * sx + sy * sy) / xx < MaxResidual * MaxResidual;
                    _slope[c] = core[c] ? (float)(Math.Sqrt(sx * sx + sy * sy) / xx / Cs) : float.NaN;
                }
            var flat = FindFlat();
            var mask = Morph(core, r, dilate: true);
            for (int c = 0; c < mask.Length; c++) mask[c] &= _hi[c] != None && _hi[c] - _ground[c] > MinHeight - 0.3f;
            mask = Morph(Morph(mask, 1, false), 1, true);
            for (int c = 0; c < mask.Length; c++) mask[c] &= _hi[c] != None;

            // 縁のセルには屋根と地面の両方が入るので、下が開いているかは内側のセルだけで調べる
            var inner = Morph(mask, 2, false);

            // 高さが続いている所をまとめ、小さいもの・凹凸の多いもの（木）・下が開いているものを除く
            var roof = new bool[N * N];
            var seen = new bool[N * N];
            var stack = new Stack<int>();
            var part = new List<int>();
            roofs = open = 0;
            for (int i = 0; i < mask.Length; i++)
            {
                if (!mask[i] || seen[i]) continue;
                part.Clear(); stack.Push(i); seen[i] = true;
                while (stack.TryPop(out int c))
                {
                    part.Add(c);
                    int x = c % N, y = c / N;
                    if (x > 0) Visit(c - 1); if (x < N - 1) Visit(c + 1);
                    if (y > 0) Visit(c - N); if (y < N - 1) Visit(c + N);
                    void Visit(int d)
                    {
                        if (!mask[d] || seen[d] || Math.Abs(_hi[d] - _hi[c]) >= 1.2f) return;
                        seen[d] = true; stack.Push(d);
                    }
                }
                if (part.Count * Cs * Cs < MinRoofArea) continue;
                int planar = 0, inside = 0, below = 0, fine = 0;
                double green = 0, blue = 0, bright = 0;
                foreach (int c in part)
                {
                    if (core[c]) planar++;
                    if (!inner[c]) continue;
                    inside++;
                    if (flat[c]) fine++;
                    green += _green[c]; blue += _blue[c]; bright += _bright[c];
                    if (_lo[c] < _ground[c] + 0.7f && _hi[c] - _lo[c] > 2) below++;
                }
                bool isPlanar = planar >= part.Count * MinPlanar;
                if (inside < 4 ? !isPlanar : fine < inside * (isPlanar ? MinFineIfPlanar : MinFine)) continue;
                if (planar < part.Count * MinPlanarGreen && green > bright * MaxGreen && blue < 0) continue; // 葉の茂った木
                bool isOpen = below > inside * MaxOpen;
                if (InCore(part[0])) { if (isOpen) open++; else roofs++; }
                if (isOpen) continue;
                foreach (int c in part) roof[c] = true;
            }
            AddLowerRoofs(roof, flat);
            if (_dense)
            {
                // 点のないセルは FillHoles が隣の屋根の高さで埋めている。家と家のすき間（影になって点がない）まで
                // 屋根になると隣の家とつながるので、まわりを屋根に囲まれたセルだけを残す
                var measured = new bool[N * N];
                for (int c = 0; c < roof.Length; c++) measured[c] = roof[c] && _count[c] > 0;
                for (int y = 1; y < N - 1; y++)
                    for (int x = 1; x < N - 1; x++)
                    {
                        int c = y * N + x, around = 0;
                        if (measured[c]) continue;
                        for (int dy = -N; dy <= N; dy += N)
                            for (int dx = -1; dx <= 1; dx++) if (measured[c + dy + dx]) around++;
                        roof[c] = around >= 6;
                    }
            }
            else roof = Morph(Morph(roof, 1, true), 1, false);
            for (int c = 0; c < roof.Length; c++) roof[c] &= _hi[c] != None && _hi[c] - _ground[c] > MinDrop;
            return roof;
        }

        /// <summary>まわり 3×3 セルが 1 枚の面に乗っている所（細い屋根でも調べられる）</summary>
        private bool[] FindFlat()
        {
            var flat = new bool[N * N];
            double limit = _dense ? 0.12 : 0.2; // 点が少ないと、傾いた屋根ではセルの最高点がばらつく
            for (int y = 1; y < N - 1; y++)
                for (int x = 1; x < N - 1; x++)
                {
                    int c = y * N + x;
                    float h = _hi[c];
                    if (h == None || h - _ground[c] <= LowRoofHeight) continue;
                    double s = 0, s2 = 0, sx = 0, sy = 0;
                    bool ok = true;
                    for (int dy = -1; dy <= 1 && ok; dy++)
                        for (int dx = -1; dx <= 1; dx++)
                        {
                            float v = _hi[c + dy * N + dx];
                            if (v == None) { ok = false; break; }
                            double d = v - h;
                            s += d; s2 += d * d; sx += d * dx; sy += d * dy;
                        }
                    s /= 9; s2 /= 9; sx /= 9; sy /= 9;
                    flat[c] = ok && s2 - s * s - (sx * sx + sy * sy) * 1.5 < limit * limit;
                }
            return flat;
        }

        /// <summary>見つけた屋根に接する、低く細い屋根（2 階屋のまわりの 1 階の屋根、玄関など）を加える</summary>
        private void AddLowerRoofs(bool[] roof, bool[] flat)
        {
            var near = Morph(roof, 3, true);
            var seen = new bool[N * N];
            var stack = new Stack<int>(); var part = new List<int>();
            for (int i = 0; i < roof.Length; i++)
            {
                if (!flat[i] || roof[i] || seen[i] || !near[i]) continue;
                part.Clear(); stack.Push(i); seen[i] = true;
                while (stack.TryPop(out int c))
                {
                    part.Add(c);
                    int x = c % N, y = c / N;
                    if (x < 1 || y < 1 || x >= N - 1 || y >= N - 1) continue;
                    Visit(c - 1); Visit(c + 1); Visit(c - N); Visit(c + N);
                    void Visit(int d)
                    {
                        if (roof[d] || seen[d] || !flat[d] || Math.Abs(_hi[d] - _hi[c]) >= 0.6f) return;
                        seen[d] = true; stack.Push(d);
                    }
                }
                if (part.Count * Cs * Cs < 2) continue; // 縁の 1 セルを広げる前の面積
                int below = 0; double green = 0, blue = 0, bright = 0;
                foreach (int c in part)
                {
                    if (_lo[c] < _ground[c] + 0.7f) below++;
                    green += _green[c]; blue += _blue[c]; bright += _bright[c];
                }
                if (below > part.Count * MaxOpen || green > bright * MaxGreen && blue < 0) continue;
                foreach (int c in part)
                {
                    roof[c] = true;
                    // 平らかを調べた 3×3 セルは、すべて同じ面にある
                    for (int dy = -N; dy <= N; dy += N)
                        for (int dx = -1; dx <= 1; dx++) if (Math.Abs(_hi[c + dy + dx] - _hi[c]) < 0.6f) roof[c + dy + dx] = true;
                }
            }
        }

        /// <summary>高さが続いている屋根のまとまり</summary>
        private sealed class Part { public List<int> Cells = new(); public float Spacing, Slope, Green, Planar; public List<float> Grain = new(); public int GrainSeen; }

        private readonly record struct Raw(float X, float Y, float Z);
        private readonly int[] _part = new int[N * N]; // セル → まとまりの番号 + 1（屋根でなければ 0）
        private int[] _rawStart = Array.Empty<int>();  // 屋根の縁の近くにある実測の点を、セルごとに並べたもの
        private Raw[] _raw = Array.Empty<Raw>();

        private List<Part> SplitRoofs(bool[] roof)
        {
            var parts = new List<Part>();
            var stack = new Stack<int>();
            for (int i = 0; i < roof.Length; i++)
            {
                if (!roof[i] || _part[i] != 0) continue;
                var part = new Part();
                parts.Add(part);
                _part[i] = parts.Count; stack.Push(i);
                while (stack.TryPop(out int c))
                {
                    part.Cells.Add(c);
                    int x = c % N, y = c / N;
                    if (x > 0) Visit(c - 1); if (x < N - 1) Visit(c + 1);
                    if (y > 0) Visit(c - N); if (y < N - 1) Visit(c + N);
                    void Visit(int d)
                    {
                        if (!roof[d] || _part[d] != 0 || Math.Abs(_hi[d] - _hi[c]) >= 1.2f) return;
                        _part[d] = parts.Count; stack.Push(d);
                    }
                }
                SplitNecks(parts);
            }
            // 屋根の面の点だけを数える（ビルの側面や、屋根を突き抜けて下に当たった点を含めると、実際より細かくなる）
            var onRoof = new int[N * N];
            foreach (var pts in src)
                foreach (ref readonly var p in pts.AsSpan())
                    if (CellOf(p, out int c) && _part[c] != 0 && p.Z > _hi[c] - 0.5f) onRoof[c]++;
            foreach (var part in parts)
            {
                double green = 0, bright = 0;
                foreach (int c in part.Cells) { green += _green[c]; bright += _bright[c]; }
                part.Green = (float)(green / Math.Max(1, bright));
                // 点の間隔は、その屋根を実際に測った密度に合わせる
                long points = 0; int cells = 0;
                foreach (int c in part.Cells) if (onRoof[c] > 0) { points += onRoof[c]; cells++; }
                var slopes = part.Cells.Where(c => _slope[c] > 0).Select(c => _slope[c]).ToList();
                slopes.Sort();
                part.Planar = (float)part.Cells.Count(c => _slope[c] >= 0) / part.Cells.Count;
                part.Slope = slopes.Count > 0 ? slopes[slopes.Count / 2] : 0;
                part.Spacing = points == 0 ? 0 : Math.Clamp(Cs / MathF.Sqrt((float)points / cells), MinSpacing, MaxSpacing);
            }
            return parts;
        }

        /// <summary>最後のまとまりが、細いくびれ（幅 2.5 m 未満）でつながった複数の建物なら分ける。軒の接した隣の家は向きが違うことがあるため</summary>
        private void SplitNecks(List<Part> parts)
        {
            var whole = parts[^1];
            int first = parts.Count;
            if (whole.Cells.Count * Cs * Cs < 2 * MinRoofArea) return;
            // 太い所（まわり 5×5 セルがすべて同じ屋根）を種にする
            var core = new HashSet<int>();
            foreach (int c in whole.Cells)
            {
                int x = c % N, y = c / N;
                if (x < 2 || y < 2 || x >= N - 2 || y >= N - 2) continue;
                bool all = true;
                for (int dy = -2 * N; dy <= 2 * N && all; dy += N)
                    for (int dx = -2; dx <= 2; dx++) if (_part[c + dy + dx] != first) { all = false; break; }
                if (all) core.Add(c);
            }
            var seeds = new List<List<int>>();
            var stack = new Stack<int>();
            foreach (int c in whole.Cells)
            {
                if (!core.Remove(c)) continue;
                var seed = new List<int>(); stack.Push(c);
                while (stack.TryPop(out int d))
                {
                    seed.Add(d);
                    if (core.Remove(d - 1)) stack.Push(d - 1); if (core.Remove(d + 1)) stack.Push(d + 1);
                    if (core.Remove(d - N)) stack.Push(d - N); if (core.Remove(d + N)) stack.Push(d + N);
                }
                if (seed.Count * Cs * Cs >= 5) seeds.Add(seed);
            }
            if (seeds.Count < 2) return;
            // 種から同時に広げ、近い方の建物に入れる
            foreach (int c in whole.Cells) _part[c] = -1;
            parts.RemoveAt(first - 1);
            var queue = new Queue<int>();
            foreach (var seed in seeds)
            {
                parts.Add(new Part());
                foreach (int c in seed) { _part[c] = parts.Count; queue.Enqueue(c); }
            }
            while (queue.TryDequeue(out int c))
            {
                int k = _part[c];
                parts[k - 1].Cells.Add(c);
                int x = c % N, y = c / N;
                if (x > 0) Grow(c - 1); if (x < N - 1) Grow(c + 1);
                if (y > 0) Grow(c - N); if (y < N - 1) Grow(c + N);
                void Grow(int d) { if (_part[d] == -1) { _part[d] = k; queue.Enqueue(d); } }
            }
        }

        private void IndexRaw()
        {
            var edge = new bool[N * N];
            for (int y = 1; y < N - 1; y++)
                for (int x = 1; x < N - 1; x++)
                {
                    int c = y * N + x, k = _part[c];
                    edge[c] = k != 0 && (_part[c - 1] != k || _part[c + 1] != k || _part[c - N] != k || _part[c + N] != k);
                }
            edge = Morph(edge, 3, true);
            _rawStart = new int[N * N + 1];
            foreach (var pts in src)
                foreach (ref readonly var p in pts.AsSpan()) if (CellOf(p, out int c) && edge[c]) _rawStart[c + 1]++;
            for (int c = 0; c < N * N; c++) _rawStart[c + 1] += _rawStart[c];
            _raw = new Raw[_rawStart[N * N]];
            var at = (int[])_rawStart.Clone();
            foreach (var pts in src)
                foreach (ref readonly var p in pts.AsSpan())
                    if (CellOf(p, out int c) && edge[c]) _raw[at[c]++] = new((float)(p.X - x0), (float)(p.Y - y0), p.Z);
        }

        private static int CellAt(float x, float y)
        {
            int cx = (int)MathF.Floor(x / Cs), cy = (int)MathF.Floor(y / Cs);
            return (uint)cx < N && (uint)cy < N ? cy * N + cx : -1;
        }

        /// <summary>壁の線のすぐ内側にある、この屋根の高さ。見つからなければ NaN</summary>
        private float RoofAt(int part, float x, float y, float nx, float ny)
        {
            for (float d = 0.25f; d < 1.6f; d += 0.4f)
            {
                int c = CellAt(x - nx * d, y - ny * d);
                if (c >= 0 && _part[c] == part) return _hi[c];
            }
            return float.NaN;
        }

        /// <summary>屋根の点が外側のどこまであるかを、辺に沿って 0.5 m ごとに調べ、その中央値を辺の位置にする</summary>
        private float RefineSide(int part, float x, float y, float dx, float dy, float length)
        {
            float nx = dy, ny = -dx;
            var ends = new List<float>();
            for (float t = 0.5f; t < length - 0.25f; t += 0.5f)
            {
                float px = x + dx * t, py = y + dy * t, top = RoofAt(part, px, py, nx, ny), end = float.NaN;
                if (float.IsNaN(top)) continue;
                ForNear(px, py, 1.1f, (in Raw q) =>
                {
                    float along = (q.X - px) * dx + (q.Y - py) * dy, off = (q.X - px) * nx + (q.Y - py) * ny;
                    if (Math.Abs(along) > 0.25f || Math.Abs(off) > 0.8f || Math.Abs(q.Z - top) > 0.6f) return;
                    if (float.IsNaN(end) || off > end) end = off;
                });
                if (!float.IsNaN(end)) ends.Add(end);
            }
            if (ends.Count == 0) return float.NaN;
            ends.Sort();
            return Math.Clamp(ends[ends.Count / 2], -0.6f, 0.6f);
        }

        private delegate void RawAction(in Raw p);
        private void ForNear(float x, float y, float r, RawAction action)
        {
            int cx0 = Math.Max(0, (int)MathF.Floor((x - r) / Cs)), cx1 = Math.Min(N - 1, (int)MathF.Floor((x + r) / Cs));
            int cy0 = Math.Max(0, (int)MathF.Floor((y - r) / Cs)), cy1 = Math.Min(N - 1, (int)MathF.Floor((y + r) / Cs));
            for (int cy = cy0; cy <= cy1; cy++)
                for (int i = _rawStart[cy * N + cx0]; i < _rawStart[cy * N + cx1 + 1]; i++) action(_raw[i]);
        }

        /// <summary>壁の上端：線のすぐ内側（0.5 m 以内）にある屋根の点の高さ。庇の下の壁では、線の真上の屋根の裏側</summary>
        private float TopAt(int part, float x, float y, float nx, float ny, bool underEave, List<float> work)
        {
            float roof = RoofAt(part, x, y, nx, ny);
            if (float.IsNaN(roof)) return roof;
            work.Clear();
            float inner = underEave ? -0.25f : -0.5f, outer = underEave ? 0.25f : 0.15f;
            ForNear(x, y, 0.6f, (in Raw q) =>
            {
                float off = (q.X - x) * nx + (q.Y - y) * ny, along = (q.X - x) * -ny + (q.Y - y) * nx;
                if (off < inner || off > outer || Math.Abs(along) > 0.3f || q.Z < roof - 0.8f || q.Z > roof + 0.4f) return;
                work.Add(q.Z);
            });
            float thickness = underEave ? RoofThickness : 0;
            if (work.Count < 3) return roof - thickness;
            work.Sort();
            return work[underEave ? work.Count / 2 : work.Count * 7 / 10] - thickness;
        }

        /// <summary>
        /// 辺の外側が低く、壁が付くかを調べる。
        /// あわせて、軒下に当たった実測の点が 1 枚の面に集まっていれば、軒先からその面までの奥行きを found に加える。
        /// </summary>
        private bool HasWall(int part, float x, float y, float dx, float dy, float length, List<float> work, List<float> found)
        {
            float nx = dy, ny = -dx;
            int wall = 0, all = 0; var h = new int[16]; // 奥行きごとの点の数（-0.2 m から 0.1 m 刻み）
            for (float t = 0.25f; t < length; t += 0.5f)
            {
                float px = x + dx * t, py = y + dy * t, top = TopAt(part, px, py, nx, ny, false, work);
                if (float.IsNaN(top)) continue;
                float bottom = BottomAt(part, px, py, nx, ny, top);
                all++;
                if (!(top - bottom > MinDrop)) continue;
                wall++;
                ForNear(px, py, 1.5f, (in Raw q) =>
                {
                    float along = (q.X - px) * dx + (q.Y - py) * dy, off = -((q.X - px) * nx + (q.Y - py) * ny);
                    if (along is < -0.25f or >= 0.25f || off is < -0.2f or >= 1.4f || q.Z > top - 0.6f || q.Z < bottom + 0.6f) return;
                    h[Math.Min(15, (int)((off + 0.2f) * 10))]++;
                });
            }
            if (wall * 2 <= all) return false;
            int total = h.Sum(), best = 1, most = 0;
            for (int i = 1; i < 15; i++) { int v = h[i - 1] + h[i] + h[i + 1]; if (v > most) { most = v; best = i; } }
            if (length > 3 && total >= 30 && most > total * 0.6f) found.Add(best * 0.1f - 0.15f);
            return true;
        }

        /// <summary>庇の出。平らな屋根（ビルなど）は 0。傾いた屋根は、測れた辺の中央値か、測れなければ標準の値</summary>
        private static float EaveDepth(float slope, float area, List<float> found)
        {
            if (slope < EaveSlope) return 0;
            var f = found.Where(d => d is > 0.2f and < 1.05f).OrderBy(d => d).ToList(); // 軒先の近くに集まるのは、雨どいや屋根の端の点
            float d = f.Count > 0 ? f[f.Count / 2] : area < 250 ? 0.55f : 0.4f;
            return Math.Clamp(d, 0.35f, 0.9f);
        }

        /// <summary>壁の下端：線のすぐ外側の低い面。同じ高さの屋根が続いていれば、その屋根の高さ（壁にならない）</summary>
        private float BottomAt(int part, float x, float y, float nx, float ny, float top)
        {
            float low = float.MaxValue, ground = float.MinValue;
            int used = 0;
            for (float d = 0.3f; d < 2.6f; d += 0.5f)
            {
                int c = CellAt(x + nx * d, y + ny * d);
                if (c < 0 || _hi[c] == None) break;
                if (_part[c] == part) { if (used > 0) break; continue; } // 線より外にはみ出した、同じ屋根
                bool roof = _part[c] != 0;
                if (used >= 2 && (roof || low < _ground[c] + 1)) break; // 地面が見えないとき（木など）だけ、先まで見る
                low = Math.Min(low, roof ? _hi[c] : _lo[c]);
                ground = Math.Max(ground, _ground[c]);
                used++;
                if (roof) break;
                if (used == 2 && top - low <= MinDrop) break;
            }
            return used == 0 ? float.NaN : Math.Max(low, ground);
        }

        /// <summary>高さの並びを、ばらつきを除いて折れ線にする（水平な軒、切妻の山形、段差をそのまま表せる）</summary>
        private static void Straighten(float[] z, float tolerance)
        {
            int n = z.Length;
            // 欠けた所は近い方の値で埋める
            for (int i = 1; i < n; i++) if (float.IsNaN(z[i])) z[i] = z[i - 1];
            for (int i = n - 2; i >= 0; i--) if (float.IsNaN(z[i])) z[i] = z[i + 1];
            if (float.IsNaN(z[0]) || n < 3) return;
            var m = new float[n]; var w = new List<float>();
            for (int i = 0; i < n; i++)
            {
                w.Clear();
                for (int k = Math.Max(0, i - 3); k <= Math.Min(n - 1, i + 3); k++) w.Add(z[k]);
                w.Sort(); m[i] = w[w.Count / 2];
            }
            var knots = new SortedSet<int> { 0, n - 1 };
            Rec(0, n - 1);
            // 折れ点の高さは、両側の点に最小二乗で合わせる（端の 1 点のばらつきで傾かないようにする）
            var at = knots.ToArray();
            var h = at.Select(i => m[i]).ToArray();
            for (int pass = 0; pass < 8; pass++)
                for (int k = 0; k < at.Length; k++)
                {
                    double num = 0, den = 1e-6 * h[k]; double sw = 1e-6;
                    num = den;
                    for (int side = -1; side <= 1; side += 2)
                    {
                        int o = k + side;
                        if (o < 0 || o >= at.Length) continue;
                        for (int i = at[k]; i != at[o]; i += side)
                        {
                            double f = (double)(i - at[k]) / (at[o] - at[k]), g = 1 - f;
                            num += g * (m[i] - f * h[o]); sw += g * g;
                        }
                    }
                    h[k] = (float)(num / sw);
                }
            for (int k = 0; k + 1 < at.Length; k++)
                for (int i = at[k]; i <= at[k + 1]; i++) z[i] = h[k] + (h[k + 1] - h[k]) * (i - at[k]) / (at[k + 1] - at[k]);
            void Rec(int a, int b)
            {
                float max = tolerance; int best = -1;
                for (int i = a + 1; i < b; i++)
                {
                    float d = Math.Abs(m[i] - (m[a] + (m[b] - m[a]) * (i - a) / (b - a)));
                    if (d > max) { max = d; best = i; }
                }
                if (best < 0) return;
                knots.Add(best); Rec(a, best); Rec(best, b);
            }
        }

        private struct ColorSum { public float R, G, B, N; }

        private CloudPoint[] Generate(bool[] roof)
        {
            var parts = SplitRoofs(roof);
            IndexRaw();

            // 壁の近く（1.25 m 以内）にある実測の点から色を集める
            var near = new bool[N * N];
            for (int c = 0; c < N * N; c++) near[c] = _rawStart[c + 1] > _rawStart[c];
            var roofTop = new float[N * N];
            for (int c = 0; c < roofTop.Length; c++) roofTop[c] = roof[c] ? _hi[c] : None;
            roofTop = Slide(roofTop, 2, min: false);
            var used = parts.Where(p => p.Spacing > 0).Select(p => p.Spacing).ToList();
            float voxel = used.Count > 0 ? used.Average() : MaxSpacing;
            var fine = new Dictionary<(int, int, int), ColorSum>();   // 1 m
            var coarse = new Dictionary<(int, int, int), ColorSum>(); // 4 m
            var roofColor = new Dictionary<int, ColorSum>();
            var occupied = new HashSet<(int, int, int)>();            // 実測の点がある所（二重に置かない）
            static void Sum(ref ColorSum s, in CloudPoint p) { s.R += p.R; s.G += p.G; s.B += p.B; s.N++; }
            foreach (var pts in src)
                foreach (ref readonly var p in pts.AsSpan())
                {
                    if (!CellOf(p, out int c) || !near[c]) continue;
                    float x = (float)(p.X - x0), y = (float)(p.Y - y0);
                    occupied.Add(Key(x, y, p.Z, voxel));
                    if (roof[c] && p.Z > _hi[c] - 0.4f)
                        Sum(ref System.Runtime.InteropServices.CollectionsMarshal.GetValueRefOrAddDefault(roofColor, c, out _), p);
                    if (p.Z < _ground[c] + 0.5f || p.Z > roofTop[c] - 0.4f) continue;
                    Sum(ref System.Runtime.InteropServices.CollectionsMarshal.GetValueRefOrAddDefault(fine, Key(x, y, p.Z, 1), out _), p);
                    Sum(ref System.Runtime.InteropServices.CollectionsMarshal.GetValueRefOrAddDefault(coarse, Key(x, y, p.Z, 4), out _), p);
                }

            // 屋根の実測の点が、まわりの平均よりどれだけ明るいか・暗いかを、建物ごとに集める
            foreach (var pts in src)
                foreach (ref readonly var p in pts.AsSpan())
                {
                    if (!CellOf(p, out int c) || _part[c] == 0 || p.Z <= _hi[c] - 0.4f || !roofColor.TryGetValue(c, out var m) || m.N < 3) continue;
                    float mean = (m.R + m.G + m.B) / m.N;
                    if (mean < 15) continue;
                    float ratio = Math.Clamp((p.R + p.G + p.B) / mean, 0.4f, 1.8f);
                    var owner = parts[_part[c] - 1];
                    int at = owner.GrainSeen++;
                    if (at < GrainSamples) owner.Grain.Add(ratio);
                    else if ((at = _rng.Next(owner.GrainSeen)) < GrainSamples) owner.Grain[at] = ratio;
                }

            var result = new List<CloudPoint>();
            var work = new List<float>();
            for (int k = 0; k < parts.Count; k++)
            {
                var part = parts[k];
                if (part.Spacing <= 0 || part.Cells.Count * Cs * Cs < MinPartArea || !part.Cells.Exists(NearCore)) continue;
                int id = k + 1;
                float free = FreeShare(part, id);
                // 設備や段差の多い工場の屋根は輪郭が入り組むが、広く平らなので斜面や木と区別できる
                bool solid = part.Planar > 0.65f && part.Green < 0.06f && part.Cells.Count * Cs * Cs > 200;
                if (free < MinFree && !solid) continue;
                var found = new List<float>();
                var walls = RoofOutline.Build(part.Cells, c => _part[c] == id, N, Cs, (x, y, dx, dy, len) => RefineSide(id, x, y, dx, dy, len),
                    (x, y, dx, dy, len) => HasWall(id, x, y, dx, dy, len, work, found),
                    () => EaveDepth(part.Slope, part.Cells.Count * Cs * Cs, found), solid || free >= MinFreeIrregular && part.Green < 0.06f);
                if (walls.Count == 0) continue;
                // 入り組んだ輪郭（周の長さの 2 乗 / 面積。正方形は 16、細長い建物でも 40 ほど）は、斜面や木の疑いがある
                float around = walls.Sum(w => MathF.Sqrt((w.X1 - w.X0) * (w.X1 - w.X0) + (w.Y1 - w.Y0) * (w.Y1 - w.Y0)));
                if (!solid && free < MinFreeIrregular && around * around > 35 * part.Cells.Count * Cs * Cs) continue;
                if (IsCanopy(part, id, around * around / (part.Cells.Count * Cs * Cs))) continue;
                foreach (var w in walls) AddWall(w, id, part.Spacing, part.Grain);
            }
            return result.ToArray();

            void AddWall(RoofOutline.Wall w, int id, float spacing, List<float> grain)
            {
                const float step = 0.25f;
                float dx = w.X1 - w.X0, dy = w.Y1 - w.Y0, len = MathF.Sqrt(dx * dx + dy * dy);
                dx /= len; dy /= len;
                float nx = dy, ny = -dx;
                int n = Math.Max(1, (int)MathF.Round(len / step));
                float unit = len / n;
                var top = new float[n + 1]; var bottom = new float[n + 1];
                for (int i = 0; i <= n; i++)
                {
                    // 角では隣の辺の屋根や外側を拾いやすいので、少し内側で測る
                    float t = Math.Clamp(i * unit, Math.Min(0.3f, len / 2), Math.Max(len - 0.3f, len / 2));
                    top[i] = TopAt(id, w.X0 + dx * t, w.Y0 + dy * t, nx, ny, w.Inset > 0, work);
                }
                Straighten(top, 0.3f);
                if (float.IsNaN(top[0])) return;
                for (int i = 0; i <= n; i++)
                {
                    float t = Math.Clamp(i * unit, Math.Min(0.3f, len / 2), Math.Max(len - 0.3f, len / 2));
                    bottom[i] = BottomAt(id, w.X0 + dx * t + nx * w.Inset, w.Y0 + dy * t + ny * w.Inset, nx, ny, top[i]); // 軒先の外側で測る
                }
                var wall = new bool[n + 1];
                for (int i = 0; i <= n; i++) wall[i] = top[i] - bottom[i] > MinDrop; // NaN（外側に点がない）なら false
                // 短い途切れはつなぎ、短い断片は除く
                Runs(wall, false, (int)(1.6f / step), true);
                Runs(wall, true, (int)(Math.Min(1f, len * 0.6f) / step), false);
                if (!Array.Exists(wall, b => b)) return;
                for (int i = 0; i <= n; i++) if (!wall[i]) bottom[i] = float.NaN;
                Straighten(bottom, 0.35f);

                // 色は 1 m ごとの格子点で求め、間は補間する
                float lowest = bottom.Min(), highest = top.Max();
                int cu = Math.Max(1, (int)MathF.Ceiling(len)), cv = Math.Max(1, (int)MathF.Ceiling(highest - lowest));
                var colors = new ColorSum[(cu + 1) * (cv + 1)];
                for (int v = 0; v <= cv; v++)
                    for (int u = 0; u <= cu; u++)
                    {
                        float t = len * u / cu;
                        float x = w.X0 + dx * t, y = w.Y0 + dy * t;
                        int c = CellAt(x - nx * 0.3f, y - ny * 0.3f);
                        colors[v * (cu + 1) + u] = ColorAt(fine, coarse, roofColor, x, y, lowest + v, Math.Max(0, c));
                    }

                int rows = Math.Max(1, (int)MathF.Ceiling((highest - lowest) / spacing));
                for (int row = 0; row < rows; row++)
                {
                    float phase = _rng.NextSingle(); // 段ごとにずらし、縦のすじが出ないようにする
                    for (float a = (phase - 1) * spacing; a < len; a += spacing)
                    {
                        float t = a + (_rng.NextSingle() - 0.5f) * 0.7f * spacing;
                        float z = lowest + (row + 0.5f + (_rng.NextSingle() - 0.5f) * 0.7f) * spacing;
                        if (t < 0 || t >= len) continue;
                        float s = t / unit; int i = Math.Min(n - 1, (int)s); float f = s - i;
                        if (!wall[i] && !wall[i + 1] || z < bottom[i] + (bottom[i + 1] - bottom[i]) * f || z > top[i] + (top[i + 1] - top[i]) * f) continue;
                        float off = (_rng.NextSingle() - 0.5f) * 0.04f;
                        float x = w.X0 + dx * t + nx * off, y = w.Y0 + dy * t + ny * off;
                        int cell = CellAt(x, y);
                        if (cell < 0 || !InCore(cell)) continue; // 外側は隣のタイルが受け持つ
                        if (occupied.Contains(Key(x, y, z, voxel))) continue;
                        float uu = t / len * cu, vv = z - lowest;
                        int u0 = Math.Min(cu - 1, (int)uu), v0 = Math.Min(cv - 1, (int)vv); float fu = uu - u0, fv = vv - v0;
                        ref var c00 = ref colors[v0 * (cu + 1) + u0]; ref var c01 = ref colors[v0 * (cu + 1) + u0 + 1];
                        ref var c10 = ref colors[(v0 + 1) * (cu + 1) + u0]; ref var c11 = ref colors[(v0 + 1) * (cu + 1) + u0 + 1];
                        float g = grain.Count > 0 ? grain[_rng.Next(grain.Count)] : 1;
                        g *= 1 + (_rng.NextSingle() - 0.5f) * 0.14f;
                        if (w.Inset > 0) g *= 1 - EaveShade * Math.Clamp(1 - (top[i] + (top[i + 1] - top[i]) * f - z), 0, 1);
                        float Mix(float p, float q, float r, float o) => ((p + (q - p) * fu) * (1 - fv) + (r + (o - r) * fu) * fv);
                        var color = new ColorSum { R = Mix(c00.R, c01.R, c10.R, c11.R), G = Mix(c00.G, c01.G, c10.G, c11.G), B = Mix(c00.B, c01.B, c10.B, c11.B), N = 1 };
                        if (_rng.NextSingle() >= BrightShare) color = Shade(color, ny);
                        result.Add(new CloudPoint((float)(x + x0), (float)(y + y0), z, Byte(color.R * g), Byte(color.G * g), Byte(color.B * g)));
                    }
                }
            }
        }

        /// <summary>
        /// まわりのうち、段差（か、別の屋根）になっている割合。
        /// 道路脇の斜面や擁壁の上は片側だけが低く、残りは同じ高さの地面に続くので、建物と区別できる。
        /// </summary>
        private float FreeShare(Part part, int id)
        {
            int edge = 0, free = 0;
            Span<int> step = [-1, 1, -N, N];
            foreach (int c in part.Cells)
            {
                int x = c % N, y = c / N;
                if (x < 4 || y < 4 || x >= N - 4 || y >= N - 4) continue;
                foreach (int s in step)
                {
                    if (_part[c + s] == id) continue;
                    edge++;
                    for (int k = 1; k <= 4; k++)
                    {
                        int d = c + s * k;
                        if (_part[d] == id) continue;
                        if (_part[d] != 0 || _hi[d] == None || _hi[c] - _hi[d] > MinDrop) { free++; break; }
                    }
                }
            }
            return edge == 0 ? 0 : (float)free / edge;
        }

        /// <summary>
        /// 観客席などを覆う、折り板状の大屋根か。側面が開いているので壁を付けない。
        /// 全体が傾いた面の折り重なりで、輪郭がギザギザで、屋根の下（客席）にも点があることで見分ける。
        /// 実データでは、輪郭の入り組み（周の長さの 2 乗 / 面積）と下に点のある割合が、観客席で 53～70 と 0.3、工場ののこぎり屋根で 34 以下と 0.06 以下。
        /// </summary>
        private bool IsCanopy(Part part, int id, float raggedness)
        {
            if (part.Cells.Count * Cs * Cs < 500 || part.Planar < 0.7f || raggedness < 42) return false;
            int inside = 0, tilted = 0, under = 0;
            foreach (int c in part.Cells)
            {
                int x = c % N, y = c / N;
                if (x < 2 || y < 2 || x >= N - 2 || y >= N - 2) continue;
                bool inner = true;
                for (int k = -2; k <= 2 && inner; k++) inner = _part[c + k] == id && _part[c + k * N] == id;
                if (!inner) continue;
                inside++;
                if (_hi[c] - _lo[c] > 2) under++;
                float gx = _hi[c + 1] - _hi[c - 1], gy = _hi[c + N] - _hi[c - N]; // 1 m あたりの高さの差
                if (gx * gx + gy * gy > 0.15f * 0.15f) tilted++;
            }
            return tilted > inside * 0.75f && under > inside * 0.15f;
        }

        private static bool NearCore(int cell)
        {
            int x = cell % N - Margin + 4, y = cell / N - Margin + 4;
            return (uint)x < TileCells + 8 && (uint)y < TileCells + 8;
        }

        /// <summary>value が続く長さが max 未満の所を to に変える（値を変えるのは、両端を除く途切れか、断片）</summary>
        private static void Runs(bool[] a, bool value, int max, bool to)
        {
            for (int i = 0; i < a.Length;)
            {
                if (a[i] != value) { i++; continue; }
                int e = i; while (e < a.Length && a[e] == value) e++;
                bool edge = i == 0 || e == a.Length;
                if (e - i < max && !(edge && !value && e - i > 2)) for (int k = i; k < e; k++) a[k] = to;
                i = e;
            }
        }

        private static byte Byte(float v) => (byte)Math.Clamp(v + 0.5f, 0, 255);
        private static (int, int, int) Key(float x, float y, float z, float size) =>
            ((int)MathF.Floor(x / size), (int)MathF.Floor(y / size), (int)MathF.Floor(z / size));

        /// <param name="ny">壁の外向きの法線の北成分</param>
        private static ColorSum Shade(ColorSum c, float ny)
        {
            float gray = 0.3f * c.R + 0.59f * c.G + 0.11f * c.B, k = WallShade * (1 - NorthShade * ny);
            float To(float v) => (gray + (v - gray) * WallTint) * k + 10; // もともと暗い色は、黒くつぶれないようにする
            return new ColorSum { R = To(c.R), G = To(c.G), B = To(c.B), N = 1 };
        }

        private static ColorSum ColorAt(Dictionary<(int, int, int), ColorSum> fine, Dictionary<(int, int, int), ColorSum> coarse,
            Dictionary<int, ColorSum> roofColor, float x, float y, float z, int cell)
        {
            var s = new ColorSum();
            Gather(fine, 1, 2, 0.9f, 1);
            if (s.N < 0.5f) Gather(coarse, 4, 2, 3.5f, 0.05f); // 近くになければ広く探す
            if (s.N < 1e-4f)
            {
                // 壁の点がまったくない：屋根の縁の色を少し暗くして使う
                for (int dy = -2; dy <= 2; dy++)
                    for (int dx = -2; dx <= 2; dx++)
                        if (roofColor.TryGetValue(cell + dy * N + dx, out var v)) { s.R += v.R * 0.8f; s.G += v.G * 0.8f; s.B += v.B * 0.8f; s.N += v.N; }
                if (s.N <= 0) return new ColorSum { R = 160, G = 160, B = 160, N = 1 };
            }
            return new ColorSum { R = s.R / s.N, G = s.G / s.N, B = s.B / s.N, N = 1 };

            void Gather(Dictionary<(int, int, int), ColorSum> map, float size, int r, float sigma, float weight)
            {
                var (kx, ky, kz) = Key(x, y, z, size);
                for (int iz = kz - r; iz <= kz + r; iz++)
                    for (int iy = ky - r; iy <= ky + r; iy++)
                        for (int ix = kx - r; ix <= kx + r; ix++)
                        {
                            if (!map.TryGetValue((ix, iy, iz), out var v)) continue;
                            float dx = (ix + 0.5f) * size - x, dy = (iy + 0.5f) * size - y, dz = (iz + 0.5f) * size - z;
                            // 点の多い所に引きずられないよう、1 つの升目の重みに上限を付ける
                            float w = weight * MathF.Exp(-(dx * dx + dy * dy + dz * dz) / (2 * sigma * sigma)) * Math.Min(v.N, 3) / v.N;
                            s.R += v.R * w; s.G += v.G * w; s.B += v.B * w; s.N += v.N * w;
                        }
            }
        }
    }
}
