using System.Globalization;
using System.Text;
using PointCloudConverter.Core;

namespace PointCloudConverter.Imagery;

/// <summary>
/// 航空写真と点群の位置のずれを、点群の高さの段差（屋根の縁・塀・木の縁など）と写真の色の境目の重なりから推定する。
///
/// 1. 点群から 0.5 m 格子の表面の高さ（各セルの最も高い点）を作り、高さの勾配が急なセル（段差）を集める
/// 2. 同じ格子で写真の明るさの勾配を求める
/// 3. 地域（既定 200 m 四方）ごとに、写真を ±MaxShift ずらしながら、段差の向きと写真の境目の向きがそろう量を探す
///    （score = Σ w·|段差の向き · 写真の勾配| / √(Σw · Σw·|写真の勾配|²)、0〜1）
/// 4. 信頼できる地域の値を近所の中央値でならし、信頼できない地域は近所か全体の値で埋める
///
/// 結果の (Dx, Dy) は「点 (x, y) の色は写真の (x + Dx, y + Dy) にある」という意味（東・北が正、m）。
/// 画面・ログ・CSV には、手入力の指定（GsiPhotoColorizer.ManualOffset）と同じ「色を動かす量」＝符号を逆にした値を出す。
/// 高さ別（低い 2〜6 m・中 6〜15 m・高い 15 m〜）の値も出すので、建物の倒れ込み（高いほどずれる）かどうかも分かる。
/// </summary>
public sealed class PhotoAligner
{
    public double Resolution { get; init; } = 0.5;
    public double RegionSize { get; init; } = 200;
    public double MaxShift { get; init; } = 6;
    /// <summary>段差とみなす高さの勾配（m/m）</summary>
    public double EdgeSlope { get; init; } = 1.0;
    /// <summary>段差とみなす高さの差（m）。段差の上下 1 m の点の高さの差</summary>
    public double MinHeight { get; init; } = 2.0;
    /// <summary>平らとみなす 2 階差分（m）</summary>
    public float FlatTolerance { get; init; } = 0.5f;
    public int MinEdges { get; init; } = 600;
    public double MinPeakRatio { get; init; } = 1.15;

    private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;
    public static readonly string[] ClassNames = { "全部", "低い 2〜4 m", "中 4〜10 m", "高い 10 m〜" };

    public sealed class Region
    {
        public int Ix, Iy;
        public double CenterX, CenterY; // シフト後の座標
        public int Edges;
        /// <summary>[全部, 低い, 中, 高い] の段差のセル数</summary>
        public int[] ClassEdges = new int[4];
        public double Dx, Dy, Score, Ratio;
        public bool Reliable;
        /// <summary>ならした・埋めたあとの値</summary>
        public double FinalDx, FinalDy;
    }

    public sealed class Result
    {
        public double OriginX, OriginY, RegionSize;
        public int RegionsX, RegionsY;
        public Region[] Regions = Array.Empty<Region>();
        public (double Dx, double Dy, double Score, int Edges)[] ByClass = Array.Empty<(double, double, double, int)>();
        public double GlobalDx, GlobalDy;
        public int ReliableCount;

        /// <summary>シフト後の座標 (x, y) での補正量。地域の中心の間を双線形補間する</summary>
        public (double Dx, double Dy) OffsetAt(double x, double y)
        {
            if (Regions.Length == 0) return (GlobalDx, GlobalDy);
            double fx = Math.Clamp((x - OriginX) / RegionSize - 0.5, 0, RegionsX - 1);
            double fy = Math.Clamp((y - OriginY) / RegionSize - 0.5, 0, RegionsY - 1);
            int x0 = Math.Min((int)fx, Math.Max(0, RegionsX - 2)), y0 = Math.Min((int)fy, Math.Max(0, RegionsY - 2));
            int x1 = Math.Min(x0 + 1, RegionsX - 1), y1 = Math.Min(y0 + 1, RegionsY - 1);
            double ax = fx - x0, ay = fy - y0;
            Region a = Regions[y0 * RegionsX + x0], b = Regions[y0 * RegionsX + x1], c = Regions[y1 * RegionsX + x0], d = Regions[y1 * RegionsX + x1];
            double dx = (a.FinalDx * (1 - ax) + b.FinalDx * ax) * (1 - ay) + (c.FinalDx * (1 - ax) + d.FinalDx * ax) * ay;
            double dy = (a.FinalDy * (1 - ax) + b.FinalDy * ax) * (1 - ay) + (c.FinalDy * (1 - ax) + d.FinalDy * ax) * ay;
            return (dx, dy);
        }

        public IEnumerable<string> Summary()
        {
            yield return string.Create(Inv, $"位置合わせ: 地域 {Regions.Count(r => r.Edges > 0)} 個のうち {ReliableCount} 個で推定、全体で色を東へ {0 - GlobalDx:+0.00;-0.00} m 北へ {0 - GlobalDy:+0.00;-0.00} m 移動");
            for (int c = 1; c < ByClass.Length; c++)
            {
                var k = ByClass[c];
                if (k.Edges > 0)
                    yield return string.Create(Inv, $"　{ClassNames[c]}の段差（{k.Edges:N0} セル）: 東へ {0 - k.Dx:+0.00;-0.00} m 北へ {0 - k.Dy:+0.00;-0.00} m（一致度 {k.Score:0.000}）");
            }
            var rel = Regions.Where(r => r.Reliable).ToArray();
            if (rel.Length >= 3)
            {
                double P(IEnumerable<double> v, double q) { var s = v.OrderBy(t => t).ToArray(); return s[(int)Math.Round(q * (s.Length - 1))]; }
                yield return string.Create(Inv,
                    $"　地域ごとのばらつき（10〜90%）: 東へ {P(rel.Select(r => 0 - r.Dx), 0.1):+0.0;-0.0}〜{P(rel.Select(r => 0 - r.Dx), 0.9):+0.0;-0.0} m、北へ {P(rel.Select(r => 0 - r.Dy), 0.1):+0.0;-0.0}〜{P(rel.Select(r => 0 - r.Dy), 0.9):+0.0;-0.0} m");
            }
        }

        public string ToCsv()
        {
            var sb = new StringBuilder("ix,iy,center_x,center_y,edges,color_east,color_north,score,ratio,reliable,final_color_east,final_color_north\n");
            foreach (var r in Regions.Where(r => r.Edges > 0))
                sb.Append(string.Create(Inv, $"{r.Ix},{r.Iy},{r.CenterX:0},{r.CenterY:0},{r.Edges},{0 - r.Dx:0.00},{0 - r.Dy:0.00},{r.Score:0.0000},{r.Ratio:0.000},{(r.Reliable ? 1 : 0)},{0 - r.FinalDx:0.00},{0 - r.FinalDy:0.00}\n"));
            return sb.ToString();
        }
    }

    private const float Empty = float.NegativeInfinity;

    public Result Estimate(IReadOnlyList<CloudPoint[]> blocks, Vector3d shift, PhotoSource photo,
        Action<double>? progress, CancellationToken cancel)
    {
        var po = new ParallelOptions { CancellationToken = cancel };
        double res = Resolution;
        int K = (int)Math.Round(MaxShift / res);
        int margin = K + 3;

        // 範囲
        float minX = float.MaxValue, minY = float.MaxValue, maxX = float.MinValue, maxY = float.MinValue;
        object gate = new();
        Parallel.ForEach(blocks, po, () => (float.MaxValue, float.MaxValue, float.MinValue, float.MinValue), (blk, _, m) =>
        {
            foreach (ref readonly var p in blk.AsSpan())
                m = (Math.Min(m.Item1, p.X), Math.Min(m.Item2, p.Y), Math.Max(m.Item3, p.X), Math.Max(m.Item4, p.Y));
            return m;
        }, m => { lock (gate) { minX = Math.Min(minX, m.Item1); minY = Math.Min(minY, m.Item2); maxX = Math.Max(maxX, m.Item3); maxY = Math.Max(maxY, m.Item4); } });
        if (minX > maxX) return new Result();

        double ox = Math.Floor(minX / res) * res - margin * res, oy = Math.Floor(minY / res) * res - margin * res;
        int W = (int)Math.Ceiling((maxX - ox) / res) + margin + 1, H = (int)Math.Ceiling((maxY - oy) / res) + margin + 1;
        if ((long)W * H > 400_000_000) throw new InvalidOperationException("範囲が広すぎて位置合わせできません。切り抜いてください");

        // 1. 表面の高さ（セルの最も高い点）
        var dsm = new float[W * H];
        Array.Fill(dsm, Empty);
        Parallel.ForEach(blocks, po, blk =>
        {
            foreach (ref readonly var p in blk.AsSpan())
            {
                int ix = (int)((p.X - ox) / res), iy = (int)((p.Y - oy) / res);
                AtomicMax(ref dsm[iy * W + ix], p.Z);
            }
        });
        // 点のないセル（間引きの隙間）はまわり 8 セルの中央値で埋める
        {
            var filled = (float[])dsm.Clone();
            Parallel.For(1, H - 1, po, iy =>
            {
                Span<float> v = stackalloc float[8];
                ReadOnlySpan<int> around = stackalloc int[] { -W - 1, -W, -W + 1, -1, 1, W - 1, W, W + 1 };
                for (int ix = 1; ix < W - 1; ix++)
                {
                    int i = iy * W + ix;
                    if (dsm[i] != Empty) continue;
                    int n = 0;
                    foreach (int o in around)
                        if (dsm[i + o] != Empty) v[n++] = dsm[i + o];
                    if (n >= 4) { v[..n].Sort(); filled[i] = v[n / 2]; }
                }
            });
            dsm = filled;
        }
        progress?.Invoke(0.15);

        // 2. 写真の明るさ（同じ格子のセル中心）
        int rc = (int)Math.Round(RegionSize / res);
        var lum = new float[W * H];
        int bands = (H + rc - 1) / rc;
        Parallel.For(0, bands, po, band =>
        {
            int y0 = band * rc, y1 = Math.Min(H, y0 + rc);
            for (int x0 = 0; x0 < W; x0 += rc)
            {
                int x1 = Math.Min(W, x0 + rc);
                var aff = photo.LocalAffine(ox + x0 * res - shift.X, oy + y0 * res - shift.Y, RegionSize);
                for (int iy = y0; iy < y1; iy++)
                    for (int ix = x0; ix < x1; ix++)
                    {
                        aff.Map(ox + (ix + 0.5) * res - shift.X, oy + (iy + 0.5) * res - shift.Y, out double px, out double py);
                        lum[iy * W + ix] = photo.Luminance(px, py);
                    }
            }
        });
        progress?.Invoke(0.35);

        // 写真の勾配（Sobel）。写真のない所は 0
        var gIx = new float[W * H];
        var gIy = new float[W * H];
        Parallel.For(1, H - 1, po, iy =>
        {
            for (int ix = 1; ix < W - 1; ix++)
            {
                int i = iy * W + ix;
                float a = lum[i - W - 1], b = lum[i - W], c = lum[i - W + 1], d = lum[i - 1], f = lum[i + 1], g = lum[i + W - 1], h = lum[i + W], k = lum[i + W + 1];
                float gx = (c + 2 * f + k - a - 2 * d - g) / 8f, gy = (g + 2 * h + k - a - 2 * b - c) / 8f;
                if (float.IsNaN(gx) || float.IsNaN(gy)) continue;
                gIx[i] = gx; gIy[i] = gy;
            }
        });
        lum = null!;
        progress?.Invoke(0.45);

        // 3. 地域ごとに段差を集めてずらし量を探す
        int RX = (W + rc - 1) / rc, RY = (H + rc - 1) / rc;
        int S = 2 * K + 1;
        var regions = new Region[RX * RY];
        var maps = new double[RX * RY][][]; // [region][class] → score map
        int doneRegions = 0;
        float slope = (float)EdgeSlope, minH = (float)MinHeight;
        Parallel.For(0, RX * RY, po, ri =>
        {
            int rx = ri % RX, ry = ri / RX;
            var reg = new Region { Ix = rx, Iy = ry, CenterX = ox + (rx + 0.5) * rc * res, CenterY = oy + (ry + 0.5) * rc * res };
            regions[ri] = reg;
            int x0 = Math.Max(margin, rx * rc), x1 = Math.Min(W - margin, (rx + 1) * rc);
            int y0 = Math.Max(margin, ry * rc), y1 = Math.Min(H - margin, (ry + 1) * rc);

            // 段差のセル
            var edges = new List<(int I, float Ux, float Uy, float W, int Cls)>();
            for (int iy = y0; iy < y1; iy++)
                for (int ix = x0; ix < x1; ix++)
                {
                    int i = iy * W + ix;
                    float a = dsm[i - W - 1], b = dsm[i - W], c = dsm[i - W + 1], d = dsm[i - 1], e = dsm[i], f = dsm[i + 1], g = dsm[i + W - 1], h = dsm[i + W], k = dsm[i + W + 1];
                    if (a == Empty || b == Empty || c == Empty || d == Empty || e == Empty || f == Empty || g == Empty || h == Empty || k == Empty) continue;
                    float gx = (float)((c + 2 * f + k - a - 2 * d - g) / (8 * res)), gy = (float)((g + 2 * h + k - a - 2 * b - c) / (8 * res));
                    float mag = MathF.Sqrt(gx * gx + gy * gy);
                    if (mag < slope) continue;
                    float ux = gx / mag, uy = gy / mag;
                    // 段差の上下（勾配の向きに ±1 m）が平ら（屋根・地面）で、はっきり高さが違うものだけ使う。
                    // 木の縁（でこぼこ）や急な山の斜面を除くため
                    int off = (int)Math.Round(1.0 / res);
                    int ti = (iy + (int)MathF.Round(uy * off)) * W + ix + (int)MathF.Round(ux * off);
                    int bi = (iy - (int)MathF.Round(uy * off)) * W + ix - (int)MathF.Round(ux * off);
                    if (!Flat(dsm, ti, W, FlatTolerance) || !Flat(dsm, bi, W, FlatTolerance)) continue;
                    float step = dsm[ti] - dsm[bi];
                    if (!(step >= minH)) continue;
                    int cls = step < 4 ? 1 : step < 10 ? 2 : 3;
                    edges.Add((i, ux, uy, 1f, cls));
                }
            reg.Edges = edges.Count;
            reg.ClassEdges[0] = edges.Count;
            foreach (var e in edges) reg.ClassEdges[e.Cls]++;
            if (edges.Count == 0) { Interlocked.Increment(ref doneRegions); return; }

            var sum = new double[4][]; var q = new double[4][]; var pw = new double[4];
            for (int c = 0; c < 4; c++) { sum[c] = new double[S * S]; q[c] = new double[S * S]; }
            foreach (var (i, ux, uy, w, cls) in edges)
            {
                pw[0] += w; pw[cls] += w;
                for (int sy = -K; sy <= K; sy++)
                {
                    int row = i + sy * W;
                    int mi = (sy + K) * S;
                    for (int sx = -K; sx <= K; sx++)
                    {
                        int j = row + sx;
                        float gx = gIx[j], gy = gIy[j];
                        double dot = Math.Abs(ux * gx + uy * gy) * w, sq = (gx * gx + gy * gy) * w;
                        sum[0][mi + sx + K] += dot; q[0][mi + sx + K] += sq;
                        sum[cls][mi + sx + K] += dot; q[cls][mi + sx + K] += sq;
                    }
                }
            }
            var m = new double[4][];
            for (int c = 0; c < 4; c++)
            {
                m[c] = new double[S * S];
                if (pw[c] <= 0) continue;
                for (int s = 0; s < S * S; s++) m[c][s] = q[c][s] > 0 ? sum[c][s] / Math.Sqrt(pw[c] * q[c][s]) : 0;
            }
            maps[ri] = m;

            var (bx, by, peak) = Peak(m[0], S, K);
            var sorted = m[0].OrderBy(v => v).ToArray();
            double median = sorted[sorted.Length / 2];
            reg.Dx = bx * res; reg.Dy = by * res; reg.Score = peak;
            reg.Ratio = median > 0 ? peak / median : 0;
            reg.Reliable = edges.Count >= MinEdges && reg.Ratio >= MinPeakRatio && Math.Abs(bx) < K - 0.5 && Math.Abs(by) < K - 0.5;
            progress?.Invoke(0.45 + 0.5 * Interlocked.Increment(ref doneRegions) / (RX * RY));
        });

        // 全体と高さ別（段差の数の重みで足し合わせる）
        var byClass = new (double, double, double, int)[4];
        for (int c = 0; c < 4; c++)
        {
            var pooled = new double[S * S];
            long total = 0;
            for (int ri = 0; ri < regions.Length; ri++)
            {
                int n = regions[ri].ClassEdges[c];
                if (maps[ri] == null || n == 0) continue;
                total += n;
                for (int s = 0; s < S * S; s++) pooled[s] += maps[ri][c][s] * n;
            }
            if (total == 0) continue;
            var (bx, by, peak) = Peak(pooled, S, K);
            byClass[c] = (bx * res, by * res, peak / total, (int)total);
        }

        var result = new Result
        {
            OriginX = ox, OriginY = oy, RegionSize = rc * res, RegionsX = RX, RegionsY = RY, Regions = regions,
            ByClass = byClass, GlobalDx = byClass[0].Item1, GlobalDy = byClass[0].Item2,
            ReliableCount = regions.Count(r => r.Reliable),
        };
        Smooth(result);
        progress?.Invoke(1);
        return result;
    }

    /// <summary>スコアの最大の位置を、放物線の当てはめで 1 セル未満まで求める</summary>
    private static (double X, double Y, double Peak) Peak(double[] map, int S, int K)
    {
        int best = 0;
        for (int s = 1; s < map.Length; s++) if (map[s] > map[best]) best = s;
        int bx = best % S, by = best / S;
        double fx = bx, fy = by;
        if (bx > 0 && bx < S - 1) fx += Vertex(map[best - 1], map[best], map[best + 1]);
        if (by > 0 && by < S - 1) fy += Vertex(map[best - S], map[best], map[best + S]);
        return (fx - K, fy - K, map[best]);
    }

    private static double Vertex(double l, double c, double r)
    {
        double den = l - 2 * c + r;
        return den < 0 ? Math.Clamp(0.5 * (l - r) / den, -0.5, 0.5) : 0;
    }

    /// <summary>信頼できる地域は近所（3×3）の中央値でならし、それ以外は 5×5 の中央値か全体の値で埋める</summary>
    private static void Smooth(Result r)
    {
        double Med(List<double> v) { v.Sort(); return v.Count % 2 == 1 ? v[v.Count / 2] : 0.5 * (v[v.Count / 2 - 1] + v[v.Count / 2]); }
        foreach (var reg in r.Regions)
        {
            int ring = reg.Reliable ? 1 : 2;
            var dx = new List<double>(); var dy = new List<double>();
            for (int y = reg.Iy - ring; y <= reg.Iy + ring; y++)
                for (int x = reg.Ix - ring; x <= reg.Ix + ring; x++)
                {
                    if (x < 0 || y < 0 || x >= r.RegionsX || y >= r.RegionsY) continue;
                    var n = r.Regions[y * r.RegionsX + x];
                    if (n.Reliable) { dx.Add(n.Dx); dy.Add(n.Dy); }
                }
            if (dx.Count >= (reg.Reliable ? 1 : 3)) { reg.FinalDx = Med(dx); reg.FinalDy = Med(dy); }
            else { reg.FinalDx = r.GlobalDx; reg.FinalDy = r.GlobalDy; }
        }
    }

    /// <summary>セル i のまわり 3×3 が平面に近いか（2 階差分が tol 以下。傾いた屋根も通る）</summary>
    private static bool Flat(float[] z, int i, int W, float tol)
    {
        if (i - W - 1 < 0 || i + W + 1 >= z.Length) return false;
        float a = z[i - W - 1], b = z[i - W], c = z[i - W + 1], d = z[i - 1], e = z[i], f = z[i + 1], g = z[i + W - 1], h = z[i + W], k = z[i + W + 1];
        if (a == Empty || b == Empty || c == Empty || d == Empty || e == Empty || f == Empty || g == Empty || h == Empty || k == Empty) return false;
        return Math.Abs(d + f - 2 * e) <= tol && Math.Abs(b + h - 2 * e) <= tol &&
               Math.Abs(a + k - 2 * e) <= tol && Math.Abs(c + g - 2 * e) <= tol &&
               Math.Abs(a + c - 2 * b) <= tol && Math.Abs(g + k - 2 * h) <= tol;
    }

    private static void AtomicMax(ref float target, float v)
    {
        float cur = Volatile.Read(ref target);
        while (v > cur)
        {
            float seen = Interlocked.CompareExchange(ref target, v, cur);
            if (seen == cur) return;
            cur = seen;
        }
    }

}
