namespace PointCloudConverter.Core.Processing;

/// <summary>
/// 補った水面に色を付ける。上から撮った写真（IPointColorizer）の色を使い、水辺の実測の点の色と写真の色の違いを打ち消して、周りとなじませる。
/// 橋や木の下、写真のない所は、近くの水面の色で埋める。写真が使えないときは、水ぎわの低い点の色を使う。
/// </summary>
public static class WaterPainter
{
    private const double Fine = 5, Tone = 40;
    /// <summary>写真と点群の色の違いを比べるときに、水面からこの距離（m）までの点を使う</summary>
    private const double Shore = 10;

    /// <param name="src">元の点群（色を比べるために読むだけで、書き換えない）</param>
    /// <param name="photo">写真の色付け。null なら周りの点の色だけで付ける</param>
    /// <returns>写真の色を使えた点の割合（0〜1）</returns>
    public static double Paint(WaterCompleter.Result water, IReadOnlyList<CloudPoint[]> src, IPointColorizer? photo, Vector3d shift,
        Action<string, double, string?> report, CancellationToken cancel)
    {
        var po = new ParallelOptions { CancellationToken = cancel };
        // 1. 水面のある升目と、その高さ
        var level = new Dictionary<(int, int), float>();
        foreach (var b in water.Buckets) foreach (ref readonly var p in b.Points.AsSpan()) level.TryAdd(Key(p.X, p.Y, Shore), p.Z);

        // 2. 水辺の点を集める。多すぎるときは間引く
        var shore = new List<CloudPoint[]>();
        object gate = new();
        Parallel.ForEach(src, po, block =>
        {
            var near = new List<CloudPoint>();
            for (int i = 0; i < block.Length; i += 3)
            {
                ref readonly var p = ref block[i];
                var (x, y) = Key(p.X, p.Y, Shore);
                for (int k = 0; k < 9; k++) if (level.ContainsKey((x + k % 3 - 1, y + k / 3 - 1))) { near.Add(p); break; }
            }
            if (near.Count > 0) lock (gate) shore.Add(near.ToArray());
        });

        var known = new Dictionary<(int, int), Mean>(); // 5 m ごとの水面の色
        long used = 0;
        if (photo != null)
        {
            // 3. 水面の点と水辺の点に、写真の色を付ける
            var copy = shore.Select(b => (CloudPoint[])b.Clone()).ToList();
            photo.Colorize(water.Buckets.Select(b => b.Points).Concat(copy).ToList(), shift, report, cancel);
            var missing = photo.MissingColor;
            bool Has(in CloudPoint p) => (p.R, p.G, p.B) != missing;

            // 4. 写真の色 → 点群の色の倍率を、40 m ごとに求めてなめらかにする
            var ratio = new Dictionary<(int, int), (Mean Cloud, Mean Photo)>();
            for (int b = 0; b < shore.Count; b++)
                for (int i = 0; i < shore[b].Length; i++)
                {
                    if (!Has(copy[b][i])) continue;
                    var k = Key(shore[b][i].X, shore[b][i].Y, Tone);
                    var (c, f) = ratio.GetValueOrDefault(k);
                    ratio[k] = (c.Add(shore[b][i]), f.Add(copy[b][i]));
                }
            var gain = new Dictionary<(int, int), (double R, double G, double B)>();
            foreach (var key in water.Buckets.SelectMany(b => b.Points.Select(p => Key(p.X, p.Y, Tone))).Distinct().SelectMany(Around).Distinct())
            {
                Mean c = default, f = default;
                for (int r = 1; r <= 8 && f.N < 2000; r *= 2) // 広い湖の真ん中では、岸まで広げる
                {
                    c = default; f = default;
                    for (int j = -r; j <= r; j++) for (int i = -r; i <= r; i++)
                        if (ratio.TryGetValue((key.Item1 + i, key.Item2 + j), out var v)) { c = c.Add(v.Cloud); f = f.Add(v.Photo); }
                }
                static double G(double a, double b) => Math.Clamp((a + 5) / (b + 5), 0.6, 1.6);
                gain[key] = f.N < 200 ? (double.NaN, 0, 0) : (G(c.R / c.N, f.R / f.N), G(c.G / c.N, f.G / f.N), G(c.B / c.N, f.B / f.N));
            }
            var fair = gain.Values.Where(g => !double.IsNaN(g.R)).ToList();
            var middle = fair.Count == 0 ? (1.0, 1.0, 1.0) : (Median(fair.Select(g => g.R)), Median(fair.Select(g => g.G)), Median(fair.Select(g => g.B)));
            foreach (var k in gain.Keys.ToList()) if (double.IsNaN(gain[k].R)) gain[k] = middle;

            Parallel.For(0, water.Buckets.Count, po, () => (Map: new Dictionary<(int, int), Mean>(), N: 0L), (b, _, s) =>
            {
                var pts = water.Buckets[b].Points; var hidden = water.Covered[b];
                for (int i = 0; i < pts.Length; i++)
                {
                    ref var p = ref pts[i];
                    if (hidden[i] || !Has(p)) { hidden[i] = true; continue; } // あとで近くの色で埋める
                    double fx = p.X / Tone - 0.5, fy = p.Y / Tone - 0.5; int ix = (int)Math.Floor(fx), iy = (int)Math.Floor(fy);
                    double ax = fx - ix, ay = fy - iy, r = 0, g = 0, bl = 0;
                    for (int k = 0; k < 4; k++)
                    {
                        double w = (k % 2 == 0 ? 1 - ax : ax) * (k / 2 == 0 ? 1 - ay : ay);
                        var v = gain[(ix + k % 2, iy + k / 2)];
                        r += w * v.R; g += w * v.G; bl += w * v.B;
                    }
                    p.R = Byte(p.R * r); p.G = Byte(p.G * g); p.B = Byte(p.B * bl);
                    var key = Key(p.X, p.Y, Fine);
                    s.Map[key] = s.Map.GetValueOrDefault(key).Add(p); s.N++;
                }
                return s;
            }, s => { lock (gate) { used += s.N; foreach (var (k, v) in s.Map) known[k] = known.GetValueOrDefault(k).Add(v); } });
        }
        else foreach (var h in water.Covered) Array.Fill(h, true);

        if (used < water.Points)
        {
            // 5. 近くの水面の色で埋める。水面の色が 1 つも分からなければ、水ぎわの低い点の色を使う
            if (known.Count == 0)
                foreach (var b in shore)
                    foreach (ref readonly var p in b.AsSpan())
                        if (level.TryGetValue(Key(p.X, p.Y, Shore), out float z) && Math.Abs(p.Z - z) < 0.5f)
                        { var k = Key(p.X, p.Y, Fine); known[k] = known.GetValueOrDefault(k).Add(p); }
            Mean all = default;
            foreach (var v in known.Values) all = all.Add(v);
            if (all.N == 0) all = new Mean(70, 85, 85, 1);
            var need = new HashSet<(int, int)>();
            for (int b = 0; b < water.Buckets.Count; b++)
                for (int i = 0; i < water.Buckets[b].Points.Length; i++)
                    if (water.Covered[b][i]) need.Add(Key(water.Buckets[b].Points[i].X, water.Buckets[b].Points[i].Y, Fine));
            var fill = need.AsParallel().WithCancellation(cancel).ToDictionary(k => k, k =>
            {
                for (int r = 1; r <= 16; r *= 2)
                {
                    Mean m = default;
                    for (int j = -r; j <= r; j++) for (int i = -r; i <= r; i++) if (known.TryGetValue((k.Item1 + i, k.Item2 + j), out var v)) m = m.Add(v);
                    if (m.N >= 20) return m;
                }
                return all;
            });
            Parallel.For(0, water.Buckets.Count, po, b =>
            {
                var pts = water.Buckets[b].Points;
                for (int i = 0; i < pts.Length; i++)
                {
                    if (!water.Covered[b][i]) continue;
                    var m = fill[Key(pts[i].X, pts[i].Y, Fine)];
                    pts[i].R = Byte(m.R / m.N); pts[i].G = Byte(m.G / m.N); pts[i].B = Byte(m.B / m.N);
                }
            });
        }
        return water.Points == 0 ? 0 : (double)used / water.Points;
    }

    private static (int, int) Key(float x, float y, double size) => ((int)Math.Floor(x / size), (int)Math.Floor(y / size));
    private static IEnumerable<(int, int)> Around((int, int) k) { for (int i = 0; i < 9; i++) yield return (k.Item1 + i % 3 - 1, k.Item2 + i / 3 - 1); }
    private static double Median(IEnumerable<double> v) { var a = v.Order().ToArray(); return a[a.Length / 2]; }
    private static byte Byte(double v) => (byte)Math.Clamp(v + 0.5, 0, 255);

    private readonly record struct Mean(double R, double G, double B, long N)
    {
        public Mean Add(in CloudPoint p) => new(R + p.R, G + p.G, B + p.B, N + 1);
        public Mean Add(Mean o) => new(R + o.R, G + o.G, B + o.B, N + o.N);
    }
}
