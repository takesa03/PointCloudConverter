using System.Globalization;
using System.IO;
using System.Text;
using System.Text.RegularExpressions;
using PointCloudConverter.Core;

namespace PointCloudConverter.Imagery;

/// <summary>変換済みの点群が地図のどこにあるか（平面直角座標の系と、変換で加えたシフト量）</summary>
/// <param name="Source">何から分かったか</param>
public sealed record GeoReference(int Zone, Vector3d Shift, string Source)
{
    /// <summary>点群の色と写真の色の位置のずれ（色を動かす量、m）</summary>
    public (double Dx, double Dy) Offset { get; init; }

    /// <summary>この場所の航空写真の色付け</summary>
    public GsiPhotoColorizer Colorizer() => new(Zone) { OffsetMode = Offset == (0, 0) ? PhotoOffsetMode.None : PhotoOffsetMode.Manual, ManualOffset = Offset };

    /// <summary>
    /// 同名の .info から読む。なければ、同じフォルダーのほかの .info の位置を順に当てはめ、
    /// 点群の色と航空写真の模様が合うものを使う（合うものがなければ null）。
    /// </summary>
    /// <param name="points">点群の一部（Z が上）。色は元の色</param>
    public static GeoReference? Find(string path, IReadOnlyList<CloudPoint[]> points, CancellationToken cancel)
    {
        string own = Path.ChangeExtension(path, ".info");
        if (Read(own) is { } g) return g;
        try
        {
            var others = Directory.EnumerateFiles(Path.GetDirectoryName(Path.GetFullPath(path))!, "*.info")
                .Select(Read).OfType<GeoReference>().DistinctBy(r => (r.Zone, r.Shift)).ToList();
            if (others.Count == 0) return null;
            var sample = Sample(points);
            var best = others.Select(o => (Ref: o, Score: Match(o, sample, cancel))).MaxBy(o => o.Score);
            if (best.Score < 0.5)
            {
                // 同じ地域の別の範囲かもしれない。シフト量は 1 km 単位なので、近くを 1 km ずつ動かして探す。
                // 写真で色付けした点群なら写真は手元に残っているので、取り寄せずに済む場所だけを調べる
                var store = new GsiTileStore();
                var near = others.SelectMany(o => Enumerable.Range(0, 17 * 17).Select(k => (o.Zone, o.Shift.X, Dx: k % 17 - 8, o.Shift.Y, Dy: k / 17 - 8, o.Shift.Z)))
                    .Select(n => (n.Zone, Shift: new Vector3d(n.X + 1000 * n.Dx, n.Y + 1000 * n.Dy, n.Z))).Distinct()
                    .Select(n => new GeoReference(n.Zone, n.Shift, "同じ地域の点群から推定")).Where(o => Cached(o, sample, store)).ToList();
                if (near.Count > 0) best = near.AsParallel().WithDegreeOfParallelism(4).Select(o => (Ref: o, Score: Match(o, sample, cancel))).MaxBy(o => o.Score);
            }
            // 写真の色付けで位置をずらしていることがあるので、ずれも探す
            foreach (double step in new[] { 1.5, 0.5 })
            {
                var (x, y) = best.Ref.Offset; int n = step > 1 ? 2 : 1;
                for (int j = -n; j <= n; j++)
                    for (int i = -n; i <= n; i++)
                    {
                        if (i == 0 && j == 0 || best.Score < 0.05) continue;
                        var o = best.Ref with { Offset = (x + i * step, y + j * step) };
                        double score = Match(o, sample, cancel);
                        if (score > best.Score + 0.01) best = (o, score);
                    }
            }

            return best.Score > 0.5 ? best.Ref with { Source = $"{best.Ref.Source}（航空写真との一致 {best.Score:0.00}、ずれ 東 {best.Ref.Offset.Dx:0.0} m 北 {best.Ref.Offset.Dy:0.0} m）" } : null;
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException or InvalidOperationException or System.Net.Http.HttpRequestException) { return null; }
    }

    private static GeoReference? Read(string info)
    {
        try
        {
            if (!File.Exists(info)) return null;
            string text = File.ReadAllText(info, Encoding.UTF8);
            var s = Regex.Match(text, @"^シフト量\s*:\s*(-?[\d.]+),\s*(-?[\d.]+),\s*(-?[\d.]+)", RegexOptions.Multiline);
            var z = Regex.Match(text, @"平面直角座標\s*(\d+)\s*系");
            if (!s.Success || !z.Success || !Core.Geo.PlaneRectangular.IsValidZone(int.Parse(z.Groups[1].Value))) return null;
            double V(int i) => double.Parse(s.Groups[i].Value, CultureInfo.InvariantCulture);
            return new(int.Parse(z.Groups[1].Value), new Vector3d(V(1), V(2), V(3)), Path.GetFileName(info));
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException or FormatException) { return null; }
    }

    /// <summary>離れた 6 か所の点。取り寄せる写真が少なくて済むよう、1 か所は 1 ブロックにまとめる</summary>
    private static List<CloudPoint[]> Sample(IReadOnlyList<CloudPoint[]> points)
    {
        var big = points.Where(p => p.Length >= 1000).ToList();
        if (big.Count == 0) big = points.Where(p => p.Length > 0).ToList();
        return Enumerable.Range(0, Math.Min(6, big.Count)).Select(i => big[(int)((i + 0.5) * big.Count / Math.Min(6, big.Count))])
            .Select(b => { int step = Math.Max(1, b.Length / 3000); return Enumerable.Range(0, b.Length / step).Select(k => b[k * step]).ToArray(); }).ToList();
    }

    /// <summary>点群の一部にかかる写真が、すべて手元にあるか</summary>
    private static bool Cached(GeoReference g, List<CloudPoint[]> sample, GsiTileStore store)
    {
        var photo = new PhotoSource(new Dictionary<long, byte[]?>(), g.Zone, GsiPhotoColorizer.DefaultZoom);
        foreach (var s in sample)
            foreach (int i in new[] { 0, s.Length / 2, s.Length - 1 })
            {
                var (px, py) = photo.ToPixel(s[i].X - g.Shift.X, s[i].Y - g.Shift.Y);
                if (!store.IsCached(GsiPhotoColorizer.DefaultZoom, (int)Math.Floor(px / GsiTileStore.TileSize), (int)Math.Floor(py / GsiTileStore.TileSize))) return false;
            }
        return true;
    }

    /// <summary>点群の明るさと写真の明るさの相関（場所ごとに平均を引いてから合わせる）</summary>
    private static double Match(GeoReference g, List<CloudPoint[]> sample, CancellationToken cancel)
    {
        var copy = sample.Select(s => (CloudPoint[])s.Clone()).ToList();
        var photo = g.Colorizer();
        try { photo.Colorize(copy, g.Shift, (_, _, _) => { }, cancel); }
        catch (InvalidOperationException) { return 0; } // 写真が 1 枚もない場所
        double ab = 0, aa = 0, bb = 0;
        for (int i = 0; i < sample.Count; i++)
        {
            static double L(in CloudPoint p) => 0.299 * p.R + 0.587 * p.G + 0.114 * p.B;
            double ma = sample[i].Average(p => L(p)), mb = copy[i].Average(p => L(p));
            for (int k = 0; k < sample[i].Length; k++)
            {
                double a = L(sample[i][k]) - ma, b = L(copy[i][k]) - mb;
                ab += a * b; aa += a * a; bb += b * b;
            }
        }
        return aa > 0 && bb > 0 ? ab / Math.Sqrt(aa * bb) : 0;
    }
}
