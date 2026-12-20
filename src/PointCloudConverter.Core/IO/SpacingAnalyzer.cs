using PointCloudConverter.Core.Processing;

namespace PointCloudConverter.Core.IO;

/// <summary>
/// 点群テキストの統計（点数・範囲・色の範囲）と、最近傍距離の分布を調べる。
/// CloudCompare の出力と自前の出力を同じ物差しで比べるための検証用。
/// </summary>
public sealed class CloudStats
{
    public long Count { get; init; }
    public Bounds3d Bounds { get; init; }
    public (byte Min, byte Max) R { get; init; }
    public (byte Min, byte Max) G { get; init; }
    public (byte Min, byte Max) B { get; init; }
    /// <summary>最近傍距離 / d の分布（区切りは Edges）。最後は 2d 以内に点がないもの</summary>
    public long[]? NnHistogram { get; init; }
    public static readonly double[] Edges = { 0.5, 0.9, 0.98, 1.0, 1.1, 1.25, 1.5, 2.0 };
    public double NnMin { get; init; }
    public long NnQueries { get; init; }
}

public static class SpacingAnalyzer
{
    public static CloudStats Analyze(string path, double d, long maxQueries = 2_000_000, CancellationToken cancel = default)
    {
        var all = new List<CloudPoint[]>();
        var bounds = Bounds3d.Empty;
        byte rMin = 255, rMax = 0, gMin = 255, gMax = 0, bMin = 255, bMax = 0;
        long count = AscReader.ReadChunks(path, chunk =>
        {
            foreach (ref readonly var p in chunk)
            {
                bounds.Encapsulate(p.X, p.Y, p.Z);
                if (p.R < rMin) rMin = p.R; if (p.R > rMax) rMax = p.R;
                if (p.G < gMin) gMin = p.G; if (p.G > gMax) gMax = p.G;
                if (p.B < bMin) bMin = p.B; if (p.B > bMax) bMax = p.B;
            }
            if (d > 0) all.Add(chunk.ToArray());
        }, cancel);

        if (d <= 0 || count == 0)
            return new CloudStats { Count = count, Bounds = bounds, R = (rMin, rMax), G = (gMin, gMax), B = (bMin, bMax) };

        // 一辺 2d のセルで索引を作れば、隣接 27 セルを見るだけで 2d 以内の最近傍が必ず見つかる
        var pts = new CloudPoint[count];
        int o = 0;
        foreach (var c in all) { c.CopyTo(pts, o); o += c.Length; }
        all.Clear();
        var grid = new CellGrid(bounds, 2 * d, 2 * d);
        var keys = new long[count];
        Parallel.For(0, (int)count, i =>
            keys[i] = CellGrid.Morton(grid.CellX(pts[i].X), grid.CellY(pts[i].Y), grid.CellZ(pts[i].Z)));
        Array.Sort(keys, pts);

        long step = Math.Max(1, count / maxQueries);
        long queries = (count + step - 1) / step;
        var hist = new long[CloudStats.Edges.Length + 1];
        double globalMin = double.MaxValue;
        object gate = new();
        Parallel.For(0L, queries, () => (h: new long[hist.Length], min: double.MaxValue), (q, _, acc) =>
        {
            long i = q * step;
            var p = pts[i];
            int cx = grid.CellX(p.X), cy = grid.CellY(p.Y), cz = grid.CellZ(p.Z);
            double best = double.MaxValue;
            for (int dz = -1; dz <= 1; dz++)
            for (int dy = -1; dy <= 1; dy++)
            for (int dx = -1; dx <= 1; dx++)
            {
                int nx = cx + dx, ny = cy + dy, nz = cz + dz;
                if ((uint)nx >= (uint)grid.CellsX || (uint)ny >= (uint)grid.CellsY || (uint)nz >= (uint)grid.CellsZ) continue;
                long key = CellGrid.Morton(nx, ny, nz);
                int lo = LowerBound(keys, key);
                for (int j = lo; j < keys.Length && keys[j] == key; j++)
                {
                    if (j == i) continue;
                    double ex = p.X - pts[j].X, ey = p.Y - pts[j].Y, ez = p.Z - pts[j].Z;
                    double d2 = ex * ex + ey * ey + ez * ez;
                    if (d2 < best) best = d2;
                }
            }
            double nn = Math.Sqrt(best);
            int bin = CloudStats.Edges.Length;
            if (nn <= 2 * d)
            {
                bin = 0;
                while (bin < CloudStats.Edges.Length && nn / d >= CloudStats.Edges[bin]) bin++;
            }
            acc.h[bin]++;
            if (nn < acc.min) acc.min = nn;
            return acc;
        }, acc =>
        {
            lock (gate)
            {
                for (int k = 0; k < hist.Length; k++) hist[k] += acc.h[k];
                if (acc.min < globalMin) globalMin = acc.min;
            }
        });

        return new CloudStats
        {
            Count = count, Bounds = bounds, R = (rMin, rMax), G = (gMin, gMax), B = (bMin, bMax),
            NnHistogram = hist, NnMin = globalMin, NnQueries = queries,
        };
    }

    private static int LowerBound(long[] keys, long key)
    {
        int lo = 0, hi = keys.Length;
        while (lo < hi)
        {
            int mid = (lo + hi) >>> 1;
            if (keys[mid] < key) lo = mid + 1; else hi = mid;
        }
        return lo;
    }
}
