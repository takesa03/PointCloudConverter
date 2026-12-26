using System.Runtime.InteropServices;

namespace PointCloudConverter.Core.Processing;

/// <summary>間引きで点を調べる順番。残る点の数と配置が少し変わる</summary>
public enum SubsampleOrder
{
    /// <summary>入力順（ファイル順→ファイル内の記録順）。CloudCompare と同じ</summary>
    Input,
    /// <summary>セルの Morton 順（八分木順）。点がやや多く、より詰まって残る</summary>
    Morton,
}

/// <summary>1 バケットの処理結果。Keys は Morton キー（昇順）で Points と同じ並び</summary>
public sealed class BucketPoints
{
    public required CloudPoint[] Points { get; init; }
    public long[]? Keys { get; set; }
    public int Count => Points.Length;
    /// <summary>隣のバケットからの参照が終わったら、キーのメモリを返す</summary>
    internal void DropKeys() => Keys = null;
}

/// <summary>
/// CloudCompare の -SS SPATIAL と同じ条件の間引き：
/// 「残した点どうしの距離が必ず d 以上」になるよう、点を順に見て、既に残した点から d 未満なら捨てる。
///
/// 処理順は既定で入力順（CloudCompare の resampleCloudSpatially と同じく点の番号順）。
/// 水平方向のバケットを市松模様の 4 色に塗り分け、同じ色のバケットは隣り合わないので並列に処理できる。
/// バケット境界付近の点は、先に処理した色の隣接バケットに残った点とも比較するので、全体で条件が保たれる。
/// </summary>
public static class SpatialSubsampler
{
    /// <summary>1 バケットを間引く。segs はファイル順。results には処理済みの隣のバケットが入っていること</summary>
    internal static BucketPoints Thin(CellGrid grid, int b, List<PointChunkList> segs, double minDistance,
        SubsampleOrder order, BucketPoints?[] results) =>
        minDistance > 0
            ? ProcessBucket(grid, b, segs, minDistance, order, results)
            : new BucketPoints { Points = Concat(segs) };

    /// <summary>市松模様の色番号（0〜3）。番号の小さいバケットから処理する</summary>
    internal static int Color(CellGrid g, int b) => (b % g.BucketsX & 1) | ((b / g.BucketsX & 1) << 1);
    private static CloudPoint[] Concat(List<PointChunkList> segs)
    {
        long n = 0;
        foreach (var c in segs) n += c.Count;
        if (n > Array.MaxLength) throw new InvalidOperationException("1 バケットの点数が多すぎます。バケットを小さくしてください");
        var pts = new CloudPoint[n];
        int o = 0;
        foreach (var c in segs)
        {
            o += c.CopyTo(pts.AsSpan(o));
            c.Release();
        }
        return pts;
    }

    private static BucketPoints ProcessBucket(CellGrid g, int b, List<PointChunkList> segs, double d,
        SubsampleOrder order, BucketPoints?[] results)
    {
        var pts = Concat(segs);
        int n = pts.Length;
        var keys = new long[n];
        for (int i = 0; i < n; i++)
        {
            ref readonly var p = ref pts[i];
            keys[i] = CellGrid.Morton(g.CellX(p.X), g.CellY(p.Y), g.CellZ(p.Z));
        }
        if (order == SubsampleOrder.Morton) Array.Sort(keys, pts);

        int k = g.CellsPerBucket;
        int bx = b % g.BucketsX, by = b / g.BucketsX;
        int myColor = Color(g, b);
        float r2 = (float)(d * d);

        var keptKeys = new long[n];
        var keptPts = new CloudPoint[n];
        var next = new int[n];
        var head = new Dictionary<long, int>(Math.Max(16, n / 8));
        int kept = 0;

        for (int i = 0; i < n; i++)
        {
            var p = pts[i];
            long key = keys[i];

            // 同じセルを先に調べる（ほとんどの点はここで捨てられる）
            if (head.TryGetValue(key, out int h) && AnyCloseLocal(h, p, keptPts, next, r2)) continue;

            int cx = g.CellX(p.X), cy = g.CellY(p.Y), cz = g.CellZ(p.Z);
            bool reject = false;
            for (int dz = -1; dz <= 1 && !reject; dz++)
            {
                int nz = cz + dz;
                if ((uint)nz >= (uint)g.CellsZ) continue;
                for (int dy = -1; dy <= 1 && !reject; dy++)
                {
                    int ny = cy + dy;
                    if ((uint)ny >= (uint)g.CellsY) continue;
                    int nby = ny / k;
                    for (int dx = -1; dx <= 1; dx++)
                    {
                        if (dx == 0 && dy == 0 && dz == 0) continue;
                        int nx = cx + dx;
                        if ((uint)nx >= (uint)g.CellsX) continue;
                        long nk = CellGrid.Morton(nx, ny, nz);
                        int nbx = nx / k;
                        if (nbx == bx && nby == by)
                        {
                            if (head.TryGetValue(nk, out int hh) && AnyCloseLocal(hh, p, keptPts, next, r2)) { reject = true; break; }
                        }
                        else
                        {
                            int nb = nby * g.BucketsX + nbx;
                            if (Color(g, nb) >= myColor) continue; // まだ処理していない（後でその側が比較する）
                            var res = results[nb];
                            if (res != null && AnyCloseSorted(res, nk, p, r2)) { reject = true; break; }
                        }
                    }
                }
            }
            if (reject) continue;

            keptKeys[kept] = key;
            keptPts[kept] = p;
            ref int slot = ref CollectionsMarshal.GetValueRefOrAddDefault(head, key, out bool exists);
            next[kept] = exists ? slot : -1;
            slot = kept;
            kept++;
        }

        Array.Resize(ref keptKeys, kept);
        Array.Resize(ref keptPts, kept);
        // 隣のバケットから二分探索で引けるよう、キー順に並べておく（Morton 順なら既に昇順）
        if (order != SubsampleOrder.Morton) Array.Sort(keptKeys, keptPts);
        return new BucketPoints { Points = keptPts, Keys = keptKeys };
    }

    private static bool AnyCloseLocal(int h, in CloudPoint p, CloudPoint[] kept, int[] next, float r2)
    {
        for (; h >= 0; h = next[h])
            if (Dist2(p, kept[h]) < r2) return true;
        return false;
    }

    private static bool AnyCloseSorted(BucketPoints res, long key, in CloudPoint p, float r2)
    {
        var keys = res.Keys!;
        int lo = 0, hi = keys.Length;
        while (lo < hi)
        {
            int mid = (lo + hi) >>> 1;
            if (keys[mid] < key) lo = mid + 1; else hi = mid;
        }
        var pts = res.Points;
        for (int i = lo; i < keys.Length && keys[i] == key; i++)
            if (Dist2(p, pts[i]) < r2) return true;
        return false;
    }

    private static float Dist2(in CloudPoint a, in CloudPoint b)
    {
        float dx = a.X - b.X, dy = a.Y - b.Y, dz = a.Z - b.Z;
        return dx * dx + dy * dy + dz * dz;
    }
}
