using System.Buffers.Binary;
using System.Globalization;
using PointCloudConverter.Core.Processing;

namespace PointCloudConverter.Core.IO;

/// <summary>
/// 点群ビューア PointCloudViewerVR（旧 FSW_PointCloudVR）の点群バイナリ形式 .pcb（version 1）を書き出す。
/// 仕様: D:\Original\Claude\PointCloudViewerVR\docs\pcb_format.md
///
///   ヘッダ  : uint32 "PCB1" / int32 version=1 / int32 点数 N / float cellSize / int32 ブロック数 B
///   ブロック: int32 start, int32 count, float center xyz, float size xyz（32 バイト × B）
///   本体    : positions float3 × N（Y-up = (x, z, y)） / colors float3 × N（0〜255）
///
/// 点は水平 cellSize の格子（原点は全点の最小 X・最小 Z）で分け、同じブロックの点を連続させ、
/// ブロックの中はランダムに並べる（ビューアは先頭 n 点だけ描いて遠景を間引くため）。
/// 位置は ASC と同じ小数桁数で丸めた値にする（同じ変換の .txt を読んだときと同じ点になる）。
/// </summary>
public static class PcbWriter
{
    public const uint Magic = 0x31424350; // "PCB1"
    public const int Version = 1;
    /// <summary>補った壁の点のファイルの拡張子（中身は .pcb と同じ形式）</summary>
    public const string WallExtension = ".wall";
    /// <summary>補った水面の点のファイル。中身は .pcb と同じ形式</summary>
    public const string WaterExtension = ".water";
    public const float DefaultCellSize = 100f;
    // ヘッダは 5 項目 × 4 バイト = 20 バイト（ビューアの PcbFile.Save と同じ。仕様書の「24 + 32·B + 24·N」の 24 は誤り）
    private const int HeaderBytes = 20, BlockBytes = 32, Chunk = 1 << 20;

    public sealed record Summary(int Points, int Blocks, float CellSize);

    /// <summary>
    /// buckets の点の座標は、小数 precision 桁に丸めた値に置き換わる（.txt の書き出しは丸めても結果が変わらない）。
    /// </summary>
    public static Summary Write(string path, IReadOnlyList<BucketPoints?> buckets, int precision, float cellSize,
        int maxParallelism, Action<long, long>? progress, CancellationToken cancel)
    {
        if (precision is < 0 or > 12) throw new ArgumentOutOfRangeException(nameof(precision));
        if (!(cellSize > 0)) throw new ArgumentOutOfRangeException(nameof(cellSize));
        var list = buckets.Where(b => b != null && b.Count > 0).Select(b => b!.Points).ToArray();
        long total = list.Sum(b => (long)b.Length);
        if (total > int.MaxValue / 3) throw new InvalidOperationException($"点が多すぎます（{total:N0} 点）。.pcb の点数は int32 で表します");
        int n = (int)total;
        var po = new ParallelOptions { MaxDegreeOfParallelism = maxParallelism, CancellationToken = cancel };

        // 点の通し番号 → (バケット, バケット内の番号)
        var starts = new int[list.Length + 1];
        for (int i = 0; i < list.Length; i++) starts[i + 1] = starts[i] + list[i].Length;

        // 1. 座標を ASC と同じ桁で丸め、水平範囲を求める（LAS の X・Y = Y-up の x・z）
        string fmt = "F" + precision.ToString(CultureInfo.InvariantCulture);
        float minX = float.MaxValue, minY = float.MaxValue, maxX = float.MinValue, maxY = float.MinValue;
        object gate = new();
        Parallel.ForEach(list, po, () => (float.MaxValue, float.MaxValue, float.MinValue, float.MinValue), (pts, _, mm) =>
        {
            Span<char> s = stackalloc char[48];
            foreach (ref var p in pts.AsSpan())
            {
                p.X = Round(p.X, fmt, s); p.Y = Round(p.Y, fmt, s); p.Z = Round(p.Z, fmt, s);
                mm = (Math.Min(mm.Item1, p.X), Math.Min(mm.Item2, p.Y), Math.Max(mm.Item3, p.X), Math.Max(mm.Item4, p.Y));
            }
            return mm;
        }, mm =>
        {
            lock (gate)
            {
                minX = Math.Min(minX, mm.Item1); minY = Math.Min(minY, mm.Item2);
                maxX = Math.Max(maxX, mm.Item3); maxY = Math.Max(maxY, mm.Item4);
            }
        });

        // 2. セル分け（ビューアの PointBlocks.Build と同じ式。float で計算する）
        int nx = 1, ny = 1;
        if (n > 0)
        {
            nx = Math.Max(1, (int)MathF.Ceiling((maxX - minX) / cellSize + 1e-3f));
            ny = Math.Max(1, (int)MathF.Ceiling((maxY - minY) / cellSize + 1e-3f));
        }
        if ((long)nx * ny > 50_000_000) throw new InvalidOperationException("範囲が広すぎてブロックに分けられません");
        int cells = nx * ny;
        int CellOf(in CloudPoint p) =>
            Math.Min(ny - 1, (int)((p.Y - minY) / cellSize)) * nx + Math.Min(nx - 1, (int)((p.X - minX) / cellSize));

        var counts = new int[cells];
        Parallel.ForEach(list, po, () => new int[cells], (pts, _, local) =>
        {
            foreach (ref readonly var p in pts.AsSpan()) local[CellOf(p)]++;
            return local;
        }, local => { lock (counts) for (int c = 0; c < cells; c++) counts[c] += local[c]; });

        var cellStart = new int[cells];
        for (int c = 0, s = 0; c < cells; c++) { cellStart[c] = s; s += counts[c]; }

        // 3. 計数ソートで通し番号を並べ、セルの中をシャッフル
        var order = new int[n];
        var cursor = (int[])cellStart.Clone();
        for (int b = 0; b < list.Length; b++)
        {
            var pts = list[b];
            int g = starts[b];
            for (int i = 0; i < pts.Length; i++) order[cursor[CellOf(pts[i])]++] = g + i;
        }
        cursor = null!;

        var nonEmpty = Enumerable.Range(0, cells).Where(c => counts[c] > 0).ToArray();
        var table = new (float MinX, float MinY, float MinZ, float MaxX, float MaxY, float MaxZ)[nonEmpty.Length];
        Parallel.For(0, nonEmpty.Length, po, k =>
        {
            int c = nonEmpty[k], s = cellStart[c], cnt = counts[c];
            var rng = new Random(unchecked(12345 + c * 7919));
            var seg = order.AsSpan(s, cnt);
            for (int i = cnt - 1; i > 0; i--)
            {
                int j = rng.Next(i + 1);
                (seg[i], seg[j]) = (seg[j], seg[i]);
            }
            // 範囲（Y-up: x = X, y = Z, z = Y）
            float x0 = float.MaxValue, y0 = float.MaxValue, z0 = float.MaxValue;
            float x1 = float.MinValue, y1 = float.MinValue, z1 = float.MinValue;
            foreach (int g in seg)
            {
                ref readonly var p = ref Resolve(list, starts, g);
                x0 = Math.Min(x0, p.X); x1 = Math.Max(x1, p.X);
                y0 = Math.Min(y0, p.Z); y1 = Math.Max(y1, p.Z);
                z0 = Math.Min(z0, p.Y); z1 = Math.Max(z1, p.Y);
            }
            table[k] = (x0, y0, z0, x1, y1, z1);
        });

        // 4. 書き出し（.part に書いてから置き換える）
        var dir = Path.GetDirectoryName(Path.GetFullPath(path));
        if (!string.IsNullOrEmpty(dir)) Directory.CreateDirectory(dir);
        string tmp = path + ".part";
        try
        {
            using (var fs = new FileStream(tmp, FileMode.Create, FileAccess.Write, FileShare.None, 1 << 20))
            {
                var head = new byte[HeaderBytes + BlockBytes * nonEmpty.Length];
                var h = head.AsSpan();
                BinaryPrimitives.WriteUInt32LittleEndian(h, Magic);
                BinaryPrimitives.WriteInt32LittleEndian(h[4..], Version);
                BinaryPrimitives.WriteInt32LittleEndian(h[8..], n);
                BinaryPrimitives.WriteSingleLittleEndian(h[12..], cellSize);
                BinaryPrimitives.WriteInt32LittleEndian(h[16..], nonEmpty.Length);
                int o = HeaderBytes;
                for (int k = 0; k < nonEmpty.Length; k++)
                {
                    int c = nonEmpty[k];
                    var t = table[k];
                    // Unity の Bounds.SetMinMax と同じ計算（extents = (max-min)/2、center = min + extents、size = extents*2）
                    float ex = (t.MaxX - t.MinX) * 0.5f, ey = (t.MaxY - t.MinY) * 0.5f, ez = (t.MaxZ - t.MinZ) * 0.5f;
                    var b = h[o..];
                    BinaryPrimitives.WriteInt32LittleEndian(b, cellStart[c]);
                    BinaryPrimitives.WriteInt32LittleEndian(b[4..], counts[c]);
                    BinaryPrimitives.WriteSingleLittleEndian(b[8..], t.MinX + ex);
                    BinaryPrimitives.WriteSingleLittleEndian(b[12..], t.MinY + ey);
                    BinaryPrimitives.WriteSingleLittleEndian(b[16..], t.MinZ + ez);
                    BinaryPrimitives.WriteSingleLittleEndian(b[20..], ex * 2);
                    BinaryPrimitives.WriteSingleLittleEndian(b[24..], ey * 2);
                    BinaryPrimitives.WriteSingleLittleEndian(b[28..], ez * 2);
                    o += BlockBytes;
                }
                fs.Write(head);

                var buf = new byte[Chunk * 12];
                long done = 0;
                for (int pass = 0; pass < 2; pass++)
                {
                    for (int s = 0; s < n; s += Chunk)
                    {
                        int len = Math.Min(Chunk, n - s);
                        bool colors = pass == 1;
                        Parallel.For(0, (len + 65535) / 65536, po, part =>
                        {
                            var span = buf.AsSpan();
                            int a = part * 65536, e = Math.Min(len, a + 65536);
                            for (int i = a; i < e; i++)
                            {
                                ref readonly var p = ref Resolve(list, starts, order[s + i]);
                                var d = span.Slice(i * 12, 12);
                                if (colors)
                                {
                                    BinaryPrimitives.WriteSingleLittleEndian(d, p.R);
                                    BinaryPrimitives.WriteSingleLittleEndian(d[4..], p.G);
                                    BinaryPrimitives.WriteSingleLittleEndian(d[8..], p.B);
                                }
                                else
                                {
                                    BinaryPrimitives.WriteSingleLittleEndian(d, p.X);
                                    BinaryPrimitives.WriteSingleLittleEndian(d[4..], p.Z);
                                    BinaryPrimitives.WriteSingleLittleEndian(d[8..], p.Y);
                                }
                            }
                        });
                        fs.Write(buf, 0, len * 12);
                        done += len;
                        progress?.Invoke(done, 2L * n);
                    }
                }
            }
            File.Move(tmp, path, overwrite: true);
        }
        catch
        {
            try { File.Delete(tmp); } catch (IOException) { }
            throw;
        }
        return new Summary(n, nonEmpty.Length, cellSize);
    }

    private static ref readonly CloudPoint Resolve(CloudPoint[][] list, int[] starts, int g)
    {
        int lo = 0, hi = list.Length - 1;
        while (lo < hi)
        {
            int mid = (lo + hi + 1) >> 1;
            if (starts[mid] <= g) lo = mid; else hi = mid - 1;
        }
        return ref list[lo][g - starts[lo]];
    }

    /// <summary>ASC と同じ文字列にしてから float に戻す（ビューアが .txt を読んだときと同じ値）</summary>
    private static float Round(float v, string fmt, Span<char> s)
    {
        ((double)v).TryFormat(s, out int w, fmt, CultureInfo.InvariantCulture);
        return float.Parse(s[..w], NumberStyles.Float, CultureInfo.InvariantCulture);
    }
}
