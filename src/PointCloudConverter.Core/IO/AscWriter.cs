using System.Globalization;
using PointCloudConverter.Core.Processing;

namespace PointCloudConverter.Core.IO;

/// <summary>
/// CloudCompare の -C_EXPORT_FMT ASC -PREC n と同じ形式で書き出す。
/// 1 行 1 点で "x y z r g b"、座標は小数 n 桁固定、色は 0〜255 の整数、区切りは空白、改行は LF。
/// </summary>
public static class AscWriter
{
    public static long Write(string path, IReadOnlyList<BucketPoints?> buckets, int precision,
        int maxParallelism, Action<long, long>? progress, CancellationToken cancel)
    {
        if (precision is < 0 or > 12) throw new ArgumentOutOfRangeException(nameof(precision));
        string fmt = "F" + precision.ToString(CultureInfo.InvariantCulture);

        var list = buckets.Where(b => b != null && b.Count > 0).Select(b => b!).ToList();
        long total = list.Sum(b => (long)b.Count), written = 0;

        var dir = Path.GetDirectoryName(Path.GetFullPath(path));
        if (!string.IsNullOrEmpty(dir)) Directory.CreateDirectory(dir);
        string tmp = path + ".part";
        try
        {
            using (var fs = new FileStream(tmp, FileMode.Create, FileAccess.Write, FileShare.None, 1 << 20))
            {
                // 数十バケットずつ並列に文字列化し、順番どおりに書く
                int window = Math.Max(4, maxParallelism * 2);
                var po = new ParallelOptions { MaxDegreeOfParallelism = maxParallelism, CancellationToken = cancel };
                for (int start = 0; start < list.Count; start += window)
                {
                    int count = Math.Min(window, list.Count - start);
                    var parts = new (byte[] buf, int len)[count];
                    Parallel.For(0, count, po, i => parts[i] = Format(list[start + i].Points, fmt));
                    foreach (var (buf, len) in parts) fs.Write(buf, 0, len);
                    written += Enumerable.Range(start, count).Sum(i => (long)list[i].Count);
                    progress?.Invoke(written, total);
                }
            }
            File.Move(tmp, path, overwrite: true);
        }
        catch
        {
            // 中断・失敗時に書きかけのファイルを残さない（既存の出力は上書きしない）
            try { File.Delete(tmp); } catch (IOException) { }
            throw;
        }
        return written;
    }

    private static (byte[], int) Format(CloudPoint[] pts, string fmt)
    {
        var inv = CultureInfo.InvariantCulture;
        int perPoint = 3 * (fmt.Length + 12) + 16;
        var buf = new byte[Math.Max(4096, pts.Length * perPoint)];
        int o = 0;
        foreach (ref readonly var p in pts.AsSpan())
        {
            if (buf.Length - o < 512) Array.Resize(ref buf, buf.Length + buf.Length / 2);
            var s = buf.AsSpan(o);
            int w, n = 0;
            // float を double にしてから丸める（CloudCompare も double 経由で書く）
            ((double)p.X).TryFormat(s, out w, fmt, inv); n += w; s[n++] = (byte)' ';
            ((double)p.Y).TryFormat(s[n..], out w, fmt, inv); n += w; s[n++] = (byte)' ';
            ((double)p.Z).TryFormat(s[n..], out w, fmt, inv); n += w; s[n++] = (byte)' ';
            p.R.TryFormat(s[n..], out w, default, inv); n += w; s[n++] = (byte)' ';
            p.G.TryFormat(s[n..], out w, default, inv); n += w; s[n++] = (byte)' ';
            p.B.TryFormat(s[n..], out w, default, inv); n += w; s[n++] = (byte)'\n';
            o += n;
        }
        return (buf, o);
    }
}
