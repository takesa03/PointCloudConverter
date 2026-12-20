using System.Buffers.Text;

namespace PointCloudConverter.Core.IO;

/// <summary>"x y z r g b" 形式のテキストを読む（出力の検証用）。6 列未満の行は読み飛ばす</summary>
public static class AscReader
{
    public static long ReadChunks(string path, Action<ReadOnlySpan<CloudPoint>> onChunk, CancellationToken cancel = default)
    {
        using var fs = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.Read, 1, FileOptions.SequentialScan);
        var buf = new byte[1 << 22];
        var pts = new CloudPoint[1 << 16];
        int np = 0, carry = 0;
        long count = 0;
        Span<double> v = stackalloc double[6];
        while (true)
        {
            cancel.ThrowIfCancellationRequested();
            int read = fs.Read(buf, carry, buf.Length - carry);
            int len = carry + read;
            bool eof = read == 0;
            var data = buf.AsSpan(0, len);
            int pos = 0;
            while (true)
            {
                int nl = data[pos..].IndexOf((byte)'\n');
                ReadOnlySpan<byte> line;
                if (nl >= 0) { line = data.Slice(pos, nl); pos += nl + 1; }
                else if (eof && pos < len) { line = data[pos..]; pos = len; }
                else break;
                if (ParseLine(line, v))
                {
                    pts[np++] = new CloudPoint((float)v[0], (float)v[1], (float)v[2],
                        ClampByte(v[3]), ClampByte(v[4]), ClampByte(v[5]));
                    if (np == pts.Length) { onChunk(pts); count += np; np = 0; }
                }
            }
            if (eof) break;
            carry = len - pos;
            data[pos..].CopyTo(buf);
            if (carry == buf.Length) throw new InvalidDataException("行が長すぎます");
        }
        if (np > 0) { onChunk(pts.AsSpan(0, np)); count += np; }
        return count;
    }

    private static byte ClampByte(double v) => (byte)Math.Clamp(Math.Round(v), 0, 255);

    private static bool ParseLine(ReadOnlySpan<byte> line, Span<double> v)
    {
        int i = 0;
        for (int c = 0; c < 6; c++)
        {
            while (i < line.Length && (line[i] == ' ' || line[i] == '\t' || line[i] == '\r' || line[i] == ',')) i++;
            if (i >= line.Length) return false;
            if (!Utf8Parser.TryParse(line[i..], out v[c], out int used)) return false;
            i += used;
        }
        return true;
    }
}
