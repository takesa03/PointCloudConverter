using System.Numerics;
using System.Runtime.InteropServices;
using System.Text.Json;
using PointCloudConverter.Core.IO;

namespace PointCloudConverter.Core.Coloring;

/// <summary>
/// 元の点の色と、色の調整の設定を入れておく .color ファイル（1 点 3 バイト。点の順番は .pcb と同じ）。
/// 並び: "PCC1"、version、点数、予備（各 4 バイト）、元の色・調整後の色・ひとつ前の色の照合値（各 8 バイト）、RGB × 点数、設定の JSON の長さと本体。
/// </summary>
public static class ColorFile
{
    public const string Extension = ".color";
    private const uint Magic = 0x31434350; // "PCC1"
    private const int Version = 1, HeaderBytes = 40;

    /// <summary>元の色と、いま反映されている設定</summary>
    public sealed record State(uint[] Original, ToneModel? Model, ToneSettings Settings);

    private sealed class Footer
    {
        public ToneModel? Model { get; set; }
        public ToneSettings? Settings { get; set; }
    }

    /// <summary>a.pcb → a.color、補った点（.wall・.water）は a.wall → a.wall.color</summary>
    public static string PathOf(string cloudPath) =>
        Path.GetExtension(cloudPath).ToLowerInvariant() is PcbWriter.WallExtension or PcbWriter.WaterExtension
            ? cloudPath + Extension : Path.ChangeExtension(cloudPath, Extension);

    /// <summary>
    /// 元の色を読む。.color がなければ null。
    /// 中の色が今の点群のものでなければ（変換し直したなど）InvalidDataException。
    /// </summary>
    public static State? Load(string cloudPath, uint[] current)
    {
        string path = PathOf(cloudPath);
        if (!File.Exists(path)) return null;
        using var fs = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.Read, 1 << 20);
        using var r = new BinaryReader(fs);
        if (fs.Length < HeaderBytes + 4 || r.ReadUInt32() != Magic || r.ReadInt32() != Version)
            throw new InvalidDataException($"{Path.GetFileName(path)} は元の色のファイルではないか、対応していない版です");
        int n = r.ReadInt32();
        r.ReadInt32();
        ulong original = r.ReadUInt64(), applied = r.ReadUInt64(), previous = r.ReadUInt64(), now = Hash(current);
        if (n != current.Length || (now != original && now != applied && now != previous))
            throw new InvalidDataException($"{Path.GetFileName(path)} は、今の点群とは別の色のものです（変換し直したなど）");
        if (fs.Length < HeaderBytes + 3L * n + 4) throw new InvalidDataException($"{Path.GetFileName(path)} が途中で切れています");
        var colors = new uint[n];
        var buf = new byte[3 << 20];
        for (int s = 0; s < n; s += 1 << 20)
        {
            int len = Math.Min(1 << 20, n - s);
            fs.ReadExactly(buf, 0, 3 * len);
            for (int i = 0; i < len; i++) colors[s + i] = (uint)buf[3 * i] << 16 | (uint)buf[3 * i + 1] << 8 | buf[3 * i + 2];
        }
        if (Hash(colors) != original) throw new InvalidDataException($"{Path.GetFileName(path)} が壊れています");
        Footer? f = null;
        try
        {
            int len = r.ReadInt32();
            if (len > 0 && len <= fs.Length - fs.Position) f = JsonSerializer.Deserialize<Footer>(r.ReadBytes(len));
        }
        catch (JsonException) { } // 元の色は無事なので、設定だけ初めからにする
        var model = f?.Model is { } m && m.IsValid() ? m : null;
        var settings = (f?.Settings ?? new()).Clamped(model?.Regions ?? 0);
        // 今の色が調整後のものでなければ、設定はまだ反映されていない
        return new State(colors, model, now == applied ? settings : new());
    }

    /// <summary>元の色を .color に残してから、点群ファイルの色を adjusted に置き換える。位置は変えない</summary>
    public static void Save(string cloudPath, uint[] original, uint[] current, uint[] adjusted, ToneModel? model, ToneSettings settings,
        Action<double>? progress, CancellationToken cancel)
    {
        string path = PathOf(cloudPath), tmpColor = path + ".tmp", tmpCloud = cloudPath + ".tmp";
        try
        {
            // 点群を先に一時ファイルへ書く。容量不足などで失敗しても、どちらのファイルも元のまま
            WriteCloud(cloudPath, tmpCloud, adjusted, progress, cancel);
            using (var fs = new FileStream(tmpColor, FileMode.Create, FileAccess.Write, FileShare.None, 1 << 20))
            using (var w = new BinaryWriter(fs))
            {
                w.Write(Magic); w.Write(Version); w.Write(original.Length); w.Write(0);
                w.Write(Hash(original)); w.Write(Hash(adjusted)); w.Write(Hash(current));
                var buf = new byte[3 << 20];
                for (int s = 0; s < original.Length; s += 1 << 20)
                {
                    cancel.ThrowIfCancellationRequested();
                    int len = Math.Min(1 << 20, original.Length - s);
                    for (int i = 0; i < len; i++)
                    {
                        uint c = original[s + i];
                        buf[3 * i] = (byte)(c >> 16); buf[3 * i + 1] = (byte)(c >> 8); buf[3 * i + 2] = (byte)c;
                    }
                    fs.Write(buf, 0, 3 * len);
                }
                var json = JsonSerializer.SerializeToUtf8Bytes(new Footer { Model = model, Settings = settings });
                w.Write(json.Length);
                w.Write(json);
                w.Flush();
                fs.Flush(flushToDisk: true);
            }
            // 元の色を先に確定する。この直後に止まっても、「ひとつ前の色」の照合値で対応が分かる
            File.Move(tmpColor, path, overwrite: true);
            File.Move(tmpCloud, cloudPath, overwrite: true);
        }
        finally
        {
            File.Delete(tmpColor);
            File.Delete(tmpCloud);
        }
    }

    private static void WriteCloud(string source, string dest, uint[] colors, Action<double>? progress, CancellationToken cancel)
    {
        using var src = new FileStream(source, FileMode.Open, FileAccess.Read, FileShare.Read, 1 << 20);
        using var r = new BinaryReader(src);
        if (r.ReadUInt32() != PcbWriter.Magic || r.ReadInt32() != PcbWriter.Version || r.ReadInt32() != colors.Length)
            throw new InvalidDataException("表示している間に、点群のファイルが変わりました。開き直してください");
        r.ReadSingle();
        long head = 20 + 32L * r.ReadInt32() + 12L * colors.Length;
        if (src.Length != head + 12L * colors.Length) throw new InvalidDataException("点群のファイルの大きさが点数と合いません");
        using var dst = new FileStream(dest, FileMode.Create, FileAccess.Write, FileShare.None, 1 << 20);
        src.Position = 0;
        var buf = new byte[12 << 20];
        for (long left = head; left > 0;)
        {
            cancel.ThrowIfCancellationRequested();
            int len = (int)Math.Min(buf.Length, left);
            src.ReadExactly(buf, 0, len);
            dst.Write(buf, 0, len);
            left -= len;
            progress?.Invoke(0.5 * (head - left) / head);
        }
        var f = new float[3 << 20];
        for (int s = 0; s < colors.Length; s += 1 << 20)
        {
            cancel.ThrowIfCancellationRequested();
            int len = Math.Min(1 << 20, colors.Length - s);
            for (int i = 0; i < len; i++)
            {
                uint c = colors[s + i];
                f[3 * i] = (byte)(c >> 16); f[3 * i + 1] = (byte)(c >> 8); f[3 * i + 2] = (byte)c;
            }
            dst.Write(MemoryMarshal.AsBytes(f.AsSpan(0, 3 * len)));
            progress?.Invoke(0.5 + 0.5 * (s + len) / colors.Length);
        }
    }

    /// <summary>ファイルに同じ調整をかける（.wall 用）。前に調整していれば、残してある元の色から計算し直す</summary>
    public static void Apply(string cloudPath, ToneModel? model, ToneSettings settings, CancellationToken cancel)
    {
        var d = PcbReader.Read(cloudPath);
        var positions = MemoryMarshal.Cast<float, Vector3>(d.Positions).ToArray();
        var current = Pack(d.Colors);
        uint[] original;
        try { original = Load(cloudPath, current)?.Original ?? current; }
        catch (InvalidDataException) { original = current; }
        var transform = new ToneTransform(model, settings);
        if (transform.IsIdentity && !File.Exists(PathOf(cloudPath))) return;
        var adjusted = new uint[original.Length];
        transform.Apply(positions, original, adjusted, cancel);
        Save(cloudPath, original, current, adjusted, model, settings, null, cancel);
    }

    public static uint[] Pack(float[] rgb)
    {
        var c = new uint[rgb.Length / 3];
        for (int i = 0; i < c.Length; i++) c[i] = (uint)(byte)rgb[3 * i] << 16 | (uint)(byte)rgb[3 * i + 1] << 8 | (byte)rgb[3 * i + 2];
        return c;
    }

    private static ulong Hash(uint[] c)
    {
        const int part = 1 << 20;
        var h = new ulong[(c.Length + part - 1) / part];
        Parallel.For(0, h.Length, p =>
        {
            ulong v = 14695981039346656037;
            for (int i = p * part, e = Math.Min(c.Length, i + part); i < e; i++) v = (v ^ (c[i] & 0xFFFFFF)) * 1099511628211;
            h[p] = v;
        });
        ulong all = (ulong)c.Length;
        foreach (ulong v in h) all = (all ^ v) * 1099511628211 + 1;
        return all;
    }
}
