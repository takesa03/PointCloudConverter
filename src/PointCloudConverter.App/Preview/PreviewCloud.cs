using System.Buffers;
using System.IO;
using System.Numerics;
using System.Runtime.InteropServices;
using PointCloudConverter.Core;
using PointCloudConverter.Core.Coloring;
using PointCloudConverter.Core.IO;
using PointCloudConverter.Core.Processing;
using PointCloudConverter.Imagery;

namespace PointCloudConverter.App.Preview;

/// <summary>表示用に読み込んだ .pcb。色は 1 点 4 バイトに詰めて、メモリをファイルの 2/3 に抑える</summary>
public sealed class PreviewCloud
{
    public readonly record struct Block(int Start, int Count, Vector3 Center, float Radius);

    public string Path { get; private init; } = "";
    public int Count { get; private init; }
    /// <summary>Y が上（X = 東、Z = 北）</summary>
    public Vector3[] Positions { get; private init; } = [];
    /// <summary>ファイルに書かれている色。0x00RRGGBB</summary>
    public uint[] Colors { get; private set; } = [];
    /// <summary>調整する前の、元の色。調整していなければ Colors と同じもの</summary>
    public uint[] Original { get; private set; } = [];
    /// <summary>色の調整の状態。Settings は、いま Colors に反映されているもの</summary>
    public ToneModel? ToneModel { get; private set; }
    public ToneSettings ToneSettings { get; private set; } = new();
    /// <summary>元の色のファイル（.color）を使えなかった理由</summary>
    public string? ColorFileError { get; private set; }
    public Block[] Blocks { get; private init; } = [];
    public float CellSize { get; private init; }
    public Vector3 Min { get; private init; }
    public Vector3 Max { get; private init; }
    /// <summary>点のおおよその間隔（m）。点の大きさの基準にする</summary>
    public float Spacing { get; private init; }

    /// <summary>一緒に表示する、補った水面の点のファイル</summary>
    public static string WaterPathOf(string path) => System.IO.Path.ChangeExtension(path, PcbWriter.WaterExtension);
    /// <summary>一緒に表示する、補った壁の点のファイル</summary>
    public static string WallPathOf(string path) => System.IO.Path.ChangeExtension(path, PcbWriter.WallExtension);

    /// <summary>この点群から建物の壁の点を補い、path に書く。壁が見つからなければ書かない（前からあるファイルもそのまま）</summary>
    public WallCompleter.Result WriteWalls(string path, Action<double>? progress, CancellationToken cancel)
    {
        var r = WallCompleter.Run(Buckets(cancel), Environment.ProcessorCount, progress, cancel);
        if (r.Points > 0) SaveExtra(path, r.Buckets, cancel);
        return r;
    }

    /// <summary>この点群の抜けた水面を補い、path に書く。水域が見つからなければ書かない（前からあるファイルもそのまま）</summary>
    /// <returns>結果と、写真の色を使えた割合。Place は写真の場所を何から求めたか（分からなければ null）</returns>
    public (WaterCompleter.Result Water, double Photo, string? Place, string Problem) WriteWater(string path, Action<string>? status, CancellationToken cancel)
    {
        var buckets = Buckets(cancel);
        var r = WaterCompleter.Run(buckets, Environment.ProcessorCount, p => status?.Invoke($"水面を計算中… {p * 100:0}%"), cancel);
        if (r.Points == 0) return (r, 0, null, "");
        status?.Invoke("場所を確認中…");
        var geo = GeoReference.Find(Path, buckets, cancel);
        string problem = geo == null ? "点群の場所が分かりませんでした" : "";
        double photo = 0;
        void Report(string stage, double f, string? text) { if (text == null) status?.Invoke($"{stage}… {f * 100:0}%"); }
        try { photo = WaterPainter.Paint(r, buckets, geo?.Colorizer(), geo?.Shift ?? Vector3d.Zero, Report, cancel); }
        catch (InvalidOperationException ex) when (geo != null)
        {
            problem = ex.Message;
            WaterPainter.Paint(r, buckets, null, geo.Shift, Report, cancel);
        }
        status?.Invoke("保存中…");
        SaveExtra(path, r.Buckets, cancel);
        return (r, photo, geo?.Source, problem);
    }

    /// <summary>補完の処理で使う形にした点群。色は元の色（色の調整は、補った点にあとで同じものをかける）</summary>
    private CloudPoint[][] Buckets(CancellationToken cancel)
    {
        // 表示用は Y が上、処理は Z が上
        var buckets = new CloudPoint[Blocks.Length][];
        Parallel.For(0, buckets.Length, new ParallelOptions { CancellationToken = cancel }, i =>
        {
            var b = Blocks[i];
            var pts = buckets[i] = new CloudPoint[b.Count];
            for (int k = 0; k < pts.Length; k++)
            {
                var p = Positions[b.Start + k];
                uint c = Original[b.Start + k];
                pts[k] = new CloudPoint(p.X, p.Z, p.Y, (byte)(c >> 16), (byte)(c >> 8), (byte)c);
            }
        });
        return buckets;
    }

    private void SaveExtra(string path, List<BucketPoints> points, CancellationToken cancel)
    {
        // 途中で閉じられても、書きかけのファイルを残さない
        string tmp = path + ".tmp";
        try
        {
            PcbWriter.Write(tmp, points, 2, CellSize, Environment.ProcessorCount, null, cancel);
            File.Move(tmp, path, overwrite: true);
        }
        finally { File.Delete(tmp); }
        ColorFile.Apply(path, ToneModel, ToneSettings, cancel);
    }

    /// <summary>元の色に調整をかけて、ファイルを書き換える。元の色は .color に残す</summary>
    public void SaveTone(ToneModel? model, ToneSettings settings, Action<double>? progress)
    {
        var adjusted = new uint[Count];
        new ToneTransform(model, settings).Apply(Positions, Original, adjusted, CancellationToken.None);
        ColorFile.Save(Path, Original, Colors, adjusted, model, settings, progress, CancellationToken.None);
        (Colors, ToneModel, ToneSettings, ColorFileError) = (adjusted, model, settings, null);
    }

    public static PreviewCloud Load(string path, IProgress<double>? progress, CancellationToken cancel)
    {
        using var fs = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.Read, 1 << 20);
        using var r = new BinaryReader(fs);
        if (fs.Length < 20 || r.ReadUInt32() != PcbWriter.Magic) throw new InvalidDataException("点群ビューア用の .pcb ファイルではありません");
        int version = r.ReadInt32();
        if (version != PcbWriter.Version) throw new InvalidDataException($".pcb の version {version} には対応していません");
        int n = r.ReadInt32();
        float cell = r.ReadSingle();
        int nb = r.ReadInt32();
        if (n <= 0 || nb <= 0 || fs.Length != 20 + 32L * nb + 24L * n)
            throw new InvalidDataException("ファイルの大きさが点数と合いません（書きかけか、壊れています）");

        var blocks = new Block[nb];
        Vector3 min = new(float.MaxValue), max = new(float.MinValue);
        for (int i = 0; i < nb; i++)
        {
            int start = r.ReadInt32(), count = r.ReadInt32();
            var c = new Vector3(r.ReadSingle(), r.ReadSingle(), r.ReadSingle());
            var half = new Vector3(r.ReadSingle(), r.ReadSingle(), r.ReadSingle()) / 2;
            if (start < 0 || count < 0 || (long)start + count > n) throw new InvalidDataException("ブロックの表が壊れています");
            blocks[i] = new Block(start, count, c, half.Length());
            min = Vector3.Min(min, c - half);
            max = Vector3.Max(max, c + half);
        }

        var pos = new Vector3[n];
        const int chunk = 1 << 20; // 点
        for (int s = 0; s < n; s += chunk)
        {
            cancel.ThrowIfCancellationRequested();
            fs.ReadExactly(MemoryMarshal.AsBytes(pos.AsSpan(s, Math.Min(chunk, n - s))));
            progress?.Report(0.5 * s / n);
        }
        var col = new uint[n];
        var buf = ArrayPool<float>.Shared.Rent(chunk * 3);
        try
        {
            for (int s = 0; s < n; s += chunk)
            {
                cancel.ThrowIfCancellationRequested();
                int len = Math.Min(chunk, n - s);
                fs.ReadExactly(MemoryMarshal.AsBytes(buf.AsSpan(0, len * 3)));
                for (int i = 0; i < len; i++)
                    col[s + i] = (uint)(byte)buf[3 * i] << 16 | (uint)(byte)buf[3 * i + 1] << 8 | (byte)buf[3 * i + 2];
                progress?.Report(0.5 + 0.5 * s / n);
            }
        }
        finally { ArrayPool<float>.Shared.Return(buf); }

        // 点のあるブロックの面積から見積もる。1 ブロックだけなら実際の範囲を使う
        double area = Math.Min((double)nb * cell * cell, Math.Max(1e-4, (double)(max.X - min.X) * (max.Z - min.Z)));
        ColorFile.State? tone = null;
        string? toneError = null;
        try { tone = ColorFile.Load(path, col); }
        catch (Exception ex) when (ex is IOException or InvalidDataException or UnauthorizedAccessException) { toneError = ex.Message; }
        return new PreviewCloud
        {
            Original = tone?.Original ?? col, ToneModel = tone?.Model, ToneSettings = tone?.Settings ?? new(), ColorFileError = toneError,
            Path = path, Count = n, Positions = pos, Colors = col, Blocks = blocks, CellSize = cell, Min = min, Max = max,
            Spacing = (float)Math.Max(0.001, Math.Sqrt(area / n)),
        };
    }
}
