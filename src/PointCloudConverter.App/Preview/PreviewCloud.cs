using System.Buffers;
using System.IO;
using System.Numerics;
using System.Runtime.InteropServices;
using PointCloudConverter.Core.IO;

namespace PointCloudConverter.App.Preview;

/// <summary>表示用に読み込んだ .pcb。色は 1 点 4 バイトに詰めて、メモリをファイルの 2/3 に抑える</summary>
public sealed class PreviewCloud
{
    public readonly record struct Block(int Start, int Count, Vector3 Center, float Radius);

    public string Path { get; private init; } = "";
    public int Count { get; private init; }
    /// <summary>Y が上（X = 東、Z = 北）</summary>
    public Vector3[] Positions { get; private init; } = [];
    public uint[] Colors { get; private init; } = []; // 0x00RRGGBB
    public Block[] Blocks { get; private init; } = [];
    public Vector3 Min { get; private init; }
    public Vector3 Max { get; private init; }
    /// <summary>点のおおよその間隔（m）。点の大きさの基準にする</summary>
    public float Spacing { get; private init; }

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
        return new PreviewCloud
        {
            Path = path, Count = n, Positions = pos, Colors = col, Blocks = blocks, Min = min, Max = max,
            Spacing = (float)Math.Max(0.001, Math.Sqrt(area / n)),
        };
    }
}
