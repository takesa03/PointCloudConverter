using System.Buffers.Binary;
using System.Text;

namespace PointCloudConverter.Core.Las;

/// <summary>LAS ファイルのヘッダー（1.0〜1.4）。必要な項目だけを読む。</summary>
public sealed class LasHeader
{
    public required string Path { get; init; }
    public byte VersionMajor { get; init; }
    public byte VersionMinor { get; init; }
    public string SystemIdentifier { get; init; } = "";
    public string GeneratingSoftware { get; init; } = "";
    public ushort HeaderSize { get; init; }
    public uint OffsetToPointData { get; init; }
    public uint NumberOfVlrs { get; init; }
    /// <summary>点データ形式（0〜10）。圧縮フラグのビットは除いた値</summary>
    public byte PointFormat { get; init; }
    public bool IsCompressed { get; init; }
    public ushort PointRecordLength { get; init; }
    public ulong PointCount { get; init; }
    public Vector3d Scale { get; init; }
    public Vector3d Offset { get; init; }
    /// <summary>ヘッダーに記録された範囲（元の座標系）</summary>
    public Bounds3d Bounds { get; init; }

    public string Version => $"{VersionMajor}.{VersionMinor}";

    /// <summary>点レコード内の RGB の位置。色を持たない形式なら -1</summary>
    public int RgbOffset => PointFormat switch
    {
        2 => 20,
        3 or 5 => 28,
        7 or 8 or 10 => 30,
        _ => -1,
    };

    public bool HasColor => RgbOffset >= 0;

    /// <summary>点レコードの最小長（形式ごとの規定値）</summary>
    public static int MinimumRecordLength(byte format) => format switch
    {
        0 => 20, 1 => 28, 2 => 26, 3 => 34, 4 => 57, 5 => 63,
        6 => 30, 7 => 36, 8 => 38, 9 => 59, 10 => 67,
        _ => -1,
    };

    public static LasHeader Read(string path)
    {
        using var fs = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.Read);
        return Read(fs, path);
    }

    public static LasHeader Read(Stream stream, string path)
    {
        var b = new byte[375];
        int n = stream.ReadAtLeast(b, 227, throwOnEndOfStream: false);
        if (n < 227) throw new InvalidDataException($"LAS ヘッダーが短すぎます: {path}");
        if (b[0] != 'L' || b[1] != 'A' || b[2] != 'S' || b[3] != 'F')
            throw new InvalidDataException($"LAS ファイルではありません（LASF シグネチャがない）: {path}");

        var s = b.AsSpan();
        byte major = b[24], minor = b[25];
        ushort headerSize = BinaryPrimitives.ReadUInt16LittleEndian(s[94..]);
        byte rawFormat = b[104];
        ulong count = BinaryPrimitives.ReadUInt32LittleEndian(s[107..]);
        // 1.4 では 64bit の点数が別にある（旧フィールドは 0 のことがある）
        if (major == 1 && minor >= 4 && headerSize >= 375 && n >= 375)
        {
            ulong count64 = BinaryPrimitives.ReadUInt64LittleEndian(s[247..]);
            if (count64 != 0) count = count64;
        }

        double D(int o) => BinaryPrimitives.ReadDoubleLittleEndian(b.AsSpan(o));
        var h = new LasHeader
        {
            Path = path,
            VersionMajor = major,
            VersionMinor = minor,
            SystemIdentifier = Ascii(s.Slice(26, 32)),
            GeneratingSoftware = Ascii(s.Slice(58, 32)),
            HeaderSize = headerSize,
            OffsetToPointData = BinaryPrimitives.ReadUInt32LittleEndian(s[96..]),
            NumberOfVlrs = BinaryPrimitives.ReadUInt32LittleEndian(s[100..]),
            PointFormat = (byte)(rawFormat & 0x3F),
            IsCompressed = (rawFormat & 0xC0) != 0,
            PointRecordLength = BinaryPrimitives.ReadUInt16LittleEndian(s[105..]),
            PointCount = count,
            Scale = new(D(131), D(139), D(147)),
            Offset = new(D(155), D(163), D(171)),
            Bounds = new Bounds3d(new(D(187), D(203), D(219)), new(D(179), D(195), D(211))),
        };
        h.Validate();
        return h;
    }

    private void Validate()
    {
        if (IsCompressed) throw new NotSupportedException($"圧縮された LAZ には未対応です: {Path}");
        int min = MinimumRecordLength(PointFormat);
        if (min < 0) throw new NotSupportedException($"未対応の点データ形式 {PointFormat}: {Path}");
        if (PointRecordLength < min)
            throw new InvalidDataException($"点レコード長 {PointRecordLength} が形式 {PointFormat} の規定 {min} より短い: {Path}");
        if (Scale.X == 0 || Scale.Y == 0 || Scale.Z == 0)
            throw new InvalidDataException($"スケール係数が 0 です: {Path}");
    }

    private static string Ascii(ReadOnlySpan<byte> s)
    {
        int end = s.IndexOf((byte)0);
        if (end >= 0) s = s[..end];
        return Encoding.ASCII.GetString(s).Trim();
    }
}
