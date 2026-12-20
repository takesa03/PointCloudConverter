using System.Buffers.Binary;

namespace PointCloudConverter.Core.Las;

/// <summary>
/// LAS の点レコードをまとめて読み、整数座標のまま渡す。
/// 座標の変換（scale/offset/シフト）は呼び出し側で行う。
/// </summary>
public static class LasReader
{
    /// <summary>
    /// 点レコードを chunkPoints 件ずつ読み、onChunk(レコード列, 件数) を呼ぶ。
    /// 戻り値は実際に読めた点数（ファイルが途中で切れていればヘッダーの点数より少ない）。
    /// </summary>
    public static ulong ReadChunks(LasHeader header, int chunkPoints,
        Action<ReadOnlySpan<byte>, int> onChunk, Action<long>? onBytes = null,
        CancellationToken cancel = default)
    {
        int recLen = header.PointRecordLength;
        var buffer = new byte[(long)recLen * chunkPoints];
        using var fs = new FileStream(header.Path, FileMode.Open, FileAccess.Read, FileShare.Read,
            bufferSize: 1, FileOptions.SequentialScan);
        fs.Seek(header.OffsetToPointData, SeekOrigin.Begin);

        ulong remaining = header.PointCount, total = 0;
        while (remaining > 0)
        {
            cancel.ThrowIfCancellationRequested();
            int want = (int)Math.Min((ulong)chunkPoints, remaining);
            int bytes = fs.ReadAtLeast(buffer.AsSpan(0, want * recLen), want * recLen, throwOnEndOfStream: false);
            int got = bytes / recLen;
            if (got == 0) break;
            onChunk(buffer.AsSpan(0, got * recLen), got);
            onBytes?.Invoke((long)got * recLen);
            total += (ulong)got;
            remaining -= (ulong)got;
            if (got < want) break;
        }
        return total;
    }

    /// <summary>最初の1点の座標（元の座標系）。点がなければ null</summary>
    public static Vector3d? ReadFirstPoint(LasHeader header)
    {
        if (header.PointCount == 0) return null;
        using var fs = new FileStream(header.Path, FileMode.Open, FileAccess.Read, FileShare.Read);
        fs.Seek(header.OffsetToPointData, SeekOrigin.Begin);
        Span<byte> b = stackalloc byte[12];
        if (fs.ReadAtLeast(b, 12, throwOnEndOfStream: false) < 12) return null;
        return Decode(header, b);
    }

    /// <summary>
    /// 先頭から最大 samplePoints 点を調べ、RGB が 16bit スケール（255 を超える値がある）かを返す。
    /// 色を持たない形式なら false。
    /// </summary>
    public static bool DetectColor16(LasHeader header, int samplePoints = 100_000)
    {
        int rgb = header.RgbOffset;
        if (rgb < 0) return false;
        bool over = false;
        ulong n = Math.Min(header.PointCount, (ulong)samplePoints);
        var limited = new LasHeader
        {
            Path = header.Path, VersionMajor = header.VersionMajor, VersionMinor = header.VersionMinor,
            HeaderSize = header.HeaderSize, OffsetToPointData = header.OffsetToPointData,
            PointFormat = header.PointFormat, PointRecordLength = header.PointRecordLength,
            PointCount = n, Scale = header.Scale, Offset = header.Offset, Bounds = header.Bounds,
        };
        int recLen = header.PointRecordLength;
        ReadChunks(limited, 65536, (span, count) =>
        {
            for (int i = 0; i < count && !over; i++)
            {
                var r = span.Slice(i * recLen + rgb, 6);
                if (BinaryPrimitives.ReadUInt16LittleEndian(r) > 255 ||
                    BinaryPrimitives.ReadUInt16LittleEndian(r[2..]) > 255 ||
                    BinaryPrimitives.ReadUInt16LittleEndian(r[4..]) > 255) over = true;
            }
        });
        return over;
    }

    public static Vector3d Decode(LasHeader h, ReadOnlySpan<byte> record) => new(
        BinaryPrimitives.ReadInt32LittleEndian(record) * h.Scale.X + h.Offset.X,
        BinaryPrimitives.ReadInt32LittleEndian(record[4..]) * h.Scale.Y + h.Offset.Y,
        BinaryPrimitives.ReadInt32LittleEndian(record[8..]) * h.Scale.Z + h.Offset.Z);
}
