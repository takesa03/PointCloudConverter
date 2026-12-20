using System.Runtime.CompilerServices;

namespace PointCloudConverter.Core.Processing;

/// <summary>
/// 間引き用の格子。一辺 cellSize の立方体セルで空間を区切り、
/// 水平方向に k×k セルをまとめた「バケット」単位で並列処理する。
/// セル番号は 3 軸それぞれ 21bit に収め、Morton 順（八分木と同じ順序）のキーにする。
/// </summary>
public sealed class CellGrid
{
    public const int MaxCellsPerAxis = 1 << 21;

    public double OriginX { get; }
    public double OriginY { get; }
    public double OriginZ { get; }
    public double CellSize { get; }
    /// <summary>1 バケットの一辺に並ぶセル数</summary>
    public int CellsPerBucket { get; }
    public int CellsX { get; }
    public int CellsY { get; }
    public int CellsZ { get; }
    public int BucketsX { get; }
    public int BucketsY { get; }
    public int BucketCount => BucketsX * BucketsY;
    public double BucketSize => CellSize * CellsPerBucket;

    private readonly double _inv;

    /// <param name="bounds">シフト後の座標での全体範囲</param>
    /// <param name="cellSize">セルの一辺（= 間引き距離）</param>
    /// <param name="bucketTarget">バケットの一辺の目安（m）</param>
    public CellGrid(Bounds3d bounds, double cellSize, double bucketTarget)
    {
        if (bounds.IsEmpty) throw new ArgumentException("範囲が空です", nameof(bounds));
        if (cellSize <= 0) throw new ArgumentOutOfRangeException(nameof(cellSize));
        CellSize = cellSize;
        _inv = 1.0 / cellSize;
        // 範囲の外側に少し余裕を持たせる（ヘッダーの範囲は丸められていることがある）
        double margin = cellSize * 2;
        OriginX = bounds.Min.X - margin;
        OriginY = bounds.Min.Y - margin;
        OriginZ = bounds.Min.Z - margin;
        CellsX = CellCount(bounds.Max.X - bounds.Min.X + margin * 2);
        CellsY = CellCount(bounds.Max.Y - bounds.Min.Y + margin * 2);
        CellsZ = CellCount(bounds.Max.Z - bounds.Min.Z + margin * 2);
        CellsPerBucket = Math.Max(1, (int)Math.Round(Math.Max(bucketTarget, cellSize) / cellSize));
        BucketsX = (CellsX + CellsPerBucket - 1) / CellsPerBucket;
        BucketsY = (CellsY + CellsPerBucket - 1) / CellsPerBucket;
    }

    private int CellCount(double extent)
    {
        double c = Math.Ceiling(extent * _inv) + 1;
        if (c > MaxCellsPerAxis)
            throw new InvalidOperationException(
                $"範囲 {extent:0} m に対して間引き距離 {CellSize} m が小さすぎます（1 軸あたり {MaxCellsPerAxis} セルまで）");
        return (int)c;
    }

    // 範囲外の点は端のセルに寄せる。単調な丸めなので「距離 d 以内の 2 点は隣接セル以内」が保たれる
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public int CellX(float x) => Clamp((int)Math.Floor((x - OriginX) * _inv), CellsX);
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public int CellY(float y) => Clamp((int)Math.Floor((y - OriginY) * _inv), CellsY);
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public int CellZ(float z) => Clamp((int)Math.Floor((z - OriginZ) * _inv), CellsZ);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int Clamp(int v, int n) => v < 0 ? 0 : v >= n ? n - 1 : v;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public int BucketOf(in CloudPoint p) =>
        CellY(p.Y) / CellsPerBucket * BucketsX + CellX(p.X) / CellsPerBucket;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static long Morton(int x, int y, int z) =>
        (long)(Spread(x) | (Spread(y) << 1) | (Spread(z) << 2));

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static ulong Spread(int v)
    {
        ulong x = (uint)v & 0x1FFFFF;
        x = (x | (x << 32)) & 0x1F00000000FFFFUL;
        x = (x | (x << 16)) & 0x1F0000FF0000FFUL;
        x = (x | (x << 8)) & 0x100F00F00F00F00FUL;
        x = (x | (x << 4)) & 0x10C30C30C30C30C3UL;
        x = (x | (x << 2)) & 0x1249249249249249UL;
        return x;
    }
}
