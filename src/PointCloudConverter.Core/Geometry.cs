using System.Globalization;
using System.Runtime.InteropServices;

namespace PointCloudConverter.Core;

/// <summary>倍精度の3次元ベクトル（座標シフト量や元座標の範囲に使う）</summary>
public readonly record struct Vector3d(double X, double Y, double Z)
{
    public static readonly Vector3d Zero = new(0, 0, 0);
    public static Vector3d operator +(Vector3d a, Vector3d b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    public override string ToString() =>
        string.Create(CultureInfo.InvariantCulture, $"({X:0.###}, {Y:0.###}, {Z:0.###})");
}

/// <summary>軸に平行な直方体の範囲</summary>
public struct Bounds3d
{
    public Vector3d Min;
    public Vector3d Max;

    public static Bounds3d Empty => new()
    {
        Min = new(double.MaxValue, double.MaxValue, double.MaxValue),
        Max = new(double.MinValue, double.MinValue, double.MinValue),
    };

    public readonly bool IsEmpty => Min.X > Max.X;

    public Bounds3d(Vector3d min, Vector3d max) { Min = min; Max = max; }

    public void Encapsulate(double x, double y, double z)
    {
        Min = new(Math.Min(Min.X, x), Math.Min(Min.Y, y), Math.Min(Min.Z, z));
        Max = new(Math.Max(Max.X, x), Math.Max(Max.Y, y), Math.Max(Max.Z, z));
    }

    public void Encapsulate(Bounds3d b)
    {
        if (b.IsEmpty) return;
        Encapsulate(b.Min.X, b.Min.Y, b.Min.Z);
        Encapsulate(b.Max.X, b.Max.Y, b.Max.Z);
    }

    public readonly Bounds3d Offset(Vector3d d) => new(Min + d, Max + d);

    public override readonly string ToString() => IsEmpty ? "(empty)" : $"{Min} - {Max}";
}

/// <summary>水平方向（XY）の矩形。切り抜き範囲の指定に使う（元の座標系）</summary>
public readonly record struct Rect2d(double MinX, double MinY, double MaxX, double MaxY)
{
    public bool Contains(double x, double y) => x >= MinX && x <= MaxX && y >= MinY && y <= MaxY;

    public static Rect2d Parse(string s)
    {
        var p = s.Split(',', StringSplitOptions.TrimEntries);
        if (p.Length != 4) throw new FormatException($"矩形は minX,minY,maxX,maxY で指定してください: {s}");
        var v = p.Select(t => double.Parse(t, CultureInfo.InvariantCulture)).ToArray();
        return new Rect2d(Math.Min(v[0], v[2]), Math.Min(v[1], v[3]), Math.Max(v[0], v[2]), Math.Max(v[1], v[3]));
    }
}

/// <summary>
/// 出力する1点。座標はシフト後の単精度（CloudCompare と同じく float で保持する）、色は 8bit。
/// 16 バイトに収まるようにしている。
/// </summary>
[StructLayout(LayoutKind.Sequential, Pack = 4)]
public struct CloudPoint
{
    public float X, Y, Z;
    public byte R, G, B, A;

    public CloudPoint(float x, float y, float z, byte r, byte g, byte b)
    {
        X = x; Y = y; Z = z; R = r; G = g; B = b; A = 255;
    }
}
