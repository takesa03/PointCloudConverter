namespace PointCloudConverter.Core;

public enum ShiftMode
{
    /// <summary>CloudCompare の -GLOBAL_SHIFT AUTO と同じ決め方（最初のファイルの最初の点から決める）</summary>
    Auto,
    /// <summary>指定した値を使う</summary>
    Manual,
    /// <summary>シフトしない（元の座標をそのまま float にする）</summary>
    None,
}

/// <summary>
/// 座標シフト量の決定。CloudCompare は大きな座標（絶対値 1e4 以上）を float で精度よく扱うため、
/// 基準点を 1000 単位で切り捨てた値だけ平行移動する。-DROP_GLOBAL_SHIFT 付きなので出力はシフト後の値になる。
/// 例: 最初の点 (39293.49, -68704.81, 655.93) → シフト (-39000, +68000, 0)
/// </summary>
public static class GlobalShift
{
    public const double MaxAbsCoordinate = 1.0e4;
    public const double Rounding = 1000.0;

    public static Vector3d Suggest(Vector3d reference) =>
        new(Axis(reference.X), Axis(reference.Y), Axis(reference.Z));

    private static double Axis(double v)
    {
        if (Math.Abs(v) < MaxAbsCoordinate) return 0;
        // 0 方向への切り捨て（-68704.81 → +68000、39293.49 → -39000）
        double s = -Math.Truncate(v / Rounding) * Rounding;
        return s == 0 ? 0 : s; // -0 を避ける
    }

    public static Vector3d Parse(string s)
    {
        var p = s.Split(',', StringSplitOptions.TrimEntries);
        if (p.Length != 3) throw new FormatException($"シフト量は x,y,z で指定してください: {s}");
        var inv = System.Globalization.CultureInfo.InvariantCulture;
        return new(double.Parse(p[0], inv), double.Parse(p[1], inv), double.Parse(p[2], inv));
    }
}
