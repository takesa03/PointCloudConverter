using System.Numerics;
using System.Text.Json.Serialization;

namespace PointCloudConverter.Core.Coloring;

/// <summary>写真の継ぎ目 1 本。始点から終点を向いて、右側の色 - 左側の色（対数）を等間隔に持つ</summary>
public sealed class Seam
{
    public float X0 { get; set; }
    public float Z0 { get; set; }
    public float X1 { get; set; }
    public float Z1 { get; set; }
    /// <summary>始点から終点まで等間隔の位置 × RGB</summary>
    public float[] Steps { get; set; } = [];

    [JsonIgnore] public float Length => MathF.Sqrt((X1 - X0) * (X1 - X0) + (Z1 - Z0) * (Z1 - Z0));

    /// <summary>a から b へ動く間にこの線をまたぐなら、色の段差（b 側 - a 側）を step に足す</summary>
    public void AddCrossing(float ax, float az, float bx, float bz, ref Vector3 step)
    {
        float dx = X1 - X0, dz = Z1 - Z0;
        float sa = (ax - X0) * dz - (az - Z0) * dx, sb = (bx - X0) * dz - (bz - Z0) * dx; // 正なら右側
        if (sa > 0 == sb > 0) return;
        float t = sa / (sa - sb);
        float v = ((ax + t * (bx - ax) - X0) * dx + (az + t * (bz - az) - Z0) * dz) / (dx * dx + dz * dz);
        if (v < 0 || v > 1) return;
        int n = Steps.Length / 3 - 1;
        float f = v * n;
        int i = Math.Min((int)f, n - 1);
        var s = Vector3.Lerp(new(Steps.AsSpan(3 * i, 3)), new(Steps.AsSpan(3 * i + 3, 3)), f - i);
        if (sb > 0) step += s; else step -= s;
    }
}

/// <summary>
/// 写真の継ぎ目の段差を打ち消す補正。継ぎ目では段差の分だけ急に変わり、それ以外ではなめらかに変わる補正量を、粗い格子で持つ。
/// 点の補正量は、まわりの格子点の値に、そこから点までにまたぐ継ぎ目の段差を加えて求める（格子が粗くても継ぎ目はぼけない）。
/// </summary>
public sealed class SeamModel
{
    private const float FieldCell = 4;
    /// <summary>補正が及ぶ距離の目安（m）。継ぎ目から離れるほど元の色に戻す</summary>
    private const float Reach = 150;
    private const float Unit = 1 / 20000f;

    public float Cell { get; set; }
    public float X0 { get; set; }
    public float Z0 { get; set; }
    public int W { get; set; }
    public int H { get; set; }
    public Seam[] Seams { get; set; } = [];
    /// <summary>格子点 × RGB の補正量（対数、1/20000 単位の short）</summary>
    public byte[] Field { get; set; } = [];

    private Vector3[]? _field;
    private Dictionary<int, Seam[]>? _near; // 継ぎ目に近い格子の番号 → 継ぎ目

    public bool IsValid() =>
        Cell > 0 && W > 1 && H > 1 && (long)W * H <= 100_000_000 && Field.Length == 6L * W * H
        && Seams.All(s => s.Steps.Length >= 6 && s.Steps.Length % 3 == 0 && s.Length > 0 && s.Steps.All(float.IsFinite)
                          && float.IsFinite(s.X0 + s.Z0 + s.X1 + s.Z1));

    /// <summary>保存されている形から、計算に使う形を用意する</summary>
    public void Prepare()
    {
        if (_field != null && _near != null) return;
        var f = new Vector3[W * H];
        for (int i = 0; i < f.Length; i++)
            f[i] = new Vector3(BitConverter.ToInt16(Field, 6 * i), BitConverter.ToInt16(Field, 6 * i + 2), BitConverter.ToInt16(Field, 6 * i + 4)) * Unit;
        _near = Index();
        _field = f;
    }

    private Dictionary<int, Seam[]> Index()
    {
        var near = new Dictionary<int, HashSet<Seam>>();
        foreach (var s in Seams)
        {
            int n = (int)(s.Length / (Cell / 2)) + 1;
            for (int k = 0; k <= n; k++)
            {
                int cx = (int)MathF.Floor((s.X0 + (s.X1 - s.X0) * k / n - X0) / Cell), cz = (int)MathF.Floor((s.Z0 + (s.Z1 - s.Z0) * k / n - Z0) / Cell);
                for (int j = Math.Max(0, cz - 1); j <= Math.Min(H - 1, cz + 1); j++)
                    for (int i = Math.Max(0, cx - 1); i <= Math.Min(W - 1, cx + 1); i++)
                    {
                        if (!near.TryGetValue(j * W + i, out var set)) near[j * W + i] = set = [];
                        set.Add(s);
                    }
            }
        }
        return near.ToDictionary(p => p.Key, p => p.Value.ToArray());
    }

    /// <summary>その場所の補正量（対数）</summary>
    public Vector3 At(float x, float z)
    {
        float u = Math.Clamp((x - X0) / Cell, 0, W - 1.001f), v = Math.Clamp((z - Z0) / Cell, 0, H - 1.001f);
        int i = (int)u, j = (int)v, k = j * W + i;
        var f = _field!;
        Vector3 a = f[k], b = f[k + 1], c = f[k + W], d = f[k + W + 1];
        if (_near!.TryGetValue(k, out var seams))
        {
            float xa = X0 + i * Cell, za = Z0 + j * Cell, xb = xa + Cell, zb = za + Cell;
            Vector3 sa = default, sb = default, sc = default, sd = default;
            foreach (var s in seams)
            {
                s.AddCrossing(xa, za, x, z, ref sa);
                s.AddCrossing(xb, za, x, z, ref sb);
                s.AddCrossing(xa, zb, x, z, ref sc);
                s.AddCrossing(xb, zb, x, z, ref sd);
            }
            a -= sa; b -= sb; c -= sc; d -= sd;
        }
        return Vector3.Lerp(Vector3.Lerp(a, b, u - i), Vector3.Lerp(c, d, u - i), v - j);
    }

    /// <summary>「継ぎ目では段差を打ち消し、それ以外では変化させない」に最も近い補正量を求める</summary>
    public static SeamModel Create(Seam[] seams, float x0, float z0, float x1, float z1, CancellationToken cancel)
    {
        float cell = Math.Max(FieldCell, MathF.Sqrt((x1 - x0) * (z1 - z0) / 4_000_000));
        var m = new SeamModel { Cell = cell, X0 = x0 - cell / 2, Z0 = z0 - cell / 2, W = (int)((x1 - x0) / cell) + 3, H = (int)((z1 - z0) / cell) + 3, Seams = seams };
        int w = m.W, h = m.H;
        m._near = m.Index();
        // 隣の格子点（右・上）へ動くときに、補正量が変わるべき量
        var right = new Dictionary<int, Vector3>();
        var up = new Dictionary<int, Vector3>();
        foreach (var (k, list) in m._near)
        {
            float x = m.X0 + k % w * cell, z = m.Z0 + k / w * cell;
            Vector3 r = default, u = default;
            foreach (var s in list) { s.AddCrossing(x, z, x + cell, z, ref r); s.AddCrossing(x, z, x, z + cell, ref u); }
            if (r != default) right[k] = -r;
            if (u != default) up[k] = -u;
        }
        var source = new Vector3[w * h];
        foreach (var (k, t) in right) if (k % w + 1 < w) { source[k] -= t; source[k + 1] += t; }
        foreach (var (k, t) in up) if (k / w + 1 < h) { source[k] -= t; source[k + w] += t; }
        var g = new Vector3[w * h];
        float keep = cell / Reach * (cell / Reach);
        const float over = 1.9f;
        for (int it = 0; it < 300; it++)
            for (int color = 0; color < 2; color++)
                Parallel.For(0, h, new ParallelOptions { CancellationToken = cancel }, j =>
                {
                    for (int i = (j + color) & 1; i < w; i += 2)
                    {
                        int k = j * w + i, n = 0;
                        var sum = source[k];
                        if (i > 0) { sum += g[k - 1]; n++; }
                        if (i + 1 < w) { sum += g[k + 1]; n++; }
                        if (j > 0) { sum += g[k - w]; n++; }
                        if (j + 1 < h) { sum += g[k + w]; n++; }
                        g[k] += over * (sum / (n + keep) - g[k]);
                    }
                });
        m._field = g;
        m.Field = new byte[6 * g.Length];
        for (int k = 0; k < g.Length; k++)
            for (int c = 0; c < 3; c++)
                BitConverter.TryWriteBytes(m.Field.AsSpan(6 * k + 2 * c), (short)Math.Clamp(MathF.Round(g[k][c] / Unit), short.MinValue, short.MaxValue));
        return m;
    }
}
