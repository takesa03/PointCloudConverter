using System.Numerics;
using PointCloudConverter.Core.Coloring;
using System.Runtime.CompilerServices;

namespace PointCloudConverter.App.Preview;

/// <summary>注視点のまわりを回るカメラ。Y が上、Yaw 0 で北（+Z）を向く</summary>
public struct OrbitCamera
{
    public Vector3 Target;
    public float Distance, Yaw, Pitch; // Pitch は見下ろす角度（ラジアン）

    public readonly Vector3 Forward => new(MathF.Sin(Yaw) * MathF.Cos(Pitch), -MathF.Sin(Pitch), MathF.Cos(Yaw) * MathF.Cos(Pitch));
    public readonly Vector3 Right => new(MathF.Cos(Yaw), 0, -MathF.Sin(Yaw));
    public readonly Vector3 Up => new(MathF.Sin(Yaw) * MathF.Sin(Pitch), MathF.Cos(Pitch), MathF.Cos(Yaw) * MathF.Sin(Pitch));
    public readonly Vector3 Eye => Target - Forward * Distance;

    private const float TanHalfFov = 0.4663f; // 縦 50 度
    public static float Focal(int height) => height / 2f / TanHalfFov;
}

/// <summary>
/// CPU だけで点群を描く。画素ごとに「奥行き（上位 32 bit）+ 色」を 1 つの値にし、
/// 小さい方を残すことで、ロックなしで並列に前後関係を処理する。
/// </summary>
public sealed class PointRenderer
{
    private const long Empty = long.MaxValue;
    private const int MaxPointPixels = 24;
    private const uint Background = 0xFF1E2228;
    /// <summary>高さの色分け。低い方から等間隔</summary>
    public static readonly (byte R, byte G, byte B)[] HeightStops =
        [(48, 60, 160), (40, 150, 200), (70, 180, 90), (230, 210, 80), (220, 110, 50), (250, 245, 240)];
    private static readonly uint[] HeightColors = BuildHeightColors();

    private long[] _z = [];
    public int[] Pixels { get; private set; } = [];
    public int Width { get; private set; }
    public int Height { get; private set; }

    /// <param name="heights">高さで色分けする範囲。外れた点は両端の色にする。null なら点の色で描く</param>
    /// <param name="hideOutside">heights の範囲から外れた点を描かない</param>
    /// <param name="maxPoints">見えている点がこれより多いときは間引いて描く（ブロックの中はシャッフル済みなので、先頭だけでよい）</param>
    /// <param name="fromOriginal">保存されている色ではなく、元の色に tone をかけて描く（tone が null なら元の色のまま）</param>
    /// <param name="spot">このまとまりのほかは暗く描く（どの場所を選んだかを示すため）</param>
    /// <returns>全点を描いたら 1、間引いたらその割合。中断したら -1</returns>
    public double Render(IReadOnlyList<PreviewCloud> clouds, in OrbitCamera cam, int width, int height, float pointSize, (float Min, float Max)? heights, bool hideOutside,
        long maxPoints, CancellationToken cancel, bool fromOriginal = false, ToneTransform? tone = null,
        (ToneModel Model, int Region)? spot = null)
    {
        if (_z.Length != width * height) { _z = new long[width * height]; Pixels = new int[width * height]; }
        Width = width; Height = height;
        var z = _z;
        Array.Fill(z, Empty);

        Vector3 eye = cam.Eye, f = cam.Forward, r = cam.Right, u = cam.Up;
        float focal = OrbitCamera.Focal(height), near = cam.Distance * 0.002f;
        float hx = width / 2f, hy = height / 2f;
        // 画面の左右・上下の面からブロックの球がはみ出しているかを調べる係数
        float nx = MathF.Sqrt(focal * focal + hx * hx), ny = MathF.Sqrt(focal * focal + hy * hy);

        bool byHeight = heights != null, hide = byHeight && hideOutside;
        var (h0, h1) = heights ?? (0, 1);
        float hs = 255f / Math.Max(0.001f, h1 - h0);

        var visible = new List<(PreviewCloud Cloud, PreviewCloud.Block Block)>();
        long total = 0;
        foreach (var c in clouds)
        foreach (var b in c.Blocks)
        {
            if (hide && (b.Center.Y + b.Radius < h0 || b.Center.Y - b.Radius > h1)) continue;
            var d = b.Center - eye;
            float bz = Vector3.Dot(d, f);
            if (bz + b.Radius < near) continue;
            if (MathF.Abs(Vector3.Dot(d, r)) * focal - bz * hx > b.Radius * nx) continue;
            if (MathF.Abs(Vector3.Dot(d, u)) * focal - bz * hy > b.Radius * ny) continue;
            visible.Add((c, b));
            total += b.Count;
        }
        double ratio = total > maxPoints ? (double)maxPoints / total : 1;

        const int slice = 1 << 16;
        var work = new List<(PreviewCloud Cloud, int Start, int Count)>();
        foreach (var (c, b) in visible)
        {
            int count = ratio >= 1 ? b.Count : Math.Max(1, (int)(b.Count * ratio));
            for (int s = 0; s < count; s += slice) work.Add((c, b.Start + s, Math.Min(slice, count - s)));
        }

        // 間引いた分だけ点を大きくして、隙間が増えないようにする
        float size = pointSize / (float)Math.Sqrt(ratio) * focal;
        Parallel.For(0, work.Count, (k, state) =>
        {
            if (cancel.IsCancellationRequested) { state.Stop(); return; }
            var (c, start, count) = work[k];
            var pos = c.Positions.AsSpan(start, count);
            var col = (fromOriginal ? c.Original : c.Colors).AsSpan(start, count);
            for (int i = 0; i < pos.Length; i++)
            {
                if (hide && (pos[i].Y < h0 || pos[i].Y > h1)) continue;
                var d = pos[i] - eye;
                float pz = Vector3.Dot(d, f);
                if (pz < near) continue;
                float inv = 1 / pz;
                float px = hx + Vector3.Dot(d, r) * focal * inv, py = hy - Vector3.Dot(d, u) * focal * inv;
                if (!(px > -MaxPointPixels && py > -MaxPointPixels && px < width + MaxPointPixels && py < height + MaxPointPixels)) continue;
                uint color = byHeight ? HeightColors[(int)Math.Clamp((pos[i].Y - h0) * hs, 0f, 255f)]
                    : tone != null ? tone.Apply(pos[i].X, pos[i].Z, col[i]) : col[i];
                if (spot is { } sp && sp.Model.RegionAt(pos[i].X, pos[i].Z) != sp.Region) color = color >> 2 & 0x3F3F3F;
                long v = (long)BitConverter.SingleToUInt32Bits(pz) << 32 | color;
                int s = Math.Clamp((int)(size * inv + 0.5f), 1, MaxPointPixels);
                if (s == 1)
                {
                    int x = (int)px, y = (int)py;
                    if (px >= 0 && py >= 0 && x < width && y < height) Put(ref z[y * width + x], v);
                    continue;
                }
                int x0 = (int)MathF.Floor(px - (s - 1) * 0.5f), y0 = (int)MathF.Floor(py - (s - 1) * 0.5f);
                int x1 = Math.Min(width, x0 + s), y1 = Math.Min(height, y0 + s);
                x0 = Math.Max(0, x0); y0 = Math.Max(0, y0);
                for (int y = y0; y < y1; y++)
                    for (int x = x0; x < x1; x++) Put(ref z[y * width + x], v);
            }
        });
        if (cancel.IsCancellationRequested) return -1;

        var pixels = Pixels;
        Parallel.For(0, height, y =>
        {
            for (int i = y * width, e = i + width; i < e; i++)
                pixels[i] = z[i] == Empty ? unchecked((int)Background) : unchecked((int)(0xFF000000 | (uint)z[i]));
        });
        return ratio;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void Put(ref long cell, long v)
    {
        long cur = Volatile.Read(ref cell);
        while (v < cur)
        {
            long seen = Interlocked.CompareExchange(ref cell, v, cur);
            if (seen == cur) return;
            cur = seen;
        }
    }

    /// <summary>直前に描いた画面で、その画素の近くに見えている点の奥行き。なければ null</summary>
    public float? DepthAt(int x, int y)
    {
        long best = Empty;
        for (int j = Math.Max(0, y - 4); j <= Math.Min(Height - 1, y + 4); j++)
            for (int i = Math.Max(0, x - 4); i <= Math.Min(Width - 1, x + 4); i++)
                best = Math.Min(best, _z[j * Width + i]);
        return best == Empty ? null : BitConverter.UInt32BitsToSingle((uint)(best >> 32));
    }

    private static uint[] BuildHeightColors()
    {
        var stops = HeightStops;
        var t = new uint[256];
        for (int i = 0; i < 256; i++)
        {
            float p = i / 255f * (stops.Length - 1);
            int k = Math.Min((int)p, stops.Length - 2);
            float w = p - k;
            uint Mix(int a, int b) => (uint)(a + (b - a) * w);
            t[i] = Mix(stops[k].R, stops[k + 1].R) << 16 | Mix(stops[k].G, stops[k + 1].G) << 8 | Mix(stops[k].B, stops[k + 1].B);
        }
        return t;
    }
}
