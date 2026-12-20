using System.Runtime.CompilerServices;
using PointCloudConverter.Core.Geo;

namespace PointCloudConverter.Imagery;

/// <summary>
/// 読み込んだ地理院タイルの写真を、Web メルカトルの全体画素座標（ズーム z で 256·2^z 画素）で引く。
/// タイルの境目をまたぐ双線形補間にも対応する。
/// </summary>
public sealed class PhotoSource
{
    private const int N = GsiTileStore.TileSize;
    private readonly Dictionary<long, byte[]?> _tiles;
    public int Zone { get; }
    public int Zoom { get; }
    public double WorldPixels { get; }

    public PhotoSource(Dictionary<long, byte[]?> tiles, int zone, int zoom)
    {
        _tiles = tiles;
        Zone = zone;
        Zoom = zoom;
        WorldPixels = N * (double)(1 << zoom);
    }

    /// <summary>平面直角座標 (east, north) → 全体画素座標（厳密な変換）</summary>
    public (double Px, double Py) ToPixel(double east, double north)
    {
        var (lat, lon) = PlaneRectangular.ToLatLon(Zone, east, north);
        double r = lat * Math.PI / 180;
        return ((lon + 180) / 360 * WorldPixels, (1 - Math.Log(Math.Tan(r) + 1 / Math.Cos(r)) / Math.PI) / 2 * WorldPixels);
    }

    /// <summary>
    /// (e0, n0) を基準にした数百 m の範囲で、平面直角座標 → 画素座標を 1 次式で近似する
    /// （数百 m なら誤差は 1 mm 未満）。
    /// </summary>
    public Affine LocalAffine(double e0, double n0, double span = 200)
    {
        var (x0, y0) = ToPixel(e0, n0);
        var (xe, ye) = ToPixel(e0 + span, n0);
        var (xn, yn) = ToPixel(e0, n0 + span);
        return new Affine(e0, n0, x0, y0, (xe - x0) / span, (ye - y0) / span, (xn - x0) / span, (yn - y0) / span);
    }

    public readonly record struct Affine(double E0, double N0, double X0, double Y0, double XdE, double YdE, double XdN, double YdN)
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void Map(double e, double n, out double px, out double py)
        {
            double de = e - E0, dn = n - N0;
            px = X0 + XdE * de + XdN * dn;
            py = Y0 + YdE * de + YdN * dn;
        }
    }

    /// <summary>全体画素座標 (px, py) の色（双線形補間）。写真がなければ false</summary>
    public bool Sample(double px, double py, out byte r, out byte g, out byte b)
    {
        double fx = px - 0.5, fy = py - 0.5; // 画素の中心が整数 + 0.5
        long x0 = (long)Math.Floor(fx), y0 = (long)Math.Floor(fy);
        double ax = fx - x0, ay = fy - y0;
        long tx = x0 >> 8, ty = y0 >> 8;
        // 4 画素とも同じタイルなら速い道
        if (((x0 + 1) >> 8) == tx && ((y0 + 1) >> 8) == ty)
        {
            if (!_tiles.TryGetValue(GsiTileStore.Key((int)tx, (int)ty), out var t) || t == null) { r = g = b = 0; return false; }
            int lx = (int)(x0 & 255), ly = (int)(y0 & 255);
            int i00 = (ly * N + lx) * 4, i10 = i00 + 4, i01 = i00 + N * 4, i11 = i01 + 4;
            Blend(t, i00, t, i10, t, i01, t, i11, ax, ay, out r, out g, out b);
            return true;
        }
        if (!Pixel(x0, y0, out var a00, out int j00) || !Pixel(x0 + 1, y0, out var a10, out int j10) ||
            !Pixel(x0, y0 + 1, out var a01, out int j01) || !Pixel(x0 + 1, y0 + 1, out var a11, out int j11))
        {
            // タイルの外れ（写真のない隣）では最も近い画素
            if (Pixel((long)Math.Floor(px), (long)Math.Floor(py), out var t, out int j))
            { b = t[j]; g = t[j + 1]; r = t[j + 2]; return true; }
            r = g = b = 0;
            return false;
        }
        Blend(a00, j00, a10, j10, a01, j01, a11, j11, ax, ay, out r, out g, out b);
        return true;
    }

    /// <summary>明るさ（0〜255）。写真がなければ NaN</summary>
    public float Luminance(double px, double py) =>
        Sample(px, py, out byte r, out byte g, out byte b) ? 0.299f * r + 0.587f * g + 0.114f * b : float.NaN;

    private bool Pixel(long x, long y, out byte[] tile, out int index)
    {
        if (_tiles.TryGetValue(GsiTileStore.Key((int)(x >> 8), (int)(y >> 8)), out var t) && t != null)
        {
            tile = t;
            index = ((int)(y & 255) * N + (int)(x & 255)) * 4;
            return true;
        }
        tile = null!;
        index = 0;
        return false;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void Blend(byte[] t00, int i00, byte[] t10, int i10, byte[] t01, int i01, byte[] t11, int i11,
        double ax, double ay, out byte r, out byte g, out byte b)
    {
        double w00 = (1 - ax) * (1 - ay), w10 = ax * (1 - ay), w01 = (1 - ax) * ay, w11 = ax * ay;
        // BGR32: B, G, R, X の順
        b = (byte)(t00[i00] * w00 + t10[i10] * w10 + t01[i01] * w01 + t11[i11] * w11 + 0.5);
        g = (byte)(t00[i00 + 1] * w00 + t10[i10 + 1] * w10 + t01[i01 + 1] * w01 + t11[i11 + 1] * w11 + 0.5);
        r = (byte)(t00[i00 + 2] * w00 + t10[i10 + 2] * w10 + t01[i01 + 2] * w01 + t11[i11 + 2] * w11 + 0.5);
    }
}
