using System.Text.RegularExpressions;

namespace PointCloudConverter.Core.Geo;

/// <summary>
/// 平面直角座標系（JGD2011、GRS80、縮尺係数 0.9999）と緯度経度の変換。
/// 国土地理院の計算式（河瀬 2011、Krüger の級数を n の 6 次まで）による。
///
/// 注意: 平面直角座標の X は北向き、Y は東向き。LAS では X が東（= 平面直角の Y）、Y が北（= 平面直角の X）。
/// このクラスの引数は LAS と同じ (east, north) の順にしている。
/// </summary>
public static class PlaneRectangular
{
    private const double A = 6378137.0;
    private const double F = 1 / 298.257222101;
    private const double M0 = 0.9999;
    private static readonly double N = F / (2 - F);

    /// <summary>1〜19 系の原点（緯度, 経度）[度]</summary>
    private static readonly (double Lat, double Lon)[] Origins =
    {
        (0, 0),
        (33, 129.5), (33, 131), (36, 132 + 10 / 60.0), (33, 133.5), (36, 134 + 20 / 60.0),
        (36, 136), (36, 137 + 10 / 60.0), (36, 138.5), (36, 139 + 50 / 60.0), (40, 140 + 50 / 60.0),
        (44, 140.25), (44, 142.25), (44, 144.25), (26, 142), (26, 127.5),
        (26, 124), (26, 131), (20, 136), (26, 154),
    };

    private static readonly double[] Alpha, Beta, Delta, Acoef;
    private static readonly double ABar;

    static PlaneRectangular()
    {
        double n = N, n2 = n * n, n3 = n2 * n, n4 = n3 * n, n5 = n4 * n, n6 = n5 * n;
        Acoef = new[]
        {
            1 + n2 / 4 + n4 / 64,
            -1.5 * (n - n3 / 8 - n5 / 64),
            15.0 / 16 * (n2 - n4 / 4),
            -35.0 / 48 * (n3 - 5.0 / 16 * n5),
            315.0 / 512 * n4,
            -693.0 / 1280 * n5,
        };
        Alpha = new[]
        {
            0,
            n / 2 - 2.0 / 3 * n2 + 5.0 / 16 * n3 + 41.0 / 180 * n4 - 127.0 / 288 * n5,
            13.0 / 48 * n2 - 3.0 / 5 * n3 + 557.0 / 1440 * n4 + 281.0 / 630 * n5,
            61.0 / 240 * n3 - 103.0 / 140 * n4 + 15061.0 / 26880 * n5,
            49561.0 / 161280 * n4 - 179.0 / 168 * n5,
            34729.0 / 80640 * n5,
        };
        Beta = new[]
        {
            0,
            n / 2 - 2.0 / 3 * n2 + 37.0 / 96 * n3 - 1.0 / 360 * n4 - 81.0 / 512 * n5,
            1.0 / 48 * n2 + 1.0 / 15 * n3 - 437.0 / 1440 * n4 + 46.0 / 105 * n5,
            17.0 / 480 * n3 - 37.0 / 840 * n4 - 209.0 / 4480 * n5,
            4397.0 / 161280 * n4 - 11.0 / 504 * n5,
            4583.0 / 161280 * n5,
        };
        Delta = new[]
        {
            0,
            2 * n - 2.0 / 3 * n2 - 2 * n3 + 116.0 / 45 * n4 + 26.0 / 45 * n5 - 2854.0 / 675 * n6,
            7.0 / 3 * n2 - 8.0 / 5 * n3 - 227.0 / 45 * n4 + 2704.0 / 315 * n5 + 2323.0 / 945 * n6,
            56.0 / 15 * n3 - 136.0 / 35 * n4 - 1262.0 / 105 * n5 + 73814.0 / 2835 * n6,
            4279.0 / 630 * n4 - 332.0 / 35 * n5 - 399572.0 / 14175 * n6,
            4174.0 / 315 * n5 - 144838.0 / 6237 * n6,
            601676.0 / 22275 * n6,
        };
        ABar = M0 * A / (1 + n) * Acoef[0];
    }

    public static bool IsValidZone(int zone) => zone is >= 1 and <= 19;

    /// <summary>原点の緯度に対応する子午線弧長（縮尺係数込み）</summary>
    private static double MeridianArc(double phi)
    {
        double s = Acoef[0] * phi;
        for (int j = 1; j <= 5; j++) s += Acoef[j] * Math.Sin(2 * j * phi);
        return M0 * A / (1 + N) * s;
    }

    /// <summary>平面直角座標 (east, north) [m] → 緯度・経度 [度]</summary>
    public static (double Lat, double Lon) ToLatLon(int zone, double east, double north)
    {
        if (!IsValidZone(zone)) throw new ArgumentOutOfRangeException(nameof(zone), "系番号は 1〜19");
        var (lat0, lon0) = Origins[zone];
        double phi0 = lat0 * Math.PI / 180;
        double xi = (north + MeridianArc(phi0)) / ABar;
        double eta = east / ABar;

        double xi2 = xi, eta2 = eta;
        for (int j = 1; j <= 5; j++)
        {
            xi2 -= Beta[j] * Math.Sin(2 * j * xi) * Math.Cosh(2 * j * eta);
            eta2 -= Beta[j] * Math.Cos(2 * j * xi) * Math.Sinh(2 * j * eta);
        }
        double chi = Math.Asin(Math.Sin(xi2) / Math.Cosh(eta2));
        double phi = chi;
        for (int j = 1; j <= 6; j++) phi += Delta[j] * Math.Sin(2 * j * chi);
        double lambda = Math.Atan2(Math.Sinh(eta2), Math.Cos(xi2));
        return (phi * 180 / Math.PI, lon0 + lambda * 180 / Math.PI);
    }

    /// <summary>緯度・経度 [度] → 平面直角座標 (east, north) [m]（検算用）</summary>
    public static (double East, double North) FromLatLon(int zone, double lat, double lon)
    {
        if (!IsValidZone(zone)) throw new ArgumentOutOfRangeException(nameof(zone), "系番号は 1〜19");
        var (lat0, lon0) = Origins[zone];
        double phi = lat * Math.PI / 180, dl = (lon - lon0) * Math.PI / 180;
        double e2n = 2 * Math.Sqrt(N) / (1 + N);
        double t = Math.Sinh(Atanh(Math.Sin(phi)) - e2n * Atanh(e2n * Math.Sin(phi)));
        double tb = Math.Sqrt(1 + t * t);
        double xi = Math.Atan2(t, Math.Cos(dl));
        double eta = Atanh(Math.Sin(dl) / tb);
        double x = xi, y = eta;
        for (int j = 1; j <= 5; j++)
        {
            x += Alpha[j] * Math.Sin(2 * j * xi) * Math.Cosh(2 * j * eta);
            y += Alpha[j] * Math.Cos(2 * j * xi) * Math.Sinh(2 * j * eta);
        }
        return (ABar * y, ABar * x - MeridianArc(lat0 * Math.PI / 180));
    }

    private static double Atanh(double v) => 0.5 * Math.Log((1 + v) / (1 - v));

    /// <summary>
    /// 国土基本図の図郭名（例: 08ME2998.las、07nc0731_org.las）の先頭 2 桁から系番号を推定する。
    /// 推定できなければ null。
    /// </summary>
    public static int? GuessZoneFromFileName(string path)
    {
        var m = Regex.Match(Path.GetFileName(path), @"^(\d{2})[A-Za-z]{2}\d");
        if (!m.Success) return null;
        int z = int.Parse(m.Groups[1].Value);
        return IsValidZone(z) ? z : null;
    }
}
