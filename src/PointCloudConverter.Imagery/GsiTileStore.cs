using System.Collections.Concurrent;
using System.Globalization;
using System.IO;
using System.Net;
using System.Net.Http;
using System.Windows.Media;
using System.Windows.Media.Imaging;

namespace PointCloudConverter.Imagery;

/// <summary>
/// 国土地理院の地理院タイル「全国最新写真（シームレス）」の取得と保存。
/// WintecTK2Converter の GsiTiles と同じ URL・保存の形（z\x\y.jpg）。
/// 一度取ってきたタイルは %LOCALAPPDATA%\PointCloudConverter\tiles に保存して使い回す。
/// WintecTK2Converter が保存したタイルがあれば、それも読む（書き込みはしない）。
/// </summary>
public sealed class GsiTileStore
{
    public const string Credit = "出典: 国土地理院（地理院タイル・全国最新写真（シームレス））";
    public const int TileSize = 256;
    private const string TileUrl = "https://cyberjapandata.gsi.go.jp/xyz/seamlessphoto/{0}/{1}/{2}.jpg";

    private static readonly HttpClient Http = MakeHttp();
    private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

    public string CacheDirectory { get; }
    private readonly string? _sharedCache;

    /// <summary>同時に取りに行く数（国土地理院のサーバーに負担をかけないよう少なめ）</summary>
    public int MaxConcurrentDownloads { get; init; } = 4;

    public GsiTileStore(string? cacheDirectory = null)
    {
        var local = Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData);
        CacheDirectory = cacheDirectory ?? Path.Combine(local, "PointCloudConverter", "tiles", "seamlessphoto");
        var shared = Path.Combine(local, "WintecTK2Converter", "tiles", "seamlessphoto");
        _sharedCache = Directory.Exists(shared) ? shared : null;
    }

    /// <summary>写真が手元にあるか（取り寄せずに使えるか）</summary>
    public bool IsCached(int zoom, int x, int y)
    {
        string rel = Path.Combine(zoom.ToString(Inv), x.ToString(Inv), y.ToString(Inv) + ".jpg");
        return File.Exists(Path.Combine(CacheDirectory, rel)) || _sharedCache != null && File.Exists(Path.Combine(_sharedCache, rel));
    }

    private static HttpClient MakeHttp()
    {
        var c = new HttpClient { Timeout = TimeSpan.FromSeconds(20) };
        c.DefaultRequestHeaders.UserAgent.ParseAdd("PointCloudConverter/1.0");
        return c;
    }

    public static long Key(int x, int y) => ((long)x << 32) | (uint)y;
    public static (int X, int Y) FromKey(long key) => ((int)(key >> 32), (int)(key & 0xFFFFFFFF));

    public sealed record LoadStats(int Total, int FromCache, int Downloaded, int Missing, int Failed);

    /// <summary>
    /// タイルをまとめて読み、BGR32（1 画素 4 バイト、256×256）の画素列にして返す。
    /// 写真がない場所（404）は null。通信に失敗したタイルも null（Failed に数える）。
    /// progress(済んだ数, 全体)
    /// </summary>
    public (Dictionary<long, byte[]?> Tiles, LoadStats Stats) Load(int zoom, IReadOnlyCollection<long> keys,
        Action<int, int>? progress, CancellationToken cancel)
    {
        var result = new ConcurrentDictionary<long, byte[]?>();
        int done = 0, fromCache = 0, downloaded = 0, missing = 0, failed = 0;
        using var gate = new SemaphoreSlim(MaxConcurrentDownloads);

        var po = new ParallelOptions { MaxDegreeOfParallelism = Math.Max(MaxConcurrentDownloads * 2, Environment.ProcessorCount / 2), CancellationToken = cancel };
        Parallel.ForEachAsync(keys, po, async (key, ct) =>
        {
            var (x, y) = FromKey(key);
            string rel = Path.Combine(zoom.ToString(Inv), x.ToString(Inv), y.ToString(Inv));
            string path = Path.Combine(CacheDirectory, rel + ".jpg");
            string none = Path.Combine(CacheDirectory, rel + ".none");
            byte[]? jpeg = null;

            if (File.Exists(path)) jpeg = await File.ReadAllBytesAsync(path, ct);
            else if (_sharedCache != null && File.Exists(Path.Combine(_sharedCache, rel + ".jpg")))
                jpeg = await File.ReadAllBytesAsync(Path.Combine(_sharedCache, rel + ".jpg"), ct);

            if (jpeg != null) Interlocked.Increment(ref fromCache);
            else if (File.Exists(none)) Interlocked.Increment(ref missing);
            else
            {
                await gate.WaitAsync(ct);
                try
                {
                    using var res = await Http.GetAsync(string.Format(Inv, TileUrl, zoom, x, y), ct);
                    if (res.StatusCode == HttpStatusCode.NotFound)
                    {
                        // 写真のない場所（海など）。次から取りに行かないよう印を残す
                        Directory.CreateDirectory(Path.GetDirectoryName(none)!);
                        await File.WriteAllBytesAsync(none, Array.Empty<byte>(), ct);
                        Interlocked.Increment(ref missing);
                    }
                    else
                    {
                        res.EnsureSuccessStatusCode();
                        jpeg = await res.Content.ReadAsByteArrayAsync(ct);
                        Directory.CreateDirectory(Path.GetDirectoryName(path)!);
                        string tmp = path + ".part";
                        await File.WriteAllBytesAsync(tmp, jpeg, ct);
                        File.Move(tmp, path, overwrite: true);
                        Interlocked.Increment(ref downloaded);
                    }
                }
                catch (Exception ex) when (ex is HttpRequestException or TaskCanceledException && !ct.IsCancellationRequested)
                {
                    Interlocked.Increment(ref failed);
                }
                finally { gate.Release(); }
            }

            result[key] = jpeg != null ? Decode(jpeg) : null;
            progress?.Invoke(Interlocked.Increment(ref done), keys.Count);
        }).GetAwaiter().GetResult();

        return (new Dictionary<long, byte[]?>(result), new LoadStats(keys.Count, fromCache, downloaded, missing, failed));
    }

    /// <summary>JPEG を BGR32 の画素列にする。壊れていれば null</summary>
    private static byte[]? Decode(byte[] jpeg)
    {
        try
        {
            using var ms = new MemoryStream(jpeg);
            var frame = BitmapDecoder.Create(ms, BitmapCreateOptions.PreservePixelFormat, BitmapCacheOption.OnLoad).Frames[0];
            if (frame.PixelWidth != TileSize || frame.PixelHeight != TileSize) return null;
            var bgr = new FormatConvertedBitmap(frame, PixelFormats.Bgr32, null, 0);
            var pixels = new byte[TileSize * TileSize * 4];
            bgr.CopyPixels(pixels, TileSize * 4, 0);
            return pixels;
        }
        catch (Exception ex) when (ex is NotSupportedException or FileFormatException or ArgumentException or InvalidOperationException)
        {
            return null;
        }
    }
}
