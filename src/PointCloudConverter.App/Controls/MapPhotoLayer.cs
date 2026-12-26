using System.Windows;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using System.Windows.Threading;
using PointCloudConverter.Core.Geo;
using PointCloudConverter.Imagery;

namespace PointCloudConverter.App.Controls;

/// <summary>
/// 地図の背景に、国土地理院の航空写真を敷く。画面に入るタイルだけを裏で取得し、届いたものから描く。
/// 写真（Web メルカトル）と平面直角座標はわずかに傾くので、タイルごとに 3 隅の位置を合わせて描く。
/// </summary>
public sealed class MapPhotoLayer
{
    private const int MinZoom = 5, MaxZoom = 18;
    private const int MaxTilesInView = 400;  // これを超えるなら粗い写真にする
    private const int MaxCachedTiles = 800;  // 1 枚 256 KB
    private const int ChunkTiles = 12;       // 一度に取る枚数。小さいほど、表示を動かしたときの切り替えが早い
    private static readonly TimeSpan RetryAfter = TimeSpan.FromSeconds(30);

    private sealed class Tile
    {
        public ImageSource? Image;        // null = 写真のない場所、または取得に失敗
        public DateTime RetryAt = DateTime.MaxValue;
        public long LastUsed;
        public int Zone;
        public Matrix ToPlane;            // タイルの画素 → 平面直角座標
    }

    private readonly GsiTileStore _store = new();
    private readonly Dictionary<(int Zoom, long Key), Tile> _tiles = new();
    private readonly DispatcherTimer _timer;
    private readonly Action _changed;
    private List<long> _wanted = new();
    private int _wantedZoom;
    private bool _loading;
    private long _frame;

    /// <summary>画面に出す状況。なければ空</summary>
    public string Status { get; private set; } = "";

    public MapPhotoLayer(Action changed)
    {
        _changed = changed;
        // 拡大・移動の途中のタイルまで取りに行かないよう、少し待ってから始める
        _timer = new DispatcherTimer { Interval = TimeSpan.FromMilliseconds(250) };
        _timer.Tick += (_, _) => { _timer.Stop(); LoadWanted(); };
    }

    /// <summary>表示をやめるときに、続きの取得を止める</summary>
    public void Stop()
    {
        _timer.Stop();
        _wanted = new List<long>();
        Status = "";
    }

    /// <param name="toScreen">平面直角座標 → 画面</param>
    /// <param name="scale">1 m あたりの物理画素数</param>
    public void Draw(DrawingContext dc, int zone, Rect plane, Matrix toScreen, double scale)
    {
        _frame++;
        var (z, x0, y0, x1, y1) = ChooseTiles(zone, plane, scale);

        // 粗いものから順に描き、細かい写真が届くまでの代わりにする
        foreach (var (key, t) in _tiles.Where(p => p.Key.Zoom <= z && p.Value.Image != null).OrderBy(p => p.Key.Zoom))
        {
            var (tx, ty) = GsiTileStore.FromKey(key.Key);
            int up = z - key.Zoom;
            if (up > 8 || tx < x0 >> up || tx > x1 >> up || ty < y0 >> up || ty > y1 >> up) continue;
            if (t.Zone != zone) { t.Zone = zone; t.ToPlane = PlaneMatrix(zone, key.Zoom, tx, ty); }
            t.LastUsed = _frame;
            dc.PushTransform(new MatrixTransform(t.ToPlane * toScreen));
            // 隣のタイルとの境目に線が出ないよう、わずかに広げる
            dc.DrawImage(t.Image, new Rect(-0.5, -0.5, GsiTileStore.TileSize + 1, GsiTileStore.TileSize + 1));
            dc.Pop();
        }

        double cx = (x0 + x1) / 2.0, cy = (y0 + y1) / 2.0;
        var now = DateTime.UtcNow;
        var wanted = new List<long>();
        for (int y = y0; y <= y1; y++)
            for (int x = x0; x <= x1; x++)
                if (!_tiles.TryGetValue((z, GsiTileStore.Key(x, y)), out var t) || t.Image == null && t.RetryAt <= now)
                    wanted.Add(GsiTileStore.Key(x, y));
        // 画面の中央から取る
        _wanted = wanted.OrderBy(k => { var (x, y) = GsiTileStore.FromKey(k); return (x - cx) * (x - cx) + (y - cy) * (y - cy); }).ToList();
        _wantedZoom = z;
        if (_wanted.Count > 0 && !_loading) { _timer.Stop(); _timer.Start(); }
    }

    private static (int Z, int X0, int Y0, int X1, int Y1) ChooseTiles(int zone, Rect plane, double scale)
    {
        var center = PlaneRectangular.ToLatLon(zone, plane.X + plane.Width / 2, plane.Y + plane.Height / 2);
        double metersPerPixel = 156543.034 * Math.Cos(center.Lat * Math.PI / 180); // ズーム 0
        int z = Math.Clamp((int)Math.Round(Math.Log2(metersPerPixel * scale)), MinZoom, MaxZoom);
        while (true)
        {
            double minX = double.MaxValue, minY = double.MaxValue, maxX = double.MinValue, maxY = double.MinValue;
            for (int i = 0; i <= 2; i++)
                for (int j = 0; j <= 2; j++)
                {
                    var (lat, lon) = PlaneRectangular.ToLatLon(zone, plane.X + plane.Width * i / 2, plane.Y + plane.Height * j / 2);
                    var (x, y) = ToTile(lat, lon, z);
                    minX = Math.Min(minX, x); maxX = Math.Max(maxX, x);
                    minY = Math.Min(minY, y); maxY = Math.Max(maxY, y);
                }
            int last = (1 << z) - 1;
            int x0 = (int)Math.Clamp(Math.Floor(minX), 0, last), x1 = (int)Math.Clamp(Math.Floor(maxX), 0, last);
            int y0 = (int)Math.Clamp(Math.Floor(minY), 0, last), y1 = (int)Math.Clamp(Math.Floor(maxY), 0, last);
            if (z == MinZoom || (long)(x1 - x0 + 1) * (y1 - y0 + 1) <= MaxTilesInView) return (z, x0, y0, x1, y1);
            z--;
        }
    }

    private static (double X, double Y) ToTile(double lat, double lon, int z)
    {
        double n = 1 << z, r = lat * Math.PI / 180;
        return ((lon + 180) / 360 * n, (1 - Math.Asinh(Math.Tan(r)) / Math.PI) / 2 * n);
    }

    private static Matrix PlaneMatrix(int zone, int z, int x, int y)
    {
        Point Corner(int cx, int cy)
        {
            double n = 1 << z;
            double lon = cx / n * 360 - 180, lat = Math.Atan(Math.Sinh(Math.PI * (1 - 2 * cy / n))) * 180 / Math.PI;
            var (e, north) = PlaneRectangular.FromLatLon(zone, lat, lon);
            return new Point(e, north);
        }
        Point o = Corner(x, y), right = Corner(x + 1, y), down = Corner(x, y + 1);
        const double s = GsiTileStore.TileSize;
        return new Matrix((right.X - o.X) / s, (right.Y - o.Y) / s, (down.X - o.X) / s, (down.Y - o.Y) / s, o.X, o.Y);
    }

    private async void LoadWanted()
    {
        if (_loading) return;
        _loading = true;
        try
        {
            while (_wanted.Count > 0)
            {
                int z = _wantedZoom;
                var keys = _wanted.Take(ChunkTiles).ToList();
                Status = $"航空写真を取得中（残り {_wanted.Count} 枚）";
                var (images, failed) = await Task.Run(() =>
                {
                    var (pixels, stats) = _store.Load(z, keys, null, CancellationToken.None);
                    return (pixels.ToDictionary(p => p.Key, p => ToImage(p.Value)), stats.Failed);
                });
                foreach (var (key, image) in images)
                    _tiles[(z, key)] = new Tile
                    {
                        Image = image, LastUsed = _frame,
                        // 失敗と「写真なし」は区別できないので、失敗があったまとまりは後で取り直す
                        RetryAt = image == null && failed > 0 ? DateTime.UtcNow + RetryAfter : DateTime.MaxValue,
                    };
                Trim();
                _wanted = _wantedZoom == z ? _wanted.Where(k => !images.ContainsKey(k)).ToList() : _wanted;
                Status = failed > 0 ? "航空写真を取得できませんでした（通信を確認してください）" : "";
                _changed();
                if (failed > 0) break;
            }
        }
        catch (Exception ex) when (ex is System.IO.IOException or UnauthorizedAccessException)
        {
            Status = $"航空写真を保存できませんでした: {ex.Message}";
            _wanted = new List<long>();
            _changed();
        }
        finally { _loading = false; }
    }

    private void Trim()
    {
        if (_tiles.Count <= MaxCachedTiles) return;
        foreach (var k in _tiles.OrderBy(p => p.Value.LastUsed).Take(_tiles.Count - MaxCachedTiles * 3 / 4).Select(p => p.Key).ToList())
            _tiles.Remove(k);
    }

    private static ImageSource? ToImage(byte[]? bgr)
    {
        if (bgr == null) return null;
        var b = BitmapSource.Create(GsiTileStore.TileSize, GsiTileStore.TileSize, 96, 96, PixelFormats.Bgr32, null, bgr, GsiTileStore.TileSize * 4);
        b.Freeze();
        return b;
    }
}
