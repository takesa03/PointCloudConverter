using System.Collections;
using System.Collections.Specialized;
using System.ComponentModel;
using System.Globalization;
using System.Windows;
using System.Windows.Input;
using System.Windows.Media;
using PointCloudConverter.App.ViewModels;
using PointCloudConverter.Core;
using PointCloudConverter.Core.Geo;

namespace PointCloudConverter.App.Controls;

/// <summary>
/// LAS タイルの範囲を上から見た地図として描く。
/// クリック: タイルの選択切り替え / 左ドラッグ: 切り抜き範囲 / 右ドラッグ: 移動 / ホイール: 拡大縮小
/// 座標は元の座標系（X が東、Y が北）。
/// </summary>
public sealed class TileMapView : FrameworkElement
{
    public static readonly DependencyProperty TilesProperty = DependencyProperty.Register(
        nameof(Tiles), typeof(IEnumerable), typeof(TileMapView),
        new FrameworkPropertyMetadata(null, (d, e) => ((TileMapView)d).OnTilesChanged(e.OldValue, e.NewValue)));

    public static readonly DependencyProperty CropRectProperty = DependencyProperty.Register(
        nameof(CropRect), typeof(Rect2d?), typeof(TileMapView),
        new FrameworkPropertyMetadata(null, FrameworkPropertyMetadataOptions.BindsTwoWayByDefault | FrameworkPropertyMetadataOptions.AffectsRender));

    public static readonly DependencyProperty ShowPhotoProperty = DependencyProperty.Register(
        nameof(ShowPhoto), typeof(bool), typeof(TileMapView),
        new FrameworkPropertyMetadata(false, FrameworkPropertyMetadataOptions.AffectsRender,
            (d, e) => { if (e.NewValue is false) ((TileMapView)d)._photo.Stop(); }));

    public static readonly DependencyProperty ZoneProperty = DependencyProperty.Register(
        nameof(Zone), typeof(int), typeof(TileMapView),
        new FrameworkPropertyMetadata(0, FrameworkPropertyMetadataOptions.AffectsRender));

    /// <summary>背景に航空写真を敷く</summary>
    public bool ShowPhoto { get => (bool)GetValue(ShowPhotoProperty); set => SetValue(ShowPhotoProperty, value); }
    /// <summary>平面直角座標の系番号。0 なら分からない（写真を出せない）</summary>
    public int Zone { get => (int)GetValue(ZoneProperty); set => SetValue(ZoneProperty, value); }

    public IEnumerable? Tiles { get => (IEnumerable?)GetValue(TilesProperty); set => SetValue(TilesProperty, value); }
    public Rect2d? CropRect { get => (Rect2d?)GetValue(CropRectProperty); set => SetValue(CropRectProperty, value); }

    // 表示変換: 画面 = (世界 - center) * scale（Y は反転）
    private Point _center;
    private double _scale = 0; // 0 = まだ全体表示していない
    private Point? _leftDown, _rightDown;
    private Point _rightCenter;
    private Point _mouse;
    private bool _dragging;
    private Rect2d? _rubber;
    private bool _userMoved; // 移動・拡大縮小したら自動の全体表示をやめる

    private static readonly Brush Background = Freeze(new SolidColorBrush(Color.FromRgb(0x1E, 0x22, 0x28)));
    private static readonly Brush SelectedFill = Freeze(new SolidColorBrush(Color.FromArgb(0x90, 0x2F, 0x7F, 0xD8)));
    private static readonly Brush UnselectedFill = Freeze(new SolidColorBrush(Color.FromArgb(0x50, 0x80, 0x80, 0x80)));
    private static readonly Brush ErrorFill = Freeze(new SolidColorBrush(Color.FromArgb(0x80, 0xC0, 0x30, 0x30)));
    private static readonly Pen TilePen = Freeze(new Pen(new SolidColorBrush(Color.FromRgb(0xA0, 0xB0, 0xC0)), 1));
    private static readonly Pen CropPen = Freeze(new Pen(Brushes.Orange, 2) { DashStyle = DashStyles.Dash });
    private static readonly Brush CropFill = Freeze(new SolidColorBrush(Color.FromArgb(0x30, 0xFF, 0xA5, 0x00)));
    private static readonly Pen GridPen = Freeze(new Pen(new SolidColorBrush(Color.FromArgb(0x30, 0xFF, 0xFF, 0xFF)), 1));
    // 写真の上では、目印が見えるように塗りを薄くし、枠で選択を示す
    private static readonly Brush PhotoSelectedFill = Freeze(new SolidColorBrush(Color.FromArgb(0x38, 0x2F, 0x7F, 0xD8)));
    private static readonly Brush PhotoUnselectedFill = Freeze(new SolidColorBrush(Color.FromArgb(0x60, 0x10, 0x14, 0x18)));
    private static readonly Pen PhotoSelectedPen = Freeze(new Pen(new SolidColorBrush(Color.FromRgb(0x60, 0xC0, 0xFF)), 1.5));
    private static readonly Pen PhotoUnselectedPen = Freeze(new Pen(new SolidColorBrush(Color.FromArgb(0xA0, 0xA0, 0xB0, 0xC0)), 1));
    private static readonly Brush LabelBack = Freeze(new SolidColorBrush(Color.FromArgb(0xA0, 0x10, 0x14, 0x18)));
    private static readonly Typeface Font = new("Segoe UI");

    private static T Freeze<T>(T f) where T : Freezable { f.Freeze(); return f; }

    private readonly MapPhotoLayer _photo;

    public TileMapView()
    {
        _photo = new MapPhotoLayer(InvalidateVisual);
        Focusable = true;
        ClipToBounds = true;
        SizeChanged += (_, _) => { if (_scale == 0) FitAll(); else InvalidateVisual(); };
    }

    private IEnumerable<LasFileItem> Items => Tiles?.OfType<LasFileItem>() ?? Enumerable.Empty<LasFileItem>();

    // ------------------------------------------------------------ データの変化を追う
    private void OnTilesChanged(object? oldValue, object? newValue)
    {
        if (oldValue is INotifyCollectionChanged o) o.CollectionChanged -= OnCollectionChanged;
        if (oldValue is IEnumerable oe) foreach (var i in oe.OfType<INotifyPropertyChanged>()) i.PropertyChanged -= OnItemChanged;
        if (newValue is INotifyCollectionChanged n) n.CollectionChanged += OnCollectionChanged;
        if (newValue is IEnumerable ne) foreach (var i in ne.OfType<INotifyPropertyChanged>()) i.PropertyChanged += OnItemChanged;
        _scale = 0;
        FitAll();
    }

    private void OnCollectionChanged(object? sender, NotifyCollectionChangedEventArgs e)
    {
        if (e.OldItems != null) foreach (var i in e.OldItems.OfType<INotifyPropertyChanged>()) i.PropertyChanged -= OnItemChanged;
        if (e.NewItems != null) foreach (var i in e.NewItems.OfType<INotifyPropertyChanged>()) i.PropertyChanged += OnItemChanged;
        if (e.Action == NotifyCollectionChangedAction.Reset && sender is IEnumerable all)
            foreach (var i in all.OfType<INotifyPropertyChanged>()) { i.PropertyChanged -= OnItemChanged; i.PropertyChanged += OnItemChanged; }
        // ファイルを追加したとき・空になったときは、前に地図を動かしていても全体表示に戻す
        if (e.Action == NotifyCollectionChangedAction.Add || !Items.Any()) FitAll();
        InvalidateVisual();
    }

    private void OnItemChanged(object? sender, PropertyChangedEventArgs e)
    {
        // ヘッダーが読めたら、ユーザーが表示を動かしていない限り全体表示し直す
        if (e.PropertyName == nameof(LasFileItem.Header) && !_userMoved) FitAll();
        InvalidateVisual();
    }

    // ------------------------------------------------------------ 表示範囲
    public void FitAll()
    {
        _userMoved = false;
        var b = Bounds3d.Empty;
        foreach (var t in Items) if (t.Header != null) b.Encapsulate(t.Header.Bounds);
        if (b.IsEmpty || ActualWidth < 10 || ActualHeight < 10) { _scale = 0; InvalidateVisual(); return; }
        double w = Math.Max(1, b.Max.X - b.Min.X), h = Math.Max(1, b.Max.Y - b.Min.Y);
        _center = new Point((b.Min.X + b.Max.X) / 2, (b.Min.Y + b.Max.Y) / 2);
        _scale = Math.Min((ActualWidth - 40) / w, (ActualHeight - 40) / h);
        InvalidateVisual();
    }

    private Point ToScreen(double x, double y) =>
        new((x - _center.X) * _scale + ActualWidth / 2, ActualHeight / 2 - (y - _center.Y) * _scale);

    private Point ToWorld(Point s) =>
        new((s.X - ActualWidth / 2) / _scale + _center.X, _center.Y - (s.Y - ActualHeight / 2) / _scale);

    private Rect ScreenRect(double minX, double minY, double maxX, double maxY) =>
        new(ToScreen(minX, maxY), ToScreen(maxX, minY));

    // ------------------------------------------------------------ 描画
    protected override void OnRender(DrawingContext dc)
    {
        dc.DrawRectangle(Background, null, new Rect(0, 0, ActualWidth, ActualHeight));
        double dpi = VisualTreeHelper.GetDpi(this).PixelsPerDip;
        if (_scale <= 0)
        {
            DrawText(dc, "LAS ファイルを追加すると、ここにタイルの範囲が表示されます", new Point(16, 16), Brushes.Gray, 13, dpi);
            return;
        }

        bool photo = ShowPhoto && PlaneRectangular.IsValidZone(Zone);
        if (photo)
        {
            var toScreen = new Matrix(_scale, 0, 0, -_scale, ActualWidth / 2 - _center.X * _scale, ActualHeight / 2 + _center.Y * _scale);
            _photo.Draw(dc, Zone, new Rect(ToWorld(new Point(0, 0)), ToWorld(new Point(ActualWidth, ActualHeight))), toScreen, _scale * dpi);
        }
        else DrawGrid(dc, dpi);

        foreach (var t in Items)
        {
            if (t.Header == null) continue;
            var b = t.Header.Bounds;
            var r = ScreenRect(b.Min.X, b.Min.Y, b.Max.X, b.Max.Y);
            dc.DrawRectangle(t.Error != null ? ErrorFill : !t.IsSelected ? (photo ? PhotoUnselectedFill : UnselectedFill)
                : photo ? PhotoSelectedFill : SelectedFill, !photo ? TilePen : t.IsSelected ? PhotoSelectedPen : PhotoUnselectedPen, r);
            if (r.Width > 60 && r.Height > 24)
            {
                var name = System.IO.Path.GetFileNameWithoutExtension(t.Name);
                var ft = MakeText(name, t.IsSelected ? Brushes.White : Brushes.LightGray, Math.Clamp(r.Width / 8, 10, 14), dpi);
                var at = new Point(r.X + (r.Width - ft.Width) / 2, r.Y + (r.Height - ft.Height) / 2);
                if (photo) dc.DrawRoundedRectangle(LabelBack, null, new Rect(at.X - 3, at.Y, ft.Width + 6, ft.Height), 2, 2);
                dc.DrawText(ft, at);
            }
        }

        var crop = _rubber ?? CropRect;
        if (crop is { } c)
        {
            var r = ScreenRect(c.MinX, c.MinY, c.MaxX, c.MaxY);
            dc.DrawRectangle(CropFill, CropPen, r);
            var size = MakeText(string.Create(CultureInfo.InvariantCulture, $"{c.MaxX - c.MinX:0} × {c.MaxY - c.MinY:0} m"), Brushes.Orange, 12, dpi);
            if (photo) dc.DrawRectangle(LabelBack, null, new Rect(r.X + 1, r.Y + 1, size.Width + 6, size.Height + 2));
            dc.DrawText(size, new Point(r.X + 4, r.Y + 2));
        }

        DrawScaleBar(dc, dpi);
        var w = ToWorld(_mouse);
        if (photo) dc.DrawRectangle(LabelBack, null, new Rect(2, ActualHeight - 24, 170, 22));
        DrawText(dc, string.Create(CultureInfo.InvariantCulture, $"X {w.X:0.0}  Y {w.Y:0.0}"),
            new Point(8, ActualHeight - 22), photo ? Brushes.White : Brushes.Silver, 12, dpi);

        string note = photo ? "国土地理院 全国最新写真（シームレス）"
            : ShowPhoto && Items.Any(t => t.Header != null) ? "航空写真を出すには、「色」の右の「系」を選んでください" : "";
        if (photo && _photo.Status.Length > 0) note = _photo.Status + "　" + note;
        if (note.Length > 0)
        {
            var ft = MakeText(note, Brushes.White, 11, dpi);
            dc.DrawRectangle(LabelBack, null, new Rect(ActualWidth - ft.Width - 12, 0, ft.Width + 12, ft.Height + 4));
            dc.DrawText(ft, new Point(ActualWidth - ft.Width - 6, 2));
        }
    }

    private void DrawGrid(DrawingContext dc, double dpi)
    {
        double step = NiceStep(120 / _scale);
        var tl = ToWorld(new Point(0, 0));
        var br = ToWorld(new Point(ActualWidth, ActualHeight));
        for (double x = Math.Floor(tl.X / step) * step; x <= br.X; x += step)
        {
            double sx = ToScreen(x, 0).X;
            dc.DrawLine(GridPen, new Point(sx, 0), new Point(sx, ActualHeight));
        }
        for (double y = Math.Floor(br.Y / step) * step; y <= tl.Y; y += step)
        {
            double sy = ToScreen(0, y).Y;
            dc.DrawLine(GridPen, new Point(0, sy), new Point(ActualWidth, sy));
        }
    }

    private void DrawScaleBar(DrawingContext dc, double dpi)
    {
        double meters = NiceStep(150 / _scale);
        double px = meters * _scale;
        var p0 = new Point(ActualWidth - px - 16, ActualHeight - 16);
        if (ShowPhoto) dc.DrawRectangle(LabelBack, null, new Rect(p0.X - 6, p0.Y - 22, px + 12, 30));
        var pen = new Pen(Brushes.Silver, 2);
        dc.DrawLine(pen, p0, new Point(p0.X + px, p0.Y));
        dc.DrawLine(pen, new Point(p0.X, p0.Y - 4), new Point(p0.X, p0.Y + 1));
        dc.DrawLine(pen, new Point(p0.X + px, p0.Y - 4), new Point(p0.X + px, p0.Y + 1));
        string label = meters >= 1000 ? $"{meters / 1000:0.#} km" : $"{meters:0.##} m";
        DrawText(dc, label, new Point(p0.X, p0.Y - 20), Brushes.Silver, 12, dpi);
    }

    private static double NiceStep(double raw)
    {
        double e = Math.Pow(10, Math.Floor(Math.Log10(raw)));
        double f = raw / e;
        return (f < 1.5 ? 1 : f < 3.5 ? 2 : f < 7.5 ? 5 : 10) * e;
    }

    private static FormattedText MakeText(string s, Brush brush, double size, double dpi) =>
        new(s, CultureInfo.CurrentUICulture, FlowDirection.LeftToRight, Font, size, brush, dpi);

    private static void DrawText(DrawingContext dc, string s, Point p, Brush brush, double size, double dpi) =>
        dc.DrawText(MakeText(s, brush, size, dpi), p);

    // ------------------------------------------------------------ 操作
    protected override void OnMouseLeftButtonDown(MouseButtonEventArgs e)
    {
        Focus();
        _leftDown = e.GetPosition(this);
        _dragging = false;
        CaptureMouse();
        e.Handled = true;
    }

    protected override void OnMouseRightButtonDown(MouseButtonEventArgs e)
    {
        _rightDown = e.GetPosition(this);
        _rightCenter = _center;
        CaptureMouse();
        e.Handled = true;
    }

    protected override void OnMouseMove(MouseEventArgs e)
    {
        _mouse = e.GetPosition(this);
        if (_scale > 0 && _rightDown is { } rd && e.RightButton == MouseButtonState.Pressed)
        {
            _center = new Point(_rightCenter.X - (_mouse.X - rd.X) / _scale, _rightCenter.Y + (_mouse.Y - rd.Y) / _scale);
            _userMoved = true;
        }
        else if (_scale > 0 && _leftDown is { } ld && e.LeftButton == MouseButtonState.Pressed)
        {
            if (!_dragging && (Math.Abs(_mouse.X - ld.X) > 4 || Math.Abs(_mouse.Y - ld.Y) > 4)) _dragging = true;
            if (_dragging)
            {
                var a = ToWorld(ld);
                var b = ToWorld(_mouse);
                _rubber = new Rect2d(Math.Round(Math.Min(a.X, b.X)), Math.Round(Math.Min(a.Y, b.Y)),
                                     Math.Round(Math.Max(a.X, b.X)), Math.Round(Math.Max(a.Y, b.Y)));
            }
        }
        InvalidateVisual();
    }

    protected override void OnMouseLeftButtonUp(MouseButtonEventArgs e)
    {
        if (_leftDown != null)
        {
            if (_dragging && _rubber is { } r && r.MaxX > r.MinX && r.MaxY > r.MinY) CropRect = r;
            else if (!_dragging && _scale > 0) ToggleTileAt(e.GetPosition(this));
        }
        _leftDown = null;
        _rubber = null;
        _dragging = false;
        if (_rightDown == null) ReleaseMouseCapture();
        InvalidateVisual();
    }

    protected override void OnMouseRightButtonUp(MouseButtonEventArgs e)
    {
        _rightDown = null;
        if (_leftDown == null) ReleaseMouseCapture();
        e.Handled = true;
    }

    protected override void OnMouseWheel(MouseWheelEventArgs e)
    {
        if (_scale <= 0) return;
        var p = e.GetPosition(this);
        var before = ToWorld(p);
        _scale *= e.Delta > 0 ? 1.25 : 0.8;
        _userMoved = true;
        var after = ToWorld(p);
        _center = new Point(_center.X + before.X - after.X, _center.Y + before.Y - after.Y);
        InvalidateVisual();
        e.Handled = true;
    }

    private void ToggleTileAt(Point screen)
    {
        var w = ToWorld(screen);
        // 境界上では後から追加したものを優先する
        var hit = Items.LastOrDefault(t => t.Header is { } h &&
            w.X >= h.Bounds.Min.X && w.X <= h.Bounds.Max.X && w.Y >= h.Bounds.Min.Y && w.Y <= h.Bounds.Max.Y);
        if (hit != null) hit.IsSelected = !hit.IsSelected;
    }
}
