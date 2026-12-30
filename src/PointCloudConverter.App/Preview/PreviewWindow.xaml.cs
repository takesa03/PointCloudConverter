using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Numerics;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using System.Windows.Threading;
using Microsoft.Win32;
using PointCloudConverter.Core.Coloring;

namespace PointCloudConverter.App.Preview;

/// <summary>
/// 変換した .pcb の簡易ビューア。操作中は点を間引いて描き、止まったら見えている全点を描く。
/// </summary>
public partial class PreviewWindow : Window
{
    private const long MovingPoints = 3_000_000;

    private readonly PointRenderer _renderer = new();
    private PreviewCloud? _cloud, _walls, _water; // 元の点群と、補った壁・水面の点（なければ null）
    private OrbitCamera _camera, _drawnCamera;
    private WriteableBitmap? _bitmap;
    private CancellationTokenSource _loadCts = new();
    private CancellationTokenSource? _fullCts;
    private bool _rendering, _dirty, _closed;
    private Point _last;

    // ---- 高さの色分けの範囲（標高 m）
    private sealed record HeightRange(string Label, float Min = 0, float Max = 0);
    private static readonly HeightRange AutoRange = new("自動（ファイルの高低差）"), CustomRange = new("範囲を指定");
    private static readonly HeightRange[] Ranges =
    [
        AutoRange,
        new("0〜20 m（低地）", 0, 20),
        new("0〜50 m（平地の市街地）", 0, 50),
        new("0〜100 m（台地の市街地）", 0, 100),
        new("0〜300 m（丘陵）", 0, 300),
        new("0〜1000 m（低い山）", 0, 1000),
        new("0〜4000 m（富士山・高山）", 0, 4000),
        CustomRange,
    ];
    private readonly AppSettings _settings;
    private float _heightMin, _heightMax = 1;
    private bool _updatingRange;

    public PreviewWindow(AppSettings settings)
    {
        InitializeComponent();
        _settings = settings;
        var bar = new LinearGradientBrush { StartPoint = new Point(0, 1), EndPoint = new Point(0, 0) };
        var stops = PointRenderer.HeightStops;
        for (int i = 0; i < stops.Length; i++)
            bar.GradientStops.Add(new GradientStop(Color.FromRgb(stops[i].R, stops[i].G, stops[i].B), i / (stops.Length - 1.0)));
        LegendBar.Fill = bar;
        HideBox.IsChecked = settings.PreviewHideOutside;
        _updatingRange = true;
        RangeBox.ItemsSource = Ranges;
        if (settings.PreviewHeightAuto || !(settings.PreviewHeightMin < settings.PreviewHeightMax)) RangeBox.SelectedItem = AutoRange;
        else
        {
            (_heightMin, _heightMax) = (settings.PreviewHeightMin, settings.PreviewHeightMax);
            RangeBox.SelectedItem = Ranges.FirstOrDefault(r => r.Min == _heightMin && r.Max == _heightMax) ?? CustomRange;
        }
        _updatingRange = false;
        ShowRange();
        BuildToneSliders();
        Closing += Window_Closing;
        Closed += (_, _) =>
        {
            _closed = true;
            _loadCts.Cancel();
            _fullCts?.Cancel();
            _cloud = _walls = _water = null;
            // 数 GB になることがあるので、すぐに返す
            Dispatcher.BeginInvoke(() => GC.Collect(GC.MaxGeneration, GCCollectionMode.Aggressive, true, true),
                DispatcherPriority.ApplicationIdle);
            _spotTimer.Stop();
        };
    }

    public async void Open(string path)
    {
        if (_savingTone || !ConfirmDiscardTone()) return;
        _loadCts.Cancel();
        var cts = _loadCts = new CancellationTokenSource();
        _fullCts?.Cancel();
        _cloud = _walls = _water = null; // 前の点群のメモリを先に手放す
        LoadTone();
        _bitmap = null;
        View.Source = null;
        Legend.Visibility = Visibility.Collapsed;
        StatusText.Text = "";
        Title = $"{Path.GetFileName(path)} - 点群の表示確認";
        MessageText.Text = "読み込み中…";
        MessageText.Visibility = Visibility.Visible;
        try
        {
            string wallPath = PreviewCloud.WallPathOf(path), waterPath = PreviewCloud.WaterPathOf(path);
            WaterBox.IsEnabled = WallBox.IsEnabled = OriginalBox.IsEnabled = false;
            SetMakeButtons(false);
            // 元の色（1 点 3 バイト）も 4 バイトに詰めて持つ
            long need = new[] { path, wallPath, waterPath }.Distinct(StringComparer.OrdinalIgnoreCase).Where(File.Exists)
                .Sum(f => new FileInfo(f).Length / 3 * 2 + (File.Exists(ColorFile.PathOf(f)) ? new FileInfo(ColorFile.PathOf(f)).Length / 3 * 4 : 0));
            if (need > GC.GetGCMemoryInfo().TotalAvailableMemoryBytes * 0.8)
                throw new InvalidOperationException($"表示に約 {need / 1e9:0.0} GB のメモリが必要なため、この PC では開けません");
            var progress = new Progress<double>(p => { if (cts == _loadCts && _cloud == null) MessageText.Text = $"読み込み中… {p * 100:0}%"; });
            var cloud = await Task.Run(() => PreviewCloud.Load(path, progress, cts.Token));
            var (walls, wallError) = await LoadExtra(wallPath);
            var (water, waterError) = await LoadExtra(waterPath);
            // 補った点のファイルだけが読めないときは、元の点群だけを表示する
            async Task<(PreviewCloud?, string)> LoadExtra(string file)
            {
                if (!File.Exists(file) || string.Equals(file, path, StringComparison.OrdinalIgnoreCase)) return (null, "");
                try { return (await Task.Run(() => PreviewCloud.Load(file, null, cts.Token)), ""); }
                catch (Exception ex) when (ex is IOException or InvalidDataException or UnauthorizedAccessException) { return (null, ex.Message); }
            }
            if (_closed || cts != _loadCts) return;
            _cloud = cloud;
            _walls = walls;
            _water = water;
            LoadTone();
            SetMakeButtons(!_makingWalls);
            ShowLayers(wallError, waterError);
            MessageText.Visibility = Visibility.Collapsed;
            ShowRange();
            Fit(top: false);
        }
        catch (OperationCanceledException) { }
        catch (Exception ex) when (ex is IOException or InvalidDataException or UnauthorizedAccessException
                                       or InvalidOperationException or OutOfMemoryException)
        {
            if (!_closed && cts == _loadCts) MessageText.Text = $"開けませんでした。\n{ex.Message}";
        }
    }

    private bool _makingWalls;

    private void SetMakeButtons(bool enabled) => MakeWallsButton.IsEnabled = MakeWaterButton.IsEnabled = enabled;

    /// <summary>元の点群・壁・水面の切り替えを、読めているものに合わせる</summary>
    private void ShowLayers(string wallError = "", string waterError = "")
    {
        WallBox.IsEnabled = _walls != null;
        WaterBox.IsEnabled = _water != null;
        OriginalBox.IsEnabled = _walls != null || _water != null;
        if (!OriginalBox.IsEnabled) OriginalBox.IsChecked = true; // 切り替えられないまま何も見えなくなるのを防ぐ
        WallBox.ToolTip = Tip(_walls, "壁", ".wall", wallError);
        WaterBox.ToolTip = Tip(_water, "水面", ".water", waterError);
        static string Tip(PreviewCloud? c, string what, string ext, string error) =>
            c != null ? $"計算で補った{what}の点（{c.Count:N0} 点）を表示します"
            : error != "" ? $"補った{what}の点（{ext}）を読めませんでした: {error}" : $"このファイルには、補った{what}の点（{ext}）がありません";
    }

    private bool ConfirmOverwrite(string path) => !File.Exists(path) ||
        DarkMessageBox.Show(this, $"{path}\nは既にあります。作り直して上書きしますか？", "上書きの確認",
            MessageBoxButton.OKCancel, MessageBoxImage.Warning) == MessageBoxResult.OK;

    /// <summary>開いている .pcb から水面の点を計算して .water に保存し、視点を変えずに重ねて表示する</summary>
    private async void MakeWater_Click(object sender, RoutedEventArgs e)
    {
        if (_cloud is not { } cloud || _makingWalls || _savingTone) return;
        string path = PreviewCloud.WaterPathOf(cloud.Path);
        if (!ConfirmOverwrite(path) || _cloud != cloud) return;
        var cts = _loadCts;
        _makingWalls = true;
        SetMakeButtons(false);
        UpdateTone();
        try
        {
            var progress = new Progress<string>(p => { if (_makingWalls) MakeWaterButton.Content = p; });
            var (r, water) = await Task.Run(() =>
            {
                var r = cloud.WriteWater(path, ((IProgress<string>)progress).Report, cts.Token);
                return (r, r.Water.Points > 0 ? PreviewCloud.Load(path, null, cts.Token) : null);
            });
            if (_closed || _cloud != cloud) return;
            if (water == null)
            {
                DarkMessageBox.Show(this, "補う水域が見つかりませんでした。", "水面を作る", MessageBoxButton.OK, MessageBoxImage.Information);
                return;
            }
            _water = water;
            ShowLayers();
            WaterBox.IsChecked = true;
            RequestRender();
            if (r.Problem != "")
                DarkMessageBox.Show(this, $"水面は作りましたが、航空写真の色を使えなかったので、周りの点の色を付けました。\n{r.Problem}", "水面を作る",
                    MessageBoxButton.OK, MessageBoxImage.Information);
        }
        catch (OperationCanceledException) { }
        catch (Exception ex)
        {
            if (!_closed) DarkMessageBox.Show(this, $"水面を作れませんでした。\n{ex.Message}", "水面を作る", MessageBoxButton.OK, MessageBoxImage.Error);
        }
        finally
        {
            _makingWalls = false;
            MakeWaterButton.Content = "水面を作る";
            SetMakeButtons(_cloud != null);
            UpdateTone();
        }
    }

    /// <summary>開いている .pcb から壁の点を計算して .wall に保存し、視点を変えずに重ねて表示する</summary>
    private async void MakeWalls_Click(object sender, RoutedEventArgs e)
    {
        if (_cloud is not { } cloud || _makingWalls || _savingTone) return;
        string wallPath = PreviewCloud.WallPathOf(cloud.Path);
        if (!ConfirmOverwrite(wallPath) || _cloud != cloud) return; // 確認している間に別のファイルが開かれることもある
        var cts = _loadCts;
        _makingWalls = true;
        SetMakeButtons(false);
        MakeWallsButton.Content = "壁を計算中…";
        UpdateTone();
        try
        {
            var progress = new Progress<double>(p => { if (_makingWalls) MakeWallsButton.Content = p < 1 ? $"壁を計算中… {p * 100:0}%" : "保存中…"; });
            var (r, walls) = await Task.Run(() =>
            {
                var r = cloud.WriteWalls(wallPath, ((IProgress<double>)progress).Report, cts.Token);
                return (r, r.Points > 0 ? PreviewCloud.Load(wallPath, null, cts.Token) : null);
            });
            if (_closed || _cloud != cloud) return;
            if (walls == null)
            {
                DarkMessageBox.Show(this, r.SparseTiles == r.Tiles
                    ? "点が少なすぎるため、壁を作れませんでした（1 m² あたり 2 点以上が必要です）。"
                    : "補う壁が見つかりませんでした。", "壁を作る", MessageBoxButton.OK, MessageBoxImage.Information);
                return;
            }
            _walls = walls;
            ShowLayers();
            WallBox.IsChecked = true;
            RequestRender();
        }
        catch (OperationCanceledException) { }
        catch (Exception ex)
        {
            if (!_closed) DarkMessageBox.Show(this, $"壁を作れませんでした。\n{ex.Message}", "壁を作る", MessageBoxButton.OK, MessageBoxImage.Error);
        }
        finally
        {
            _makingWalls = false;
            MakeWallsButton.Content = "壁を作る";
            SetMakeButtons(_cloud != null);
            UpdateTone();
        }
    }

    private void Fit(bool top)
    {
        if (_cloud is not { } c) return;
        var size = c.Max - c.Min;
        double aspect = Math.Max(0.2, Surface.ActualWidth / Math.Max(1, Surface.ActualHeight));
        float extent = (float)Math.Max(size.Z, size.X / aspect);
        _camera = new OrbitCamera
        {
            Target = (c.Min + c.Max) / 2,
            Distance = Math.Max(1f, top ? extent * 1.12f + size.Y / 2 : Math.Max(extent, size.Y) * 1.15f),
            Yaw = 0,
            Pitch = top ? MathF.PI / 2 : 0.7f,
        };
        RequestRender();
    }

    // ---------------------------------------------------------------- 描画
    private async void RequestRender()
    {
        _dirty = true;
        _fullCts?.Cancel();
        if (_rendering) return;
        _rendering = true;
        try
        {
            while (_dirty && !_closed && _cloud is { } cloud)
            {
                _dirty = false;
                double ratio = await DrawAsync(cloud, MovingPoints, CancellationToken.None);
                if (_dirty || ratio is < 0 or >= 1) continue;
                await Task.Delay(120);
                if (_dirty) continue;
                using var cts = new CancellationTokenSource();
                _fullCts = cts;
                await DrawAsync(cloud, long.MaxValue, cts.Token);
                _fullCts = null;
            }
        }
        finally { _rendering = false; }
    }

    private async Task<double> DrawAsync(PreviewCloud cloud, long maxPoints, CancellationToken cancel)
    {
        var dpi = VisualTreeHelper.GetDpi(this);
        int w = (int)(Surface.ActualWidth * dpi.DpiScaleX), h = (int)(Surface.ActualHeight * dpi.DpiScaleY);
        if (w < 8 || h < 8) return -1;
        var cam = _camera;
        float size = (float)SizeSlider.Value * cloud.Spacing;
        (float, float)? heights = ColorBox.SelectedIndex == 1 ? (_heightMin, _heightMax) : null;
        bool hide = HidesOutside;
        bool original = OriginalBox.IsChecked == true;
        var shown = new List<PreviewCloud>();
        if (original) shown.Add(cloud);
        if (_walls != null && WallBox.IsChecked == true) shown.Add(_walls);
        if (_water != null && WaterBox.IsChecked == true) shown.Add(_water);
        long extra = shown.Where(c => c != cloud).Sum(c => (long)c.Count);
        var (fromOriginal, tone) = ToneForDrawing(cloud);
        var spot = _spot is int r && _toneModel is { } model ? (model, r) : default((ToneModel, int)?);
        var sw = Stopwatch.StartNew();
        double ratio = await Task.Run(() => _renderer.Render(shown, cam, w, h, size, heights, hide, maxPoints, cancel, fromOriginal, tone, spot));
        if (ratio < 0 || _closed || _cloud != cloud) return -1;
        if (_bitmap == null || _bitmap.PixelWidth != w || _bitmap.PixelHeight != h)
            View.Source = _bitmap = new WriteableBitmap(w, h, 96, 96, PixelFormats.Bgr32, null);
        _bitmap.WritePixels(new Int32Rect(0, 0, w, h), _renderer.Pixels, w * 4, 0);
        _drawnCamera = cam;
        var s = cloud.Max - cloud.Min;
        StatusText.Text = $"{shown.Sum(c => (long)c.Count):N0} 点{(extra == 0 ? "" : original ? $"（うち補完 {extra:N0} 点）" : "（補完した点のみ）")}　{s.X:N0} × {s.Z:N0} m、高低差 {s.Y:N0} m　" +
                          (ratio < 1 ? $"簡略表示 {ratio * 100:0}%" : hide ? "範囲内の全点を表示" : "全点を表示") + $"（{sw.ElapsedMilliseconds} ms）";
        return ratio;
    }

    // ---------------------------------------------------------------- 操作
    private void Surface_MouseDown(object sender, MouseButtonEventArgs e)
    {
        _last = e.GetPosition(Surface);
        if (_picking != Picking.None && e.ChangedButton == MouseButton.Left) { PickRegion(_last); return; }
        if (e.ChangedButton == MouseButton.Left && e.ClickCount == 2) { CenterAt(_last); return; }
        Surface.CaptureMouse();
    }

    private void Surface_MouseUp(object sender, MouseButtonEventArgs e)
    {
        if (e.LeftButton == MouseButtonState.Released && e.RightButton == MouseButtonState.Released) Surface.ReleaseMouseCapture();
    }

    private void Surface_MouseMove(object sender, MouseEventArgs e)
    {
        if (!Surface.IsMouseCaptured || _cloud == null) return;
        var p = e.GetPosition(Surface);
        float dx = (float)(p.X - _last.X), dy = (float)(p.Y - _last.Y);
        _last = p;
        if (dx == 0 && dy == 0) return;
        if (e.RightButton == MouseButtonState.Pressed)
        {
            // 注視点の奥行きで、つかんだ場所がマウスに付いてくる量だけ動かす
            float k = _camera.Distance / OrbitCamera.Focal((int)Math.Max(1, Surface.ActualHeight));
            if (Keyboard.Modifiers.HasFlag(ModifierKeys.Shift))
                _camera.Target += (-dx * _camera.Right + dy * Vector3.UnitY) * k; // 高さを変える
            else
            {
                // 上下のドラッグは、地面に沿った前後の移動にする。浅い角度ほど地面は縦に縮んで見えるので、その分を戻す
                var ahead = new Vector3(MathF.Sin(_camera.Yaw), 0, MathF.Cos(_camera.Yaw));
                float slope = Math.Max(0.25f, MathF.Abs(MathF.Sin(_camera.Pitch)));
                _camera.Target += (-dx * _camera.Right + dy / slope * ahead) * k;
            }
        }
        else if (e.LeftButton == MouseButtonState.Pressed)
        {
            _camera.Yaw += dx * 0.006f;
            _camera.Pitch = Math.Clamp(_camera.Pitch + dy * 0.006f, -MathF.PI / 2, MathF.PI / 2);
        }
        else return;
        RequestRender();
    }

    private void Surface_MouseWheel(object sender, MouseWheelEventArgs e)
    {
        if (_cloud is not { } c) return;
        float limit = Math.Max(10, (c.Max - c.Min).Length() * 5);
        _camera.Distance = Math.Clamp(_camera.Distance * MathF.Pow(0.85f, e.Delta / 120f), 0.5f, limit);
        RequestRender();
    }

    /// <summary>画面のその位置に見えている点を注視点にして、少し近づく</summary>
    private void CenterAt(Point p)
    {
        if (PointAt(p, out float depth) is not { } target) return;
        _camera.Target = target;
        _camera.Distance = Math.Max(0.5f, depth * 0.6f);
        RequestRender();
    }

    /// <summary>画面のその位置に見えている点の座標。点がなければ null</summary>
    private Vector3? PointAt(Point p, out float depth)
    {
        depth = 0;
        if (_cloud == null || _bitmap == null || _rendering) return null; // 描いている途中は奥行きが揃っていない
        float x = (float)(p.X * _renderer.Width / Surface.ActualWidth), y = (float)(p.Y * _renderer.Height / Surface.ActualHeight);
        if (_renderer.DepthAt((int)x, (int)y) is not float d) return null;
        depth = d;
        var cam = _drawnCamera;
        float k = depth / OrbitCamera.Focal(_renderer.Height);
        return cam.Eye + cam.Forward * depth
               + cam.Right * ((x - _renderer.Width / 2f) * k) - cam.Up * ((y - _renderer.Height / 2f) * k);
    }

    private void Color_Changed(object sender, SelectionChangedEventArgs e)
    {
        if (!IsInitialized) return;
        ShowRange();
        RequestRender();
    }

    private void Range_Changed(object sender, SelectionChangedEventArgs e)
    {
        if (_updatingRange || RangeBox.SelectedItem is not HeightRange r) return;
        // 「範囲を指定」は、今の範囲を出発点にする
        if (r != AutoRange && r != CustomRange) (_heightMin, _heightMax) = (r.Min, r.Max);
        ShowRange();
        SaveRange();
        RequestRender();
    }

    private void RangeText_Changed(object sender, TextChangedEventArgs e)
    {
        if (_updatingRange || !IsInitialized) return;
        bool ok = TryParse(RangeMinBox.Text, out float min) & TryParse(RangeMaxBox.Text, out float max) && min < max;
        MarkRange(ok);
        if (!ok) return; // 入力の途中。直るまで前の範囲のまま
        (_heightMin, _heightMax) = (min, max);
        _updatingRange = true;
        RangeBox.SelectedItem = CustomRange;
        _updatingRange = false;
        ShowLegend();
        SaveRange();
        RequestRender();
    }

    /// <summary>自動の範囲はブロックの表から求めていて端の点が丸め誤差で外れ得るので、隠さない</summary>
    private bool HidesOutside => ColorBox.SelectedIndex == 1 && HideBox.IsChecked == true && !ReferenceEquals(RangeBox.SelectedItem, AutoRange);

    private void Hide_Click(object sender, RoutedEventArgs e)
    {
        _settings.PreviewHideOutside = HideBox.IsChecked == true;
        ShowLegend();
        RequestRender();
    }

    private static bool TryParse(string s, out float v) =>
        float.TryParse(s, NumberStyles.Float, CultureInfo.InvariantCulture, out v) && float.IsFinite(v);

    private void MarkRange(bool ok)
    {
        foreach (var box in new[] { RangeMinBox, RangeMaxBox })
            if (ok) box.ClearValue(ForegroundProperty); else box.Foreground = Brushes.Salmon;
    }

    /// <summary>今の範囲を入力欄と凡例に出す。自動なら、開いているファイルの高低差を範囲にする</summary>
    private void ShowRange()
    {
        if (ReferenceEquals(RangeBox.SelectedItem, AutoRange) && _cloud is { } c) (_heightMin, _heightMax) = (c.Min.Y, Math.Max(c.Max.Y, c.Min.Y + 0.01f));
        _updatingRange = true;
        RangeMinBox.Text = _heightMin.ToString("0.##", CultureInfo.InvariantCulture);
        RangeMaxBox.Text = _heightMax.ToString("0.##", CultureInfo.InvariantCulture);
        _updatingRange = false;
        MarkRange(true);
        ShowLegend();
    }

    private void ShowLegend()
    {
        bool on = ColorBox.SelectedIndex == 1;
        RangePanel.Visibility = on ? Visibility.Visible : Visibility.Collapsed;
        Legend.Visibility = on && _cloud != null ? Visibility.Visible : Visibility.Collapsed;
        string format = _heightMax - _heightMin < 10 ? "0.##" : _heightMax - _heightMin < 100 ? "0.#" : "0";
        string Text(float v) => v.ToString(format, CultureInfo.InvariantCulture) + " m";
        bool hide = HidesOutside;
        HideBox.IsEnabled = !ReferenceEquals(RangeBox.SelectedItem, AutoRange);
        LegendMax.Text = Text(_heightMax) + (!hide && _cloud?.Max.Y > _heightMax ? " 以上" : "");
        LegendMid.Text = Text((_heightMin + _heightMax) / 2);
        LegendMin.Text = Text(_heightMin) + (!hide && _cloud?.Min.Y < _heightMin ? " 以下" : "");
        if (_cloud is not { } c) return; // 読み込み中・エラーの文は消さない
        bool none = hide && (c.Max.Y < _heightMin || c.Min.Y > _heightMax);
        if (none) MessageText.Text = $"この範囲に点がありません（ファイルの高さは {c.Min.Y:0.#}〜{c.Max.Y:0.#} m）";
        MessageText.Visibility = none ? Visibility.Visible : Visibility.Collapsed;
    }

    /// <summary>本体を閉じるときに settings.json へ保存される</summary>
    private void SaveRange()
    {
        _settings.PreviewHeightAuto = ReferenceEquals(RangeBox.SelectedItem, AutoRange);
        (_settings.PreviewHeightMin, _settings.PreviewHeightMax) = (_heightMin, _heightMax);
    }

    private void Size_Changed(object sender, RoutedPropertyChangedEventArgs<double> e) { if (IsInitialized) RequestRender(); }
    private void Surface_SizeChanged(object sender, SizeChangedEventArgs e) => RequestRender();
    private void Layer_Changed(object sender, RoutedEventArgs e) => RequestRender();
    private void Oblique_Click(object sender, RoutedEventArgs e) => Fit(top: false);
    private void Top_Click(object sender, RoutedEventArgs e) => Fit(top: true);

    private void Open_Click(object sender, RoutedEventArgs e)
    {
        if (AskFile(this, _cloud == null ? null : Path.GetDirectoryName(_cloud.Path)) is { } path) Open(path);
    }

    public static string? AskFile(Window owner, string? directory)
    {
        var dlg = new OpenFileDialog { Title = "表示する .pcb を選ぶ", Filter = "点群 (*.pcb)|*.pcb" };
        if (Directory.Exists(directory)) dlg.InitialDirectory = directory;
        return dlg.ShowDialog(owner) == true ? dlg.FileName : null;
    }

    private static string? DroppedPcb(DragEventArgs e) =>
        (e.Data.GetData(DataFormats.FileDrop) as string[])?.FirstOrDefault(p => p.EndsWith(".pcb", StringComparison.OrdinalIgnoreCase));

    private void Window_DragOver(object sender, DragEventArgs e)
    {
        e.Effects = DroppedPcb(e) != null ? DragDropEffects.Copy : DragDropEffects.None;
        e.Handled = true;
    }

    private void Window_Drop(object sender, DragEventArgs e) { if (DroppedPcb(e) is { } p) Open(p); }
}
