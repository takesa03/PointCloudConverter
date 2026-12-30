using System.ComponentModel;
using System.IO;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using System.Windows.Threading;
using PointCloudConverter.Core.Coloring;

namespace PointCloudConverter.App.Preview;

/// <summary>
/// 色の調整のパネル。描くときに元の色から計算するので、スライダーの動きがそのまま画面に出る。
/// 保存するまでファイルは変わらない。
/// </summary>
public partial class PreviewWindow
{
    private const int DefaultStrength = 100;

    private enum Picking { None, Base, Target }
    private sealed record ToneSlider(Slider Slider, Func<int> Get);
    private readonly List<ToneSlider> _toneSliders = [];
    private ToneModel? _toneModel;
    private ToneSettings _tone = new();
    private Picking _picking;
    private int _target = -1; // 微調整の対象。-1 なら全体、0 以上ならまとまりの番号
    private int? _spot;       // 選んだ場所を示すため、一時的に目立たせているまとまり
    private readonly DispatcherTimer _spotTimer = new() { Interval = TimeSpan.FromMilliseconds(900) };
    private bool _updatingTone, _savingTone, _analyzing, _analyzed;
    private string _toneNote = "";

    private bool ToneChanged => _cloud is { } c && (_tone != c.ToneSettings || (_tone.Strength > 0 && !ReferenceEquals(_toneModel, c.ToneModel)));
    private bool ToneBusy => _savingTone || _analyzing || _makingWalls;

    private void BuildToneSliders()
    {
        _spotTimer.Tick += (_, _) => { _spotTimer.Stop(); _spot = null; RequestRender(); };
        Add(StrengthHost, "強さ", 0, "100 で境目の差をすべて打ち消します", () => _tone.Strength, v => _tone with { Strength = v });
        AddFine("明るさ", "", s => s.Brightness, (s, v) => s with { Brightness = v });
        AddFine("コントラスト", "", s => s.Contrast, (s, v) => s with { Contrast = v });
        AddFine("鮮やかさ", "-100 で白黒になります", s => s.Saturation, (s, v) => s with { Saturation = v });
        AddFine("色温度（青 ⇔ 赤）", "", s => s.Temperature, (s, v) => s with { Temperature = v });
        AddFine("色合い（緑 ⇔ 赤紫）", "", s => s.Tint, (s, v) => s with { Tint = v });
        AddFine("植物の色（黄緑 ⇔ 青緑）", "緑の強い点（草木）だけを変えます", s => s.GreenHue, (s, v) => s with { GreenHue = v });
        AddFine("植物の鮮やかさ", "緑の強い点（草木）だけを変えます", s => s.GreenSaturation, (s, v) => s with { GreenSaturation = v });

        // 微調整は、選んでいる範囲（全体か場所）の値を出し、その値だけを変える
        void AddFine(string name, string tip, Func<FineTuning, int> get, Func<FineTuning, int, FineTuning> set) =>
            Add(FineHost, name, -100, tip, () => get(_target < 0 ? _tone : _tone.Region(_target)),
                v => _target < 0 ? (ToneSettings)set(_tone, v) : _tone.WithRegion(_target, set(_tone.Region(_target), v)));

        void Add(Panel host, string name, int min, string tip, Func<int> get, Func<int, ToneSettings> set)
        {
            var value = new TextBlock { Text = "0" };
            DockPanel.SetDock(value, Dock.Right);
            var head = new DockPanel { Margin = new Thickness(0, 8, 0, 0), Background = System.Windows.Media.Brushes.Transparent };
            head.Children.Add(value);
            head.Children.Add(new TextBlock { Text = name });
            head.ToolTip = (tip.Length > 0 ? tip + "。" : "") + "ダブルクリックで 0 に戻します";
            var slider = new Slider { Minimum = min, Maximum = 100, SmallChange = 1, LargeChange = 5, IsSnapToTickEnabled = true, TickFrequency = 1 };
            head.MouseLeftButtonDown += (_, e) => { if (e.ClickCount == 2) slider.Value = 0; };
            slider.ValueChanged += (_, _) =>
            {
                int v = (int)Math.Round(slider.Value);
                value.Text = min < 0 && v > 0 ? $"+{v}" : $"{v}";
                if (!_updatingTone) SetTone(set(v));
            };
            host.Children.Add(head);
            host.Children.Add(slider);
            _toneSliders.Add(new ToneSlider(slider, get));
        }
    }

    /// <summary>描くときに使う色。保存済みの調整と同じなら、ファイルの色をそのまま使う</summary>
    private (bool FromOriginal, ToneTransform? Tone) ToneForDrawing(PreviewCloud cloud)
    {
        if (CompareBox.IsChecked == true) return (true, null);
        if (_tone == cloud.ToneSettings && ReferenceEquals(_toneModel, cloud.ToneModel)) return (false, null);
        var t = new ToneTransform(_toneModel, _tone);
        return (true, t.IsIdentity ? null : t);
    }

    /// <summary>開いた点群に保存されている調整を、パネルに出す</summary>
    private void LoadTone()
    {
        _toneModel = _cloud?.ToneModel;
        _picking = Picking.None;
        _target = -1;
        _spot = null;
        _analyzed = false;
        CompareBox.IsChecked = false;
        _toneNote = _cloud?.ColorFileError is { } error ? $"{error}。今の色を元の色として扱います" : "";
        SetTone(_cloud?.ToneSettings ?? new(), draw: false);
    }

    private void SetTone(ToneSettings s, bool draw = true)
    {
        _tone = s;
        if (draw)
        {
            CompareBox.IsChecked = false; // 元の色を見たまま動かしても、変化が分からない
            _spot = null;
            _toneNote = "";
        }
        UpdateTone();
        if (!draw) return;
        if (ColorBox.SelectedIndex != 0) ColorBox.SelectedIndex = 0; // 描き直しも行われる
        else RequestRender();
    }

    /// <summary>パネルの表示を、今の状態に合わせる</summary>
    private void UpdateTone()
    {
        _updatingTone = true;
        BaseBox.Items.Clear();
        BaseBox.Items.Add("全体の中間");
        for (int r = 0; _toneModel is { Regions: > 1 } && r < _toneModel.Regions; r++) BaseBox.Items.Add($"場所 {r + 1}（{_toneModel!.Area[r] / 1e6:0.0#} km²）");
        BaseBox.SelectedIndex = Math.Min(_tone.BaseRegion + 1, BaseBox.Items.Count - 1);
        TargetBox.Items.Clear();
        TargetBox.Items.Add("全体");
        for (int r = 0; r < BaseBox.Items.Count - 1; r++) TargetBox.Items.Add((_tone.Region(r).IsZero ? "" : "● ") + BaseBox.Items[r + 1]); // ● は調整あり
        _target = Math.Min(_target, TargetBox.Items.Count - 2);
        TargetBox.SelectedIndex = _target + 1;
        foreach (var t in _toneSliders) t.Slider.Value = t.Get();
        _updatingTone = false;

        ToneContent.IsEnabled = _cloud != null && !ToneBusy;
        HarmonizePanel.IsEnabled = _toneModel != null;
        AnalyzeButton.Content = _analyzing ? "探しています…" : _toneModel != null ? "境目を探し直す" : "色調の境目を探す";
        var found = new List<string>();
        if (_toneModel is { Regions: > 1 } m) found.Add($"色調の違う場所 {m.Regions} つ");
        if (_toneModel?.Seams is { } seams) found.Add($"写真の継ぎ目 {seams.Seams.Length} 本");
        RegionText.Text = found.Count > 0 ? string.Join("、", found) + "が見つかっています"
            : _analyzed ? "境目は見つかりませんでした" : "まだ探していません（必要なければ 2 だけでも使えます）";
        TargetText.Text = _target >= 0 ? $"場所 {_target + 1} だけを変えます。全体の調整に上乗せされます"
            : _toneModel is { Regions: > 1 } ? "全体を同じように変えます" : "場所ごとの調整は、色調の違う場所が見つかると使えます";
        ZeroButton.ToolTip = _target >= 0 ? $"場所 {_target + 1} に上乗せした調整だけを 0 にします" : "全体の調整を 0 にします。場所ごとに上乗せした調整は残ります";
        MemoryButton.IsEnabled = _target < 0;
        TargetBox.IsEnabled = PickTargetButton.IsEnabled = BaseBox.IsEnabled = PickButton.IsEnabled = _toneModel is { Regions: > 1 }; // 継ぎ目だけなら、基準を選ぶ意味がない
        PickButton.Content = _picking == Picking.Base ? "取り消す" : "画面で選ぶ";
        PickTargetButton.Content = _picking == Picking.Target ? "取り消す" : "画面で選ぶ";
        Surface.Cursor = _picking != Picking.None ? Cursors.Cross : null;
        SaveToneButton.IsEnabled = ToneChanged;
        ToneStatus.Text = _toneNote.Length > 0 ? _toneNote
            : _picking == Picking.Base ? "合わせたい色調の場所をクリックしてください"
            : _picking == Picking.Target ? "調整したい場所をクリックしてください"
            : ToneChanged ? "まだ保存していません"
            : _cloud is { } c && c.ToneSettings != new ToneSettings() ? "保存した調整を表示しています" : "元の色のままです";
    }

    private void ToneBox_Click(object sender, RoutedEventArgs e)
    {
        TonePanel.Visibility = ToneBox.IsChecked == true ? Visibility.Visible : Visibility.Collapsed;
        if (TonePanel.Visibility == Visibility.Visible && ColorBox.SelectedIndex != 0) ColorBox.SelectedIndex = 0;
        if (_picking != Picking.None) { _picking = Picking.None; UpdateTone(); }
    }

    private async void Analyze_Click(object sender, RoutedEventArgs e)
    {
        if (_cloud is not { } cloud || ToneBusy) return;
        var cts = _loadCts;
        _analyzing = true;
        _toneNote = "";
        UpdateTone();
        ToneModel? model = null;
        string? error = null;
        try
        {
            var blocks = cloud.Blocks.Select(b => (b.Start, b.Count)).ToList();
            model = await Task.Run(() => ToneAnalyzer.Analyze(cloud.Positions, cloud.Original, blocks, cloud.Spacing, cts.Token));
        }
        catch (OperationCanceledException) { }
        catch (Exception ex) { error = ex.Message; }
        _analyzing = false;
        if (_closed) return;
        if (_cloud != cloud) { UpdateTone(); return; } // 探している間に別のファイルが開かれた
        _analyzed = error == null;
        if (error != null) _toneNote = $"探せませんでした: {error}";
        else if (model == null)
        {
            _toneModel = null;
            SetTone(_tone with { Strength = 0, BaseRegion = ToneSettings.Middle, Regions = [] });
            _toneNote = cloud.Spacing * 1.3f > 1 ? "撮影の区切りは見つかりませんでした。点の間隔が粗いため、写真の継ぎ目は探していません" : "撮影の区切りも、写真の継ぎ目も見つかりませんでした";
        }
        else
        {
            // 場所の分け方が前と同じなら、基準の色と場所ごとの調整を引き継ぐ。違えば番号の意味が変わるので初めからにする
            bool same = model.SameRegions(_toneModel), lost = !same && _tone.Regions.Length > 0;
            // 結果も同じなら前のものを使い続け、「保存していない」とみなさない
            if (!same || _toneModel!.Seams != null || model.Seams != null || !model.Vegetation.SequenceEqual(_toneModel.Vegetation) || !model.Other.SequenceEqual(_toneModel.Other))
                _toneModel = model;
            var tone = _tone with { Strength = _tone.Strength > 0 ? _tone.Strength : DefaultStrength };
            if (!same) _target = -1;
            SetTone(same ? tone : tone with { BaseRegion = ToneSettings.Middle, Regions = [] });
            if (lost) _toneNote = "場所の分け方が変わったので、場所ごとの調整を 0 にしました";
        }
        UpdateTone();
    }

    private void Base_Changed(object sender, SelectionChangedEventArgs e)
    {
        if (!_updatingTone && BaseBox.SelectedIndex >= 0) SetTone(_tone with { BaseRegion = BaseBox.SelectedIndex - 1 });
    }

    private void Target_Changed(object sender, SelectionChangedEventArgs e)
    {
        if (!_updatingTone && TargetBox.SelectedIndex >= 0) SetTarget(TargetBox.SelectedIndex - 1);
    }

    /// <summary>微調整の対象を選ぶ。場所を選んだら、どこなのかが分かるように少しの間そこだけを明るく見せる</summary>
    private void SetTarget(int target)
    {
        _target = target;
        _toneNote = "";
        _spotTimer.Stop();
        _spot = target >= 0 ? target : null;
        if (_spot != null) _spotTimer.Start();
        UpdateTone();
        RequestRender();
    }

    private void Pick_Click(object sender, RoutedEventArgs e) => TogglePicking(Picking.Base);
    private void PickTarget_Click(object sender, RoutedEventArgs e) => TogglePicking(Picking.Target);

    private void TogglePicking(Picking kind)
    {
        _picking = _picking == kind ? Picking.None : kind;
        _toneNote = "";
        UpdateTone();
    }

    private void PickRegion(Point p)
    {
        if (_toneModel is not { } m || PointAt(p, out _) is not { } at) return; // 点のない所なら、選び直してもらう
        int region = m.RegionAt(at.X, at.Z);
        var kind = _picking;
        _picking = Picking.None;
        if (kind == Picking.Base) SetTone(_tone with { BaseRegion = region }); else SetTarget(region);
    }

    private void Compare_Click(object sender, RoutedEventArgs e) => RequestRender();
    private void Memory_Click(object sender, RoutedEventArgs e) => SetTone(_tone.WithMemoryColor());
    private void ZeroFine_Click(object sender, RoutedEventArgs e) => SetTone(_target < 0 ? _tone.WithoutFineTuning() : _tone.WithRegion(_target, new()));
    private void ResetTone_Click(object sender, RoutedEventArgs e) => SetTone(new());

    private async void SaveTone_Click(object sender, RoutedEventArgs e)
    {
        if (_cloud is not { } cloud || ToneBusy || !ToneChanged) return;
        string wallPath = PreviewCloud.WallPathOf(cloud.Path), waterPath = PreviewCloud.WaterPathOf(cloud.Path), colorPath = ColorFile.PathOf(cloud.Path);
        var extra = new[] { wallPath, waterPath }.Where(File.Exists).ToList();
        string note = cloud.ColorFileError != null ? $"今ある {Path.GetFileName(colorPath)} は使えないので、今の色を元の色として作り直します。"
            : $"元の色は {Path.GetFileName(colorPath)} に残るので、いつでも戻せます。";
        if (DarkMessageBox.Show(this, $"{Path.GetFileName(cloud.Path)}{string.Concat(extra.Select(f => " と " + Path.GetFileName(f)))} の色を書き換えます。\n{note}",
                "色の保存", MessageBoxButton.OKCancel, MessageBoxImage.Question) != MessageBoxResult.OK || _cloud != cloud || ToneBusy) return;
        var (model, tone) = (_toneModel, _tone);
        _savingTone = true;
        SetMakeButtons(false);
        _toneNote = "保存中…";
        UpdateTone();
        try
        {
            var progress = new Progress<double>(p => { if (_savingTone) ToneStatus.Text = $"保存中… {p * 100:0}%"; });
            await Task.Run(() => cloud.SaveTone(model, tone, ((IProgress<double>)progress).Report));
            _toneNote = "保存しました";
            foreach (string file in extra)
                try
                {
                    var c = await Task.Run(() =>
                    {
                        ColorFile.Apply(file, model, tone, CancellationToken.None);
                        return PreviewCloud.Load(file, null, CancellationToken.None);
                    });
                    if (file == wallPath) _walls = c; else _water = c;
                }
                catch (Exception ex) { _toneNote = $"点群は保存しましたが、補完した点の色は変えられませんでした: {ex.Message}"; }
        }
        catch (Exception ex)
        {
            _toneNote = "";
            DarkMessageBox.Show(this, $"保存できませんでした。\n{ex.Message}", "色の保存", MessageBoxButton.OK, MessageBoxImage.Error);
        }
        finally { _savingTone = false; }
        SetMakeButtons(_cloud != null);
        UpdateTone();
        RequestRender();
    }

    /// <summary>保存していない調整があれば、捨ててよいか尋ねる</summary>
    private bool ConfirmDiscardTone() =>
        !ToneChanged || DarkMessageBox.Show(this, "色の調整を保存していません。破棄しますか？", "色の調整",
            MessageBoxButton.OKCancel, MessageBoxImage.Warning) == MessageBoxResult.OK;

    private void Window_Closing(object? sender, CancelEventArgs e)
    {
        if (_savingTone || !ConfirmDiscardTone()) e.Cancel = true; // 書き込みの途中では閉じない
    }
}
