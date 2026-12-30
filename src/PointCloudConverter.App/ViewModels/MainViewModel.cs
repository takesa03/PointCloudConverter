using System.Collections.ObjectModel;
using System.ComponentModel;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Text;
using System.Windows;
using System.Windows.Threading;
using Microsoft.Win32;
using PointCloudConverter.Core;
using PointCloudConverter.Core.Geo;
using PointCloudConverter.Core.Las;
using PointCloudConverter.Core.Processing;
using PointCloudConverter.Imagery;

namespace PointCloudConverter.App.ViewModels;

public sealed class MainViewModel : ObservableObject
{
    private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;
    private readonly AppSettings _settings;

    public MainViewModel(AppSettings settings)
    {
        _settings = settings;
        Files.CollectionChanged += (_, e) =>
        {
            if (e.NewItems != null) foreach (LasFileItem i in e.NewItems) i.PropertyChanged += OnFileChanged;
            if (e.OldItems != null) foreach (LasFileItem i in e.OldItems) i.PropertyChanged -= OnFileChanged;
            OnSelectionChanged();
        };
        Presets = new ObservableCollection<PresetData>(settings.Presets);

        AddFolderCommand = new RelayCommand(AddFolder, () => !IsRunning);
        AddFilesCommand = new RelayCommand(AddFiles, () => !IsRunning);
        RemoveFilesCommand = new RelayCommand(p => RemoveFiles(p as System.Collections.IList), p => !IsRunning && p is System.Collections.IList { Count: > 0 });
        ClearFilesCommand = new RelayCommand(() => Files.Clear(), () => !IsRunning && Files.Count > 0);
        SelectAllCommand = new RelayCommand(() => SetAllSelected(true), () => !IsRunning);
        SelectNoneCommand = new RelayCommand(() => SetAllSelected(false), () => !IsRunning);
        ClearCropCommand = new RelayCommand(() => UseCrop = false, () => !IsRunning);
        CropToSelectionCommand = new RelayCommand(CropToSelection, () => !IsRunning && SelectedFiles.Any(f => f.IsReady));
        BrowseOutputCommand = new RelayCommand(BrowseOutput, () => !IsRunning);
        OpenOutputFolderCommand = new RelayCommand(OpenOutputFolder, () => Directory.Exists(OutputDirectory));
        ApplyPresetCommand = new RelayCommand(() => { if (SelectedPreset != null) ApplyPreset(SelectedPreset); }, () => !IsRunning && SelectedPreset != null);
        SavePresetCommand = new RelayCommand(SavePreset, () => !IsRunning && !string.IsNullOrWhiteSpace(PresetName));
        DeletePresetCommand = new RelayCommand(DeletePreset, () => !IsRunning && SelectedPreset != null);
        RunCommand = new RelayCommand(async () => await RunAsync(), CanRun);
        CancelCommand = new RelayCommand(() => _cts?.Cancel(), () => IsRunning);

        _timer = new DispatcherTimer { Interval = TimeSpan.FromMilliseconds(250) };
        _timer.Tick += (_, _) => OnPropertyChanged(nameof(ElapsedText));

        // 前回の状態を戻す
        ApplyPreset(settings.Current);
        _useCrop = settings.UseCrop;
        _cropMinX = settings.CropMinX; _cropMinY = settings.CropMinY;
        _cropMaxX = settings.CropMaxX; _cropMaxY = settings.CropMaxY;
        _outputDirectory = settings.OutputDirectory;
        _autoFileName = settings.AutoFileName;
        _outputFileName = settings.OutputFileName;
        _format = settings.Format;
        _writeMetadata = settings.WriteMetadata;
        _completeWalls = settings.CompleteWalls;
        _completeWater = settings.CompleteWater;
        _showMapPhoto = settings.ShowMapPhoto;
        foreach (var f in settings.Files.Where(f => File.Exists(f.Path)))
            AddFile(f.Path, f.Selected);
        UpdateAutoFileName();
    }

    // ================================================================ 入力ファイル
    public ObservableCollection<LasFileItem> Files { get; } = new();
    private IEnumerable<LasFileItem> SelectedFiles => Files.Where(f => f.IsSelected);

    public RelayCommand AddFolderCommand { get; }
    public RelayCommand AddFilesCommand { get; }
    public RelayCommand RemoveFilesCommand { get; }
    public RelayCommand ClearFilesCommand { get; }
    public RelayCommand SelectAllCommand { get; }
    public RelayCommand SelectNoneCommand { get; }

    public string SelectionSummary
    {
        get
        {
            var sel = SelectedFiles.ToList();
            ulong pts = 0;
            foreach (var f in sel) pts += f.PointCount;
            int loading = Files.Count(f => f.Header == null && f.Error == null);
            return string.Create(Inv, $"選択 {sel.Count} / {Files.Count} ファイル　{pts:N0} 点") +
                   (loading > 0 ? $"（{loading} 件読み込み中）" : "");
        }
    }

    private void AddFolder()
    {
        var dlg = new OpenFolderDialog { Title = "LAS ファイルのあるフォルダ", Multiselect = true };
        if (dlg.ShowDialog() != true) return;
        foreach (var dir in dlg.FolderNames) AddFolderFiles(dir);
    }

    /// <summary>フォルダとそのサブフォルダの LAS をすべて追加する</summary>
    private void AddFolderFiles(string dir)
    {
        var files = LasFiles.FindInFolder(dir);
        int added = files.Count(f => AddFile(f, true));
        int known = files.Count - added;
        AppendLog(files.Count == 0
            ? $"{dir} とそのサブフォルダに LAS ファイルがありません"
            : $"{dir} から {added} ファイル（サブフォルダを含む）を追加しました" +
              (known > 0 ? $"。追加済みの {known} ファイルは選択し直しました" : ""));
    }

    private void AddFiles()
    {
        var dlg = new OpenFileDialog { Title = "LAS ファイル", Filter = "LAS ファイル (*.las)|*.las|すべて (*.*)|*.*", Multiselect = true };
        if (dlg.ShowDialog() != true) return;
        foreach (var f in dlg.FileNames) AddFile(f, true);
    }

    /// <summary>ドラッグ＆ドロップされたファイル・フォルダを追加する</summary>
    public void AddPaths(IEnumerable<string> paths)
    {
        if (IsRunning) return;
        foreach (var p in paths)
        {
            if (Directory.Exists(p)) AddFolderFiles(p);
            else if (File.Exists(p) && p.EndsWith(".las", StringComparison.OrdinalIgnoreCase)) AddFile(p, true);
        }
    }

    /// <summary>一覧に追加する。既にあれば選択状態だけを合わせて false を返す</summary>
    private bool AddFile(string path, bool selected)
    {
        path = Path.GetFullPath(path);
        if (Files.FirstOrDefault(f => string.Equals(f.Path, path, StringComparison.OrdinalIgnoreCase)) is { } known)
        {
            known.IsSelected = selected;
            return false;
        }
        var item = new LasFileItem(path) { IsSelected = selected };
        Files.Add(item);
        _ = item.LoadAsync();
        return true;
    }

    private void RemoveFiles(System.Collections.IList? items)
    {
        if (items == null) return;
        foreach (var i in items.OfType<LasFileItem>().ToList()) Files.Remove(i);
    }

    private void SetAllSelected(bool value) { foreach (var f in Files) f.IsSelected = value; }

    private void OnFileChanged(object? sender, PropertyChangedEventArgs e)
    {
        if (e.PropertyName is nameof(LasFileItem.IsSelected) or nameof(LasFileItem.Header) or nameof(LasFileItem.Error))
            OnSelectionChanged();
    }

    private void OnSelectionChanged()
    {
        OnPropertyChanged(nameof(SelectionSummary));
        OnPropertyChanged(nameof(AutoShiftText));
        OnPropertyChanged(nameof(PhotoHintText));
        OnPropertyChanged(nameof(MapZone));
        UpdateAutoFileName();
        CommandManagerInvalidate(); // ヘッダー読み込み完了などは入力イベントを伴わないので明示的に再評価する
    }

    // ================================================================ パラメーター
    public IReadOnlyList<Option<SubsampleOrder>> OrderOptions { get; } = new[]
    {
        new Option<SubsampleOrder>(SubsampleOrder.Input, "入力順（CloudCompare と同じ）"),
        new Option<SubsampleOrder>(SubsampleOrder.Morton, "セル順（点がやや多く残る）"),
    };
    public IReadOnlyList<Option<ShiftMode>> ShiftOptions { get; } = new[]
    {
        new Option<ShiftMode>(ShiftMode.Auto, "自動（CloudCompare の AUTO と同じ）"),
        new Option<ShiftMode>(ShiftMode.Manual, "指定"),
        new Option<ShiftMode>(ShiftMode.None, "シフトしない"),
    };
    public IReadOnlyList<Option<ColorMode>> ColorOptions { get; } = new[]
    {
        new Option<ColorMode>(ColorMode.Auto, "自動判定"),
        new Option<ColorMode>(ColorMode.Bits8, "8bit（0〜255）"),
        new Option<ColorMode>(ColorMode.Bits16, "16bit（0〜65535）"),
    };
    public IReadOnlyList<int> PrecisionOptions { get; } = Enumerable.Range(0, 7).ToArray();

    private double _spatialDistance = 0.3;
    private SubsampleOrder _order;
    private int _precision = 2;
    private ShiftMode _shiftMode;
    private string _manualShift = "0,0,0";
    private ColorMode _colorMode;

    public double SpatialDistance
    {
        get => _spatialDistance;
        set
        {
            if (value < 0) throw new ArgumentException("0 以上にしてください");
            if (Set(ref _spatialDistance, value)) UpdateAutoFileName();
            _spatialText = value.ToString("0.###", Inv);
            OnPropertyChanged(nameof(SpatialText));
        }
    }

    private string _spatialText = "0.3";
    /// <summary>入力欄の文字列。打ち込むたびに数値として確定する（"0." のような途中の入力も保つ）</summary>
    public string SpatialText
    {
        get => _spatialText;
        set
        {
            _spatialText = value;
            if (!double.TryParse(value, NumberStyles.Float, Inv, out double d) || d < 0)
                throw new ArgumentException("0 以上の数値を入れてください");
            if (Set(ref _spatialDistance, d, nameof(SpatialDistance))) UpdateAutoFileName();
        }
    }
    public SubsampleOrder Order { get => _order; set => Set(ref _order, value); }
    public int Precision { get => _precision; set => Set(ref _precision, value); }
    public ShiftMode ShiftMode
    {
        get => _shiftMode;
        set { if (Set(ref _shiftMode, value)) { OnPropertyChanged(nameof(IsManualShift)); OnPropertyChanged(nameof(AutoShiftText)); } }
    }
    public bool IsManualShift => ShiftMode == ShiftMode.Manual;
    public string ManualShift
    {
        get => _manualShift;
        set { GlobalShift.Parse(value); Set(ref _manualShift, value); }
    }
    public ColorMode ColorMode { get => _colorMode; set => Set(ref _colorMode, value); }

    // ---- 色の取り方（LAS の色 / 航空写真）
    public IReadOnlyList<Option<ColorSource>> ColorSourceOptions { get; } = new[]
    {
        new Option<ColorSource>(ColorSource.Las, "LAS の色"),
        new Option<ColorSource>(ColorSource.Photo, "航空写真（国土地理院）"),
    };
    /// <summary>0 = ファイル名から推定、1〜19 = 平面直角座標の系番号</summary>
    public IReadOnlyList<Option<int>> ZoneOptions { get; } =
        new[] { new Option<int>(0, "自動") }
            .Concat(Enumerable.Range(1, 19).Select(z => new Option<int>(z, $"{z} 系"))).ToArray();

    private ColorSource _colorSource;
    private int _zone;
    public ColorSource ColorSource
    {
        get => _colorSource;
        set { if (Set(ref _colorSource, value)) { OnPropertyChanged(nameof(IsPhotoColor)); OnPropertyChanged(nameof(UsesZone)); OnPropertyChanged(nameof(IsManualPhotoOffset)); OnPropertyChanged(nameof(PhotoHintText)); UpdateAutoFileName(); } }
    }
    public bool IsPhotoColor => ColorSource == ColorSource.Photo;
    public int Zone
    {
        get => _zone;
        set { if (Set(ref _zone, value)) { OnPropertyChanged(nameof(PhotoHintText)); OnPropertyChanged(nameof(MapZone)); } }
    }

    private bool _showMapPhoto = true;
    /// <summary>地図の背景に航空写真を敷く</summary>
    public bool ShowMapPhoto
    {
        get => _showMapPhoto;
        set { if (Set(ref _showMapPhoto, value)) OnPropertyChanged(nameof(UsesZone)); }
    }
    /// <summary>系番号を使う機能（写真の色付け、地図の背景）が有効か</summary>
    public bool UsesZone => IsPhotoColor || ShowMapPhoto;
    /// <summary>地図に使う系番号。選択を外しても変わらないよう、一覧の全ファイルから決める。0 = 分からない</summary>
    public int MapZone => Zone > 0 ? Zone
        : Files.Select(f => PlaneRectangular.GuessZoneFromFileName(f.Path)).FirstOrDefault(z => z != null) ?? 0;

    // ---- 航空写真の位置の補正
    public IReadOnlyList<Option<PhotoOffsetMode>> PhotoOffsetOptions { get; } = new[]
    {
        new Option<PhotoOffsetMode>(PhotoOffsetMode.None, "補正しない"),
        new Option<PhotoOffsetMode>(PhotoOffsetMode.Manual, "色をずらす量を指定"),
        new Option<PhotoOffsetMode>(PhotoOffsetMode.Auto, "自動で推定（試験的）"),
    };
    private PhotoOffsetMode _photoOffsetMode = PhotoOffsetMode.None;
    private string _photoOffsetText = "0,0";
    public PhotoOffsetMode PhotoOffsetMode
    {
        get => _photoOffsetMode;
        set { if (Set(ref _photoOffsetMode, value)) OnPropertyChanged(nameof(IsManualPhotoOffset)); }
    }
    public bool IsManualPhotoOffset => IsPhotoColor && PhotoOffsetMode == PhotoOffsetMode.Manual;
    /// <summary>「東,北」（m）。色を動かす量で、東・北が正</summary>
    public string PhotoOffsetText
    {
        get => _photoOffsetText;
        set { ParseOffset(value); Set(ref _photoOffsetText, value); }
    }
    private static (double, double) ParseOffset(string s)
    {
        var p = s.Split(',');
        if (p.Length != 2 || !double.TryParse(p[0], NumberStyles.Float, Inv, out double e) || !double.TryParse(p[1], NumberStyles.Float, Inv, out double n))
            throw new ArgumentException("東,北 の形で入れてください（例: 1.5,0）");
        return (e, n);
    }

    /// <summary>実際に使う系番号。決められなければ null</summary>
    private int? EffectiveZone =>
        Zone > 0 ? Zone
        : SelectedFiles.Select(f => PlaneRectangular.GuessZoneFromFileName(f.Path)).FirstOrDefault(z => z != null);

    /// <summary>航空写真の色付けの説明（系番号と最初の点の緯度経度）</summary>
    public string PhotoHintText
    {
        get
        {
            if (!IsPhotoColor) return "";
            if (EffectiveZone is not int zone) return "系番号をファイル名から推定できません。系を選んでください";
            string head = Zone > 0 ? $"{zone} 系" : $"ファイル名から {zone} 系と推定";
            var first = SelectedFiles.FirstOrDefault(f => f.IsReady);
            if (first?.FirstPoint is { } p)
            {
                var (lat, lon) = PlaneRectangular.ToLatLon(zone, p.X, p.Y);
                head += string.Create(Inv, $" → 北緯 {lat:0.0000}° 東経 {lon:0.0000}°");
            }
            return head + "。" + GsiTileStore.Credit;
        }
    }

    /// <summary>実際に使われるシフト量の説明</summary>
    public string AutoShiftText
    {
        get
        {
            switch (ShiftMode)
            {
                case ShiftMode.None: return "元の座標をそのまま使います";
                case ShiftMode.Manual: return "x,y,z をカンマ区切りで指定（例: -39000,68000,0）";
            }
            var first = SelectedFiles.FirstOrDefault(f => f.IsReady);
            if (first?.FirstPoint is not { } p) return "（ファイルを読み込むと表示）";
            return $"シフト量 {GlobalShift.Suggest(p)}（{first.Name} の最初の点から）";
        }
    }

    // ---------------------------------------------------------------- プリセット
    public ObservableCollection<PresetData> Presets { get; }
    private PresetData? _selectedPreset;
    private string _presetName = "";
    public PresetData? SelectedPreset
    {
        get => _selectedPreset;
        set
        {
            if (!Set(ref _selectedPreset, value)) return;
            if (value != null) { PresetName = value.Name; ApplyPreset(value); }
            CommandManagerInvalidate();
        }
    }
    public string PresetName { get => _presetName; set { if (Set(ref _presetName, value)) CommandManagerInvalidate(); } }
    public RelayCommand ApplyPresetCommand { get; }
    public RelayCommand SavePresetCommand { get; }
    public RelayCommand DeletePresetCommand { get; }

    private void ApplyPreset(PresetData p)
    {
        SpatialDistance = p.SpatialDistance;
        Order = p.Order;
        Precision = p.Precision;
        ShiftMode = p.ShiftMode;
        _manualShift = p.ManualShift;
        OnPropertyChanged(nameof(ManualShift));
        ColorMode = p.ColorMode;
        ColorSource = p.ColorSource;
        Zone = p.Zone;
        PhotoOffsetMode = p.PhotoOffsetMode;
        try { PhotoOffsetText = p.PhotoOffset; } catch (ArgumentException) { PhotoOffsetText = "0,0"; }
    }

    private PresetData CurrentAsPreset(string name) => new()
    {
        Name = name, SpatialDistance = SpatialDistance, Order = Order, Precision = Precision,
        ShiftMode = ShiftMode, ManualShift = ManualShift, ColorMode = ColorMode,
        ColorSource = ColorSource, Zone = Zone, PhotoOffsetMode = PhotoOffsetMode, PhotoOffset = PhotoOffsetText,
    };

    private void SavePreset()
    {
        var name = PresetName.Trim();
        var p = CurrentAsPreset(name);
        int i = Presets.ToList().FindIndex(x => x.Name == name);
        if (i >= 0) Presets[i] = p; else Presets.Add(p);
        _selectedPreset = p;
        OnPropertyChanged(nameof(SelectedPreset));
    }

    private void DeletePreset()
    {
        if (SelectedPreset == null) return;
        Presets.Remove(SelectedPreset);
        _selectedPreset = null;
        OnPropertyChanged(nameof(SelectedPreset));
    }

    // ---------------------------------------------------------------- 切り抜き
    private bool _useCrop;
    private double _cropMinX, _cropMinY, _cropMaxX, _cropMaxY;
    public bool UseCrop { get => _useCrop; set { if (Set(ref _useCrop, value)) CropChanged(); } }
    public double CropMinX { get => _cropMinX; set { if (Set(ref _cropMinX, value)) CropChanged(); } }
    public double CropMinY { get => _cropMinY; set { if (Set(ref _cropMinY, value)) CropChanged(); } }
    public double CropMaxX { get => _cropMaxX; set { if (Set(ref _cropMaxX, value)) CropChanged(); } }
    public double CropMaxY { get => _cropMaxY; set { if (Set(ref _cropMaxY, value)) CropChanged(); } }
    public RelayCommand ClearCropCommand { get; }
    public RelayCommand CropToSelectionCommand { get; }

    /// <summary>地図とやり取りする切り抜き範囲（使わないときは null）</summary>
    public Rect2d? CropRect
    {
        get => UseCrop ? new Rect2d(Math.Min(CropMinX, CropMaxX), Math.Min(CropMinY, CropMaxY),
                                    Math.Max(CropMinX, CropMaxX), Math.Max(CropMinY, CropMaxY)) : null;
        set
        {
            SetCrop(value);
            // 地図で囲んだ範囲のファイルが選ばれていないと変換できない・欠けるので、選択に加える
            if (value is { } c) SelectFilesIn(FilesIn(c, 0).Where(f => !f.IsSelected).ToList());
        }
    }

    /// <summary>範囲と縦横とも margin（m）より多く重なるファイル</summary>
    private IEnumerable<LasFileItem> FilesIn(Rect2d c, double margin) => Files.Where(f => f.IsReady && f.Header!.Bounds is var b &&
        Math.Min(b.Max.X, c.MaxX) - Math.Max(b.Min.X, c.MinX) > margin &&
        Math.Min(b.Max.Y, c.MaxY) - Math.Max(b.Min.Y, c.MinY) > margin);

    private void SelectFilesIn(IReadOnlyList<LasFileItem> files)
    {
        if (files.Count == 0) return;
        foreach (var f in files) f.IsSelected = true;
        AppendLog($"切り抜き範囲にかかる {files.Count} ファイルを選択しました: {NamesOf(files)}");
    }

    private static string NamesOf(IReadOnlyList<LasFileItem> files) =>
        string.Join("、", files.Take(5).Select(f => f.Name)) + (files.Count > 5 ? $" ほか {files.Count - 5} 件" : "");

    /// <summary>切り抜き範囲に選択中のファイルがあるか確かめる。なければ知らせて、変換をやめるなら false</summary>
    private bool CheckCrop()
    {
        if (CropRect is not { } c) return true;
        var inside = FilesIn(c, 0).ToList();
        if (inside.Any(f => f.IsSelected))
        {
            // 「選択タイルの範囲にする」は 1 m 単位に広げるので、隣と 1 m までの重なりは数えない
            var rest = FilesIn(c, 1).Where(f => !f.IsSelected).ToList();
            if (rest.Count > 0) AppendLog($"注意: 切り抜き範囲にかかる {rest.Count} ファイルは選択されていないため、その部分は出力されません: {NamesOf(rest)}");
            return true;
        }
        if (inside.Count == 0)
        {
            DarkMessageBox.Show("切り抜き範囲に、一覧のファイルのデータがありません。\n地図で範囲を指定し直すか、「解除」を押してください。", "切り抜き範囲の確認",
                MessageBoxButton.OK, MessageBoxImage.Warning);
            return false;
        }
        if (DarkMessageBox.Show($"切り抜き範囲にかかるファイルが選択されていません。\n{NamesOf(inside)}\n\n選択に加えて変換しますか？", "切り抜き範囲の確認",
                MessageBoxButton.OKCancel, MessageBoxImage.Question) != MessageBoxResult.OK) return false;
        SelectFilesIn(inside);
        return true;
    }

    private void SetCrop(Rect2d? value)
    {
        if (value is { } r)
        {
            _cropMinX = r.MinX; _cropMinY = r.MinY; _cropMaxX = r.MaxX; _cropMaxY = r.MaxY;
            OnPropertyChanged(nameof(CropMinX)); OnPropertyChanged(nameof(CropMinY));
            OnPropertyChanged(nameof(CropMaxX)); OnPropertyChanged(nameof(CropMaxY));
            _useCrop = true;
        }
        else _useCrop = false;
        CropChanged();
    }

    private void CropChanged()
    {
        OnPropertyChanged(nameof(CropRect));
        OnPropertyChanged(nameof(UseCrop));
        UpdateAutoFileName();
    }

    private void CropToSelection()
    {
        var b = Bounds3d.Empty;
        foreach (var f in SelectedFiles) if (f.Header != null) b.Encapsulate(f.Header.Bounds);
        if (!b.IsEmpty) SetCrop(new Rect2d(Math.Floor(b.Min.X), Math.Floor(b.Min.Y), Math.Ceiling(b.Max.X), Math.Ceiling(b.Max.Y)));
    }

    // ================================================================ 出力
    private string _outputDirectory = "";
    private string _outputFileName = "";
    private bool _autoFileName = true;
    public string OutputDirectory { get => _outputDirectory; set { if (Set(ref _outputDirectory, value)) CommandManagerInvalidate(); } }
    public string OutputFileName { get => _outputFileName; set { if (Set(ref _outputFileName, value)) CommandManagerInvalidate(); } }
    public bool AutoFileName { get => _autoFileName; set { if (Set(ref _autoFileName, value)) UpdateAutoFileName(); } }

    public IReadOnlyList<Option<OutputFormat>> FormatOptions { get; } = new[]
    {
        new Option<OutputFormat>(OutputFormat.Pcb, "PCB（ビューア用バイナリ）"),
        new Option<OutputFormat>(OutputFormat.Txt, "TXT（ASC テキスト）"),
        new Option<OutputFormat>(OutputFormat.Both, "PCB と TXT の両方"),
    };
    private OutputFormat _format = OutputFormat.Pcb;
    public OutputFormat Format
    {
        get => _format;
        set { if (Set(ref _format, value)) UpdateAutoFileName(); }
    }

    private bool _completeWalls;
    public bool CompleteWalls { get => _completeWalls; set => Set(ref _completeWalls, value); }
    private bool _completeWater;
    public bool CompleteWater { get => _completeWater; set => Set(ref _completeWater, value); }

    private bool _writeMetadata = true;
    /// <summary>入力・設定・結果をまとめたテキストも書き出す</summary>
    public bool WriteMetadata { get => _writeMetadata; set => Set(ref _writeMetadata, value); }

    private static string ExtensionOf(OutputFormat f) => f == OutputFormat.Txt ? ".txt" : ".pcb";
    public RelayCommand BrowseOutputCommand { get; }
    public RelayCommand OpenOutputFolderCommand { get; }

    /// <summary>既存のファイル名に合わせて「フォルダ名_export_間引き距離.txt」にする（例: fsw_export_0.3.txt）</summary>
    private void UpdateAutoFileName()
    {
        if (!AutoFileName) return;
        var dirs = SelectedFiles.Select(f => Path.GetFileName(Path.GetDirectoryName(f.Path)) ?? "").Distinct().ToList();
        string prefix = dirs.Count == 1 && dirs[0].Length > 0 ? dirs[0] : "pointcloud";
        string d = SpatialDistance > 0 ? SpatialDistance.ToString("0.0##", Inv) : "all";
        OutputFileName = $"{prefix}_export_{d}{(IsPhotoColor ? "_photo" : "")}{(UseCrop ? "_crop" : "")}{ExtensionOf(Format)}";
    }

    private void BrowseOutput()
    {
        var dlg = new OpenFolderDialog { Title = "出力先フォルダ" };
        if (Directory.Exists(OutputDirectory)) dlg.InitialDirectory = OutputDirectory;
        if (dlg.ShowDialog() == true) OutputDirectory = dlg.FolderName;
    }

    private void OpenOutputFolder()
    {
        var path = OutputPath;
        if (File.Exists(path)) Process.Start("explorer.exe", $"/select,\"{path}\"");
        else if (Directory.Exists(OutputDirectory)) Process.Start("explorer.exe", $"\"{OutputDirectory}\"");
    }

    /// <summary>今の出力名の .pcb（なければ null）</summary>
    public string? ExistingPcb
    {
        get
        {
            if (string.IsNullOrWhiteSpace(OutputDirectory) || string.IsNullOrWhiteSpace(OutputFileName)) return null;
            var path = Path.ChangeExtension(OutputPath, ".pcb");
            return File.Exists(path) ? path : null;
        }
    }

    private string OutputPath
    {
        get
        {
            // 拡張子は出力形式に合わせる（.txt / .pcb 以外の拡張子は名前の一部とみなす）
            var name = OutputFileName.Trim();
            var ext = Path.GetExtension(name);
            if (ext.Equals(".txt", StringComparison.OrdinalIgnoreCase) || ext.Equals(".pcb", StringComparison.OrdinalIgnoreCase))
                name = name[..^ext.Length];
            return name.Length == 0 ? "" : Path.Combine(OutputDirectory, name + ExtensionOf(Format));
        }
    }

    // ================================================================ 実行
    private CancellationTokenSource? _cts;
    private readonly DispatcherTimer _timer;
    private readonly Stopwatch _elapsed = new();
    private bool _isRunning;
    private string _stage = "待機中";
    private double _progress;
    private readonly StringBuilder _log = new();

    public bool IsRunning
    {
        get => _isRunning;
        private set { if (Set(ref _isRunning, value)) CommandManagerInvalidate(); }
    }
    public string Stage { get => _stage; private set => Set(ref _stage, value); }
    public double Progress { get => _progress; private set => Set(ref _progress, value); }
    public string ElapsedText => _elapsed.Elapsed.ToString(@"mm\:ss", Inv);
    public string Log => _log.ToString();
    public RelayCommand RunCommand { get; }
    public RelayCommand CancelCommand { get; }

    private void CommandManagerInvalidate()
    {
        System.Windows.Input.CommandManager.InvalidateRequerySuggested();
        OnPropertyChanged(nameof(RunBlockedText));
    }

    private bool CanRun() => !IsRunning && RunBlockedText.Length == 0;

    /// <summary>「変換開始」を押せない理由。押せるとき・実行中は空</summary>
    public string RunBlockedText
    {
        get
        {
            if (IsRunning) return "";
            if (Files.Count == 0) return "入力ファイルを追加してください";
            if (!SelectedFiles.Any()) return "使うファイルが選ばれていません";
            int bad = SelectedFiles.Count(f => f.Error != null);
            if (bad > 0) return $"読めないファイルが {bad} 件選ばれています";
            int loading = SelectedFiles.Count(f => !f.IsReady);
            if (loading > 0) return $"ファイルの情報を読み込み中（残り {loading} 件）";
            if (string.IsNullOrWhiteSpace(OutputDirectory)) return "出力先フォルダを指定してください";
            if (string.IsNullOrWhiteSpace(OutputFileName)) return "出力ファイル名を入れてください";
            return "";
        }
    }

    private void AppendLog(string line)
    {
        _log.AppendLine($"[{DateTime.Now:HH:mm:ss}] {line}");
        OnPropertyChanged(nameof(Log));
    }

    private async Task RunAsync()
    {
        if (!CheckCrop()) return;
        string output = OutputPath;
        var target = new ConvertOptions { OutputPath = output, Format = Format };
        // 前の変換で作った壁と水面のファイルも、上書き（補完しないときは削除）される
        var existing = target.OutputFiles.Append(target.WallFile).Append(target.WaterFile).Where(File.Exists).ToList();
        if (existing.Count > 0 &&
            DarkMessageBox.Show($"{string.Join("\n", existing)}\nは既にあります。上書きしますか？", "上書きの確認",
                MessageBoxButton.OKCancel, MessageBoxImage.Warning) != MessageBoxResult.OK)
            return;

        var options = new ConvertOptions
        {
            InputFiles = SelectedFiles.Select(f => f.Path).ToList(),
            OutputPath = output,
            Format = Format,
            WriteMetadata = WriteMetadata,
            CompleteWalls = CompleteWalls,
            CompleteWater = CompleteWater,
            SpatialDistance = SpatialDistance,
            SubsampleOrder = Order,
            Precision = Precision,
            ShiftMode = ShiftMode,
            ManualShift = ShiftMode == ShiftMode.Manual ? GlobalShift.Parse(ManualShift) : Vector3d.Zero,
            ColorMode = ColorMode,
            Crop = CropRect,
        };
        if (IsPhotoColor)
        {
            if (EffectiveZone is not int zone)
            {
                DarkMessageBox.Show("平面直角座標の系番号をファイル名から推定できません。「系」を選んでください。", "航空写真の色付け",
                    MessageBoxButton.OK, MessageBoxImage.Warning);
                return;
            }
            options.Colorizer = new GsiPhotoColorizer(zone)
            {
                OffsetMode = PhotoOffsetMode,
                ManualOffset = PhotoOffsetMode == PhotoOffsetMode.Manual ? ParseOffset(PhotoOffsetText) : (0, 0),
            };
        }

        // LAS の色を使うときも、水面の色だけは写真から取る。系が分からなければ周りの点の色になる
        if (CompleteWater && !IsPhotoColor && EffectiveZone is int waterZone) options.WaterPhoto = new GsiPhotoColorizer(waterZone);

        AppendLog(string.Create(Inv,
            $"開始: {options.InputFiles.Count} ファイル、間引き {SpatialDistance} m、小数 {Precision} 桁{(UseCrop ? "、切り抜きあり" : "")} → {output}"));
        _cts = new CancellationTokenSource();
        IsRunning = true;
        Progress = 0;
        _elapsed.Restart();
        _timer.Start();
        var progress = new Progress<ConvertProgress>(p =>
        {
            Stage = p.Stage;
            Progress = p.Fraction * 100;
            if (p.Message != null) AppendLog(p.Message);
        });
        try
        {
            var token = _cts.Token;
            var r = await Task.Run(() => new ConvertJob(options, progress).Run(token));
            foreach (var w in r.Warnings) AppendLog("警告: " + w);
            AppendLog(string.Create(Inv,
                $"完了: 入力 {r.InputPoints:N0} 点{(r.CroppedOut > 0 ? $"（切り抜きで除外 {r.CroppedOut:N0}）" : "")} → 出力 {r.OutputPoints:N0} 点（{100.0 * r.OutputPoints / Math.Max(1, r.InputPoints - r.CroppedOut):0.0}%）"));
            AppendLog($"　範囲 {r.OutputBounds}");
            AppendLog(string.Create(Inv,
                $"　時間 読み込み・間引き {r.ReadTime.TotalSeconds:0.0}s / 書き出し {r.WriteTime.TotalSeconds:0.0}s"));
            Stage = "完了";
        }
        catch (OperationCanceledException)
        {
            AppendLog("中断しました");
            Stage = "中断";
            Progress = 0;
        }
        catch (Exception ex)
        {
            AppendLog("エラー: " + ex.Message);
            Stage = "エラー";
            DarkMessageBox.Show(ex.Message, "変換できませんでした", MessageBoxButton.OK, MessageBoxImage.Error);
        }
        finally
        {
            _elapsed.Stop();
            _timer.Stop();
            OnPropertyChanged(nameof(ElapsedText));
            _cts.Dispose();
            _cts = null;
            IsRunning = false;
            // 数 GB の作業領域をすぐに返す
            GC.Collect(GC.MaxGeneration, GCCollectionMode.Aggressive, blocking: true, compacting: true);
        }
    }

    // ================================================================ 保存
    public void SaveSettings(double width, double height)
    {
        _settings.Files = Files.Select(f => new FileEntry { Path = f.Path, Selected = f.IsSelected }).ToList();
        _settings.Current = CurrentAsPreset("(現在)");
        _settings.UseCrop = UseCrop;
        _settings.CropMinX = CropMinX; _settings.CropMinY = CropMinY;
        _settings.CropMaxX = CropMaxX; _settings.CropMaxY = CropMaxY;
        _settings.OutputDirectory = OutputDirectory;
        _settings.OutputFileName = OutputFileName;
        _settings.AutoFileName = AutoFileName;
        _settings.Format = Format;
        _settings.WriteMetadata = WriteMetadata;
        _settings.CompleteWalls = CompleteWalls;
        _settings.CompleteWater = CompleteWater;
        _settings.ShowMapPhoto = ShowMapPhoto;
        _settings.Presets = Presets.ToList();
        _settings.WindowWidth = width;
        _settings.WindowHeight = height;
        _settings.Save();
    }

    public void CancelIfRunning() => _cts?.Cancel();
}
