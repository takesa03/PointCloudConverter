using System.Globalization;
using PointCloudConverter.Core;
using PointCloudConverter.Core.Las;

namespace PointCloudConverter.App.ViewModels;

/// <summary>入力ファイル一覧の 1 行。ヘッダーは追加後に別スレッドで読む</summary>
public sealed class LasFileItem : ObservableObject
{
    private bool _isSelected = true;
    private LasHeader? _header;
    private string _colorText = "…";
    private string? _error;

    public LasFileItem(string path) { Path = path; }

    public string Path { get; }
    public string Name => System.IO.Path.GetFileName(Path);

    public bool IsSelected { get => _isSelected; set => Set(ref _isSelected, value); }

    public LasHeader? Header
    {
        get => _header;
        private set
        {
            if (!Set(ref _header, value)) return;
            OnPropertyChanged(nameof(PointCountText));
            OnPropertyChanged(nameof(RangeText));
            OnPropertyChanged(nameof(IsReady));
        }
    }

    /// <summary>最初の点（自動シフト量の計算に使う）</summary>
    public Vector3d? FirstPoint { get; private set; }

    public string? Error { get => _error; private set { Set(ref _error, value); OnPropertyChanged(nameof(IsReady)); } }
    public bool IsReady => Header != null && Error == null;
    public ulong PointCount => Header?.PointCount ?? 0;

    public string PointCountText => Header == null ? (Error != null ? "エラー" : "読み込み中") :
        Header.PointCount.ToString("N0", CultureInfo.InvariantCulture);

    public string ColorText { get => _colorText; private set => Set(ref _colorText, value); }

    public string RangeText
    {
        get
        {
            if (Header == null) return Error ?? "";
            var b = Header.Bounds;
            return string.Create(CultureInfo.InvariantCulture,
                $"X {b.Min.X:0}〜{b.Max.X:0}  Y {b.Min.Y:0}〜{b.Max.Y:0}  Z {b.Min.Z:0}〜{b.Max.Z:0}");
        }
    }

    public string ToolTip => Error ?? (Header == null ? Path :
        $"{Path}\nLAS {Header.Version} 形式 {Header.PointFormat}  {Header.GeneratingSoftware}");

    /// <summary>ヘッダー・色のビット数・最初の点を読む（別スレッドから呼んでよい）</summary>
    public async Task LoadAsync()
    {
        try
        {
            var (h, color, first) = await Task.Run(() =>
            {
                var hh = LasHeader.Read(Path);
                string c = !hh.HasColor ? "なし" : LasReader.DetectColor16(hh, 10000) ? "16bit" : "8bit";
                return (hh, c, LasReader.ReadFirstPoint(hh));
            });
            FirstPoint = first;
            ColorText = color;
            Header = h;
        }
        catch (Exception ex)
        {
            ColorText = "";
            Error = ex.Message;
        }
        OnPropertyChanged(nameof(PointCountText));
        OnPropertyChanged(nameof(ToolTip));
    }
}
