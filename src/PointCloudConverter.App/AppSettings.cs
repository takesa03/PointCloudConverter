using System.Globalization;
using System.IO;
using System.Text.Json;
using System.Text.Json.Serialization;
using PointCloudConverter.Core;
using PointCloudConverter.Core.Processing;
using PointCloudConverter.Imagery;

namespace PointCloudConverter.App;

/// <summary>点の色をどこから取るか</summary>
public enum ColorSource { Las, Photo }

/// <summary>パラメーターの組み合わせ（プリセット）</summary>
public sealed class PresetData
{
    public string Name { get; set; } = "";
    public double SpatialDistance { get; set; } = 0.3;
    public int Precision { get; set; } = 2;
    public SubsampleOrder Order { get; set; } = SubsampleOrder.Input;
    public ShiftMode ShiftMode { get; set; } = ShiftMode.Auto;
    public string ManualShift { get; set; } = "0,0,0";
    public ColorMode ColorMode { get; set; } = ColorMode.Auto;
    public ColorSource ColorSource { get; set; } = ColorSource.Las;
    /// <summary>平面直角座標の系番号（0 = ファイル名から推定）</summary>
    public int Zone { get; set; }
    /// <summary>航空写真の位置の補正（既定は補正しない）</summary>
    public PhotoOffsetMode PhotoOffsetMode { get; set; } = PhotoOffsetMode.None;
    /// <summary>補正を指定するときに色を動かす量「東,北」（m、東・北が正）</summary>
    public string PhotoOffset { get; set; } = "0,0";

    public override string ToString() => Name;
}

public sealed class FileEntry
{
    public string Path { get; set; } = "";
    public bool Selected { get; set; } = true;
}

/// <summary>前回の状態とプリセット。exe と同じフォルダの settings.json に保存する</summary>
public sealed class AppSettings
{
    /// <summary>設定の形の版。1 = PhotoOffset が「色を動かす量」。書かれていない古い設定（0）は「色を取る写真の位置」で、符号が逆</summary>
    public int Version { get; set; }
    private const int CurrentVersion = 1;

    public List<FileEntry> Files { get; set; } = new();
    public PresetData Current { get; set; } = new() { Name = "(現在)" };
    public bool UseCrop { get; set; }
    public double CropMinX { get; set; }
    public double CropMinY { get; set; }
    public double CropMaxX { get; set; }
    public double CropMaxY { get; set; }
    public string OutputDirectory { get; set; } = "";
    public string OutputFileName { get; set; } = "";
    public bool AutoFileName { get; set; } = true;
    /// <summary>出力形式（既定は ビューア用バイナリ .pcb）</summary>
    public OutputFormat Format { get; set; } = OutputFormat.Pcb;
    /// <summary>地図の背景に航空写真を敷く</summary>
    public bool ShowMapPhoto { get; set; } = true;
    /// <summary>メタ情報のテキストも書き出す</summary>
    public bool WriteMetadata { get; set; } = true;
    public bool CompleteWalls { get; set; }
    public bool CompleteWater { get; set; }
    /// <summary>表示確認の「高さ」の色分けを、ファイルの高低差に合わせる。false なら下の範囲（標高 m）に固定</summary>
    public bool PreviewHeightAuto { get; set; } = true;
    public float PreviewHeightMin { get; set; }
    public float PreviewHeightMax { get; set; }
    /// <summary>固定の範囲から外れた点を表示しない</summary>
    public bool PreviewHideOutside { get; set; }
    public List<PresetData> Presets { get; set; } = new();
    public double WindowWidth { get; set; } = 1400;
    public double WindowHeight { get; set; } = 900;

    private static readonly JsonSerializerOptions Json = new()
    {
        WriteIndented = true,
        Converters = { new JsonStringEnumConverter() },
    };

    public static string FilePath => Path.Combine(AppContext.BaseDirectory, "settings.json");

    public static AppSettings Load()
    {
        try
        {
            if (File.Exists(FilePath))
            {
                var s = JsonSerializer.Deserialize<AppSettings>(File.ReadAllText(FilePath), Json);
                if (s == null) return CreateDefault();
                if (s.Version < 1)
                    foreach (var p in s.Presets.Append(s.Current)) p.PhotoOffset = Negate(p.PhotoOffset);
                s.Version = CurrentVersion;
                // ビューアが移動したので、旧フォルダを出力先にしていたら新しいフォルダへ
                if (string.Equals(s.OutputDirectory?.TrimEnd('\\'), OldViewerData, StringComparison.OrdinalIgnoreCase)
                    && !Directory.Exists(OldViewerData) && Directory.Exists(ViewerData))
                    s.OutputDirectory = ViewerData;
                return s;
            }
        }
        catch (Exception ex) when (ex is IOException or JsonException or UnauthorizedAccessException)
        {
            // 壊れていたら既定値で始める（元のファイルは残す）
            try { File.Copy(FilePath, FilePath + ".bad", overwrite: true); } catch (IOException) { }
        }
        return CreateDefault();
    }

    /// <summary>「東,北」の符号を逆にする。読めなければそのまま返す</summary>
    private static string Negate(string s)
    {
        var inv = CultureInfo.InvariantCulture;
        var p = s?.Split(',') ?? [];
        return p.Length == 2 && double.TryParse(p[0], NumberStyles.Float, inv, out double e) && double.TryParse(p[1], NumberStyles.Float, inv, out double n)
            ? string.Create(inv, $"{0 - e},{0 - n}") : s ?? "0,0";
    }

    public void Save()
    {
        try { File.WriteAllText(FilePath, JsonSerializer.Serialize(this, Json)); }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException) { }
    }

    /// <summary>点群ビューア（PointCloudViewerVR）のデータフォルダ</summary>
    public const string ViewerData = @"D:\Original\Claude\PointCloudViewerVR\PointCloudData";
    private const string OldViewerData = @"D:\Original\unity\FSW_PointCloudVR\PointCloudData";

    private static AppSettings CreateDefault()
    {
        return new AppSettings
        {
            Version = CurrentVersion,
            OutputDirectory = Directory.Exists(ViewerData) ? ViewerData : Environment.GetFolderPath(Environment.SpecialFolder.MyDocuments),
            Presets =
            {
                new PresetData { Name = "標準 0.3 m", SpatialDistance = 0.3 },
                new PresetData { Name = "高密度 0.25 m", SpatialDistance = 0.25 },
                new PresetData { Name = "軽量 0.5 m", SpatialDistance = 0.5 },
                new PresetData { Name = "確認用 1.0 m", SpatialDistance = 1.0 },
            },
        };
    }
}
