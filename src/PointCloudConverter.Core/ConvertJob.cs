using System.Buffers.Binary;
using System.Diagnostics;
using PointCloudConverter.Core.IO;
using PointCloudConverter.Core.Las;
using PointCloudConverter.Core.Processing;

namespace PointCloudConverter.Core;

public enum ColorMode
{
    /// <summary>ファイルごとに先頭の点を調べ、255 を超える値があれば 16bit とみなす</summary>
    Auto,
    Bits8,
    Bits16,
}

public enum OutputFormat
{
    /// <summary>ビューア用バイナリ .pcb（ブロック分割・シャッフル済み）</summary>
    Pcb,
    /// <summary>CloudCompare 互換の ASC テキスト .txt</summary>
    Txt,
    /// <summary>.pcb と .txt の両方</summary>
    Both,
}

/// <summary>変換の設定。既定値は fsw の export*.cmd と同じ（SPATIAL 0.3、PREC 2、GLOBAL_SHIFT AUTO）</summary>
public sealed class ConvertOptions
{
    public List<string> InputFiles { get; set; } = new();
    /// <summary>出力ファイル。拡張子は Format に合わせて付け替える（Both なら .txt と .pcb の 2 つ）</summary>
    public string OutputPath { get; set; } = "";
    public OutputFormat Format { get; set; } = OutputFormat.Pcb;
    /// <summary>.pcb のブロックの一辺（m）。ビューアの blockSize と同じ 100 にする</summary>
    public float PcbCellSize { get; set; } = PcbWriter.DefaultCellSize;

    /// <summary>実際に書き出すファイル（.txt、.pcb の順）</summary>
    public IReadOnlyList<string> OutputFiles => Format switch
    {
        OutputFormat.Txt => new[] { Path.ChangeExtension(OutputPath, ".txt") },
        OutputFormat.Pcb => new[] { Path.ChangeExtension(OutputPath, ".pcb") },
        _ => new[] { Path.ChangeExtension(OutputPath, ".txt"), Path.ChangeExtension(OutputPath, ".pcb") },
    };
    /// <summary>間引きの最小距離（m）。0 なら間引かない</summary>
    public double SpatialDistance { get; set; } = 0.3;
    /// <summary>間引きで点を調べる順番（既定は CloudCompare と同じ入力順）</summary>
    public SubsampleOrder SubsampleOrder { get; set; } = SubsampleOrder.Input;
    /// <summary>座標の小数桁数</summary>
    public int Precision { get; set; } = 2;
    public ShiftMode ShiftMode { get; set; } = ShiftMode.Auto;
    public Vector3d ManualShift { get; set; }
    public ColorMode ColorMode { get; set; } = ColorMode.Auto;
    /// <summary>間引いたあとの点に色を付け直す処理（航空写真など）。null なら LAS の色のまま</summary>
    public IPointColorizer? Colorizer { get; set; }
    /// <summary>切り抜き範囲（元の座標系の XY）。null なら全体</summary>
    public Rect2d? Crop { get; set; }
    /// <summary>並列処理の単位とする水平ブロックの一辺（m）</summary>
    public double BucketSize { get; set; } = 50;
    public int MaxParallelism { get; set; } = Environment.ProcessorCount;
}

public sealed record ConvertProgress(string Stage, double Fraction, string? Message = null);

public sealed class ConvertResult
{
    public long InputPoints { get; init; }
    public long CroppedOut { get; init; }
    public long OutputPoints { get; init; }
    public Vector3d Shift { get; init; }
    /// <summary>出力した点の範囲（シフト後の座標）</summary>
    public Bounds3d OutputBounds { get; init; }
    public TimeSpan ReadTime { get; init; }
    public TimeSpan SubsampleTime { get; init; }
    public TimeSpan ColorizeTime { get; init; }
    public TimeSpan WriteTime { get; init; }
    public List<string> Warnings { get; init; } = new();
}

/// <summary>
/// LAS 群を読み込み、座標シフト → 統合 → 間引き → ASC 書き出しを行う。
/// CloudCompare の次のコマンドと同等:
///   -O -GLOBAL_SHIFT AUTO a.las -O ... -DROP_GLOBAL_SHIFT -MERGE_CLOUDS
///   -SS SPATIAL d -REMOVE_ALL_SFS -C_EXPORT_FMT ASC -PREC n -SAVE_CLOUDS FILE out.txt
/// </summary>
public sealed class ConvertJob
{
    private readonly ConvertOptions _o;
    private readonly IProgress<ConvertProgress>? _progress;

    public ConvertJob(ConvertOptions options, IProgress<ConvertProgress>? progress = null)
    {
        _o = options;
        _progress = progress;
    }

    public ConvertResult Run(CancellationToken cancel = default)
    {
        if (_o.InputFiles.Count == 0) throw new ArgumentException("入力ファイルがありません");
        if (string.IsNullOrWhiteSpace(_o.OutputPath)) throw new ArgumentException("出力ファイルを指定してください");
        if (_o.SpatialDistance < 0) throw new ArgumentException("間引き距離は 0 以上にしてください");
        var warnings = new List<string>();

        // 1. ヘッダー
        Report("ヘッダー読み込み", 0);
        var headers = _o.InputFiles.Select(LasHeader.Read).ToList();

        // 2. シフト量
        Vector3d shift = _o.ShiftMode switch
        {
            ShiftMode.Manual => _o.ManualShift,
            ShiftMode.None => Vector3d.Zero,
            _ => GlobalShift.Suggest(headers.Select(LasReader.ReadFirstPoint).FirstOrDefault(p => p != null)
                                     ?? headers[0].Bounds.Min),
        };
        Report("ヘッダー読み込み", 1, $"シフト量 {shift}");

        // 切り抜き範囲にかからないファイルは読まない（シフト量は全ファイルから決めたものを使う）
        if (_o.Crop is { } c0)
        {
            int before = headers.Count;
            headers = headers.Where(h => h.Bounds.Max.X >= c0.MinX && h.Bounds.Min.X <= c0.MaxX &&
                                         h.Bounds.Max.Y >= c0.MinY && h.Bounds.Min.Y <= c0.MaxY).ToList();
            if (headers.Count == 0) throw new InvalidOperationException("切り抜き範囲が入力ファイルの範囲と重なりません");
            if (headers.Count < before) Report("ヘッダー読み込み", 1, $"切り抜き範囲にかかる {headers.Count} / {before} ファイルを読みます");
        }

        // 3. 全体の範囲（シフト後）と格子
        var bounds = Bounds3d.Empty;
        foreach (var h in headers) bounds.Encapsulate(h.Bounds);
        if (_o.Crop is { } crop)
        {
            bounds = new Bounds3d(
                new(Math.Max(bounds.Min.X, crop.MinX), Math.Max(bounds.Min.Y, crop.MinY), bounds.Min.Z),
                new(Math.Min(bounds.Max.X, crop.MaxX), Math.Min(bounds.Max.Y, crop.MaxY), bounds.Max.Z));
            if (bounds.Min.X > bounds.Max.X || bounds.Min.Y > bounds.Max.Y)
                throw new InvalidOperationException("切り抜き範囲が入力ファイルの範囲と重なりません");
        }
        var shifted = bounds.Offset(shift);
        double cell = _o.SpatialDistance > 0 ? _o.SpatialDistance : _o.BucketSize;
        var grid = new CellGrid(shifted, cell, _o.BucketSize);

        // 4. 読み込みとバケット分け
        var sw = Stopwatch.StartNew();
        var segments = new List<PointChunkList>?[grid.BucketCount];
        var perFile = new (int file, PointChunkList?[] buckets)[headers.Count];
        long totalBytes = headers.Sum(h => (long)h.PointCount * h.PointRecordLength), readBytes = 0;
        long inputPoints = 0, croppedOut = 0;
        var colorInfo = new string[headers.Count];

        var po = new ParallelOptions { MaxDegreeOfParallelism = Math.Min(_o.MaxParallelism, 8), CancellationToken = cancel };
        Parallel.For(0, headers.Count, po, fi =>
        {
            var h = headers[fi];
            bool color16 = _o.ColorMode switch
            {
                ColorMode.Bits16 => true,
                ColorMode.Bits8 => false,
                _ => LasReader.DetectColor16(h),
            };
            colorInfo[fi] = !h.HasColor ? "色なし" : color16 ? "16bit" : "8bit";
            var local = new PointChunkList?[grid.BucketCount];
            long cropped = 0;
            int rec = h.PointRecordLength, rgb = h.RgbOffset;
            double sx = h.Scale.X, sy = h.Scale.Y, sz = h.Scale.Z;
            double ox = h.Offset.X, oy = h.Offset.Y, oz = h.Offset.Z;
            var crop = _o.Crop;
            ulong n = LasReader.ReadChunks(h, 1 << 18, (span, count) =>
            {
                for (int i = 0; i < count; i++)
                {
                    var r = span.Slice(i * rec, rec);
                    double x = BinaryPrimitives.ReadInt32LittleEndian(r) * sx + ox;
                    double y = BinaryPrimitives.ReadInt32LittleEndian(r[4..]) * sy + oy;
                    double z = BinaryPrimitives.ReadInt32LittleEndian(r[8..]) * sz + oz;
                    if (crop is { } c && !c.Contains(x, y)) { cropped++; continue; }
                    byte cr = 255, cg = 255, cb = 255;
                    if (rgb >= 0)
                    {
                        var col = r.Slice(rgb, 6);
                        int vr = BinaryPrimitives.ReadUInt16LittleEndian(col);
                        int vg = BinaryPrimitives.ReadUInt16LittleEndian(col[2..]);
                        int vb = BinaryPrimitives.ReadUInt16LittleEndian(col[4..]);
                        if (color16) { vr >>= 8; vg >>= 8; vb >>= 8; }
                        cr = (byte)Math.Min(vr, 255); cg = (byte)Math.Min(vg, 255); cb = (byte)Math.Min(vb, 255);
                    }
                    // CloudCompare と同じく、double で計算してシフトしてから float にする
                    var p = new CloudPoint((float)(x + shift.X), (float)(y + shift.Y), (float)(z + shift.Z), cr, cg, cb);
                    int b = grid.BucketOf(p);
                    (local[b] ??= new PointChunkList()).Add(p);
                }
            }, bytes =>
            {
                long done = Interlocked.Add(ref readBytes, bytes);
                Report("読み込み", (double)done / Math.Max(1, totalBytes));
            }, cancel);

            if (n < h.PointCount)
                lock (warnings) warnings.Add($"{Path.GetFileName(h.Path)}: ヘッダーの点数 {h.PointCount} に対し {n} 点しか読めませんでした");
            Interlocked.Add(ref inputPoints, (long)n);
            Interlocked.Add(ref croppedOut, cropped);
            perFile[fi] = (fi, local);
        });

        // ファイル順にまとめる（並列読み込みでも結果が毎回同じになるように）
        foreach (var (_, local) in perFile)
            for (int b = 0; b < local.Length; b++)
                if (local[b] is { } c) (segments[b] ??= new()).Add(c);
        perFile = null!;
        var readTime = sw.Elapsed;
        for (int i = 0; i < headers.Count; i++)
            if (colorInfo[i] == "色なし")
                warnings.Add($"{Path.GetFileName(headers[i].Path)}: 色を持たない形式 {headers[i].PointFormat} のため白にしました");

        // 5. 間引き
        sw.Restart();
        var results = SpatialSubsampler.Run(grid, segments, _o.SpatialDistance, _o.SubsampleOrder, _o.MaxParallelism,
            (d, t) => Report("間引き", (double)d / Math.Max(1, t)), cancel);
        var subsampleTime = sw.Elapsed;

        // 5b. 色付け（航空写真など）
        var colorizeTime = TimeSpan.Zero;
        if (_o.Colorizer is { } colorizer)
        {
            sw.Restart();
            var blocks = results.Where(r => r != null && r.Count > 0).Select(r => r!.Points).ToList();
            colorizer.Colorize(blocks, shift, Report, cancel);
            colorizeTime = sw.Elapsed;
        }

        var outBounds = Bounds3d.Empty;
        foreach (var r in results)
        {
            if (r == null) continue;
            foreach (ref readonly var p in r.Points.AsSpan()) outBounds.Encapsulate(p.X, p.Y, p.Z);
        }

        // 6. 書き出し
        sw.Restart();
        long written = results.Sum(r => (long)(r?.Count ?? 0));
        foreach (var file in _o.OutputFiles)
        {
            if (file.EndsWith(".pcb", StringComparison.OrdinalIgnoreCase))
            {
                var s = PcbWriter.Write(file, results, _o.Precision, _o.PcbCellSize, _o.MaxParallelism,
                    (d, t) => Report("書き出し (pcb)", (double)d / Math.Max(1, t)), cancel);
                Report("書き出し (pcb)", 1, $"{Path.GetFileName(file)}: {s.Points:N0} 点、{s.CellSize:0.###} m のブロック {s.Blocks:N0} 個");
            }
            else
            {
                AscWriter.Write(file, results, _o.Precision, _o.MaxParallelism,
                    (d, t) => Report("書き出し (txt)", (double)d / Math.Max(1, t)), cancel);
                Report("書き出し (txt)", 1, $"{Path.GetFileName(file)}: {written:N0} 点");
            }
        }
        var writeTime = sw.Elapsed;
        Report("完了", 1);

        return new ConvertResult
        {
            InputPoints = inputPoints,
            CroppedOut = croppedOut,
            OutputPoints = written,
            Shift = shift,
            OutputBounds = outBounds,
            ReadTime = readTime,
            SubsampleTime = subsampleTime,
            ColorizeTime = colorizeTime,
            WriteTime = writeTime,
            Warnings = warnings,
        };
    }

    private void Report(string stage, double fraction, string? message = null) =>
        _progress?.Report(new ConvertProgress(stage, Math.Clamp(fraction, 0, 1), message));
}
