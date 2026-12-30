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
    /// <summary>入力・設定・結果をまとめたテキストも書き出す</summary>
    public bool WriteMetadata { get; set; }
    /// <summary>メタ情報のファイル（中身はテキスト）。ビューアは .txt をすべて点群とみなすので、.info にする</summary>
    public string MetadataFile => Path.ChangeExtension(OutputPath, ".info");
    /// <summary>航空レーザーで抜けた建物の壁を点で補い、WallFile に書き出す（元の点群のファイルは変わらない）</summary>
    public bool CompleteWalls { get; set; }
    /// <summary>補った壁の点のファイル。中身は .pcb と同じ形式。ビューアは同名の点群と一緒に読み、別々に表示を切り替える</summary>
    public string WallFile => Path.ChangeExtension(OutputPath, PcbWriter.WallExtension);
    /// <summary>レーザーが返らずに抜けた水面を点で補い、WaterFile に書き出す（元の点群のファイルは変わらない）</summary>
    public bool CompleteWater { get; set; }
    /// <summary>補った水面の点のファイル。中身は .pcb と同じ形式</summary>
    public string WaterFile => Path.ChangeExtension(OutputPath, PcbWriter.WaterExtension);
    /// <summary>補った水面に色を付ける写真。null なら Colorizer、それもなければ周りの点の色を使う</summary>
    public IPointColorizer? WaterPhoto { get; set; }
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
    /// <summary>読み込みと間引きにかかった時間（並行して進める）</summary>
    public TimeSpan ReadTime { get; init; }
    public TimeSpan ColorizeTime { get; init; }
    public TimeSpan WriteTime { get; init; }
    /// <summary>補った壁の点の数</summary>
    public long WallPoints { get; init; }
    /// <summary>壁を補う対象にした屋根の数（おおよそ）と、下が開いているとみて除いた屋根の数</summary>
    public int WallRoofs { get; init; }
    public int WallOpenRoofs { get; init; }
    public TimeSpan WallTime { get; init; }
    /// <summary>補った水面の点の数、水域の数、面積（m²）</summary>
    public long WaterPoints { get; init; }
    public int WaterBodies { get; init; }
    public double WaterArea { get; init; }
    public TimeSpan WaterTime { get; init; }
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

        // 4. 読み込みながら間引く
        var sw = Stopwatch.StartNew();
        long inputPoints = 0, croppedOut = 0;
        BucketPoints?[] results;
        var trust = new BoundsTrust[headers.Count];
        while (true)
        {
            try
            {
                results = ReadAndThin(headers, shift, grid, trust, warnings, out inputPoints, out croppedOut, cancel);
                break;
            }
            catch (HeaderBoundsException ex)
            {
                // そのファイルの点がどこに入るか分からないので、最初に読むことにしてやり直す
                Report("読み込み・間引き", 0, $"{ex.Message}。このファイルを先に読む方法でやり直します");
                trust[ex.File] = ex.FarAway ? BoundsTrust.Wrong : BoundsTrust.Loose;
                // 何度もやり直すより、残りもまとめて疑う方が早い
                if (trust.Count(t => t != BoundsTrust.Ok) > 3)
                    for (int i = 0; i < trust.Length; i++) if (trust[i] == BoundsTrust.Ok) trust[i] = BoundsTrust.Loose;
            }
        }
        var readTime = sw.Elapsed;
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

        // 5c. 壁の補完（色も近くの点から取るので、色付けのあとに行う）
        WallCompleter.Result? walls = null;
        var wallTime = TimeSpan.Zero;
        if (_o.CompleteWalls)
        {
            sw.Restart();
            walls = WallCompleter.Run(results.Where(r => r != null && r.Count > 0).Select(r => r!.Points).ToList(),
                _o.MaxParallelism, f => Report("壁の補完", f), cancel);
            wallTime = sw.Elapsed;
            Report("壁の補完", 1, $"壁の点 {walls.Points:N0} 点（屋根 約 {walls.Roofs:N0} か所。下が開いている {walls.OpenRoofs:N0} か所は除外）");
            if (walls.SparseTiles > 0)
                warnings.Add($"点が少なすぎるため、{walls.Tiles:N0} 区画のうち {walls.SparseTiles:N0} 区画では壁を補えませんでした");
        }

        // 5d. 水面の補完
        WaterCompleter.Result? water = null;
        var waterTime = TimeSpan.Zero;
        if (_o.CompleteWater)
        {
            sw.Restart();
            var all = results.Where(r => r != null && r.Count > 0).Select(r => r!.Points).ToList();
            water = WaterCompleter.Run(all, _o.MaxParallelism, f => Report("水面の補完", f), cancel);
            Report("水面の補完", 1, $"水面の点 {water.Points:N0} 点（水域 {water.Bodies:N0} か所、{water.Area:N0} m²）");
            if (water.Points > 0)
            {
                var photo = _o.WaterPhoto ?? _o.Colorizer;
                if (photo == null) warnings.Add("点群の場所（平面直角座標の系）が分からないため、水面の色は周りの点から付けました");
                try { WaterPainter.Paint(water, all, photo, shift, Report, cancel); }
                catch (InvalidOperationException ex) when (photo != null)
                {
                    warnings.Add($"航空写真を使えないため、水面の色は周りの点から付けました: {ex.Message}");
                    WaterPainter.Paint(water, all, null, shift, Report, cancel);
                }
            }
            waterTime = sw.Elapsed;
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
        if (walls is { Points: > 0 })
        {
            PcbWriter.Write(_o.WallFile, walls.Buckets, _o.Precision, _o.PcbCellSize, _o.MaxParallelism,
                (d, t) => Report("書き出し (wall)", (double)d / Math.Max(1, t)), cancel);
            Report("書き出し (wall)", 1, $"{Path.GetFileName(_o.WallFile)}: {walls.Points:N0} 点");
        }
        else if (File.Exists(_o.WallFile))
        {
            // 前の変換で作った壁を残すと、ビューアが新しい点群に重ねて表示してしまう
            File.Delete(_o.WallFile);
            Report("書き出し", 1, $"前の変換の {Path.GetFileName(_o.WallFile)} を削除しました");
        }
        if (water is { Points: > 0 })
        {
            PcbWriter.Write(_o.WaterFile, water.Buckets, _o.Precision, _o.PcbCellSize, _o.MaxParallelism,
                (d, t) => Report("書き出し (water)", (double)d / Math.Max(1, t)), cancel);
            Report("書き出し (water)", 1, $"{Path.GetFileName(_o.WaterFile)}: {water.Points:N0} 点");
        }
        else if (File.Exists(_o.WaterFile))
        {
            File.Delete(_o.WaterFile);
            Report("書き出し", 1, $"前の変換の {Path.GetFileName(_o.WaterFile)} を削除しました");
        }
        if (_o.OutputPath.EndsWith(".pcb", StringComparison.OrdinalIgnoreCase))
            foreach (string old in new[] { Coloring.ColorFile.PathOf(_o.OutputPath), Coloring.ColorFile.PathOf(_o.WallFile), Coloring.ColorFile.PathOf(_o.WaterFile) })
                if (File.Exists(old))
                {
                    // 点の並びが変わったので、前の変換の「元の色」はもう使えない
                    File.Delete(old);
                    Report("書き出し", 1, $"前の変換の {Path.GetFileName(old)} を削除しました");
                }
        var writeTime = sw.Elapsed;

        var result = new ConvertResult
        {
            InputPoints = inputPoints,
            CroppedOut = croppedOut,
            OutputPoints = written,
            Shift = shift,
            OutputBounds = outBounds,
            ReadTime = readTime,
            ColorizeTime = colorizeTime,
            WriteTime = writeTime,
            WallPoints = walls?.Points ?? 0,
            WallRoofs = walls?.Roofs ?? 0,
            WallOpenRoofs = walls?.OpenRoofs ?? 0,
            WallTime = wallTime,
            WaterPoints = water?.Points ?? 0,
            WaterBodies = water?.Bodies ?? 0,
            WaterArea = water?.Area ?? 0,
            WaterTime = waterTime,
            Warnings = warnings,
        };
        if (_o.WriteMetadata)
        {
            try
            {
                MetadataWriter.Write(_o.MetadataFile, _o, result, headers);
                Report("メタ情報", 1, $"メタ情報: {_o.MetadataFile}");
            }
            catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
            {
                warnings.Add($"メタ情報を書けませんでした: {ex.Message}"); // 点群は書けているので失敗にはしない
            }
        }
        Report("完了", 1);
        return result;
    }

    /// <summary>LAS のヘッダーに書かれた範囲をどこまで信じるか</summary>
    private enum BoundsTrust
    {
        Ok,
        /// <summary>範囲の近くにはみ出した点がある</summary>
        Loose,
        /// <summary>範囲がまったく違う。離れた点も壊れた点とはみなさない</summary>
        Wrong,
    }

    /// <summary>ヘッダーの範囲からこれより離れた点は、少数なら壊れた記録とみなして除く（m）</summary>
    private const double BrokenPointDistance = 1000;

    /// <summary>ファイルを読みながら、必要な点がそろったバケットから順に間引く</summary>
    private BucketPoints?[] ReadAndThin(List<LasHeader> headers, Vector3d shift, CellGrid grid, BoundsTrust[] trust,
        List<string> warnings, out long inputPoints, out long croppedOut, CancellationToken cancel)
    {
        const double margin = 1.0; // ヘッダーの範囲の丸めに備える（m）
        var rects = headers.Select((h, i) =>
        {
            if (trust[i] != BoundsTrust.Ok) return (0, 0, grid.BucketsX - 1, grid.BucketsY - 1);
            var b = h.Bounds.Offset(shift);
            int k = grid.CellsPerBucket;
            return (grid.CellX((float)(b.Min.X - margin)) / k, grid.CellY((float)(b.Min.Y - margin)) / k,
                    grid.CellX((float)(b.Max.X + margin)) / k, grid.CellY((float)(b.Max.Y + margin)) / k);
        }).ToArray();

        // 長い方の軸に沿って端から読む。読みかけの部分との境目が短くなり、待たせる点が減る
        var all = Bounds3d.Empty;
        foreach (var h in headers) all.Encapsulate(h.Bounds);
        bool alongX = all.Max.X - all.Min.X >= all.Max.Y - all.Min.Y;
        var readOrder = Enumerable.Range(0, headers.Count)
            .OrderBy(i => trust[i] == BoundsTrust.Ok) // 範囲の分からないファイルは、ほかを待たせないよう先に読む
            .ThenBy(i => Math.Round((alongX ? headers[i].Bounds.Min.X : headers[i].Bounds.Min.Y) / 10))
            .ThenBy(i => alongX ? headers[i].Bounds.Min.Y : headers[i].Bounds.Min.X)
            .ThenBy(i => i);

        long totalBytes = headers.Sum(h => (long)h.PointCount * h.PointRecordLength), readBytes = 0;
        long input = 0, croppedAll = 0;
        var fileWarnings = new List<string>[headers.Count];

        var pipeline = new StreamingPipeline(grid, rects, readOrder, _o.SpatialDistance, _o.SubsampleOrder, cancel);
        var results = pipeline.Run(_o.MaxParallelism, Math.Min(_o.MaxParallelism, 8), (fi, add) =>
        {
            var h = headers[fi];
            var warn = fileWarnings[fi] = new List<string>();
            bool color16 = _o.ColorMode switch
            {
                ColorMode.Bits16 => true,
                ColorMode.Bits8 => false,
                _ => LasReader.DetectColor16(h),
            };
            var local = new PointChunkList?[grid.BucketCount];
            var touched = new List<int>();
            long cropped = 0, broken = 0;
            bool checkFar = trust[fi] != BoundsTrust.Wrong;
            double farX0 = h.Bounds.Min.X - BrokenPointDistance, farX1 = h.Bounds.Max.X + BrokenPointDistance;
            double farY0 = h.Bounds.Min.Y - BrokenPointDistance, farY1 = h.Bounds.Max.Y + BrokenPointDistance;
            double farZ0 = h.Bounds.Min.Z - BrokenPointDistance, farZ1 = h.Bounds.Max.Z + BrokenPointDistance;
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
                    if (checkFar && (x < farX0 || x > farX1 || y < farY0 || y > farY1 || z < farZ0 || z > farZ1)) { broken++; continue; }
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
                    if (local[b] == null) { local[b] = new PointChunkList(); touched.Add(b); }
                    local[b]!.Add(p);
                }
            }, bytes =>
            {
                long done = Interlocked.Add(ref readBytes, bytes);
                Report("読み込み・間引き", (double)done / Math.Max(1, totalBytes));
            }, cancel);

            // 離れた点が多いときは、点ではなくヘッダーの方が誤っている
            if (broken * 100 > (long)n) throw new HeaderBoundsException(h.Path, fi, farAway: true);
            if (broken > 0) warn.Add($"{Path.GetFileName(h.Path)}: 位置が範囲から大きく外れた {broken:N0} 点を、壊れた記録とみなして除きました");
            foreach (int b in touched) add(b, local[b]!);
            if (n < h.PointCount) warn.Add($"{Path.GetFileName(h.Path)}: ヘッダーの点数 {h.PointCount} に対し {n} 点しか読めませんでした");
            if (!h.HasColor) warn.Add($"{Path.GetFileName(h.Path)}: 色を持たない形式 {h.PointFormat} のため白にしました");
            Interlocked.Add(ref input, (long)n);
            Interlocked.Add(ref croppedAll, cropped);
        }, fi => headers[fi].Path);

        foreach (var w in fileWarnings) if (w != null) warnings.AddRange(w);
        inputPoints = input;
        croppedOut = croppedAll;
        return results;
    }

    private void Report(string stage, double fraction, string? message = null) =>
        _progress?.Report(new ConvertProgress(stage, Math.Clamp(fraction, 0, 1), message));
}
