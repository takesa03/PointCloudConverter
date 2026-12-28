using System.Diagnostics;
using System.Globalization;
using System.Text;
using PointCloudConverter.Core;
using PointCloudConverter.Core.Geo;
using PointCloudConverter.Core.IO;
using PointCloudConverter.Core.Las;
using PointCloudConverter.Core.Processing;
using PointCloudConverter.Imagery;

namespace PointCloudConverter.Cli;

internal static class Program
{
    private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

    private static int Main(string[] args)
    {
        Console.OutputEncoding = Encoding.UTF8;
        if (args.Length == 0 || args[0] is "-h" or "--help" or "help") { Usage(); return 0; }
        if (args[0] is "--version" or "version") { Console.WriteLine($"pcconv {Version}"); return 0; }
        using var cts = new CancellationTokenSource();
        Console.CancelKeyPress += (_, e) => { e.Cancel = true; cts.Cancel(); };
        try
        {
            return args[0] switch
            {
                "convert" => Convert(args[1..], cts.Token),
                "info" => Info(args[1..]),
                "stats" => Stats(args[1..], cts.Token),
                "geo" => Geo(args[1..]),
                "pcb-check" => PcbCheck(args[1..]),
                "walls" => Walls(args[1..], cts.Token),
                _ => throw new ArgumentException($"不明なコマンド: {args[0]}"),
            };
        }
        catch (OperationCanceledException) { Console.Error.WriteLine("中断しました"); return 2; }
        catch (Exception ex) when (ex is ArgumentException or FormatException or IOException
                                       or InvalidDataException or NotSupportedException or InvalidOperationException)
        {
            Console.Error.WriteLine($"エラー: {ex.Message}");
            return 1;
        }
    }

    private static string Version => System.Reflection.Assembly.GetExecutingAssembly().GetName().Version?.ToString() ?? "";

    private static void Usage()
    {
        Console.WriteLine($"pcconv {Version}");
        Console.WriteLine("""
            pcconv - LAS を統合・間引きして点群ビューア用の .pcb / ASC テキストにする

              pcconv convert [オプション] <入力...>
                  入力: LAS ファイル、フォルダ（サブフォルダを含む *.las）、@リストファイル（1 行 1 パス）
                  -o, --output <file>      出力ファイル（必須。拡張子は --format に合わせて付け替える）
                  --format pcb|txt|both    出力形式（既定 pcb = ビューア用バイナリ、txt = ASC テキスト）
                  --meta                   入力・設定・結果を <出力名>.info（テキスト）にも書く
                  --walls                  建物の壁を点で補い、<出力名>.wall に書く（元の点群のファイルは変わらない）
                  --spatial <m>            間引きの最小距離（既定 0.3、0 で間引かない）
                  --order input|morton     間引きで点を調べる順番（既定 input = CloudCompare と同じ）
                  --prec <n>               座標の小数桁数（既定 2）
                  --shift auto|none|x,y,z  座標シフト（既定 auto = CloudCompare の GLOBAL_SHIFT AUTO）
                  --color auto|8|16        LAS の色のビット数（既定 auto）
                  --crop minX,minY,maxX,maxY  元の座標系での切り抜き範囲
                  --colorize las|photo     点の色（既定 las。photo = 国土地理院の航空写真で色付け）
                  --zone <1〜19>           平面直角座標の系番号（既定はファイル名の先頭 2 桁から推定）
                  --zoom <n>               航空写真のズーム（既定 18 = 約 0.5 m/画素）
                  --photo-offset auto|none|東,北  航空写真の位置の補正（既定 none。東,北 は色を動かす量 m で、東・北が正。auto は試験的）
                  --align-csv <file>       auto の地域ごとの推定値を CSV に書く（確認用）
                  --bucket <m>             並列処理の単位（既定 50）
                  --threads <n>            並列数（既定 CPU 数）

              pcconv walls <file.pcb> [-o <file.wall>]
                  変換済みの .pcb から建物の壁の点を補い、同名の .wall に書く（.pcb は変わらない）

              pcconv info <入力...>        LAS ヘッダーの一覧と、自動シフト量を表示

              pcconv stats <txt> [--spacing <m>] [--queries <n>]
                  点数・範囲・色の範囲を表示。--spacing を付けると最近傍距離の分布も調べる
            """);
    }

    // ---------------------------------------------------------------- convert
    private static int Convert(string[] args, CancellationToken cancel)
    {
        var o = new ConvertOptions();
        var inputs = new List<string>();
        bool colorize = false;
        int? zone = null;
        int zoom = GsiPhotoColorizer.DefaultZoom;
        var offsetMode = PhotoOffsetMode.None;
        (double, double) manualOffset = (0, 0);
        string? alignCsv = null;
        for (int i = 0; i < args.Length; i++)
        {
            string a = args[i];
            string Next() => i + 1 < args.Length ? args[++i] : throw new ArgumentException($"{a} の値がありません");
            switch (a)
            {
                case "-o": case "--output": o.OutputPath = Next(); break;
                case "--spatial": o.SpatialDistance = double.Parse(Next(), Inv); break;
                case "--meta": o.WriteMetadata = true; break;
                case "--walls": o.CompleteWalls = true; break;
                case "--prec": o.Precision = int.Parse(Next(), Inv); break;
                case "--format":
                    o.Format = Next() switch
                    {
                        "pcb" => OutputFormat.Pcb, "txt" => OutputFormat.Txt, "both" => OutputFormat.Both,
                        var v => throw new ArgumentException($"--format の値が不正: {v}（pcb / txt / both）"),
                    };
                    break;
                case "--order":
                    o.SubsampleOrder = Next() switch
                    {
                        "input" => SubsampleOrder.Input, "morton" => SubsampleOrder.Morton,
                        var v => throw new ArgumentException($"--order の値が不正: {v}"),
                    };
                    break;
                case "--shift":
                    string s = Next();
                    if (s == "auto") o.ShiftMode = ShiftMode.Auto;
                    else if (s == "none") o.ShiftMode = ShiftMode.None;
                    else { o.ShiftMode = ShiftMode.Manual; o.ManualShift = GlobalShift.Parse(s); }
                    break;
                case "--color":
                    o.ColorMode = Next() switch
                    {
                        "auto" => ColorMode.Auto, "8" => ColorMode.Bits8, "16" => ColorMode.Bits16,
                        var v => throw new ArgumentException($"--color の値が不正: {v}"),
                    };
                    break;
                case "--crop": o.Crop = Rect2d.Parse(Next()); break;
                case "--colorize":
                    colorize = Next() switch
                    {
                        "las" => false, "photo" => true,
                        var v => throw new ArgumentException($"--colorize の値が不正: {v}（las か photo）"),
                    };
                    break;
                case "--zone": zone = int.Parse(Next(), Inv); break;
                case "--zoom": zoom = int.Parse(Next(), Inv); break;
                case "--photo-offset":
                    {
                        var v = Next();
                        if (v == "auto") offsetMode = PhotoOffsetMode.Auto;
                        else if (v == "none") offsetMode = PhotoOffsetMode.None;
                        else
                        {
                            var parts = v.Split(',');
                            if (parts.Length != 2) throw new ArgumentException("--photo-offset は auto / none / 東,北（m）");
                            offsetMode = PhotoOffsetMode.Manual;
                            manualOffset = (double.Parse(parts[0], Inv), double.Parse(parts[1], Inv));
                        }
                        break;
                    }
                case "--align-csv": alignCsv = Next(); break;
                case "--bucket": o.BucketSize = double.Parse(Next(), Inv); break;
                case "--threads": o.MaxParallelism = Math.Max(1, int.Parse(Next(), Inv)); break;
                default:
                    if (a.StartsWith('-') && a.Length > 1 && !File.Exists(a)) throw new ArgumentException($"不明なオプション: {a}");
                    inputs.Add(a);
                    break;
            }
        }
        o.InputFiles = ExpandInputs(inputs);
        if (colorize)
        {
            zone ??= PlaneRectangular.GuessZoneFromFileName(o.InputFiles[0])
                     ?? throw new ArgumentException("ファイル名から平面直角座標の系番号を推定できません。--zone で指定してください");
            o.Colorizer = new GsiPhotoColorizer(zone.Value, zoom)
            {
                OffsetMode = offsetMode, ManualOffset = manualOffset, AlignmentCsvPath = alignCsv,
            };
        }

        Console.WriteLine($"入力 {o.InputFiles.Count} ファイル → {string.Join(", ", o.OutputFiles)}");
        Console.WriteLine(string.Create(Inv,
            $"間引き {o.SpatialDistance} m / 小数 {o.Precision} 桁 / シフト {o.ShiftMode}{(o.ShiftMode == ShiftMode.Manual ? " " + o.ManualShift : "")} / 色 {o.ColorMode}"));
        if (o.Crop is { } c) Console.WriteLine(string.Create(Inv, $"切り抜き X {c.MinX}〜{c.MaxX}, Y {c.MinY}〜{c.MaxY}"));

        var total = Stopwatch.StartNew();
        string lastStage = "";
        int lastPct = -1;
        var progress = new SyncProgress<ConvertProgress>(p =>
        {
            if (p.Message != null) Console.WriteLine($"  {p.Message}");
            int pct = (int)(p.Fraction * 100);
            if (p.Stage == lastStage && pct / 10 == lastPct / 10 && pct != 100) return;
            if (p.Stage != lastStage && lastStage != "") Console.WriteLine();
            lastStage = p.Stage; lastPct = pct;
            Console.Write($"\r  {p.Stage} {pct,3}%  ({total.Elapsed:mm\\:ss})");
        });

        var r = new ConvertJob(o, progress).Run(cancel);
        Console.WriteLine();
        foreach (var w in r.Warnings) Console.WriteLine($"警告: {w}");
        Console.WriteLine(string.Create(Inv, $"""
            シフト量     : {r.Shift}
            入力点数     : {r.InputPoints:N0}{(r.CroppedOut > 0 ? $"（切り抜きで除外 {r.CroppedOut:N0}）" : "")}
            出力点数     : {r.OutputPoints:N0}（{100.0 * r.OutputPoints / Math.Max(1, r.InputPoints - r.CroppedOut):0.0}%）
            出力範囲     : {r.OutputBounds}
            時間         : 読み込み・間引き {r.ReadTime.TotalSeconds:0.0}s{(o.Colorizer != null ? $" / 色付け {r.ColorizeTime.TotalSeconds:0.0}s" : "")} / 書き出し {r.WriteTime.TotalSeconds:0.0}s / 計 {total.Elapsed.TotalSeconds:0.0}s
            """));
        return 0;
    }

    private static List<string> ExpandInputs(List<string> inputs)
    {
        var files = new List<string>();
        foreach (var a in inputs)
        {
            if (a.StartsWith('@'))
            {
                string list = a[1..];
                string baseDir = Path.GetDirectoryName(Path.GetFullPath(list)) ?? ".";
                foreach (var line in File.ReadAllLines(list))
                {
                    var t = line.Trim().Trim('"');
                    if (t.Length == 0 || t.StartsWith('#')) continue;
                    files.Add(Path.IsPathRooted(t) ? t : Path.Combine(baseDir, t));
                }
            }
            else if (Directory.Exists(a))
                files.AddRange(LasFiles.FindInFolder(a));
            else if (File.Exists(a)) files.Add(a);
            else throw new FileNotFoundException($"入力が見つかりません: {a}");
        }
        if (files.Count == 0) throw new ArgumentException("入力ファイルがありません");
        return files;
    }

    // ---------------------------------------------------------------- info
    private static int Info(string[] args)
    {
        var files = ExpandInputs(args.ToList());
        var headers = files.Select(LasHeader.Read).ToList();
        Console.WriteLine($"{"ファイル",-16} {"ver",4} {"形式",4} {"点数",14} {"色",6}  範囲（X / Y / Z）");
        var all = Bounds3d.Empty;
        ulong sum = 0;
        foreach (var h in headers)
        {
            string color = !h.HasColor ? "なし" : LasReader.DetectColor16(h, 10000) ? "16bit" : "8bit";
            var b = h.Bounds;
            Console.WriteLine(string.Create(Inv,
                $"{Path.GetFileName(h.Path),-16} {h.Version,4} {h.PointFormat,4} {h.PointCount,14:N0} {color,6}  {b.Min.X:0.##}〜{b.Max.X:0.##} / {b.Min.Y:0.##}〜{b.Max.Y:0.##} / {b.Min.Z:0.##}〜{b.Max.Z:0.##}"));
            all.Encapsulate(b);
            sum += h.PointCount;
        }
        var first = headers.Select(LasReader.ReadFirstPoint).FirstOrDefault(p => p != null);
        Console.WriteLine(string.Create(Inv, $"合計 {headers.Count} ファイル {sum:N0} 点、範囲 {all}"));
        if (first is { } f) Console.WriteLine($"最初の点 {f} → 自動シフト量 {GlobalShift.Suggest(f)}");
        if (PlaneRectangular.GuessZoneFromFileName(files[0]) is int zone && first is { } fp)
        {
            var (lat, lon) = PlaneRectangular.ToLatLon(zone, fp.X, fp.Y);
            Console.WriteLine(string.Create(Inv, $"ファイル名から {zone} 系と推定 → 最初の点は 北緯 {lat:0.000000}° 東経 {lon:0.000000}°"));
        }
        return 0;
    }

    // ---------------------------------------------------------------- geo（座標変換の検算）
    // ---------------------------------------------------------------- walls（変換済みの .pcb に壁を補う）
    private static int Walls(string[] args, CancellationToken cancel)
    {
        if (args.Length is not (1 or 3) || (args.Length == 3 && args[1] is not ("-o" or "--output")))
            throw new ArgumentException("walls <file.pcb> [-o <file.wall>]");
        string output = args.Length == 3 ? args[2] : Path.ChangeExtension(args[0], PcbWriter.WallExtension);
        if (string.Equals(Path.GetFullPath(output), Path.GetFullPath(args[0]), StringComparison.OrdinalIgnoreCase))
            throw new ArgumentException("出力に元のファイルは指定できません");
        var sw = Stopwatch.StartNew();
        var d = PcbReader.Read(args[0]);
        // .pcb は Y が上、処理は Z が上
        var buckets = new CloudPoint[d.Blocks.Length][];
        Parallel.For(0, buckets.Length, i =>
        {
            var b = d.Blocks[i];
            var pts = buckets[i] = new CloudPoint[b.Count];
            for (int k = 0; k < pts.Length; k++)
            {
                long j = 3L * (b.Start + k);
                pts[k] = new CloudPoint(d.Positions[j], d.Positions[j + 2], d.Positions[j + 1],
                    (byte)d.Colors[j], (byte)d.Colors[j + 1], (byte)d.Colors[j + 2]);
            }
        });
        float cell = d.CellSize;
        d = null;
        Console.WriteLine($"読み込み {sw.Elapsed.TotalSeconds:0.0} 秒");
        sw.Restart();
        var r = WallCompleter.Run(buckets, Environment.ProcessorCount, null, cancel);
        Console.WriteLine($"壁の点 {r.Points:N0} 点（屋根 約 {r.Roofs:N0} か所、下が開いているため除外 {r.OpenRoofs:N0} か所、点が少なく対象外 {r.SparseTiles:N0} / {r.Tiles:N0} 区画）{sw.Elapsed.TotalSeconds:0.0} 秒");
        Console.WriteLine($"最大メモリ {Process.GetCurrentProcess().PeakWorkingSet64 / 1e9:0.0} GB");
        if (r.Points == 0) { Console.WriteLine("補う壁が見つからなかったため、ファイルは書きません"); return 0; }
        PcbWriter.Write(output, r.Buckets, 2, cell, Environment.ProcessorCount, null, cancel);
        Console.WriteLine($"{output}（{new FileInfo(output).Length:N0} バイト）");
        return 0;
    }

    // ---------------------------------------------------------------- pcb-check（.pcb の検証）
    private static int PcbCheck(string[] args)
    {
        if (args.Length is not (1 or 3) || (args.Length == 3 && args[1] != "--txt"))
            throw new ArgumentException("pcb-check <file.pcb> [--txt 同じ変換の file.txt]");
        var sw = Stopwatch.StartNew();
        var d = PcbReader.Read(args[0]);
        Console.WriteLine(string.Create(Inv, $"点数 {d.Points:N0} / ブロック {d.Blocks.Length:N0}（一辺 {d.CellSize} m）/ {d.FileBytes:N0} バイト（読み込み {sw.Elapsed.TotalSeconds:0.0}s）"));
        var errors = PcbReader.Validate(d);
        foreach (var e in errors) Console.WriteLine("NG: " + e);
        if (errors.Count == 0) Console.WriteLine("OK: 連続配置・セル分け・範囲・色の範囲");
        Console.WriteLine(string.Create(Inv, $"シャッフル: 先頭 10% の重心のずれ 最大 {PcbReader.ShuffleSkew(d) * 100:0.00}%（ブロックの大きさ比、1000 点以上のブロック）"));

        if (args.Length == 3)
        {
            // 並びによらない点の集合のハッシュで、.txt を読んだ点と同じかを比べる
            static ulong H(float x, float y, float z, float r, float g, float b)
            {
                ulong h = 1469598103934665603UL;
                foreach (float v in new[] { x, y, z, r, g, b }) { h ^= BitConverter.SingleToUInt32Bits(v); h *= 1099511628211UL; h ^= h >> 29; }
                return h * 0x9E3779B97F4A7C15UL;
            }
            ulong hp = 0;
            for (int i = 0; i < d.Points; i++)
                hp += H(d.Positions[3 * i], d.Positions[3 * i + 2], d.Positions[3 * i + 1], d.Colors[3 * i], d.Colors[3 * i + 1], d.Colors[3 * i + 2]);
            ulong ht = 0;
            long nt = AscReader.ReadChunks(args[2], span => { foreach (var p in span) ht += H(p.X, p.Y, p.Z, p.R, p.G, p.B); });
            bool same = nt == d.Points && ht == hp;
            Console.WriteLine(same ? $"OK: {args[2]} と同じ点の集まり（{nt:N0} 点）" : $"NG: {args[2]} と違う（txt {nt:N0} 点）");
            if (!same) errors.Add("txt と不一致");
        }
        return errors.Count == 0 ? 0 : 1;
    }

    private static int Geo(string[] args)
    {
        if (args.Length != 3) throw new ArgumentException("pcconv geo <系番号> <東 (LAS の X)> <北 (LAS の Y)>");
        int zone = int.Parse(args[0], Inv);
        double e = double.Parse(args[1], Inv), n = double.Parse(args[2], Inv);
        var (lat, lon) = PlaneRectangular.ToLatLon(zone, e, n);
        var (e2, n2) = PlaneRectangular.FromLatLon(zone, lat, lon);
        Console.WriteLine(string.Create(Inv, $"{zone} 系 東 {e:0.000} 北 {n:0.000} → 北緯 {lat:0.000000000}° 東経 {lon:0.000000000}°"));
        Console.WriteLine(string.Create(Inv, $"逆変換 東 {e2:0.0000} 北 {n2:0.0000}（差 {Math.Abs(e2 - e) * 1000:0.000} mm / {Math.Abs(n2 - n) * 1000:0.000} mm）"));
        return 0;
    }

    // ---------------------------------------------------------------- stats
    private static int Stats(string[] args, CancellationToken cancel)
    {
        string? path = null;
        double spacing = 0;
        long queries = 2_000_000;
        for (int i = 0; i < args.Length; i++)
        {
            switch (args[i])
            {
                case "--spacing": spacing = double.Parse(args[++i], Inv); break;
                case "--queries": queries = long.Parse(args[++i], Inv); break;
                default: path = args[i]; break;
            }
        }
        if (path == null) throw new ArgumentException("ファイルを指定してください");
        var sw = Stopwatch.StartNew();
        var s = SpacingAnalyzer.Analyze(path, spacing, queries, cancel);
        Console.WriteLine(string.Create(Inv, $"""
            ファイル : {path}
            点数     : {s.Count:N0}
            範囲     : {s.Bounds}
            色       : R {s.R.Min}〜{s.R.Max}  G {s.G.Min}〜{s.G.Max}  B {s.B.Min}〜{s.B.Max}
            """));
        if (s.NnHistogram is { } h)
        {
            Console.WriteLine(string.Create(Inv, $"最近傍距離（{s.NnQueries:N0} 点を調査、d = {spacing} m、最小 {s.NnMin:0.0000} m）"));
            var e = CloudStats.Edges;
            for (int k = 0; k < h.Length; k++)
            {
                string label = k == 0 ? $"      < {e[0]:0.00}d"
                    : k < e.Length ? $"{e[k - 1]:0.00}〜{e[k]:0.00}d"
                    : "   2d 以内になし";
                Console.WriteLine(string.Create(Inv, $"  {label,-16} {h[k],12:N0}  {100.0 * h[k] / s.NnQueries,6:0.00}%"));
            }
        }
        Console.WriteLine(string.Create(Inv, $"({sw.Elapsed.TotalSeconds:0.0}s)"));
        return 0;
    }

    /// <summary>呼び出したスレッドでそのまま実行する IProgress（コンソールにはロックして書く）</summary>
    private sealed class SyncProgress<T>(Action<T> action) : IProgress<T>
    {
        private readonly object _gate = new();
        public void Report(T value) { lock (_gate) action(value); }
    }
}
