using System.Diagnostics;
using System.Globalization;
using System.Text;
using PointCloudConverter.Core;
using PointCloudConverter.Core.IO;
using PointCloudConverter.Core.Las;
using PointCloudConverter.Core.Processing;

namespace PointCloudConverter.Cli;

internal static class Program
{
    private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

    private static int Main(string[] args)
    {
        Console.OutputEncoding = Encoding.UTF8;
        if (args.Length == 0 || args[0] is "-h" or "--help" or "help") { Usage(); return 0; }
        using var cts = new CancellationTokenSource();
        Console.CancelKeyPress += (_, e) => { e.Cancel = true; cts.Cancel(); };
        try
        {
            return args[0] switch
            {
                "convert" => Convert(args[1..], cts.Token),
                "info" => Info(args[1..]),
                "stats" => Stats(args[1..], cts.Token),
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

    private static void Usage()
    {
        Console.WriteLine("""
            pcconv - LAS を統合・間引きして点群ビューア用の ASC テキストにする

              pcconv convert [オプション] <入力...>
                  入力: LAS ファイル、フォルダ（中の *.las）、@リストファイル（1 行 1 パス）
                  -o, --output <file>      出力ファイル（必須）
                  --spatial <m>            間引きの最小距離（既定 0.3、0 で間引かない）
                  --order input|morton     間引きで点を調べる順番（既定 input = CloudCompare と同じ）
                  --prec <n>               座標の小数桁数（既定 2）
                  --shift auto|none|x,y,z  座標シフト（既定 auto = CloudCompare の GLOBAL_SHIFT AUTO）
                  --color auto|8|16        LAS の色のビット数（既定 auto）
                  --crop minX,minY,maxX,maxY  元の座標系での切り抜き範囲
                  --bucket <m>             並列処理の単位（既定 50）
                  --threads <n>            並列数（既定 CPU 数）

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
        for (int i = 0; i < args.Length; i++)
        {
            string a = args[i];
            string Next() => i + 1 < args.Length ? args[++i] : throw new ArgumentException($"{a} の値がありません");
            switch (a)
            {
                case "-o": case "--output": o.OutputPath = Next(); break;
                case "--spatial": o.SpatialDistance = double.Parse(Next(), Inv); break;
                case "--prec": o.Precision = int.Parse(Next(), Inv); break;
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
                case "--bucket": o.BucketSize = double.Parse(Next(), Inv); break;
                case "--threads": o.MaxParallelism = Math.Max(1, int.Parse(Next(), Inv)); break;
                default:
                    if (a.StartsWith('-') && a.Length > 1 && !File.Exists(a)) throw new ArgumentException($"不明なオプション: {a}");
                    inputs.Add(a);
                    break;
            }
        }
        o.InputFiles = ExpandInputs(inputs);

        Console.WriteLine($"入力 {o.InputFiles.Count} ファイル → {o.OutputPath}");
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
            時間         : 読み込み {r.ReadTime.TotalSeconds:0.0}s / 間引き {r.SubsampleTime.TotalSeconds:0.0}s / 書き出し {r.WriteTime.TotalSeconds:0.0}s / 計 {total.Elapsed.TotalSeconds:0.0}s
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
                files.AddRange(Directory.GetFiles(a, "*.las").Order(StringComparer.OrdinalIgnoreCase));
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
