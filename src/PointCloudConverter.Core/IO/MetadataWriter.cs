using System.Globalization;
using System.Reflection;
using System.Text;
using PointCloudConverter.Core.Geo;
using PointCloudConverter.Core.Las;

namespace PointCloudConverter.Core.IO;

/// <summary>変換の入力・設定・結果を、人が読めるテキストに残す（UTF-8）。
/// Shift_JIS にない文字（波ダッシュ U+301C、マイナス U+2212 など）は、TeraPad などで「?」になるので使わない</summary>
public static class MetadataWriter
{
    private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

    /// <param name="headers">実際に読んだ LAS（切り抜き範囲にかからないものは含まない）</param>
    public static void Write(string path, ConvertOptions o, ConvertResult r, IReadOnlyList<LasHeader> headers)
    {
        var s = new StringBuilder();
        void Line(FormattableString f) => s.AppendLine(f.ToString(Inv));

        var version = (Assembly.GetEntryAssembly() ?? Assembly.GetExecutingAssembly()).GetName();
        Line($"点群変換メタ情報");
        Line($"作成日時     : {DateTime.Now:yyyy-MM-dd HH:mm:ss}");
        Line($"変換ツール   : {version.Name} {version.Version}");

        s.AppendLine().AppendLine("[出力]");
        foreach (var file in o.OutputFiles)
            Line($"ファイル     : {Path.GetFullPath(file)}（{new FileInfo(file).Length:N0} バイト）");
        Line($"点数         : {r.OutputPoints:N0}");
        if (r.WallPoints > 0)
        {
            Line($"壁のファイル : {Path.GetFullPath(o.WallFile)}（{new FileInfo(o.WallFile).Length:N0} バイト）");
            Line($"壁の点数     : {r.WallPoints:N0}（計算で補った点。実測ではない）");
        }
        if (r.WaterPoints > 0)
        {
            Line($"水面のファイル : {Path.GetFullPath(o.WaterFile)}（{new FileInfo(o.WaterFile).Length:N0} バイト）");
            Line($"水面の点数   : {r.WaterPoints:N0}（計算で補った点。実測ではない）");
            if ((o.WaterPhoto ?? o.Colorizer) is { } photo) Line($"水面の色     : {photo.Description}");
        }
        if (!r.OutputBounds.IsEmpty)
        {
            var b = r.OutputBounds;
            Line($"範囲 X       : {b.Min.X:0.###} ～ {b.Max.X:0.###}（幅 {b.Max.X - b.Min.X:0.###} m）");
            Line($"範囲 Y       : {b.Min.Y:0.###} ～ {b.Max.Y:0.###}（幅 {b.Max.Y - b.Min.Y:0.###} m）");
            Line($"範囲 Z       : {b.Min.Z:0.###} ～ {b.Max.Z:0.###}（幅 {b.Max.Z - b.Min.Z:0.###} m）");
        }

        s.AppendLine().AppendLine("[座標]");
        Line($"シフト量     : {r.Shift.X:0.###}, {r.Shift.Y:0.###}, {r.Shift.Z:0.###}");
        Line($"元の座標     : 出力の座標 - シフト量（X = 東、Y = 北、Z = 高さ）");
        if (o.OutputFiles.Any(f => f.EndsWith(".pcb", StringComparison.OrdinalIgnoreCase)))
            Line($"軸の並び     : .pcb の中の位置は X, Z, Y の順（Y が上）。このファイルの範囲は X, Y, Z（Z が上）");
        if (!r.OutputBounds.IsEmpty)
        {
            var b = r.OutputBounds.Offset(new Vector3d(-r.Shift.X, -r.Shift.Y, -r.Shift.Z));
            Line($"元の範囲 X   : {b.Min.X:0.###} ～ {b.Max.X:0.###}");
            Line($"元の範囲 Y   : {b.Min.Y:0.###} ～ {b.Max.Y:0.###}");
            Line($"元の範囲 Z   : {b.Min.Z:0.###} ～ {b.Max.Z:0.###}");
            if (PlaneRectangular.GuessZoneFromFileName(headers[0].Path) is int zone)
            {
                var (lat, lon) = PlaneRectangular.ToLatLon(zone, (b.Min.X + b.Max.X) / 2, (b.Min.Y + b.Max.Y) / 2);
                Line($"範囲の中心   : 北緯 {lat:0.000000}° 東経 {lon:0.000000}°（平面直角座標 {zone} 系。系はファイル名から推定）");
            }
        }

        s.AppendLine().AppendLine("[設定]");
        Line($"間引き距離   : {(o.SpatialDistance > 0 ? o.SpatialDistance.ToString("0.####", Inv) + " m" : "間引かない")}");
        Line($"間引きの順番 : {(o.SubsampleOrder == Processing.SubsampleOrder.Input ? "入力順" : "セル順 (Morton)")}");
        Line($"小数の桁数   : {o.Precision}");
        Line($"シフトの方法 : {o.ShiftMode switch { ShiftMode.Auto => "自動", ShiftMode.None => "なし", _ => "手動" }}");
        Line($"LAS の色     : {o.ColorMode switch { ColorMode.Auto => "自動判定", ColorMode.Bits8 => "8 bit", _ => "16 bit" }}");
        Line($"点の色       : {o.Colorizer?.Description ?? "LAS の色"}");
        if (o.Crop is { } c) Line($"切り抜き     : X {c.MinX} ～ {c.MaxX}、Y {c.MinY} ～ {c.MaxY}（元の座標）");
        else Line($"切り抜き     : なし");

        Line($"壁の補完     : {(o.CompleteWalls ? "する" : "しない")}");
        Line($"水面の補完   : {(o.CompleteWater ? "する" : "しない")}");

        s.AppendLine().AppendLine("[処理]");
        Line($"入力点数     : {r.InputPoints:N0}");
        if (r.CroppedOut > 0) Line($"切り抜き除外 : {r.CroppedOut:N0}");
        Line($"読み込み・間引き : {r.ReadTime.TotalSeconds:0.0} 秒");
        if (o.Colorizer != null) Line($"色付け       : {r.ColorizeTime.TotalSeconds:0.0} 秒");
        if (o.CompleteWalls) Line($"壁の補完     : {r.WallTime.TotalSeconds:0.0} 秒（屋根 約 {r.WallRoofs:N0} か所、下が開いているため除外 {r.WallOpenRoofs:N0} か所）");
        if (o.CompleteWater) Line($"水面の補完   : {r.WaterTime.TotalSeconds:0.0} 秒（水域 {r.WaterBodies:N0} か所、{r.WaterArea:N0} m²）");
        Line($"書き出し     : {r.WriteTime.TotalSeconds:0.0} 秒");

        s.AppendLine();
        Line($"[警告] {r.Warnings.Count} 件");
        foreach (var w in r.Warnings) s.AppendLine(w);

        s.AppendLine();
        Line($"[入力] {headers.Count:N0} ファイル（点数と範囲は LAS のヘッダーの値、元の座標）");
        s.AppendLine("ファイル\tLAS\t形式\t点数\tX最小\tX最大\tY最小\tY最大\tZ最小\tZ最大");
        foreach (var h in headers)
        {
            var b = h.Bounds;
            Line($"{h.Path}\t{h.Version}\t{h.PointFormat}\t{h.PointCount}\t{b.Min.X:0.###}\t{b.Max.X:0.###}\t{b.Min.Y:0.###}\t{b.Max.Y:0.###}\t{b.Min.Z:0.###}\t{b.Max.Z:0.###}");
        }

        Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(path))!);
        File.WriteAllText(path, s.ToString(), new UTF8Encoding(encoderShouldEmitUTF8Identifier: true));
    }
}
