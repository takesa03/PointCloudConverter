using System.Globalization;
using System.IO;
using PointCloudConverter.Core;
using PointCloudConverter.Core.Geo;

namespace PointCloudConverter.Imagery;

/// <summary>航空写真の位置の補正のしかた</summary>
public enum PhotoOffsetMode
{
    /// <summary>補正しない</summary>
    None,
    /// <summary>点群の段差と写真の境目から地域ごとに推定する</summary>
    Auto,
    /// <summary>指定した量だけずらす</summary>
    Manual,
}

/// <summary>
/// 地理院タイルの航空写真で点に色を付ける。
/// 点の平面直角座標 → 緯度経度 → Web メルカトルの画素位置 → 写真の色（双線形補間）。
/// 上から見た色なので、木の下の地面や建物の壁には上にあるものの色が付く。
/// 写真と点群の位置のずれは、PhotoOffsetMode.Auto で推定して補正できる（PhotoAligner）。
/// </summary>
public sealed class GsiPhotoColorizer : IPointColorizer
{
    public const int DefaultZoom = 18;
    private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

    private readonly int _zone;
    private readonly int _zoom;
    private readonly GsiTileStore _store;

    /// <summary>写真のない場所の点の色</summary>
    public (byte R, byte G, byte B) MissingColor { get; init; } = (160, 160, 160);
    public PhotoOffsetMode OffsetMode { get; init; } = PhotoOffsetMode.None;
    /// <summary>Manual のときに色を動かす量（東・北が正、m）。点 (x, y) の色を写真の (x - Dx, y - Dy) から取る</summary>
    public (double Dx, double Dy) ManualOffset { get; init; }
    /// <summary>Auto の推定結果を地域ごとに書き出す CSV（確認用、null なら書かない）</summary>
    public string? AlignmentCsvPath { get; init; }
    public PhotoAligner Aligner { get; init; } = new();
    /// <summary>Auto の推定結果（最初の色付けのときに 1 回だけ推定する）</summary>
    public PhotoAligner.Result? LastAlignment { get; private set; }

    public GsiPhotoColorizer(int zone, int zoom = DefaultZoom, GsiTileStore? store = null)
    {
        if (!PlaneRectangular.IsValidZone(zone)) throw new ArgumentOutOfRangeException(nameof(zone), "系番号は 1〜19 で指定してください");
        if (zoom is < 2 or > 18) throw new ArgumentOutOfRangeException(nameof(zoom), "ズームは 2〜18 で指定してください");
        _zone = zone;
        _zoom = zoom;
        _store = store ?? new GsiTileStore();
    }

    public string Description =>
        $"航空写真で色付け（平面直角座標 {_zone} 系、ズーム {_zoom}、位置の補正 " +
        OffsetMode switch
        {
            PhotoOffsetMode.Auto => "自動",
            PhotoOffsetMode.Manual => string.Create(Inv, $"色を東へ {ManualOffset.Dx:+0.0#;-0.0#} m 北へ {ManualOffset.Dy:+0.0#;-0.0#} m 移動"),
            _ => "なし",
        } + $"）。{GsiTileStore.Credit}";

    public void Colorize(IReadOnlyList<CloudPoint[]> blocks, Vector3d shift,
        Action<string, double, string?> report, CancellationToken cancel)
    {
        const string stage = "航空写真";
        report(stage, 0, Description);
        var po = new ParallelOptions { CancellationToken = cancel };
        var probe = new PhotoSource(new Dictionary<long, byte[]?>(), _zone, _zoom);

        // 1. 必要なタイルを調べる（ずらす場合は、ずらした先が隣のタイルに出る分も）
        double reach = OffsetMode switch
        {
            PhotoOffsetMode.Auto => Aligner.MaxShift + 2,
            PhotoOffsetMode.Manual => Math.Max(Math.Abs(ManualOffset.Dx), Math.Abs(ManualOffset.Dy)) + 1,
            _ => 0,
        };
        var keys = new HashSet<long>();
        object gate = new();
        Parallel.ForEach(blocks, po, () => new HashSet<long>(), (blk, _, set) =>
        {
            if (blk.Length == 0) return set;
            var aff = probe.LocalAffine(blk[0].X - shift.X, blk[0].Y - shift.Y);
            double mpx = reach / Math.Max(1e-6, Math.Abs(aff.XdE)) + 1;
            foreach (ref readonly var p in blk.AsSpan())
            {
                aff.Map(p.X - shift.X, p.Y - shift.Y, out double px, out double py);
                set.Add(TileKey(px, py));
                if (reach > 0)
                {
                    set.Add(TileKey(px - mpx, py - mpx)); set.Add(TileKey(px + mpx, py - mpx));
                    set.Add(TileKey(px - mpx, py + mpx)); set.Add(TileKey(px + mpx, py + mpx));
                }
            }
            return set;
        }, set => { lock (gate) keys.UnionWith(set); });
        report(stage, 0, $"タイル {keys.Count:N0} 枚が必要です（{_store.CacheDirectory}）");

        // 2. タイルを読む（無ければ国土地理院から取ってくる）
        var (tiles, st) = _store.Load(_zoom, keys, (d, t) => report("航空写真の取得", (double)d / Math.Max(1, t), null), cancel);
        report(stage, 0, $"タイル: 保存済み {st.FromCache:N0} / 新たに取得 {st.Downloaded:N0} / 写真なし {st.Missing:N0}" +
                         (st.Failed > 0 ? $" / 取得失敗 {st.Failed:N0}" : ""));
        if (st.Failed > 0 && st.Failed == st.Total)
            throw new InvalidOperationException("航空写真を 1 枚も取得できませんでした。インターネット接続を確認してください");
        var photo = new PhotoSource(tiles, _zone, _zoom);

        // 3. 位置のずれ
        Func<double, double, (double, double)> offsetAt = (_, _) => (0, 0);
        if (OffsetMode == PhotoOffsetMode.Manual)
        {
            var m = ManualOffset;
            offsetAt = (_, _) => (-m.Dx, -m.Dy); // 色を動かす量 → 写真の色を取る位置
        }
        else if (OffsetMode == PhotoOffsetMode.Auto)
        {
            // 同じ点群の続き（補った水面など）には、最初に推定した結果をそのまま使う
            if (LastAlignment is not { } al)
            {
                LastAlignment = al = Aligner.Estimate(blocks, shift, photo, f => report("位置合わせ", f, null), cancel);
                foreach (var line in al.Summary()) report("位置合わせ", 1, line);
                if (AlignmentCsvPath != null) File.WriteAllText(AlignmentCsvPath, al.ToCsv());
            }
            offsetAt = al.OffsetAt;
        }

        // 4. 色を付ける
        long total = blocks.Sum(b => (long)b.Length), done = 0, missing = 0;
        var (mr, mg, mb) = MissingColor;
        Parallel.ForEach(blocks, po, blk =>
        {
            if (blk.Length == 0) return;
            long miss = 0;
            var span = blk.AsSpan();
            // ブロック（50 m 四方）の中では 1 次式の変換で十分。補正量はブロックの中心の値を使う
            var aff = photo.LocalAffine(span[0].X - shift.X, span[0].Y - shift.Y);
            float cx = 0, cy = 0;
            foreach (ref readonly var p in span) { cx += p.X; cy += p.Y; }
            var (dx, dy) = offsetAt(cx / span.Length, cy / span.Length);
            for (int i = 0; i < span.Length; i++)
            {
                ref var p = ref span[i];
                aff.Map(p.X - shift.X + dx, p.Y - shift.Y + dy, out double px, out double py);
                if (!photo.Sample(px, py, out p.R, out p.G, out p.B)) { p.R = mr; p.G = mg; p.B = mb; miss++; }
            }
            Interlocked.Add(ref missing, miss);
            report(stage, (double)Interlocked.Add(ref done, span.Length) / Math.Max(1, total), null);
        });
        if (missing > 0)
            report(stage, 1, string.Create(Inv, $"写真のない場所の {missing:N0} 点（{100.0 * missing / Math.Max(1, total):0.0}%）は灰色にしました"));
    }

    private static long TileKey(double px, double py) =>
        GsiTileStore.Key((int)Math.Floor(px / GsiTileStore.TileSize), (int)Math.Floor(py / GsiTileStore.TileSize));
}
