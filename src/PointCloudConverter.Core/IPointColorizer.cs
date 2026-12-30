namespace PointCloudConverter.Core;

/// <summary>
/// 間引いたあとの点に色を付ける処理（航空写真など）。ConvertJob が書き出しの直前に呼ぶ。
/// </summary>
public interface IPointColorizer
{
    /// <summary>ログに出す説明（出典を含める）</summary>
    string Description { get; }

    /// <summary>色が分からない場所の点に付ける色</summary>
    (byte R, byte G, byte B) MissingColor { get; }

    /// <summary>
    /// blocks の各点の R,G,B を書き換える。点の座標はシフト後なので、元の座標は (点 − shift)。
    /// 進捗とメッセージは report(段階, 割合, メッセージ) で返す。
    /// </summary>
    void Colorize(IReadOnlyList<CloudPoint[]> blocks, Vector3d shift,
        Action<string, double, string?> report, CancellationToken cancel);
}
