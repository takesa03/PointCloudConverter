using System.Numerics;
using System.Text.Json.Serialization;

namespace PointCloudConverter.Core.Coloring;

/// <summary>
/// 色調のまとまり（撮影の違いなど）と、まとまりごとの補正量。
/// 範囲は東西・南北の直線（写真の向きに合わせてわずかに傾く）で区切り、区切られた長方形をまとまりの番号に対応させる。座標は .pcb と同じ（X = 東、Z = 北）。
/// </summary>
public sealed class ToneModel
{
    public float[] LinesX { get; set; } = [];
    public float[] LinesZ { get; set; } = [];
    /// <summary>直線の傾き。LinesX は X = LinesX + TiltX × Z、LinesZ は Z = LinesZ + TiltZ × X。空なら傾きなし</summary>
    public float[] TiltX { get; set; } = [];
    public float[] TiltZ { get; set; } = [];
    /// <summary>長方形（南から北、西から東の順）→ まとまりの番号</summary>
    public int[] RegionOf { get; set; } = [];
    /// <summary>まとまりの面積（m²）</summary>
    public double[] Area { get; set; } = [];
    /// <summary>まとまり × RGB の補正量（自然対数）。植生とそれ以外で分ける。基準を引く前の値</summary>
    public float[] Vegetation { get; set; } = [];
    public float[] Other { get; set; } = [];
    /// <summary>写真の継ぎ目の補正。まとまりごとの補正のあとにかける。継ぎ目がなければ null</summary>
    public SeamModel? Seams { get; set; }

    public int Regions => Area.Length;

    /// <summary>まとまりの分け方が同じか（番号ごとの微調整を引き継げるか）</summary>
    public bool SameRegions(ToneModel? o) =>
        o != null && Regions == o.Regions && RegionOf.AsSpan().SequenceEqual(o.RegionOf)
        && Near(LinesX, o.LinesX, 0.5f) && Near(LinesZ, o.LinesZ, 0.5f) && Near(Tilt(TiltX, LinesX), Tilt(o.TiltX, o.LinesX), 5e-4f) && Near(Tilt(TiltZ, LinesZ), Tilt(o.TiltZ, o.LinesZ), 5e-4f);

    private static bool Near(float[] a, float[] b, float limit) => a.Length == b.Length && a.Zip(b).All(p => Math.Abs(p.First - p.Second) <= limit);
    private static float[] Tilt(float[] tilt, float[] lines) => tilt.Length == 0 ? new float[lines.Length] : tilt;

    public int RegionAt(float x, float z)
    {
        int c = 0, r = 0;
        if (TiltX.Length > 0) { for (int i = 0; i < LinesX.Length; i++) if (x >= LinesX[i] + TiltX[i] * z) c++; }
        else while (c < LinesX.Length && x >= LinesX[c]) c++;
        if (TiltZ.Length > 0) { for (int i = 0; i < LinesZ.Length; i++) if (z >= LinesZ[i] + TiltZ[i] * x) r++; }
        else while (r < LinesZ.Length && z >= LinesZ[r]) r++;
        return RegionOf[r * (LinesX.Length + 1) + c];
    }

    public bool IsValid() =>
        LinesX.Length <= 1000 && LinesZ.Length <= 1000 && Regions > 0
        && (TiltX.Length == 0 || TiltX.Length == LinesX.Length) && (TiltZ.Length == 0 || TiltZ.Length == LinesZ.Length)
        && RegionOf.Length == (LinesX.Length + 1) * (LinesZ.Length + 1)
        && Vegetation.Length == 3 * Regions && Other.Length == 3 * Regions
        && RegionOf.All(r => r >= 0 && r < Regions)
        && (Seams == null || Seams.IsValid())
        && Vegetation.Concat(Other).Concat(LinesX).Concat(LinesZ).Concat(TiltX).Concat(TiltZ).All(float.IsFinite);
}

/// <summary>色の微調整。値はどれも -100〜100 で、0 なら何もしない</summary>
public record FineTuning
{
    public int Brightness { get; init; }
    public int Contrast { get; init; }
    public int Saturation { get; init; }
    /// <summary>+ で暖かく（赤み）、- で冷たく（青み）</summary>
    public int Temperature { get; init; }
    /// <summary>+ で赤紫、- で緑</summary>
    public int Tint { get; init; }
    /// <summary>植生だけの色合い。+ で青緑、- で黄緑</summary>
    public int GreenHue { get; init; }
    /// <summary>植生だけの鮮やかさ</summary>
    public int GreenSaturation { get; init; }

    [JsonIgnore] public bool IsZero => (Brightness | Contrast | Saturation | Temperature | Tint | GreenHue | GreenSaturation) == 0;

    private protected static int Limit(int v) => Math.Clamp(v, -100, 100);

    /// <summary>微調整の値だけを取り出したもの</summary>
    public FineTuning Fine() => new()
    {
        Brightness = Limit(Brightness), Contrast = Limit(Contrast), Saturation = Limit(Saturation), Temperature = Limit(Temperature),
        Tint = Limit(Tint), GreenHue = Limit(GreenHue), GreenSaturation = Limit(GreenSaturation),
    };
}

/// <summary>色の調整の設定。FineTuning の値は全体の微調整で、Regions の値はそれに上乗せする</summary>
public sealed record ToneSettings : FineTuning
{
    /// <summary>基準の色を「全体の中間」にするときの BaseRegion</summary>
    public const int Middle = -1;

    /// <summary>色調をそろえる強さ（0〜100）。0 ならそろえない</summary>
    public int Strength { get; init; }
    /// <summary>基準にするまとまりの番号。Middle なら全体の中間</summary>
    public int BaseRegion { get; init; } = Middle;
    /// <summary>まとまりごとの微調整。まとまりの数より短ければ、残りは上乗せなし</summary>
    public FineTuning[] Regions { get; init; } = [];

    public FineTuning Region(int r) => r < Regions.Length ? Regions[r] : new();

    public ToneSettings WithRegion(int r, FineTuning fine)
    {
        var list = Enumerable.Range(0, Math.Max(Regions.Length, r + 1)).Select(i => i == r ? fine.Fine() : Region(i)).ToList();
        while (list.Count > 0 && list[^1].IsZero) list.RemoveAt(list.Count - 1); // 同じ設定が、いつも同じ形になるように
        return this with { Regions = [.. list] };
    }

    /// <summary>見て覚えている印象（緑は鮮やか、全体はくっきり）に近づける、控えめな組み合わせ</summary>
    public ToneSettings WithMemoryColor() => this with
    {
        Brightness = 8, Contrast = 20, Saturation = 12, Temperature = 4, Tint = 0, GreenHue = 0, GreenSaturation = 20,
    };

    /// <summary>全体の微調整だけを 0 にする</summary>
    public ToneSettings WithoutFineTuning() => new() { Strength = Strength, BaseRegion = BaseRegion, Regions = Regions };

    public ToneSettings Clamped(int regions)
    {
        var s = this with
        {
            Strength = Math.Clamp(Strength, 0, 100), BaseRegion = BaseRegion >= 0 && BaseRegion < regions ? BaseRegion : Middle, Regions = [],
            Brightness = Limit(Brightness), Contrast = Limit(Contrast), Saturation = Limit(Saturation), Temperature = Limit(Temperature),
            Tint = Limit(Tint), GreenHue = Limit(GreenHue), GreenSaturation = Limit(GreenSaturation),
        };
        for (int r = 0; r < Math.Min(regions, Regions?.Length ?? 0); r++) if (Regions![r] is { } fine) s = s.WithRegion(r, fine);
        return s;
    }

    public bool Equals(ToneSettings? o) =>
        base.Equals(o) && Strength == o!.Strength && BaseRegion == o.BaseRegion && Regions.AsSpan().SequenceEqual(o.Regions);
    public override int GetHashCode() => HashCode.Combine(base.GetHashCode(), Strength, BaseRegion, Regions.Length);
}

/// <summary>微調整 1 組の計算。明るさ・コントラストは表にしておく</summary>
internal sealed class FineTransform
{
    private readonly Vector3 _balance;
    private readonly float _saturation, _greenSaturation, _greenHue;
    private readonly float[] _tone = new float[256]; // 明るさ（0〜255）→ 倍率

    /// <param name="extra">s に上乗せする値</param>
    public FineTransform(FineTuning s, FineTuning extra)
    {
        float t = (s.Temperature + extra.Temperature) / 100f, m = (s.Tint + extra.Tint) / 100f;
        _balance = new Vector3(1 + 0.25f * t + 0.06f * m, 1 - 0.18f * m, 1 - 0.25f * t + 0.06f * m);
        _balance /= Vector3.Dot(_balance, ToneTransform.Luma); // 明るさは変えない
        _saturation = Math.Max(0, 1 + (s.Saturation + extra.Saturation) / 100f);
        _greenSaturation = Math.Max(-1, (s.GreenSaturation + extra.GreenSaturation) / 100f);
        _greenHue = 0.25f * (s.GreenHue + extra.GreenHue) / 100f;
        // コントラストは、100 を超えると暗い側の明暗が逆転する
        double gamma = Math.Pow(2, -(s.Brightness + extra.Brightness) / 100.0), c = Math.Clamp(s.Contrast + extra.Contrast, -100, 100) / 100.0;
        for (int i = 0; i < 256; i++)
        {
            double y0 = Math.Max(i, 0.5) / 255, y = Math.Pow(y0, gamma);
            y = Math.Clamp(y + 2 * c * y * (1 - y) * (y - 0.45), 0, 1);
            _tone[i] = (float)(y / y0);
        }
    }

    public Vector3 Apply(Vector3 c)
    {
        float w = _greenHue != 0 || _greenSaturation != 0 ? ToneTransform.Greenness(c) : 0;
        c *= _balance;
        if (w > 0) c *= new Vector3(1 - _greenHue * w, 1, 1 + _greenHue * w);
        float y = Vector3.Dot(c, ToneTransform.Luma);
        c = new Vector3(y) + (c - new Vector3(y)) * (_saturation * (1 + _greenSaturation * w));
        return ToneTransform.Limit(Vector3.Max(c, Vector3.Zero) * _tone[Math.Clamp((int)(y + 0.5f), 0, 255)]);
    }
}

/// <summary>元の色から調整後の色を求める。いつも元の色から計算するので、何度やり直しても劣化しない</summary>
public sealed class ToneTransform
{
    private readonly ToneModel? _model;
    private readonly SeamModel? _seams;
    private readonly float _strength;
    private readonly Vector3[] _veg = [], _other = [];
    private readonly FineTransform? _fine;            // 全体で同じ微調整をかけるとき
    private readonly FineTransform?[]? _regionFine;   // まとまりごとに違う微調整をかけるとき
    private readonly ToneModel? _regions;
    internal static readonly Vector3 Luma = new(0.299f, 0.587f, 0.114f);

    public ToneTransform(ToneModel? model, ToneSettings s)
    {
        if (model != null && s.Strength > 0)
        {
            _model = model;
            float k = _strength = s.Strength / 100f;
            _seams = model.Seams;
            _seams?.Prepare();
            _veg = Gains(model, model.Vegetation, s.BaseRegion, k);
            _other = Gains(model, model.Other, s.BaseRegion, k);
        }
        if (model != null && s.Regions.Any(r => !r.IsZero))
        {
            _regions = model;
            _regionFine = Enumerable.Range(0, model.Regions).Select(r => s.IsZero && s.Region(r).IsZero ? null : new FineTransform(s, s.Region(r))).ToArray();
        }
        else if (!s.IsZero) _fine = new FineTransform(s, new());
    }

    public bool IsIdentity => _model == null && _fine == null && _regionFine == null;

    private static Vector3[] Gains(ToneModel m, float[] g, int baseRegion, float k)
    {
        Vector3 At(int r) => new(g[3 * r], g[3 * r + 1], g[3 * r + 2]);
        Vector3 origin = Vector3.Zero;
        if (baseRegion >= 0 && baseRegion < m.Regions) origin = At(baseRegion);
        else
        {
            double total = m.Area.Sum();
            for (int r = 0; r < m.Regions; r++) origin += At(r) * (float)(m.Area[r] / total);
        }
        var result = new Vector3[m.Regions];
        for (int r = 0; r < result.Length; r++)
        {
            var v = (At(r) - origin) * k;
            result[r] = new Vector3(MathF.Exp(v.X), MathF.Exp(v.Y), MathF.Exp(v.Z));
        }
        return result;
    }

    /// <summary>植生らしさ（0〜1）。緑が赤・青の平均より強いほど大きい</summary>
    public static float Greenness(Vector3 c)
    {
        float excess = c.Y - (c.X + c.Z) / 2;
        return Math.Clamp((excess / (Vector3.Dot(c, Luma) + 10) - 0.03f) * 10, 0, 1);
    }

    /// <summary>色は 0x00RRGGBB</summary>
    public uint Apply(float x, float z, uint rgb)
    {
        var c = new Vector3((byte)(rgb >> 16), (byte)(rgb >> 8), (byte)rgb);
        int region = -1;
        if (_model != null)
        {
            region = _model.RegionAt(x, z);
            c *= Vector3.Lerp(_other[region], _veg[region], Greenness(c));
            if (_seams != null)
            {
                var g = _seams.At(x, z) * _strength;
                c *= new Vector3(MathF.Exp(g.X), MathF.Exp(g.Y), MathF.Exp(g.Z));
            }
            c = Limit(c);
        }
        var fine = _regionFine == null ? _fine : _regionFine[region >= 0 ? region : _regions!.RegionAt(x, z)];
        if (fine != null) c = fine.Apply(c);
        return (uint)(c.X + 0.5f) << 16 | (uint)(c.Y + 0.5f) << 8 | (uint)(c.Z + 0.5f);
    }

    /// <summary>255 を超えたら、色合いを保ったまま明るさを下げる（白飛びと色の転びを防ぐ）</summary>
    internal static Vector3 Limit(Vector3 c)
    {
        float max = Math.Max(c.X, Math.Max(c.Y, c.Z));
        return max > 255 ? c * (255 / max) : c;
    }

    public void Apply(Vector3[] positions, uint[] original, uint[] result, CancellationToken cancel)
    {
        if (IsIdentity) { Array.Copy(original, result, original.Length); return; }
        const int part = 1 << 16;
        Parallel.For(0, (original.Length + part - 1) / part, new ParallelOptions { CancellationToken = cancel }, p =>
        {
            for (int i = p * part, e = Math.Min(original.Length, i + part); i < e; i++)
                result[i] = Apply(positions[i].X, positions[i].Z, original[i]);
        });
    }
}
