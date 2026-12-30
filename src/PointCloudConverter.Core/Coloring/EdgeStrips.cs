using System.Numerics;

namespace PointCloudConverter.Core.Coloring;

/// <summary>
/// 境目の候補の直線 1 本の周りを、格子より細かく測ったもの。線の位置と傾きを合わせ、区間ごとの段差を返す。
/// 位置は格子の単位で、線が南北（Vertical）なら u = 東西・v = 南北、東西ならその逆。
/// </summary>
internal sealed class EdgeStrips
{
    private const int Half = 8;           // 線の両側に取る格子の数
    private const int Sub = 8;            // 格子 1 つの分割数
    private const int K = 2 * Half * Sub;
    private const float MaxSlope = 0.009f; // 写真の傾きとみなす上限（約 0.5°。実例で 0.33°。滑走路などの斜めの線を除く）
    private const float Floor = 0.02f;    // 周りの段差がこれより小さくても、これだけはあるとみなす

    public bool Vertical { get; private init; }
    public int Rows { get; private init; }
    /// <summary>線の位置。v の所で u = Pos + Slope × v</summary>
    public float Pos { get; private set; }
    public float Slope { get; private set; }
    /// <summary>傾きを決めるのに使えた段差の合計。大きいほど確か</summary>
    public float Weight { get; private set; }
    public float At(float v) => Pos + Slope * v;

    private int _line;
    private Vector4[] _sum = [];  // 行 × K。色の対数の和と点数
    private Vector3[] _step = []; // 行 × K。その位置の両側 1 格子分の平均の差。測れなければ NaN
    private Vector3[] _far = [];  // 同じ位置の、両側 1 格子を飛ばした先の 2 格子分の平均の差

    public static List<EdgeStrips> Build(ToneAnalyzer.Grid g, List<int> lx, List<int> lz, Vector3[] pos, uint[] col,
        IReadOnlyList<(int Start, int Count)> blocks, CancellationToken cancel)
    {
        EdgeStrips New(int line, bool vertical) => new() { Vertical = vertical, Rows = vertical ? g.H : g.W, _line = line, Pos = line, _sum = new Vector4[(vertical ? g.H : g.W) * K] };
        var all = lx.Select(l => New(l, true)).Concat(lz.Select(l => New(l, false))).ToList();
        var log = Enumerable.Range(0, 256).Select(v => MathF.Log(Math.Max(v, 4))).ToArray();
        Parallel.For(0, blocks.Count, new ParallelOptions { CancellationToken = cancel }, q =>
        {
            var b = blocks[q];
            if (b.Count == 0) return;
            var r = g.Bounds[q];
            foreach (var s in all)
            {
                float u0 = s.Vertical ? g.X0 : g.Z0, v0 = s.Vertical ? g.Z0 : g.X0, from = u0 + (s._line - Half) * g.Cell;
                if ((s.Vertical ? r.X1 : r.Z1) < from || (s.Vertical ? r.X0 : r.Z0) > from + 2 * Half * g.Cell) continue;
                int t0 = Math.Clamp((int)(((s.Vertical ? r.Z0 : r.X0) - v0) / g.Cell), 0, s.Rows - 1), t1 = Math.Clamp((int)(((s.Vertical ? r.Z1 : r.X1) - v0) / g.Cell), t0, s.Rows - 1);
                var local = new Vector4[(t1 - t0 + 1) * K];
                float scale = Sub / g.Cell;
                for (int i = b.Start; i < b.Start + b.Count; i++)
                {
                    var p = pos[i];
                    int k = (int)MathF.Floor(((s.Vertical ? p.X : p.Z) - from) * scale);
                    if ((uint)k >= K) continue;
                    int t = Math.Clamp((int)(((s.Vertical ? p.Z : p.X) - v0) / g.Cell), t0, t1);
                    uint c = col[i];
                    local[(t - t0) * K + k] += new Vector4(log[(byte)(c >> 16)], log[(byte)(c >> 8)], log[(byte)c], 1);
                }
                lock (s) for (int i = 0; i < local.Length; i++) s._sum[t0 * K + i] += local[i];
            }
        });
        Parallel.ForEach(all, s => s.Differentiate());
        return all;
    }

    private void Differentiate()
    {
        _step = Differences(0, Sub);
        _far = Differences(Sub, 2 * Sub);
        _sum = [];
    }

    /// <summary>各位置から両側へ skip だけ離れた先の、幅 width の平均の差</summary>
    private Vector3[] Differences(int skip, int width)
    {
        var result = new Vector3[_sum.Length];
        Array.Fill(result, new Vector3(float.NaN));
        var to = new Vector4[K + 1]; // 行の先頭からの和
        for (int t = 0; t < Rows; t++)
        {
            for (int k = 0; k < K; k++) to[k + 1] = to[k] + _sum[t * K + k];
            for (int k = skip + width; k + skip + width <= K; k++)
            {
                Vector4 a = to[k - skip] - to[k - skip - width], b = to[k + skip + width] - to[k + skip];
                if (a.W < 0.5f || b.W < 0.5f) continue;
                var d = b / b.W - a / a.W;
                result[t * K + k] = new(d.X, d.Y, d.Z);
            }
        }
        return result;
    }

    /// <summary>行 rows について、線から offset（分割の数）だけ離れた所の段差の大きさ（中央値）。測れない行が多ければ負</summary>
    private static float Size(Vector3[] steps, List<int> rows, Func<int, int> center, int offset, List<float>[] buffer)
    {
        foreach (var l in buffer) l.Clear();
        foreach (int t in rows)
        {
            int k = center(t) + offset;
            if (k < 0 || k >= K) continue;
            var d = steps[t * K + k];
            if (float.IsNaN(d.X)) continue;
            for (int c = 0; c < 3; c++) buffer[c].Add(d[c]);
        }
        if (buffer[0].Count < rows.Count * 0.5f) return -1;
        return Math.Max(Math.Abs(ToneAnalyzer.Median(buffer[0])), Math.Max(Math.Abs(ToneAnalyzer.Median(buffer[1])), Math.Abs(ToneAnalyzer.Median(buffer[2]))));
    }

    private static List<float>[] Buffer() => [[], [], []];

    /// <summary>区間ごとに段差のいちばん大きい位置を求め、それらが最も多く乗る直線に合わせる。use は使う行（null なら全部）</summary>
    public void Fit(bool[]? use)
    {
        int seg = Math.Max(16, Rows > 0 ? Math.Min(80, Rows / 3) : 16);
        var buffer = Buffer();
        var found = new List<(float V, float U, float W)>();
        var total = new float[K];
        for (int s = 0; s < Rows; s += seg)
        {
            var rows = Enumerable.Range(s, Math.Min(seg, Rows - s)).Where(t => use == null || use[t]).ToList();
            if (rows.Count < 12) continue;
            var size = new float[K];
            for (int k = Sub; k + Sub <= K; k++) size[k] = Math.Max(0, Size(_step, rows, _ => k, 0, buffer));
            for (int k = 0; k < K; k++) total[k] += size[k] * rows.Count;
            int best = Array.IndexOf(size, size.Max());
            float usual = ToneAnalyzer.Median(size.Where(v => v > 0).ToList());
            if (size[best] > 0.05f && size[best] > 3 * usual) found.Add(((float)rows.Average() + 0.5f, _line - Half + best / (float)Sub, size[best] * rows.Count));
        }
        // 直線に乗る（ずれが格子の半分以内）点が最も多くなる組み合わせを選び、それらで合わせ直す
        List<(float V, float U, float W)> on = [];
        float weight = 0;
        for (int a = 0; a < found.Count; a++)
            for (int b = a + 1; b < found.Count; b++)
            {
                float slope = (found[b].U - found[a].U) / (found[b].V - found[a].V);
                if (Math.Abs(slope) > MaxSlope) continue;
                var near = found.Where(p => Math.Abs(p.U - found[a].U - slope * (p.V - found[a].V)) < 0.5f).ToList();
                if (near.Sum(p => p.W) is var w && w > weight) (on, weight) = (near, w);
            }
        if (on.Count >= 3)
        {
            float mv = on.Sum(p => p.V * p.W) / weight, mu = on.Sum(p => p.U * p.W) / weight;
            float slope = on.Sum(p => p.W * (p.V - mv) * (p.U - mu)) / on.Sum(p => p.W * (p.V - mv) * (p.V - mv));
            if (Math.Abs(slope) <= MaxSlope) { (Slope, Pos, Weight) = (slope, mu - slope * mv, weight); return; }
        }
        // 短くて傾きが分からない線は、傾きなしで位置だけを合わせる
        int at = Enumerable.Range((Half - 2) * Sub, 4 * Sub + 1).MaxBy(k => total[k]);
        (Slope, Pos, Weight) = (0, total[at] > 0 ? _line - Half + at / (float)Sub : _line, 0);
    }

    /// <summary>行ごとの段差（色の対数）。写真の境目とみなせない所は 0、測れない所は NaN</summary>
    public Vector3[] Edge { get; private set; } = [];

    /// <summary>
    /// 行ごとの段差を求める。段差が 4 区間（約 300 m。はっきりした段差なら 3 区間）続くか、6 区間のうち 5 区間で出る所と、その近くだけを残す。
    /// 田畑の縁や農道は、短い範囲では段差があっても、長くは続かない
    /// </summary>
    public void FindEdge(int seg)
    {
        int n = (Rows + seg - 1) / seg;
        var step = new Vector3?[n];
        for (int i = 0; i < n; i++) step[i] = Measure(i * seg, Math.Min(Rows, (i + 1) * seg));
        bool Has(int i) => step[i] is { } v && v != default;
        var keep = new bool[n];
        foreach (var (len, most, least) in new[] { (3, 3, 0.2f), (4, 4, 0), (6, 5, 0) })
            for (int a = 0; a + len <= n; a++)
            {
                var span = Enumerable.Range(a, len).ToList();
                if (!Has(a) || !Has(a + len - 1) || span.Any(i => step[i] == null) || span.Count(Has) < most || span.Average(i => Vector3.Abs(step[i]!.Value) is var v ? Math.Max(v.X, Math.Max(v.Y, v.Z)) : 0) < least) continue;
                foreach (int i in span) keep[i] = true;
            }
        // 続いている所のすぐ先（間が 2 区間まで）に出る段差も、同じ境目の続きとみなす
        for (bool more = true; more;)
        {
            more = false;
            for (int i = 0; i < n; i++)
                if (!keep[i] && Has(i) && Enumerable.Range(Math.Max(0, i - 3), Math.Min(n, i + 4) - Math.Max(0, i - 3)).Any(k => keep[k] && Has(k))) keep[i] = more = true;
        }
        Edge = new Vector3[Rows];
        for (int i = 0; i < n; i++)
        {
            var v = step[i] == null ? new Vector3(float.NaN) : keep[i] ? step[i]!.Value : default;
            Edge.AsSpan(i * seg, Math.Min(seg, Rows - i * seg)).Fill(v);
        }
    }

    /// <summary>平行な線 o との間が細い帯（滑走路や広い道路）なら、両方の段差を消す。帯の両縁では、段差が逆向きで同じくらいになる</summary>
    public void CancelBand(EdgeStrips o, float width)
    {
        for (int t = 0; t < Rows; t++)
        {
            Vector3 a = Edge[t], b = o.Edge[t];
            if (float.IsNaN(a.X) || float.IsNaN(b.X) || a == default || b == default || Math.Abs(At(t) - o.At(t)) > width) continue;
            if (Vector3.Dot(a, b) >= 0 || (a + b).Length() > 0.6f * Math.Max(a.Length(), b.Length())) continue;
            Edge[t] = o.Edge[t] = default;
        }
    }

    /// <summary>行 from～to の段差。周りの段差（地面の模様）に埋もれていれば 0。測れなければ null</summary>
    private Vector3? Measure(int from, int to)
    {
        var rows = Enumerable.Range(from, to - from).ToList();
        if (rows.Count < 6) return null;
        var buffer = Buffer();
        int Center(int t) => (int)MathF.Round((At(t + 0.5f) - _line + Half) * Sub);
        const int near = 3; // 線の位置の誤差として許す幅（分割の数）
        float Most(int offset) => Enumerable.Range(offset - near, 2 * near + 1).Max(o => Size(_step, rows, Center, o, buffer));
        float step = Most(0);
        if (step < 0) return null;
        // 農道や水路のような細い線は、すぐ両側では色が変わっても、その先では元に戻る。写真の境目なら先でも違ったまま
        float far = Size(_far, rows, Center, 0, buffer);
        if (far < 0) return null; // データの端で、片側にほとんど点がない
        step = Math.Min(step, far);
        var around = new List<float>();
        for (int o = Sub + near + 1; o < K; o += 4)
        {
            if (Most(o) is >= 0 and var a) around.Add(a);
            if (Most(-o) is >= 0 and var b) around.Add(b);
        }
        if (around.Count < 4) return null;
        if (step <= 2.5f * Math.Max(ToneAnalyzer.Median(around), Floor)) return default(Vector3);
        // 大きさは上で決めた値、向きは線の位置での値
        Size(_step, rows, Center, 0, buffer);
        var d = new Vector3(ToneAnalyzer.Median(buffer[0]), ToneAnalyzer.Median(buffer[1]), ToneAnalyzer.Median(buffer[2]));
        float size = Vector3.Abs(d) is var m ? Math.Max(m.X, Math.Max(m.Y, m.Z)) : 0;
        return size > 0 ? d * (step / size) : default(Vector3);
    }
}
