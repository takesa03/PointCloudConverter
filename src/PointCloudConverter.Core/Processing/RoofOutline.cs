namespace PointCloudConverter.Core.Processing;

/// <summary>
/// 格子で見つけた屋根の輪郭を、直線の辺と角に整える。
///
/// 格子の縁をそのまま使うと、斜めを向いた建物の壁が波打ち、角が丸くなる。そこで輪郭を一周たどって辺に分け、
/// 建物の主な向きとその直角にそろえ、辺どうしの交点を角にする。直角でない長い辺は、そのままの向きの直線にする。
/// 座標はタイルの隅を原点とする m。輪郭は、屋根が進行方向の左側になる向きにたどる。
/// </summary>
internal static class RoofOutline
{
    /// <param name="Inset">屋根の端から壁までの奥行き（庇の出）</param>
    public readonly record struct Wall(float X0, float Y0, float X1, float Y1, float Inset);

    private const float AxisTolerance = 20;   // 主な向きからのずれがこれ以下なら、直角の辺とみなす（度）
    private const float MinFreeLength = 2.5f;   // 直角でない辺として残す最小の長さ（m）。短いものは角の丸まりとみなして捨てる
    private const float MergeOffset = 0.6f;   // 平行な辺のずれがこれより小さければ 1 本にまとめる（m）
    private const float MinSegment = 0.8f;    // 辺の最小の長さ（m）
    private const float SmallArea = 40f;      // これより小さく、直角にそろわない屋根は長方形とみなす（m2）
    private const float MinHoleArea = 6f;     // 中庭とみなす最小の面積（m2）

    /// <summary>輪郭の 1 辺。Nx・Ny は外向きの法線、Offset は原点からの法線方向の距離</summary>
    private sealed class Side
    {
        public int I0, I1;     // 受け持つ輪郭の点の範囲（I1 は点の数を超えることがある）
        public int Axis;       // 0～3 = 主な向きから 90 度ごと、-1 = 自由な向き
        public float Dx, Dy, Offset, T0, T1;
        public float Nx => Dy;
        public float Ny => -Dx;
    }

    /// <param name="cells">屋根のセルの番号（幅 n の格子）</param>
    /// <param name="inside">そのセルがこの屋根に含まれるか</param>
    /// <param name="refine">辺（始点・向き・長さ）の位置を実測の点に合わせるときの、外向きのずれ。決められなければ NaN</param>
    /// <param name="hasWall">辺（始点・向き・長さ）に壁が付くか。付かない辺は動かさない</param>
    /// <param name="freeForm">直角にそろわない輪郭（曲線の建物など）も認めるか。木の疑いがあれば false</param>
    /// <param name="eave">この屋根の庇の出（m）。hasWall をすべての辺で呼んだあとに尋ねる</param>
    public static List<Wall> Build(List<int> cells, Func<int, bool> inside, int n, float cs,
        Func<float, float, float, float, float, float> refine, Func<float, float, float, float, float, bool> hasWall, Func<float> eave, bool freeForm)
    {
        var loops = Trace(cells, inside, n);
        var walls = new List<Wall>();
        if (loops.Count == 0) return walls;
        var points = loops.ConvertAll(l => Midpoints(l, n + 1, cs));
        var (axis, support) = MainAxis(points);
        foreach (var p in points)
        {
            float area = Area(p);
            if (area < 0 && -area < MinHoleArea) continue; // 点の抜けや小さな突起の跡
            var poly = support > 0.45f ? Rectify(p, axis, refine) : null;
            // 形が大きく変わったら、そろえ方が合っていない
            if (poly == null || Math.Abs(Area(poly) - area) > 0.25f * Math.Abs(area) + 2) 
            {
                // 小さな屋根は 0.5 m の格子では形が決まらず丸くなる。長方形に当てはめ、合わなければ壁を付けない
                if (area < 0) continue;
                poly = area < SmallArea ? Rectangle(p, area) : freeForm ? Simplify(p, 0.4f) : null;
                if (poly == null) continue;
            }
            Inset(poly, hasWall, eave, walls);
        }
        return walls;
    }

    /// <summary>壁の付く辺を庇の分だけ内側へ下げ、隣の辺との交点を角にする</summary>
    private static void Inset((float X, float Y)[] raw, Func<float, float, float, float, float, bool> hasWall, Func<float> eave, List<Wall> walls)
    {
        var p = new List<(float X, float Y)>();
        foreach (var q in raw) if (p.Count == 0 || Far(p[^1], q)) p.Add(q);
        while (p.Count > 1 && !Far(p[^1], p[0])) p.RemoveAt(p.Count - 1);
        int n = p.Count;
        if (n < 3) return;
        static bool Far((float X, float Y) a, (float X, float Y) b) => (a.X - b.X) * (a.X - b.X) + (a.Y - b.Y) * (a.Y - b.Y) > 0.01f;
        var dir = new (float X, float Y)[n]; var depth = new float[n];
        for (int i = 0; i < n; i++)
        {
            var a = p[i]; var b = p[(i + 1) % n];
            float dx = b.X - a.X, dy = b.Y - a.Y, len = MathF.Sqrt(dx * dx + dy * dy);
            dir[i] = (dx / len, dy / len);
            depth[i] = hasWall(a.X, a.Y, dx / len, dy / len, len) ? 1 : 0;
        }
        float e = eave();
        for (int i = 0; i < n; i++) depth[i] *= e;
        var v = new (float X, float Y)[n];
        for (int attempt = 0; attempt < 4; attempt++)
        {
            for (int i = 0; i < n; i++)
            {
                int h = (i + n - 1) % n;
                var a = dir[h]; var b = dir[i];
                float cross = a.X * b.Y - a.Y * b.X;
                // 内向きの法線は (-Y, X)。両方の辺を下げた線の交点を求める
                float ax = -a.Y * depth[h], ay = a.X * depth[h], bx = -b.Y * depth[i], by = b.X * depth[i];
                if (Math.Abs(cross) < 0.15f) { v[i] = (p[i].X + (ax + bx) / 2, p[i].Y + (ay + by) / 2); continue; }
                float t = ((bx - ax) * b.Y - (by - ay) * b.X) / cross;
                v[i] = (p[i].X + ax + a.X * t, p[i].Y + ay + a.Y * t);
            }
            bool ok = true;
            for (int i = 0; i < n && ok; i++)
            {
                var a = v[i]; var b = v[(i + 1) % n];
                ok = (b.X - a.X) * dir[i].X + (b.Y - a.Y) * dir[i].Y > 0;
            }
            if (ok) break;
            // 細い所で辺が裏返るなら、庇を浅くする
            for (int i = 0; i < n; i++) depth[i] = attempt == 2 ? 0 : depth[i] / 2;
        }
        for (int i = 0; i < n; i++)
        {
            var a = v[i]; var b = v[(i + 1) % n];
            if (Far(a, b)) walls.Add(new(a.X, a.Y, b.X, b.Y, depth[i]));
        }
    }

    /// <summary>セルの集まりの縁を一周ずつたどる。格子点の番号（幅 n+1）を返す</summary>
    private static List<List<int>> Trace(List<int> cells, Func<int, bool> inside, int n)
    {
        int w = n + 1;
        int[] step = [1, w, -1, -w]; // 右・上・左・下
        var edges = new Dictionary<int, int>(); // 格子点 → 出ていく向き（ビット）
        void Add(int from, int dir) => edges[from] = edges.GetValueOrDefault(from) | 1 << dir;
        foreach (int c in cells)
        {
            int x = c % n, y = c / n, k = y * w + x;
            if (y == 0 || !inside(c - n)) Add(k, 0);
            if (x == n - 1 || !inside(c + 1)) Add(k + 1, 1);
            if (y == n - 1 || !inside(c + n)) Add(k + w + 1, 2);
            if (x == 0 || !inside(c - 1)) Add(k + w, 3);
        }
        var loops = new List<List<int>>();
        foreach (int start in edges.Keys.OrderBy(k => k).ToList())
            while (edges.TryGetValue(start, out int bits) && bits != 0)
            {
                int dir = System.Numerics.BitOperations.TrailingZeroCount(bits), at = start;
                var loop = new List<int>();
                while (true)
                {
                    edges[at] &= ~(1 << dir);
                    loop.Add(at);
                    at += step[dir];
                    int next = edges.GetValueOrDefault(at);
                    if (at == start && loop.Count > 2 && (next & 1 << (dir + 1) % 4) == 0) break;
                    // 角だけで接するセルとつながらないよう、左へ曲がるのを優先する
                    if ((next & 1 << (dir + 1) % 4) != 0) dir = (dir + 1) % 4;
                    else if ((next & 1 << dir) == 0 && (next & 1 << (dir + 3) % 4) != 0) dir = (dir + 3) % 4;
                    else if ((next & 1 << dir) == 0) break;
                }
                if (loop.Count >= 4) loops.Add(loop);
            }
        return loops;
    }

    private static (float X, float Y)[] Midpoints(List<int> loop, int w, float cs)
    {
        var p = new (float X, float Y)[loop.Count];
        for (int i = 0; i < p.Length; i++)
        {
            int a = loop[i], b = loop[(i + 1) % p.Length];
            p[i] = ((a % w + b % w) * 0.5f * cs, (a / w + b / w) * 0.5f * cs);
        }
        return p;
    }

    private static float Area((float X, float Y)[] p)
    {
        double s = 0;
        for (int i = 0; i < p.Length; i++) { var a = p[i]; var b = p[(i + 1) % p.Length]; s += (double)(a.X - p[0].X) * (b.Y - p[0].Y) - (double)(b.X - p[0].X) * (a.Y - p[0].Y); }
        return (float)(s / 2);
    }

    /// <summary>輪郭の向きを 90 度で折り返して集計し、いちばん多い向き（度）と、それにそろう割合を返す</summary>
    private static (float Angle, float Support) MainAxis(List<(float X, float Y)[]> loops)
    {
        const int reach = 5; // 前後 2.5 m の弦の向き
        var hist = new double[90];
        foreach (var p in loops)
            for (int i = 0; i < p.Length; i++)
            {
                var a = p[(i - reach % p.Length + p.Length) % p.Length]; var b = p[(i + reach) % p.Length];
                float dx = b.X - a.X, dy = b.Y - a.Y, len = MathF.Sqrt(dx * dx + dy * dy);
                if (len < 1) continue;
                double ang = Math.Atan2(dy, dx) * 180 / Math.PI;
                hist[(int)Math.Floor((ang % 90 + 90) % 90) % 90] += len * len; // 角をまたぐ弦は短いので軽くなる
            }
        double Window(int c, int r) { double s = 0; for (int k = -r; k <= r; k++) s += hist[(c + k + 90) % 90]; return s; }
        int best = 0; double top = -1;
        for (int c = 0; c < 90; c++) { double v = Window(c, 4); if (v > top) { top = v; best = c; } }
        double sum = 0, off = 0, total = hist.Sum();
        for (int k = -6; k <= 6; k++) { double v = hist[(best + k + 90) % 90]; sum += v; off += v * k; }
        return total <= 0 ? (0, 0) : ((float)(best + 0.5 + (sum > 0 ? off / sum : 0)), (float)(Window(best, 12) / total));
    }

    /// <summary>輪郭を囲む最小の長方形。すき間が多ければ（長方形らしくなければ）null</summary>
    private static (float X, float Y)[]? Rectangle((float X, float Y)[] p, float area)
    {
        float best = float.MaxValue;
        (float X, float Y)[]? rect = null;
        for (int deg = 0; deg < 90; deg += 2)
        {
            float c = MathF.Cos(deg * MathF.PI / 180), s = MathF.Sin(deg * MathF.PI / 180);
            float u0 = float.MaxValue, u1 = float.MinValue, v0 = float.MaxValue, v1 = float.MinValue;
            foreach (var (x, y) in p)
            {
                float u = x * c + y * s, v = y * c - x * s;
                u0 = Math.Min(u0, u); u1 = Math.Max(u1, u); v0 = Math.Min(v0, v); v1 = Math.Max(v1, v);
            }
            float a = (u1 - u0) * (v1 - v0);
            if (a >= best) continue;
            best = a;
            (float X, float Y) At(float u, float v) => (u * c - v * s, u * s + v * c);
            rect = [At(u0, v0), At(u1, v0), At(u1, v1), At(u0, v1)];
        }
        return area > best * 0.7f ? rect : null;
    }

    private static int[] Split((float X, float Y)[] p, float tolerance)
    {
        // 中心からいちばん遠い点（たいてい角）と、そこからいちばん遠い点で二つに分けて始める
        float cx = p.Average(q => q.X), cy = p.Average(q => q.Y);
        int Far(float x, float y) { int b = 0; float d = -1; for (int i = 0; i < p.Length; i++) { float e = (p[i].X - x) * (p[i].X - x) + (p[i].Y - y) * (p[i].Y - y); if (e > d) { d = e; b = i; } } return b; }
        int s = Far(cx, cy), t = Far(p[s].X, p[s].Y);
        if (t < s) t += p.Length;
        var keep = new SortedSet<int> { s, t, s + p.Length };
        void Rec(int a, int b)
        {
            var (ax, ay) = p[a % p.Length]; var (bx, by) = p[b % p.Length];
            float dx = bx - ax, dy = by - ay, len = MathF.Sqrt(dx * dx + dy * dy), max = tolerance;
            int at = -1;
            for (int i = a + 1; i < b; i++)
            {
                var (x, y) = p[i % p.Length];
                float d = len < 1e-3f ? MathF.Sqrt((x - ax) * (x - ax) + (y - ay) * (y - ay)) : Math.Abs((x - ax) * dy - (y - ay) * dx) / len;
                if (d > max) { max = d; at = i; }
            }
            if (at < 0) return;
            keep.Add(at); Rec(a, at); Rec(at, b);
        }
        Rec(s, t); Rec(t, s + p.Length);
        return keep.ToArray();
    }

    private static (float X, float Y)[] Simplify((float X, float Y)[] p, float tolerance)
    {
        // 格子の段を均してから折れ線にする
        var q = new (float X, float Y)[p.Length];
        for (int i = 0; i < p.Length; i++)
        {
            float x = 0, y = 0;
            for (int k = -2; k <= 2; k++) { var a = p[(i + k + p.Length * 2) % p.Length]; x += a.X; y += a.Y; }
            q[i] = (x / 5, y / 5);
        }
        var v = Split(q, tolerance);
        return v.Take(v.Length - 1).Select(i => q[i % q.Length]).ToArray();
    }

    private static (float X, float Y)[]? Rectify((float X, float Y)[] p, float axis, Func<float, float, float, float, float, float> refine)
    {
        int n = p.Length;
        var v = Split(p, 0.7f);
        var sides = new List<Side>();
        for (int i = 0; i + 1 < v.Length; i++)
        {
            var a = p[v[i] % n]; var b = p[v[i + 1] % n];
            float dx = b.X - a.X, dy = b.Y - a.Y, len = MathF.Sqrt(dx * dx + dy * dy);
            if (len < 0.5f) continue;
            double turn = (Math.Atan2(dy, dx) * 180 / Math.PI - axis) / 90;
            int k = (int)Math.Round(turn);
            // 長い辺は少しの角度でも端が大きくずれるので、そろえるのはずれが小さいときだけ
            double diff = Math.Abs(turn - k) * 90;
            bool snap = diff <= AxisTolerance && (diff <= 5 || len * Math.Sin(diff * Math.PI / 180) < 1.2);
            if (!snap && len < MinFreeLength) continue; // 丸まった角。両隣の辺を延ばして角にする
            var s = new Side { I0 = v[i], I1 = v[i + 1], Axis = snap ? (k % 4 + 4) % 4 : -1 };
            if (snap)
            {
                double r = (axis + 90 * k) * Math.PI / 180;
                s.Dx = (float)Math.Cos(r); s.Dy = (float)Math.Sin(r);
            }
            else { s.Dx = dx / len; s.Dy = dy / len; }
            s.Offset = OffsetOf(p, s);
            sides.Add(s);
        }

        if (!Clean(p, sides, MergeOffset)) return null;
        // 屋根の端の実測点に合わせる（格子の 0.5 m より細かく決まる）
        foreach (var s in sides)
        {
            float x = s.Dx * s.T0 + s.Nx * s.Offset, y = s.Dy * s.T0 + s.Ny * s.Offset;
            float d = refine(x, y, s.Dx, s.Dy, s.T1 - s.T0);
            if (!float.IsNaN(d)) s.Offset += d;
        }
        if (!Clean(p, sides, 0.35f)) return null;
        return Vertices(p, sides);
    }

    /// <summary>辺の法線方向の位置。両端は角の丸まりを含むので除き、中央の点の中央値を採る</summary>
    private static float OffsetOf((float X, float Y)[] p, Side s)
    {
        int cut = (s.I1 - s.I0) / 6;
        var d = new List<float>();
        for (int i = s.I0 + cut; i <= s.I1 - cut; i++) { var q = p[i % p.Length]; d.Add(q.X * s.Nx + q.Y * s.Ny); }
        d.Sort();
        // 斜めの辺では格子の縁が段になる。中央値は段の偏りを受けるので、中ほどの平均にする
        int a = d.Count / 4, b = d.Count - a;
        float sum = 0;
        for (int i = a; i < b; i++) sum += d[i];
        return sum / (b - a);
    }

    /// <summary>ずれの小さい平行な辺をまとめ、短すぎる辺を除く。辺が足りなくなったら false</summary>
    private static bool Clean((float X, float Y)[] p, List<Side> sides, float merge)
    {
        while (true)
        {
            if (sides.Count < 3) return false;
            bool changed = false;
            for (int i = 0; i < sides.Count && sides.Count > 3; i++)
            {
                var a = sides[i]; var b = sides[(i + 1) % sides.Count];
                if (a.Axis < 0 || a.Axis != b.Axis || Math.Abs(a.Offset - b.Offset) >= merge) continue;
                float la = a.I1 - a.I0, lb = b.I1 - b.I0;
                a.Offset = (a.Offset * la + b.Offset * lb) / (la + lb);
                a.I1 = b.I1 < a.I0 ? b.I1 + p.Length : b.I1;
                sides.Remove(b);
                changed = true; i--;
                if (i < -1) i = -1;
            }
            Vertices(p, sides);
            int shortest = -1; float min = MinSegment;
            for (int i = 0; i < sides.Count; i++) { float len = sides[i].T1 - sides[i].T0; if (len < min) { min = len; shortest = i; } }
            if (shortest >= 0 && sides.Count > 4) { sides.RemoveAt(shortest); changed = true; }
            if (!changed) return true;
        }
    }

    /// <summary>隣り合う辺の交点を角にする。平行な辺の間は、直角の短い辺でつなぐ</summary>
    private static (float X, float Y)[] Vertices((float X, float Y)[] p, List<Side> sides)
    {
        var v = new List<(float X, float Y)>();
        for (int i = 0; i < sides.Count; i++)
        {
            var a = sides[i]; var b = sides[(i + 1) % sides.Count];
            float cross = a.Dx * b.Dy - a.Dy * b.Dx;
            if (Math.Abs(cross) > 0.3f)
            {
                float x = (a.Offset * b.Ny - b.Offset * a.Ny) / cross, y = (a.Nx * b.Offset - b.Nx * a.Offset) / cross;
                a.T1 = x * a.Dx + y * a.Dy; b.T0 = x * b.Dx + y * b.Dy;
                v.Add((x, y));
            }
            else
            {
                int end = a.I1, start = b.I0 < end - p.Length / 2 ? b.I0 + p.Length : b.I0;
                var q = p[((end + start) / 2 % p.Length + p.Length) % p.Length];
                a.T1 = q.X * a.Dx + q.Y * a.Dy; b.T0 = q.X * b.Dx + q.Y * b.Dy;
                v.Add((a.Dx * a.T1 + a.Nx * a.Offset, a.Dy * a.T1 + a.Ny * a.Offset));
                v.Add((b.Dx * b.T0 + b.Nx * b.Offset, b.Dy * b.T0 + b.Ny * b.Offset));
            }
        }
        return v.ToArray();
    }
}
