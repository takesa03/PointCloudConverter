using System.Runtime.InteropServices;

namespace PointCloudConverter.Core.IO;

/// <summary>.pcb を読み、仕様の条件を満たしているか調べる（確認用）</summary>
public static class PcbReader
{
    public sealed class PcbData
    {
        public int Points;
        public float CellSize;
        public (int Start, int Count, float Cx, float Cy, float Cz, float Sx, float Sy, float Sz)[] Blocks = Array.Empty<(int, int, float, float, float, float, float, float)>();
        public float[] Positions = Array.Empty<float>(); // x,y,z（Y-up）× N
        public float[] Colors = Array.Empty<float>();
        public long FileBytes;
    }

    public static PcbData Read(string path)
    {
        using var fs = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.Read, 1 << 20);
        using var r = new BinaryReader(fs);
        if (r.ReadUInt32() != PcbWriter.Magic) throw new InvalidDataException("PCB1 ではありません");
        int ver = r.ReadInt32();
        if (ver != PcbWriter.Version) throw new InvalidDataException($"version {ver} は未対応");
        var d = new PcbData { Points = r.ReadInt32(), CellSize = r.ReadSingle(), FileBytes = fs.Length };
        int nb = r.ReadInt32();
        d.Blocks = new (int, int, float, float, float, float, float, float)[nb];
        for (int i = 0; i < nb; i++)
            d.Blocks[i] = (r.ReadInt32(), r.ReadInt32(), r.ReadSingle(), r.ReadSingle(), r.ReadSingle(),
                           r.ReadSingle(), r.ReadSingle(), r.ReadSingle());
        d.Positions = new float[3L * d.Points];
        d.Colors = new float[3L * d.Points];
        fs.ReadExactly(MemoryMarshal.AsBytes(d.Positions.AsSpan()));
        fs.ReadExactly(MemoryMarshal.AsBytes(d.Colors.AsSpan()));
        if (fs.Position != fs.Length) throw new InvalidDataException($"末尾に余分な {fs.Length - fs.Position} バイトがあります");
        return d;
    }

    /// <summary>仕様の条件 1〜5 を調べ、問題を文字列で返す（空なら合格）</summary>
    public static List<string> Validate(PcbData d)
    {
        var errors = new List<string>();
        int n = d.Points;
        long expected = 20 + 32L * d.Blocks.Length + 24L * n;
        if (d.FileBytes != expected) errors.Add($"ファイルの大きさ {d.FileBytes:N0} ≠ 20 + 32·B + 24·N = {expected:N0}");

        // 連続配置
        long next = 0;
        foreach (var b in d.Blocks)
        {
            if (b.Count <= 0) errors.Add($"空のブロック（start {b.Start}）");
            if (b.Start != next) { errors.Add($"ブロックの start {b.Start} ≠ 前のブロックの終わり {next}"); break; }
            next = (long)b.Start + b.Count;
        }
        if (next != n) errors.Add($"count の合計 {next:N0} ≠ 点数 {n:N0}");
        if (errors.Count > 0) return errors;

        // 格子（ビューアと同じ式）
        var p = d.Positions;
        float minX = float.MaxValue, minZ = float.MaxValue, maxX = float.MinValue, maxZ = float.MinValue;
        for (int i = 0; i < n; i++)
        {
            float x = p[3 * i], z = p[3 * i + 2];
            if (x < minX) minX = x; if (x > maxX) maxX = x;
            if (z < minZ) minZ = z; if (z > maxZ) maxZ = z;
        }
        float cs = d.CellSize;
        int nx = Math.Max(1, (int)MathF.Ceiling((maxX - minX) / cs + 1e-3f));
        int nz = Math.Max(1, (int)MathF.Ceiling((maxZ - minZ) / cs + 1e-3f));

        var seenCells = new HashSet<int>();
        int badCell = 0, badBounds = 0;
        foreach (var b in d.Blocks)
        {
            int cell = -1;
            float x0 = float.MaxValue, y0 = float.MaxValue, z0 = float.MaxValue, x1 = float.MinValue, y1 = float.MinValue, z1 = float.MinValue;
            for (int i = b.Start; i < b.Start + b.Count; i++)
            {
                float x = p[3 * i], y = p[3 * i + 1], z = p[3 * i + 2];
                int c = Math.Min(nz - 1, (int)((z - minZ) / cs)) * nx + Math.Min(nx - 1, (int)((x - minX) / cs));
                if (cell < 0) cell = c; else if (c != cell) badCell++;
                x0 = Math.Min(x0, x); x1 = Math.Max(x1, x); y0 = Math.Min(y0, y); y1 = Math.Max(y1, y); z0 = Math.Min(z0, z); z1 = Math.Max(z1, z);
            }
            if (!seenCells.Add(cell)) errors.Add($"セル {cell} が 2 つのブロックに分かれています");
            // 原点から遠いと float の刻みが 1 mm より粗くなる（16 km を超えると約 2 mm）
            float far = Math.Max(Math.Max(Math.Max(Math.Abs(x0), Math.Abs(x1)), Math.Max(Math.Abs(z0), Math.Abs(z1))), Math.Max(Math.Abs(y0), Math.Abs(y1)));
            float tol = Math.Max(1e-3f, (MathF.BitIncrement(far) - far) * 1.5f);
            if (Math.Abs(b.Cx - b.Sx / 2 - x0) > tol || Math.Abs(b.Cx + b.Sx / 2 - x1) > tol ||
                Math.Abs(b.Cy - b.Sy / 2 - y0) > tol || Math.Abs(b.Cy + b.Sy / 2 - y1) > tol ||
                Math.Abs(b.Cz - b.Sz / 2 - z0) > tol || Math.Abs(b.Cz + b.Sz / 2 - z1) > tol)
                badBounds++;
        }
        if (badCell > 0) errors.Add($"別のセルの点が混ざっている: {badCell:N0} 点");
        if (badBounds > 0) errors.Add($"範囲が点と合わないブロック: {badBounds:N0} 個");

        var c2 = d.Colors;
        for (int i = 0; i < c2.Length; i++)
            if (!(c2[i] >= 0 && c2[i] <= 255) || c2[i] != MathF.Round(c2[i])) { errors.Add($"色の値が 0〜255 の整数でない: {c2[i]}"); break; }
        return errors;
    }

    /// <summary>
    /// ブロックの先頭 frac の点が、ブロック全体を一様に覆っているか（シャッフルの確認）。
    /// 各ブロックの先頭部分の重心とブロック全体の重心のずれを、ブロックの大きさに対する割合で返す（最大値）。
    /// </summary>
    public static double ShuffleSkew(PcbData d, double frac = 0.1, int minCount = 1000)
    {
        double worst = 0;
        var p = d.Positions;
        foreach (var b in d.Blocks)
        {
            if (b.Count < minCount) continue;
            int head = Math.Max(1, (int)(b.Count * frac));
            double ax = 0, az = 0, hx = 0, hz = 0;
            for (int i = 0; i < b.Count; i++)
            {
                int k = b.Start + i;
                ax += p[3 * k]; az += p[3 * k + 2];
                if (i < head) { hx += p[3 * k]; hz += p[3 * k + 2]; }
            }
            ax /= b.Count; az /= b.Count; hx /= head; hz /= head;
            double size = Math.Max(1e-6, Math.Max(b.Sx, b.Sz));
            worst = Math.Max(worst, Math.Max(Math.Abs(hx - ax), Math.Abs(hz - az)) / size);
        }
        return worst;
    }
}
