namespace PointCloudConverter.Core.Processing;

/// <summary>
/// 点を固定長のチャンクに追記していくリスト。List&lt;T&gt; の倍々拡張による
/// 一時的なメモリ倍増や大きな配列のコピーを避ける。
/// </summary>
public sealed class PointChunkList
{
    private const int ChunkSize = 8192;
    private readonly List<CloudPoint[]> _chunks = new();
    private CloudPoint[]? _current;
    private int _used = ChunkSize;

    public long Count { get; private set; }

    public void Add(in CloudPoint p)
    {
        if (_used == ChunkSize)
        {
            _current = new CloudPoint[ChunkSize];
            _chunks.Add(_current);
            _used = 0;
        }
        _current![_used++] = p;
        Count++;
    }

    /// <summary>dest に全点をコピーし、書き込んだ件数を返す</summary>
    public int CopyTo(Span<CloudPoint> dest)
    {
        int o = 0;
        for (int i = 0; i < _chunks.Count; i++)
        {
            int n = i == _chunks.Count - 1 ? _used : ChunkSize;
            _chunks[i].AsSpan(0, n).CopyTo(dest[o..]);
            o += n;
        }
        return o;
    }
}
