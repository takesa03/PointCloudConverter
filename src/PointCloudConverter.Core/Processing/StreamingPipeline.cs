namespace PointCloudConverter.Core.Processing;

/// <summary>ヘッダーの範囲の外にある点が見つかり、先に間引いたバケットに点を足せなくなった</summary>
internal sealed class HeaderBoundsException(string path, int file, bool farAway = false)
    : Exception($"{Path.GetFileName(path)}: ヘッダーの範囲の外に点があります")
{
    public int File { get; } = file;
    /// <summary>多くの点がヘッダーの範囲から大きく離れている（ヘッダーの方が誤っている）</summary>
    public bool FarAway { get; } = farAway;
}

/// <summary>
/// ファイルの読み込みとバケットの間引きを並行して進める。
///
/// あるバケットにかかるファイルをすべて読み終え、先に処理すべき隣のバケット（色番号の小さいもの）も
/// 終わったら、その場で間引いて元の点を捨てる。メモリに残るのは、間引いた後の点と、
/// まだ読んでいないファイルに接している部分の点だけになる。
/// 各バケットが見る点の並びと隣の結果は、全部読んでから間引く場合と同じなので、結果も同じになる。
/// </summary>
internal sealed class StreamingPipeline
{
    private readonly CellGrid _g;
    private readonly (int X0, int Y0, int X1, int Y1)[] _fileRects;
    private readonly double _d;
    private readonly SubsampleOrder _order;
    private readonly CancellationToken _cancel;

    private readonly object _lock = new();
    private readonly List<(int File, PointChunkList Points)>?[] _segments;
    private readonly BucketPoints?[] _results;
    private readonly int[] _pendingFiles;   // まだ読み終えていない、このバケットにかかるファイルの数
    private readonly byte[] _pendingLower;  // まだ終わっていない、色番号の小さい隣のバケットの数
    private readonly byte[] _pendingUpper;  // このバケットの結果をこれから参照する隣のバケットの数
    private readonly Stack<int> _ready = new();
    private readonly Queue<int> _files;
    private int _readers, _working, _finished;
    private Exception? _error;
    private long _memoryCheck;

    /// <param name="fileRects">各ファイルの点が入るバケットの範囲（両端を含む）</param>
    /// <param name="readOrder">ファイルを読む順番。結果には影響せず、メモリの使用量だけが変わる</param>
    public StreamingPipeline(CellGrid grid, (int X0, int Y0, int X1, int Y1)[] fileRects, IEnumerable<int> readOrder,
        double minDistance, SubsampleOrder order, CancellationToken cancel)
    {
        _g = grid;
        _fileRects = fileRects;
        _d = minDistance;
        _order = order;
        _cancel = cancel;
        _files = new Queue<int>(readOrder);
        int n = grid.BucketCount;
        _segments = new List<(int, PointChunkList)>?[n];
        _results = new BucketPoints?[n];
        _pendingFiles = new int[n];
        _pendingLower = new byte[n];
        _pendingUpper = new byte[n];

        foreach (var r in fileRects)
            for (int y = r.Y0; y <= r.Y1; y++)
                for (int x = r.X0; x <= r.X1; x++) _pendingFiles[y * grid.BucketsX + x]++;
        if (minDistance > 0)
            for (int b = 0; b < n; b++)
                foreach (int nb in Neighbors(b))
                    if (SpatialSubsampler.Color(grid, nb) < SpatialSubsampler.Color(grid, b)) _pendingLower[b]++;
                    else _pendingUpper[b]++;
        // どのファイルもかからないバケットは最初から終わっている
        var empty = new Stack<int>();
        for (int b = 0; b < n; b++) if (_pendingFiles[b] == 0 && _pendingLower[b] == 0) empty.Push(b);
        while (empty.TryPop(out int b)) FinishLocked(b, null, empty);
    }

    /// <summary>
    /// 全ファイルを処理する。readFile(ファイル番号, 点の追加先) は並列に呼ばれる。
    /// 追加先には、このファイルの範囲に入るバケットの番号を渡す。
    /// </summary>
    public BucketPoints?[] Run(int maxParallelism, int maxReaders, Action<int, Action<int, PointChunkList>> readFile,
        Func<int, string> pathOf)
    {
        var threads = new Thread[Math.Max(1, maxParallelism)];
        for (int i = 0; i < threads.Length; i++)
        {
            threads[i] = new Thread(() => Work(Math.Max(1, maxReaders), readFile, pathOf)) { IsBackground = true, Name = "pcconv" };
            threads[i].Start();
        }
        foreach (var t in threads) t.Join();
        PointChunkList.ClearPool();
        _cancel.ThrowIfCancellationRequested();
        if (_error != null) System.Runtime.ExceptionServices.ExceptionDispatchInfo.Capture(_error).Throw();
        if (_finished != _g.BucketCount) throw new InvalidOperationException("間引きが最後まで終わりませんでした");
        return _results;
    }

    private void Work(int maxReaders, Action<int, Action<int, PointChunkList>> readFile, Func<int, string> pathOf)
    {
        try
        {
            while (true)
            {
                int bucket = -1, file = -1;
                lock (_lock)
                {
                    while (true)
                    {
                        if (_error != null || _cancel.IsCancellationRequested) return;
                        // 間引きを優先する（元の点を早く捨てて、読み込みだけが先に進まないようにする）
                        if (_ready.TryPop(out bucket)) { _working++; break; }
                        bucket = -1;
                        if (_files.Count > 0 && _readers < maxReaders) { file = _files.Dequeue(); _readers++; break; }
                        if (_files.Count == 0 && _readers == 0 && _working == 0) { Monitor.PulseAll(_lock); return; }
                        Monitor.Wait(_lock, 200);
                    }
                }
                if (bucket >= 0) ProcessBucket(bucket);
                else ReadFile(file, readFile, pathOf);
            }
        }
        catch (Exception ex)
        {
            lock (_lock)
            {
                _error ??= ex;
                Monitor.PulseAll(_lock);
            }
        }
    }

    private void ProcessBucket(int b)
    {
        BucketPoints? r = null;
        if (_segments[b] is { } entries)
        {
            _segments[b] = null;
            entries.Sort((p, q) => p.File.CompareTo(q.File)); // 読み終えた順ではなくファイル順に並べる
            var segs = entries.ConvertAll(e => e.Points);
            r = SpatialSubsampler.Thin(_g, b, segs, _d, _order, _results);
        }
        lock (_lock)
        {
            FinishLocked(b, r, _ready);
            _working--;
            Monitor.PulseAll(_lock);
        }
    }

    private void ReadFile(int file, Action<int, Action<int, PointChunkList>> readFile, Func<int, string> pathOf)
    {
        CheckMemory();
        var rect = _fileRects[file];
        var got = new List<(int Bucket, PointChunkList Points)>();
        readFile(file, (b, pts) =>
        {
            int x = b % _g.BucketsX, y = b / _g.BucketsX;
            if (x < rect.X0 || x > rect.X1 || y < rect.Y0 || y > rect.Y1) throw new HeaderBoundsException(pathOf(file), file);
            got.Add((b, pts));
        });
        lock (_lock)
        {
            foreach (var (b, pts) in got) (_segments[b] ??= new()).Add((file, pts));
            for (int y = rect.Y0; y <= rect.Y1; y++)
                for (int x = rect.X0; x <= rect.X1; x++)
                {
                    int b = y * _g.BucketsX + x;
                    if (--_pendingFiles[b] == 0 && _pendingLower[b] == 0) _ready.Push(b);
                }
            _readers--;
            Monitor.PulseAll(_lock);
        }
    }

    /// <summary>バケット b の結果を確定し、それを待っていた隣のバケットのうち処理できるようになったものを ready に積む</summary>
    private void FinishLocked(int b, BucketPoints? result, Stack<int> ready)
    {
        _results[b] = result;
        _finished++;
        if (_d <= 0) return;
        if (_pendingUpper[b] == 0) result?.DropKeys();
        int color = SpatialSubsampler.Color(_g, b);
        foreach (int nb in Neighbors(b))
        {
            if (SpatialSubsampler.Color(_g, nb) > color)
            {
                if (--_pendingLower[nb] == 0 && _pendingFiles[nb] == 0) ready.Push(nb);
            }
            else if (--_pendingUpper[nb] == 0) _results[nb]?.DropKeys(); // もう誰も参照しない
        }
    }

    private IEnumerable<int> Neighbors(int b)
    {
        int bx = b % _g.BucketsX, by = b / _g.BucketsX;
        for (int y = Math.Max(0, by - 1); y <= Math.Min(_g.BucketsY - 1, by + 1); y++)
            for (int x = Math.Max(0, bx - 1); x <= Math.Min(_g.BucketsX - 1, bx + 1); x++)
                if (x != bx || y != by) yield return y * _g.BucketsX + x;
    }

    /// <summary>メモリを使い切って PC 全体が重くなる前に、理由の分かるエラーで止める</summary>
    private void CheckMemory()
    {
        long limit = (long)(GC.GetGCMemoryInfo().TotalAvailableMemoryBytes * 0.85);
        if (limit <= 0 || GC.GetTotalMemory(false) < limit) return;
        if (Interlocked.Exchange(ref _memoryCheck, 1) != 0) return; // ほかのスレッドが確認中
        try
        {
            if (GC.GetTotalMemory(true) >= limit)
                throw new InvalidOperationException(
                    "メモリが足りないため中止しました。間引き距離を大きくするか、使うファイルや切り抜き範囲を減らしてください");
        }
        finally { Interlocked.Exchange(ref _memoryCheck, 0); }
    }
}
