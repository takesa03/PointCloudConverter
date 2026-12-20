namespace PointCloudConverter.Core.Las;

public static class LasFiles
{
    /// <summary>
    /// フォルダとそのサブフォルダにある *.las を探す。並びはフォルダからの相対パス順
    /// （最初のファイルが自動シフト量を決めるので、毎回同じ並びにする）。
    /// 読めないサブフォルダは飛ばす。
    /// </summary>
    public static IReadOnlyList<string> FindInFolder(string folder)
    {
        var opt = new EnumerationOptions
        {
            RecurseSubdirectories = true,
            IgnoreInaccessible = true,
            MatchCasing = MatchCasing.CaseInsensitive,
            AttributesToSkip = FileAttributes.Hidden | FileAttributes.System,
        };
        return Directory.EnumerateFiles(folder, "*.las", opt)
            .OrderBy(f => Path.GetRelativePath(folder, f), StringComparer.OrdinalIgnoreCase)
            .ToList();
    }
}
