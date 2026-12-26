using System.IO;
using System.Windows;
using System.Windows.Threading;

namespace PointCloudConverter.App;

public partial class App : Application
{
    protected override void OnStartup(StartupEventArgs e)
    {
        DispatcherUnhandledException += OnUnhandled;
        AppDomain.CurrentDomain.UnhandledException += (_, a) => WriteCrashLog(a.ExceptionObject as Exception);
        DarkTitleBar.Register();
        base.OnStartup(e);
    }

    private static void OnUnhandled(object sender, DispatcherUnhandledExceptionEventArgs e)
    {
        string path = WriteCrashLog(e.Exception);
        DarkMessageBox.Show($"予期しないエラーが起きました。\n{e.Exception.Message}\n\n詳細: {path}", "点群変換ツール",
            MessageBoxButton.OK, MessageBoxImage.Error);
        e.Handled = true;
    }

    private static string WriteCrashLog(Exception? ex)
    {
        string path = Path.Combine(AppContext.BaseDirectory, "crash.log");
        try { File.AppendAllText(path, $"===== {DateTime.Now:yyyy-MM-dd HH:mm:ss}\n{ex}\n\n"); }
        catch (IOException) { }
        return path;
    }
}
