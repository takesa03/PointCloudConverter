using System.ComponentModel;
using System.Windows;
using PointCloudConverter.App.Preview;
using PointCloudConverter.App.ViewModels;

namespace PointCloudConverter.App;

public partial class MainWindow : Window
{
    private readonly MainViewModel _vm;
    private readonly AppSettings _settings;

    public MainWindow()
    {
        InitializeComponent();
        var version = System.Reflection.Assembly.GetExecutingAssembly().GetName().Version;
        Title = $"{Title} v{version}";
        var settings = _settings = AppSettings.Load();
        Width = Math.Max(MinWidth, settings.WindowWidth);
        Height = Math.Max(MinHeight, settings.WindowHeight);
        _vm = new MainViewModel(settings);
        DataContext = _vm;
        // exe にフォルダや LAS をドロップして起動したとき、または引数で渡したときに追加する
        var args = Environment.GetCommandLineArgs().Skip(1).ToList();
        if (args.Count > 0) _vm.AddPaths(args);
        // .pcb を渡されたら、簡易ビューアで開く
        if (args.FirstOrDefault(IsPcb) is { } pcb) Loaded += (_, _) => ShowPreview(pcb);
    }

    protected override void OnClosing(CancelEventArgs e)
    {
        if (_vm.IsRunning)
        {
            if (DarkMessageBox.Show(this, "変換中です。中断して終了しますか？", "終了の確認",
                    MessageBoxButton.OKCancel, MessageBoxImage.Warning) != MessageBoxResult.OK)
            {
                e.Cancel = true;
                return;
            }
            _vm.CancelIfRunning();
        }
        _vm.SaveSettings(ActualWidth, ActualHeight);
        base.OnClosing(e);
    }

    private static bool IsPcb(string path) =>
        path.EndsWith(".pcb", StringComparison.OrdinalIgnoreCase) && System.IO.File.Exists(path);

    private void Preview_Click(object sender, RoutedEventArgs e)
    {
        if ((_vm.ExistingPcb ?? PreviewWindow.AskFile(this, _vm.OutputDirectory)) is { } path) ShowPreview(path);
    }

    private PreviewWindow? _preview;

    /// <summary>点群はメモリを多く使うので、ウィンドウは 1 つだけにして使い回す</summary>
    private void ShowPreview(string path)
    {
        if (_preview == null)
        {
            _preview = new PreviewWindow(_settings) { Owner = this };
            _preview.Closed += (_, _) => _preview = null;
            _preview.Show();
        }
        _preview.Activate();
        _preview.Open(path);
    }

    private void FitAll_Click(object sender, RoutedEventArgs e) => Map.FitAll();

    private void LogBox_TextChanged(object sender, System.Windows.Controls.TextChangedEventArgs e) => LogBox.ScrollToEnd();

    private void Window_DragOver(object sender, DragEventArgs e)
    {
        e.Effects = e.Data.GetDataPresent(DataFormats.FileDrop) && !_vm.IsRunning ? DragDropEffects.Copy : DragDropEffects.None;
        e.Handled = true;
    }

    private void Window_Drop(object sender, DragEventArgs e)
    {
        if (e.Data.GetData(DataFormats.FileDrop) is not string[] paths) return;
        _vm.AddPaths(paths);
        if (paths.FirstOrDefault(IsPcb) is { } pcb) ShowPreview(pcb);
    }
}
