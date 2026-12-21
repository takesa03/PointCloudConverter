using System.ComponentModel;
using System.Windows;
using PointCloudConverter.App.ViewModels;

namespace PointCloudConverter.App;

public partial class MainWindow : Window
{
    private readonly MainViewModel _vm;

    public MainWindow()
    {
        InitializeComponent();
        var version = System.Reflection.Assembly.GetExecutingAssembly().GetName().Version;
        Title = $"{Title} v{version}";
        var settings = AppSettings.Load();
        Width = Math.Max(MinWidth, settings.WindowWidth);
        Height = Math.Max(MinHeight, settings.WindowHeight);
        _vm = new MainViewModel(settings);
        DataContext = _vm;
        // exe にフォルダや LAS をドロップして起動したとき、または引数で渡したときに追加する
        var args = Environment.GetCommandLineArgs().Skip(1).ToList();
        if (args.Count > 0) _vm.AddPaths(args);
    }

    protected override void OnClosing(CancelEventArgs e)
    {
        if (_vm.IsRunning)
        {
            if (MessageBox.Show("変換中です。中断して終了しますか？", "終了の確認",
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

    private void FitAll_Click(object sender, RoutedEventArgs e) => Map.FitAll();

    private void LogBox_TextChanged(object sender, System.Windows.Controls.TextChangedEventArgs e) => LogBox.ScrollToEnd();

    private void Window_DragOver(object sender, DragEventArgs e)
    {
        e.Effects = e.Data.GetDataPresent(DataFormats.FileDrop) && !_vm.IsRunning ? DragDropEffects.Copy : DragDropEffects.None;
        e.Handled = true;
    }

    private void Window_Drop(object sender, DragEventArgs e)
    {
        if (e.Data.GetData(DataFormats.FileDrop) is string[] paths) _vm.AddPaths(paths);
    }
}
