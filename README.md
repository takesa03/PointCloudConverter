# PointCloudConverter

LAS 点群を統合・間引きして、FSW_PointCloudVR（`PointCloudData\*.txt`）で読める ASC テキストにするツール。
これまで CloudCompare のコマンドラインで行っていた次の処理と同じ出力を作る。

```
CloudCompare -SILENT -AUTO_SAVE OFF -O -GLOBAL_SHIFT AUTO a.las -O ... ^
  -DROP_GLOBAL_SHIFT -MERGE_CLOUDS -SS SPATIAL 0.3 -REMOVE_ALL_SFS -C_EXPORT_FMT ASC -PREC 2 -SAVE_CLOUDS FILE out.txt
```

## 構成

| プロジェクト | 内容 |
|---|---|
| `src/PointCloudConverter.Core` | LAS 読み込み、座標シフト、間引き、ASC 書き出し（UI 非依存） |
| `src/PointCloudConverter.Cli` | コマンドライン版 `pcconv.exe` |
| `src/PointCloudConverter.App` | WPF 版 `PointCloudConverter.exe` |

## WPF 版

```powershell
.\src\PointCloudConverter.App\bin\Release\net10.0-windows\PointCloudConverter.exe [LAS やフォルダ...]
```

- **入力ファイル**: 「フォルダを追加」「ファイルを追加」、ウィンドウへのドラッグ＆ドロップ、起動引数で追加。
  ヘッダーから点数・色のビット数・範囲を表示し、チェックで使うファイルを選ぶ
- **タイル範囲**: 各ファイルの範囲を地図で表示。クリックで選択の切り替え、左ドラッグで切り抜き範囲、
  右ドラッグで移動、ホイールで拡大縮小
- **パラメーター**: 間引き距離・処理順・小数桁数・座標シフト・色。組み合わせはプリセットとして保存できる。
  自動シフト量は最初に選ばれているファイルの最初の点から計算して表示する
- **切り抜き**: 数値入力・地図のドラッグ・「選択タイルの範囲にする」で指定。範囲にかからないファイルは読まない
- **出力**: 既定の出力先は `D:\Original\unity\FSW_PointCloudVR\PointCloudData`。
  ファイル名は既存の名前に合わせて自動で付く（例: `fsw_export_0.3.txt`、切り抜きありなら `_crop` 付き）。
  上書き前に確認し、中断・失敗時は書きかけのファイルを残さない
- 前回の状態とプリセットは exe と同じフォルダの `settings.json` に保存される。
  予期しない例外は `crash.log` に記録される

## 使い方

```powershell
dotnet build -c Release
$pc = ".\src\PointCloudConverter.Cli\bin\Release\net10.0\pcconv.exe"

# フォルダ内の全 LAS を 0.3 m で間引き（export.cmd 相当）
& $pc convert "D:\Original\unity\静岡\shizuoka\fsw" --spatial 0.3 --prec 2 -o fsw_export_0.3.txt

# ファイルを指定。@list.txt で 1 行 1 パスのリストも使える
& $pc convert a.las b.las --spatial 0.25 -o out.txt

# 元の座標系で範囲を切り抜く
& $pc convert "D:\...\fsw" --crop 38800,-69600,39600,-68700 -o part.txt

& $pc info "D:\...\fsw"                    # ヘッダー一覧と自動シフト量
& $pc stats out.txt --spacing 0.3          # 点数・範囲・最近傍距離の分布
```

主なオプション: `--spatial <m>`（0 で間引かない）、`--prec <n>`、`--shift auto|none|x,y,z`、
`--color auto|8|16`、`--order input|morton`、`--threads <n>`。

## CloudCompare との対応

- **座標シフト**: 最初のファイルの最初の点の座標を 1000 m 単位で 0 方向に切り捨て、その符号を反転した値だけずらす。
  絶対値 1e4 未満の軸はずらさない。例: fsw は (-39000, +68000, 0)、suzuki は (+74000, +144000, 0)
- **座標の精度**: double で計算してシフトしたあと float にする
- **色**: LAS の 16bit 値を上位 8bit にする（255 を超える値があるファイルだけ）
- **間引き**: 点を入力順（ファイル順→記録順）に調べ、既に残した点から d 未満なら捨てる。
  格子ハッシュで近傍 27 セルだけを調べる。50 m 四方のバケットを 4 色に塗り分けて並列処理する
- **出力**: `x y z r g b`、座標は小数 n 桁固定、改行は LF

## 検証結果（2026-12-21）

| データ | CloudCompare | 本ツール | 差 |
|---|---|---|---|
| fsw 20 ファイル SPATIAL 1.0 | 5,018,384 点 | 5,022,058 点 | +0.07%（95.5% の点が完全一致） |
| fsw 20 ファイル SPATIAL 0.3 | 41,861,660 点 | 41,875,648 点 | +0.03% |
| suzuki 4 ファイル SPATIAL 0.3 PREC 3 | 3,879,413 点 | 3,882,924 点 | +0.09% |

範囲（シフト後）と色の範囲は完全に一致した。最近傍距離の分布もほぼ同じ。
fsw（1.5 億点）の 0.3 m 変換は約 7 秒（32 スレッド）。
