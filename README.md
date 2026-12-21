# PointCloudConverter

<img src="assets/AppIcon.png" width="128" alt="PointCloudConverter のアイコン">

LAS 点群を統合・間引きして、自作の点群ビューア PointCloudViewerVR で読める `.pcb`（既定）または ASC テキストにする Windows 用ツール（C# / WPF、コマンドライン版つき）。
これまで CloudCompare のコマンドラインで行っていた次の処理と同じ出力を作る。

```
CloudCompare -SILENT -AUTO_SAVE OFF -O -GLOBAL_SHIFT AUTO a.las -O ... ^
  -DROP_GLOBAL_SHIFT -MERGE_CLOUDS -SS SPATIAL 0.3 -REMOVE_ALL_SFS -C_EXPORT_FMT ASC -PREC 2 -SAVE_CLOUDS FILE out.txt
```

## 構成

| プロジェクト | 内容 |
|---|---|
| `src/PointCloudConverter.Core` | LAS 読み込み、座標シフト、間引き、.pcb / ASC 書き出し（UI 非依存） |
| `src/PointCloudConverter.Imagery` | 国土地理院の航空写真タイルの取得と色付け（WPF の画像デコーダーを使うため Windows 用） |
| `src/PointCloudConverter.Cli` | コマンドライン版 `pcconv.exe` |
| `src/PointCloudConverter.App` | WPF 版 `PointCloudConverter.exe` |

## 動作環境

- Windows 10 / 11
- .NET 10（ビルドには .NET 10 SDK）

## 航空写真で色付け

色のない LAS（岐阜のデータなど）に、国土地理院の地理院タイル「全国最新写真（シームレス）」の色を付ける。

- 間引いたあとの点の座標（平面直角座標、JGD2011）を緯度経度に直し、ズーム 18（約 0.5 m/画素）の写真から双線形補間で色を取る
- 系番号はファイル名の先頭 2 桁から推定する（`07nc0731_org.las` = 7 系、`08ME2998.las` = 8 系）。推定できなければ指定する
- タイルは `%LOCALAPPDATA%\PointCloudConverter\tiles\seamlessphoto\z\x\y.jpg` に保存して使い回す（同時取得は 4 本まで）。
  WintecTK2Converter が保存したタイルもあれば読む。写真のない場所は灰色
- **位置の補正**（既定は補正しない）: 写真（オルソ画像）と点群は場所によって 1〜2 m ずれる。座標変換の誤差ではない
  （pyproj と小数点以下 9 桁まで一致）。`--photo-offset 東,北`（m）で、色を取る写真の位置をずらせる。
  色を東へ 1 m 動かしたいときは `-1,0`。
- `--photo-offset auto` は試験的。建物の縁（段差）と写真の境目が重なるずらし量を 200 m 四方ごとに探すが、
  岐阜では影・建物の倒れ込み・道路や水路の両側の縁の取り違えで外れ、水路では逆向きに悪化した（東 +1.7 m と推定、実際は西寄りが正しい所がある）。
  `--align-csv` で地域ごとの推定値を出せる
- 出典: 国土地理院（地理院タイル・全国最新写真（シームレス））。公開するときはこの出典を明記する
- 上から見た色なので、木の下の地面には木の色、建物の壁には屋根や地面の色が付く。
  シームレス写真は撮影時期の違う写真をつないでいるので、区画ごとに色合いが変わることがある
- 確認: 静岡（元々色がある）の 500 m × 400 m で LAS の色と比べ、相関が最大になるずれは 0 m（±4 m で探索）。
  座標変換は国土地理院の計算例と 20 cm 以内、往復の誤差 0 mm
- 岐阜 20 ファイル（1.4 億点）を 0.3 m で: 出力 8,113 万点、タイル 644 枚、初回の取得込みで 19 秒

## WPF 版

```powershell
.\src\PointCloudConverter.App\bin\Release\net10.0-windows\PointCloudConverter.exe [LAS やフォルダ...]
```

- **入力ファイル**: 「フォルダを追加」「ファイルを追加」、ウィンドウへのドラッグ＆ドロップ、起動引数で追加。
  ヘッダーから点数・色のビット数・範囲を表示し、チェックで使うファイルを選ぶ
- **タイル範囲**: 各ファイルの範囲を地図で表示。クリックで選択の切り替え、左ドラッグで切り抜き範囲、
  右ドラッグで移動、ホイールで拡大縮小
- **パラメーター**: 間引き距離・処理順・小数桁数・座標シフト・色（LAS の色 / 航空写真と系番号）。組み合わせはプリセットとして保存できる。
  自動シフト量は最初に選ばれているファイルの最初の点から計算して表示する
- **切り抜き**: 数値入力・地図のドラッグ・「選択タイルの範囲にする」で指定。範囲にかからないファイルは読まない
- **出力**: 既定の出力先は `D:\Original\Claude\PointCloudViewerVR\PointCloudData`（点群ビューア PointCloudViewerVR のデータフォルダ）。このフォルダがない PC ではドキュメントフォルダ。
  前回の出力先が旧フォルダ `D:\Original\unity\FSW_PointCloudVR\PointCloudData` なら、起動時に新しいフォルダへ切り替える。
  ファイル名は既存の名前に合わせて自動で付く（例: `fsw_export_0.3.txt`、切り抜きありなら `_crop` 付き）。
  上書き前に確認し、中断・失敗時は書きかけのファイルを残さない
- 前回の状態とプリセットは exe と同じフォルダの `settings.json` に保存される。
  予期しない例外は `crash.log` に記録される

## 使い方

```powershell
dotnet build -c Release
$pc = ".\src\PointCloudConverter.Cli\bin\Release\net10.0-windows\pcconv.exe"

# フォルダ内の全 LAS を 0.3 m で間引き（export.cmd 相当）
& $pc convert "D:\Original\unity\静岡\shizuoka\fsw" --spatial 0.3 --prec 2 -o fsw_export_0.3.txt

# ファイルを指定。@list.txt で 1 行 1 パスのリストも使える
& $pc convert a.las b.las --spatial 0.25 -o out.txt

# 元の座標系で範囲を切り抜く
& $pc convert "D:\...\fsw" --crop 38800,-69600,39600,-68700 -o part.txt

# 国土地理院の航空写真で色付け（系番号はファイル名から推定、--zone 7 で指定も可）
& $pc convert "D:\Original\unity\岐阜\LAS" --spatial 0.3 --colorize photo -o gifu_export_0.3_photo.txt

& $pc info "D:\...\fsw"                    # ヘッダー一覧と自動シフト量、推定した系と緯度経度
& $pc geo 8 39293.49 -68704.81             # 平面直角座標 → 緯度経度（検算用）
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

## バージョン

- 番号は `Major.Minor.Build.Revision`。Major.Minor.Build は `src/PointCloudConverter.App` と `src/PointCloudConverter.Cli` の csproj の
  `VersionMajorMinorBuild` を手で書き換える（2 つをそろえる）。Revision はビルドのたびに各プロジェクトの `revision.txt` が 1 つ増える
- GUI はタイトルバー、CLI は `pcconv --version` で表示する。リリースの区切りには `v1.0.0` のようなタグを付ける

## ライセンス

MIT License. 詳細は [LICENSE](LICENSE) を参照してください。

航空写真のタイルは本リポジトリに含まれず、実行時に国土地理院から取得します。色付けした結果を公開するときは、
「国土地理院（地理院タイル・全国最新写真（シームレス））」の出典を明記してください。
