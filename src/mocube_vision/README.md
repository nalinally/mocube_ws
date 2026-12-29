# mocube_vision

カメラの画像から、モジュールが 1 マスのうちどこまで進んだかを測ります。
その場で測って `/vision/positions` に出し、`mocube_estimator` がそれで推定を直します。撮った動画でも同じように測れます。

## 測り方

1. 最初のコマで、見えている面の目印がちょうど 1 マス (113.1 mm) 間隔に並ぶように、画像と格子の射影変換を合わせる。
2. 各モジュールの面の見本を最初の止まっているコマから作り、毎回その見本と比べて位置と傾きを測る。
3. いちばん下の段の動かないモジュールが元の位置に来るように全体を直し、カメラの揺れを消す。
   原点のモジュールが動く手では、そのあと原点のモジュールが元の座標に来るように平行移動する。

面の一致度が 0.80 より低いコマは、測定なしとします。

## 使い方

```bash
ros2 run mocube_vision track_video <場面.yaml> <動画> <出力.csv>
ros2 run mocube_vision compare_bag <出力.csv> <rosbag.mcap> <動いた ID> <動き出しの時刻 HH:MM:SS.s> <図.png>
```

場面の YAML (`scenes/`) に、測る範囲の時刻、動くモジュールの ID、各モジュールの格子点と左の小窓のだいたいの画素
(天地を直した画像で) を書きます。`compare_bag` は `/module_states` の推定と並べ、速さが指令どおりの何倍だったかも出します。

## その場で測る

`real.launch.py record:=true` では自動で動きます (`measure:=false` でやめる)。カメラだけなら
`ros2 run mocube_vision camera --ros-args -p measure:=true`。

1. 全モジュールの推定位置が決まって 0.5 秒止まっていると、画像から面を自動で探す。
2. 並びの形が `/module_states` と同じなら、それぞれの ID を決めて追い始める。違えば 1 秒ごとに探し直す。
3. ウィンドウに、面の枠、格子点からの進み [マス]、傾き [deg] を重ねる。動いている間は枠が黄色になる。

- カメラは b 面が正面に見える側に置く。画像の右を +x、上を +z とみなす。
- 追うのはいちばん手前の列だけ。奥行き (y) は測れない。
- 測り始めるときに、手前の列の b 面が全部見えていること。途中で隠れたモジュールは、見えたらまた追う。

## カメラ

Windows につないだ USB カメラの映像を WSL から取り込みます。ウィンドウに今の映像が映ります。
Ctrl+C か、ウィンドウで q を押すと止まります。

```bash
ros2 run mocube_vision camera --ros-args -p title:=試験の名前    # 映しながら保存する
ros2 run mocube_vision camera --ros-args -p record:=false          # 見るだけ
```

- `C:\Users\obama\Videos\mocube` に、映像 (`.mkv`) と、各コマが届いた時刻 (`.csv`、rosbag と同じ時計) を置く。
  カメラから届くまでの遅れは引いていない。
- 4K は 1 分で約 1.2 GB。`-p size:=1920x1080` なら約 0.4 GB。
- 音も、カメラについているマイクで録り、横の `.wav` に置く。`archive` が圧縮するときに動画に入れる。
  `-p audio:=false` で録らない。別のマイクは `-p microphone:=名前の一部`。マイクが使えなければ映像だけ残す。
  映像と同じ ffmpeg で録ると映像が毎秒 6 コマほどに落ちるので、別に録っている。画面録画には音は入らない。
- ウィンドウの左上に、保存中 (REC) か見るだけ (LIVE) か、経過時間、1 秒あたりのコマ数が出る。
  × で閉じると、映すのだけをやめて保存は続ける。`-p view:=false` でウィンドウを出さない。
- 確認用に縮めた映像を `/camera/image/compressed` に出す。
- ほかのアプリがカメラを使っている間は取り込めない。
- Windows 版の ffmpeg を `C:\Users\obama\AppData\Local\mocube\ffmpeg.exe` に置いておく
  (PyPI の `imageio-ffmpeg` の win_amd64 の wheel に入っている exe の名前を変えたもの)。別の場所なら `-p ffmpeg:=...`。

## スライド用に歪みを直す

カメラの映像は、レンズのせいで外側ほどふくらんで写ります。`undistort` で、まっすぐな物がまっすぐに見える動画を作れます。

```bash
ros2 run mocube_vision undistort 動画.mp4 [-o フォルダ] [--width 3840]   # 静止画 (.png, .jpg) も可
```

元のファイルは変えず、`…_歪み補正.mp4` (1920x1080、H.264) を作ります。係数は今の 4K カメラのもの (`undistort.py`)。
会話が入らないように音は消します。残すときは `--audio` をつけます。
位置の測定 (`measure`) は、直す前の映像で行います。

## 試験の録画と再生

```bash
ros2 launch mocube_sim real.launch.py record:=true                         # rosbag・カメラ・画面をまとめて録る
ros2 launch mocube_sim replay.launch.py bag:=<rosbag.mcap>                 # 同じ名前の動画を時刻を合わせて映す
ros2 launch mocube_sim replay.launch.py bag:=<rosbag.mcap> reestimate:=true  # 推定もやり直す
ros2 run mocube_vision reestimate <rosbag.mcap>...                         # 画面を出さずに推定をやり直して比べる
```

画面録画は、つながっている全モニターを並びのとおりに 1 本にします (縦置きは回して並べます)。
ほかのウィンドウの後ろに隠れた部分は写りません。RViz と draw_plan は重ならないように置いてください。
映っているものは全部残り、`archive` で Drive に上がります。

動画は終了後に裏で圧縮し (`archive`)、Drive の `09_写真_動画/mocube(ラッピニ)` に置く。上がったのを確かめてから
元の映像を消す。経過は `~/.ros/mocube/archive.log`。`archive:=false` でやめる。

`replay.launch.py` の `up_speed_ratio` は 0.855 が既定なので、記録したときに変えていたら同じ値を渡す。

## 限界

- 射影変換は最初のコマに合わせるので、カメラが途中で大きく動く動画には使えない。
- 奥行き方向の動きは測れない。
- 動画と rosbag の時刻は、傾きが 1° 以上出た回は IMU で、出なかった回は動き出しで合わせる
  (後者は、動き出しの遅れを 0.15 秒と仮定している)。
