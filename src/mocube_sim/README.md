# mocube_sim

`device_manager` と実機のモジュールの代わりになるシミュレータです。
`/servo_commands` を受けて、`device_manager` と同じ形の `/modules` を出します。
実機なしで `state_estimator`・`move_server`・`plan_executor` などのロジックをデバッグするのに使います。

```
 実機:            /servo_commands → device_manager → UDP → モジュール (サーボ・赤外線)
                                                               ↓
                  /modules        ← device_manager ← UDP ←────┘
 シミュレータ:    /servo_commands → module_sim (本当の位置を持つ) → /modules
```

`mocube_planner` の `sim_modules` との違いは、**推定とは別に本当の位置を持つ** ことです。
`sim_modules` は `state_estimator` の推定位置を正解とみなして赤外線を作るので、推定のまちがいが表に出ません。
`module_sim` はサーボ指令だけから本当の位置を動かし、その位置から赤外線を作ります。

## 使い方

```bash
ros2 run mocube_sim module_sim --ros-args -p layout_file:=plan.json
```

`layout_file` は初期配置です。次のどちらかを渡します。

- YAML の `ID: [x, y, z]` (`state_estimator` の `initial_positions_file` と同じ形)。例は `config/three_modules.example.yaml`
- `mocube_planner` の `plan` で作った計画の JSON (`initial` を使う)

実機のモジュールと混ざらないよう、`ROS_DOMAIN_ID` を変えるか、`device_manager` を止めておきます。

### 計画を通しで試す

```bash
export ROS_DOMAIN_ID=77   # 全ターミナルで同じ値
ros2 run mocube_sim module_sim --ros-args -p layout_file:=plan.json
ros2 run mocube_estimator state_estimator --ros-args -p up_speed_ratio:=1.0  # シミュレータでは荷重で遅くならない
ros2 run mocube_executor move_server --ros-args -p up_speed_ratio:=1.0
ros2 run mocube_planner plan_executor --ros-args -p plan_file:=plan.json
```

`state_estimator` には初期配置を与えなくても、実機と同じく赤外線で見えた順に置かれます。

推定と本当の速さがずれたときの動きを試すには、`speed_gain_mm` を `state_estimator` と違う値にします。

```bash
ros2 run mocube_sim module_sim --ros-args -p layout_file:=plan.json -p speed_gain_mm:=0.25
```

### RViz で見る (まとめて起動)

`launch/demo.launch.py` で、`module_sim`・`state_estimator`・`move_server`・RViz を起動し、
`plan_delay` 秒後に `plan_executor` が計画を実行します。`plan_file` は絶対パスで渡します。

```bash
ros2 launch mocube_sim demo.launch.py plan_file:=$PWD/plan.json
```

| 引数 | 既定値 | 内容 |
|---|---|---|
| `plan_file` | (必須) | 計画の JSON。初期配置にも使う |
| `ir_range` | 0.1 | `module_sim` の `ir_range` |
| `camera` | false | カメラで測った位置もまねて出す (いちばん手前の列だけ、奥行きは測れない)。true なら `move_server` は位置で止める |
| `sim_up_speed_ratio` / `command_delay` | 1.0 / 0.0 | 上向きが荷重で遅くなるまね (本当の速さの比) / 指令が動きに効くまでの遅れ [s] |
| `dead_faces` | `['']` | 赤外線を受けられない受信器 (例: `"['4f', '1u']"`) |
| `snap_range` | 0.1 | `module_sim` の `snap_range`。0 にすると、`ir_range` 0.1 で手前止まりがたまって失敗する (下の「試した結果」) |
| `sim_speed_gain_mm` | 2.5705 | `module_sim` の `speed_gain_mm` (推定は 2.5705 のまま) |
| `run_plan` | true | false なら `plan_executor` を起動しない (別のターミナルで手で起動する) |
| `plan_delay` | 5.0 | `plan_executor` を起動するまでの時間 [s] |
| `rviz` | true | RViz を起動するか |

RViz の表示 (`rviz/mocube_sim.rviz`):

| 表示 | 意味 |
|---|---|
| 灰色の立方体 | 本当の位置 (止まっている)。濃い灰色が原点のモジュール (`origin_id`、既定は ID3) |
| 橙の立方体 | 本当の位置 (動いている) |
| 白い数字 | ID |
| 水色の枠線 | 推定の位置 (`/module_states`)。立方体からずれていれば推定がずれている |
| TF (既定で非表示) | 推定の `mocube_<ID>` |

マーカーは `/sim/markers` (`visualization_msgs/MarkerArray`) に `true_state_period` ごとに出します。

### 実機で RViz を見る (`real.launch.py`)

実機には本当の位置が無いので、推定 (`/module_states`) を立方体で描きます。
描くのは `estimate_viz` ノードで、`/estimate/markers` に出します。

立方体は、IMU の傾きで傾けて描くことも、傾けずに描く (既定) こともできます。起動時は `tilt:=true`、動いている間は次で切り替えます。
傾くのは `calibrate_imu` で初期化したモジュールだけです ([mocube_estimator の README](../mocube_estimator/README.md))。

```bash
ros2 param set /estimate_viz tilt true    # 傾ける
ros2 param set /estimate_viz tilt false   # 傾けない
```


```bash
ros2 launch mocube_sim real.launch.py record:=true
ros2 launch mocube_sim real.launch.py run_plan:=true plan_file:=$PWD/plan.json   # 計画も実行する (実機が動く)
```

起動するもの: `device_manager` (かならず起動する。別に `ros2 run` で起動していると UDP 5000 を取り合うので止めておく)、`state_estimator`、`move_server`、`estimate_viz`、RViz と `log_overlay` (`rviz:=true` のとき)、PlotJuggler (`plotjuggler:=true` のとき)、
`plan_executor` (`run_plan:=true` のとき)、rosbag の記録 (`record:=true` のとき、`bag_recorder`)。

rosbag は `<bag_dir>/<年月日_時分秒>.mcap` に記録します。ディレクトリにせず `.mcap` 1 ファイルで置くので、
`ros2 bag play`・`ros2 bag info`・PlotJuggler でそのまま開けます
(記録中は隠しディレクトリ `.<名前>.recording/` に書き、止めたら移す)。

Ctrl+C で全部が止まったあと、端末でタイトルを聞き、rosbag と `device_manager` のログ
`~/.ros/log/python3_<pid>_<時刻>.log` の名前の先頭に `<タイトル>_` をつけます
(`title:=` を渡せば聞かずにそれをつける。空のまま Enter・Ctrl+C・Ctrl+D ならつけない)。
`n` / `no` (大文字小文字は問わない) と答えると、rosbag もログも消して残しません。

```
/home/.../.ros/mocube/bags/20261215_171311.mcap
/home/.../.ros/log/python3_38380_1797322406408.log
にタイトルをつけますか? (つけないなら空のまま Enter、残さないなら n): 電流 テスト
/home/.../.ros/mocube/bags/電流_テスト_20261215_171311.mcap
/home/.../.ros/log/電流_テスト_python3_38380_1797322406408.log
```

| 引数 | 既定値 | 内容 |
|---|---|---|
| `plan_file` | 空 | 計画の JSON (絶対パス)。`run_plan:=true` のときだけ使う |
| `run_plan` | false | `plan_executor` を起動するか。実機が動くので既定は false |
| `plan_delay` | 5.0 | `plan_executor` を起動するまでの時間 [s] |
| `initial_positions_file` | 空 | `state_estimator` の初期配置 (YAML)。空なら赤外線で見えた順に置く |
| `speed_gain_mm` | 2.5705 | `state_estimator` の速度係数 [mm/s/deg] |
| `up_speed_ratio` | 0.855 | 上向きに動かすときの、本当の速さ / 指令どおりの速さ。`move_server` は上向きの指令をこれで割り、`state_estimator` は上向きの速さにこれを掛ける。1.0 なら補正しない |
| `rviz` | true | RViz を起動するか |
| `tilt` | false | RViz の立方体を IMU の傾きで傾けるか |
| `current_limit` | 10 | 全サーボの電流制限 1..63 (1 ≒ 0.1 A、10 ≒ 1.0 A)。`device_manager` の同名パラメータに渡す。0 ならファームの起動時の値のまま。動かしている間は `ros2 param set /device_manager current_limit <値>` で変えられる |
| `plotjuggler` | false | PlotJuggler を起動するか |
| `record` | false | rosbag に記録するか |
| `bag_dir` | `~/.ros/mocube/bags` | rosbag を置くディレクトリ。この直下に `<年月日_時分秒>.mcap` を置く |
| `title` | 空 | rosbag と `device_manager` のログの名前につけるタイトル。空なら終了時に聞く |

RViz は、前回のウィンドウの位置と大きさで開きます (`demo`・`real`・`replay` とも。`rviz_window` が `rviz2` を起動し、
位置を `~/.ros/mocube/rviz/<設定の名前>_window.json` に覚えます。既定に戻すならこのファイルを消す)。前回のモニターが無いときは大きさだけを使います。
RViz で保存した表示の変更は次の起動で消えるので、残すなら `rviz/*.rviz` を直してください。

RViz の表示 (`rviz/mocube_real.rviz`):

| 表示 | 意味 |
|---|---|
| 灰色の立方体 | 推定の位置 (止まっている)。濃い灰色が原点のモジュール (`origin_id`、既定は ID3) |
| 橙の立方体 | 推定の位置 (動いている。前回の `/module_states` からの変化で判断) |
| 赤の立方体 | オフライン (`/modules` の `online` が false) |
| 半透明の黄の立方体 | オンラインだが位置がまだ決まっていない (原点のモジュールから赤外線でたどれていない)。構造から離れた -y 側の待機列に並べるだけで、本当の位置ではない |
| 白い数字 | ID |
| TF (既定で非表示) | 推定の `mocube_<ID>` |
| 左下の文字 | テキストログ (`/rosout`)。新しい 12 行を `時刻 レベル ノード名: 内容` で出す。白 INFO・黄 WARN・赤 ERROR |

左下のログは `log_overlay` ノードが `/rosout` を受けて `/log/overlay` に出し、RViz の `rviz_2d_overlay_plugins/TextOverlay` で描く
(RViz 標準の文字マーカーは ASCII しか描けないため)。launch の外で動かしたスクリプト (`scripts/timed_return_test.py` など) のログも出る。
RViz・rosbag の記録・再生・`log_overlay` 自身のログは出さない。パラメータ `lines` (行数)・`min_level` (例: 30 で WARN 以上だけ)・
`ignore_nodes` で変えられる。要るパッケージ: `sudo apt install ros-jazzy-rviz-2d-overlay-plugins`。

記録するトピック: `/modules`、`/servo_commands`、`/module_states`、`/estimate/markers`、`/tf`、`/rosout`。

PlotJuggler は既定では開きません (`plotjuggler:=true` で開く)。自分で開くときは `ros2 run mocube_sim plotjuggler_live src/mocube_sim/plotjuggler/mocube.xml` (tmux の `real`・`sim` window の右下に入力済み)。
`plotjuggler_live` は `plotjuggler/mocube.xml` のレイアウトで開きます。
「Start Streaming?」に **Yes** で ROS2 Topic Subscriber を始めます。topic を選ぶ画面が出たら `/modules` を確かめて OK (URL は要らない)。
No を押したり、PlotJuggler を自分で開いてからレイアウトを読んだりすると、まだ届いていない系列がグラフから消える
(PlotJuggler 3.17 の動き。「Can't find one or more curves」の警告が出る)。
`plotjuggler_live` は、レイアウトに `previouslyLoaded_Streamer` を足したもの (`~/.ros/mocube/plotjuggler_live.xml`) で開くことで、
グラフを読む前に系列を空で作らせている。レイアウトのタブ:

| タブ | 内容 |
|---|---|
| `s_cur` | `/modules` の `servo_currents` (ICS の生の値。逆転で 64 付近に跳ぶ) |
| `s_cur_sign` | `/modules` の `servo_currents_signed` (正転 +・逆転 − の連続値) |

どちらもモジュール `modules[0]` のサーボ 0〜5。下の細いグラフは `/rosout/level` で、テキストログが出た時刻に縦棒が立つ
(高さはレベル: 20 INFO・30 WARN・40 ERROR)。文字は描けないので、内容は左の系列一覧の `/rosout/msg`・`/rosout/name` の
値の列で見る (グラフ上でカーソルを置いた時刻の、直前のログが出る)。ライブでは ROS2 Topic Subscriber で `/modules` と `/rosout` を受ける。
レイアウトを変えたいときは、PlotJuggler の File → Save Layout で `src/mocube_sim/plotjuggler/mocube.xml` に上書きし、
`colcon build --packages-select mocube_sim` をしてから launch を起動し直す
(保存したファイルに `previouslyLoaded_Datafiles` (前に開いた .mcap のパス) が入っていたら消しておく)。

#### 記録した rosbag を見る (`replay.launch.py`)

```bash
ros2 launch mocube_sim replay.launch.py bag:=$HOME/.ros/mocube/bags/電流_20261215_170000.mcap
ros2 launch mocube_sim replay.launch.py bag:=$(ls -t ~/.ros/mocube/bags/*.mcap | head -1) rate:=2.0  # 最新を 2 倍速で
```

RViz を開き、`play_delay` (既定 3 秒) 後に再生します。推定は記録したものをそのまま流し、計算し直しません。
記録した `/rosout` のテキストログも `log_overlay` が RViz の左下に出します (時刻は記録したときのもの)。
PlotJuggler も同じレイアウト (`plotjuggler/mocube.xml`) で開き、bag が `.mcap` なら再生を待たずにファイルを直接読みます
(`plotjuggler:=false` で開かない)。
ほかのノードと混ざらないよう、`real.launch.py` は止めてから使います。

### 本当の位置を見る・動かす

```bash
ros2 topic echo /sim/true_states        # 本当の位置。/module_states (推定) と比べる
ros2 service call /sim/set_grid_positions mocube_msgs/srv/SetGridPositions \
  "{positions: [{id: 1, x: 1, y: 0, z: 1}]}"   # 本当の位置を格子点へ置き直す (押して直した、の代わり)
```

## 実機と同じにしているところ

| 項目 | ふるまい | 元にしたもの |
|---|---|---|
| 指令の検査 | 範囲外の角度・サーボ番号外・不明なモードは warning を出して捨てる。台帳にない ID も warning | `device_manager` の `to_servo_packet` をそのまま呼ぶ |
| 指令の解釈 | `setPos` / `setPosWd` / `setFree` / `setFreeAll`。角度は `{:g}` で文字列にしたものを読むので丸めも同じ | ファームの `ServoController` の写し (`firmware.py`) |
| ウォッチドッグ | `setPosWd` の更新が 1 秒途絶えると 0 (停止)。0 を送るか `setPos` を送ると監視をやめる | 同上 |
| 電源投入直後 | 全サーボ脱力 | 同上 |
| オンライン | 1 秒ごとに HEARTBEAT が届き、`last_seen` が進む。起動から最初の HEARTBEAT までは offline | ファームの `PcLink`、`device_registry` |
| 赤外線 | 各モジュールが 0.1 秒ごとにビーコンを送り、正の側のモジュールの d / l / b 面の LED を、負の側の u / r / f 面の受信器が受ける。受けた時刻で `receivers` の `address` と `t` を上書きし、消さない | `NeighborDetector`、`device_registry` |
| `/modules` | 0.01 秒ごと。ID 順。`mac` は `02:00:00:00:00:<ID>`、`addr` は `127.0.0.1` | `device_manager` |

## 動きのモデル

位置推定 (`mocube_estimator`) と同じ理想モデルで動かします (計算には `Estimator` を使います)。

- 接している組の相対速度を両側のサーボの回転指令から決め、`origin_id` (いなければ最小の ID) を固定して最小二乗で解く
- 面に垂直な向きは拘束しない。脱力と 0 は止まっている
- 速さは回転指令に比例し、係数は `speed_gain_mm` (**`state_estimator` とは別に設定**)

ばらつき、衝突、かみ合いの外れ、通信の遅れ・取りこぼしは入れていません。
このため、推定とシミュレータで `speed_gain_mm` が同じなら、赤外線の補正がなくても推定は本当の位置と一致します。
動きのモデルそのもの (どちらの塊が動くか、など) が実機と違っていても、このシミュレータでは見つかりません。

## パラメータ

| 名前 | 既定値 | 内容 |
|---|---|---|
| `layout_file` | (必須) | 初期配置 (YAML または計画の JSON) |
| `origin_id` | `3` | 床に対して動かないモジュール (state_estimator と揃える)。計画の JSON から読むときは、計画の ID1 (原点) をこの ID に付け替える |
| `edge_length_mm` | 113.1 | モジュールの一辺 [mm] |
| `speed_gain_mm` | 2.5705 | 回転指令 1 deg あたりの本当の相対移動速度 [mm/s]。`state_estimator` と別 |
| `ir_range` | 0.1 | 赤外線を受ける、向かい合う面の中心のずれの上限 (一辺に対する割合)。実機では未測定 |
| `snap_range` | 0.1 | 止まっているモジュールが格子点からこの距離 (一辺に対する割合) 以内なら、その格子点に寄せる。実機で面どうしがかみ合ってそろう動きのまね (実機では確かめていない)。0 なら寄せない |
| `contact_tolerance` | 0.1 | 接触判定の許容 (一辺に対する割合)。`state_estimator` と同じ意味 |
| `beacon_period` | 0.1 | 赤外線ビーコンの周期 [s] (ファームの `IR_BEACON_INTERVAL_MS`) |
| `heartbeat_period` | 1.0 | HEARTBEAT の周期 [s] (ファームの `HEARTBEAT_INTERVAL_MS`) |
| `timeout` | 3.0 | HEARTBEAT が途絶えてから offline にするまで [s] (`device_manager` の `timeout`) |
| `watchdog` | 1.0 | `setPosWd` のウォッチドッグ [s] (ファームの `KRS_WATCHDOG_MS`) |
| `publish_period` | 0.01 | 位置を進めて `/modules` を出す周期 [s] |
| `true_state_period` | 0.05 | `/sim/true_states` と `/sim/markers` を出す周期 [s] |
| `world_frame` | `world` | マーカーのフレーム (`state_estimator` の `world_frame` と同じ) |

## トピック・サービス

| 名前 | 型 | 向き |
|---|---|---|
| `/servo_commands` | `mocube_msgs/ServoCommands` | 購読 |
| `/modules` | `mocube_msgs/Modules` | 出力 |
| `/sim/true_states` | `mocube_msgs/ModuleStates` | 出力 (本当の位置。`grid_*` は最も近い格子点、`localized` は常に true) |
| `/sim/set_grid_positions` | `mocube_msgs/srv/SetGridPositions` | サービス (本当の位置を置き直す) |
| `/sim/markers` | `visualization_msgs/MarkerArray` | 出力 (RViz 用) |
| `/module_states` | `mocube_msgs/ModuleStates` | 購読 (表示の枠線にだけ使う) |

## 構成

| ファイル | 内容 |
|---|---|
| `firmware.py` | ファームの `ServoController` の写し (パケットの解釈とウォッチドッグ) |
| `world.py` | 本体 (`World`)。本当の位置、赤外線、台帳。ROS に依存しないので単体テストできる |
| `markers.py` | RViz 用のマーカー (`module_sim` と `estimate_viz` で共用) |
| `estimate_viz.py` | ROS ノード。実機用。推定 (`/module_states`) を立方体で `/estimate/markers` に出す |
| `plotjuggler_live.py` | ライブ用に受信の設定を足したレイアウトで PlotJuggler を開く (`real.launch.py` と tmux が使う) |
| `log_overlay.py` | ROS ノード。`/rosout` のテキストログを RViz の左下に重ねて出す (`/log/overlay`) |
| `bag_recorder.py` | `ros2 bag record` で記録し、止まったら `.mcap` 1 ファイルにして置く (`real.launch.py` が使う) |
| `module_sim.py` | ROS ノード |
| `launch/demo.launch.py` | 全体を起動して RViz で見る |
| `launch/real.launch.py` | 実機版。`device_manager` から RViz まで起動し、rosbag に記録できる |
| `launch/replay.launch.py` | 記録した rosbag を RViz で見る |
| `rviz/mocube_sim.rviz` | RViz の設定 |
| `rviz/mocube_real.rviz` | RViz の設定 (実機・再生用) |
| `plotjuggler/mocube.xml` | PlotJuggler のレイアウト (実機・再生用) |

```bash
colcon test --packages-select mocube_sim && colcon test-result --verbose
```

## 試した結果 (2026-11-04)

`l_wall_to_floor` の 10 手を、上の 4 ノードを別プロセスで動かして試しました (速度係数は推定と同じ 0.2)。

| `ir_range` | 結果 | 終わったときの本当の位置 |
|---|---|---|
| 0.1 (既定) | 3 手目で `FAILED` (赤外線の確認が取れない) | — |
| 0.02 | 10 手とも成功 | 目標の格子点から 1.5 mm 以内 |

`ir_range` = 0.1 での失敗の流れ:

1. `move_server` は「新しい接触の赤外線を受け、最も近い格子点が目的の点」になった時点で止める。
   赤外線は格子点の約 11 mm 手前から受かるので、推定は格子点に揃えられるが、本当は手前で止まる
2. 2 手目で ID10 が本当は格子点の約 18 mm 上で止まった
3. 3 手目で ID11 がその上に降り、`10.u ← 11` を受けた。推定は ID10 を格子点にいるとみなしているので、
   ID11 も約 18 mm 手前で「着いた」ことになり、止まった。期待した赤外線 (`1.r ← 11`, `11.r ← 13`) は届かず失敗

`mocube_executor` の制限「赤外線が格子点の手前で受かると、その場で止まります」が、手をまたいで積み上がって起きます。
実機での赤外線の受かる範囲を測り、`ir_range` に入れて確かめる必要があります。

2026-12-18 に、止まったモジュールを格子点に寄せる `snap_range` (既定 0.1) を足しました。
手前で止まっても本当の位置が格子点にそろうので、ずれがたまりません。
`bench_to_tower` は、寄せないと 5 手目 (ID3 (2,0,2)→(1,0,2)) で失敗します。
4 手目までに ID3 が本当は格子点から x に +0.095、z に −0.19 マスずれ、`4.u ← 3` が受かる範囲に入らないためです。
寄せると、`ir_range` 0.1 のまま 6 手とも成功します (ROS を使わない再生で確認)。
実機で本当にかみ合ってそろうかは確かめていません。

## 制限

- 時間は実時間 (壁時計) で進みます。速く回すことはできません
- `IR,send` (任意フレームの送信) は受けても何もしません
- モジュールの抜き差し、ID の払い出し (REGISTER)、台帳ファイル `devices.json` は扱いません。全モジュールが登録済みで始まります
