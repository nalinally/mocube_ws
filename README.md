# mocube_ws

mocube というモジュラロボットを制御するための ROS 2 ワークスペースです。
各モジュールは M5Stack AtomS3 + KRS サーボ + 赤外線送受信器でできていて、
Wi-Fi (UDP) で PC 上の ROS 2 ノードとつながります。

- 開発環境: Ubuntu 24.04 / ROS 2 Jazzy (WSL2 でも動作)
- ファームウェア: PlatformIO (Arduino framework, ESP32-S3)

## ドキュメント一覧

| 対象 | ドキュメント | 内容 |
|---|---|---|
| WS 全体 | この README | 構成、セットアップ、通信プロトコル、症状別の調べ方 |
| ファームウェア全体 | [firmware/README.md](firmware/README.md) | PlatformIO の環境構築・書き込み |
| モジュールのファーム | [firmware/mocube_main/README.md](firmware/mocube_main/README.md) | クラス構成、起動/ループの流れ、赤外線デコード、既知の落とし穴 |
| ROS ブリッジ | [src/mocube_bridge/README.md](src/mocube_bridge/README.md) | device_manager ノードの内部、パラメータ、台帳ファイル、servo_teleop (サーボの手動操作) の使い方 |
| 位置推定 | [src/mocube_estimator/README.md](src/mocube_estimator/README.md) | state_estimator ノード: 赤外線とサーボ指令からモジュールの位置を推定、座標と面・サーボの対応 |
| 変形計画 | [src/mocube_planner/README.md](src/mocube_planner/README.md) | 変形の計画づくりと実行 (plan, plan_executor)、実機なしでの試し方 |
| 1 手の実行 | [src/mocube_executor/README.md](src/mocube_executor/README.md) | move_server ノード: 1 手を実行する action サーバ、止め方の決まり、異常時の動き |
| シミュレータ | [src/mocube_sim/README.md](src/mocube_sim/README.md) | module_sim ノード: device_manager と実機の代わりに、サーボ指令から本当の位置を動かして `/modules` を出す |
| 画像での測定 | [src/mocube_vision/README.md](src/mocube_vision/README.md) | 動画から、モジュールが 1 マスのうちどこまで進んだかと傾きを測り、rosbag の推定と比べる |
| メッセージ定義 | [src/mocube_msgs/README.md](src/mocube_msgs/README.md) | `/modules`, `/servo_commands`, `/module_states` の各フィールドの意味 |

## WSL2 (mirrored) での DDS の設定

mirrored モードでは `127.0.0.1` 宛ての UDP のうち 1473 バイト以上が黙って失われ、
後から起動したノードがつながらなくなります。ROS を使うシェルで次の設定が必要です (`~/.bashrc` に書いておくと確実です)。

```bash
export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/git/mocube_ws/config/fastdds_wsl_mirrored.xml
```

`ros2` コマンドも含めて、全プロセスで同じ設定にします。設定を変えたら `ros2 daemon stop` で daemon を止めてください。

## ディレクトリ構成

```
mocube_ws/
├── README.md
├── firmware/                    # PlatformIO (COLCON_IGNORE 済み)
│   ├── setup_pio.sh / activate.sh
│   └── mocube_main/             # AtomS3 用ファーム
├── external/                    # 外部ツール (COLCON_IGNORE 済み)
│   ├── build_pathfinder.sh
│   └── modular-robotics/        # Pathfinder (git submodule)
├── scripts/
│   ├── ir_return_test.py        # サーボを 1 秒正回転 -> 赤外線が戻るまで負回転 (実機の確認用、1 回きり)
│   ├── timed_return_test.py     # 同じだが戻りは時間で止める (赤外線の反応時刻はログに出すだけ)
│   ├── tilt_test.py             # 奥の F 面で手前を上げ下げし、止めている間の傾きを IMU で測る (ID は起動後に聞く)
│   └── make_run_index.py        # 動画・画面録画・rosbag・起きたことを時刻で対応させた表を、Drive の 09_写真_動画/ に作る
├── config/
│   ├── fastdds_wsl_mirrored.xml # Fast DDS の設定 (上の「WSL2 (mirrored) での DDS の設定」を参照)
│   ├── module_ids.json          # モジュールの MAC -> ID の対応表 (device_manager が読み書きする。git で管理)
│   └── imu_calibration.json     # IMU の取り付けの傾き (calibrate_imu を呼ぶと state_estimator が書く)
└── src/                         # ROS 2 パッケージ (mocube_sim と mocube_vision 以外は git submodule)
    ├── mocube_bridge/           # device_manager ノード (Python)
    ├── mocube_estimator/        # state_estimator ノード (位置推定, Python)
    ├── mocube_planner/          # 変形計画と plan_executor ノード (Python)
    ├── mocube_executor/         # 1 手を実行する move_server ノード (Python)
    ├── mocube_sim/              # device_manager と実機の代わりのシミュレータ module_sim、RViz 表示と launch (Python)
    ├── mocube_vision/           # 動画からモジュールの位置と傾きを測る (Python)
    └── mocube_msgs/             # メッセージ定義
```

`src/` の各パッケージは別リポジトリ (submodule) なので、そこを変更したら
それぞれのリポジトリで commit/push してから、WS 側で submodule の参照を commit します。

## 全体像

```
 ┌───────────── AtomS3 モジュール (複数台) ─────────────┐
 │  PcLink ── Wi-Fi/UDP ──────────┐                      │
 │  ServoController ── ICS ── KRS │                      │
 │  NeighborDetector ── IR TX/RX ─┼─ 隣のモジュールと赤外線で ID を交換
 │  StatusDisplay ── LCD          │                      │
 └────────────────────────────────┼──────────────────────┘
          UDP :5000 (broadcast)   │   ▲ UDP :5000 (unicast 応答)
                                  ▼   │
 ┌────────────── PC (ROS 2) ─────────────────────────────┐
 │  device_manager ノード                                │
 │   ├ DeviceRegistry ── config/module_ids.json (MAC->ID)│
 │   ├ publish ──> /modules (Modules.msg, 100 Hz)        │
 │   └ subscribe <── /servo_commands (ServoCommands)     │
 └───────────────────────────────────────────────────────┘
```

1. モジュールは起動すると Wi-Fi に繋ぎ、`REGISTER,<MAC>` をブロードキャストする
2. PC は MAC を台帳で引き (無ければ新しい ID を払い出して保存し)、`ID,<id>` を返す
3. モジュールは 1 秒ごとに `HEARTBEAT,<MAC>` を送り、PC は `ACK,<id>` を返す
   - PC: 3 秒 HEARTBEAT が来なければそのモジュールを offline にする
   - モジュール: 3 秒 ACK が来なければ画面の PC バッジを赤にする
4. モジュールは 100 ms ごとに自分の ID を赤外線ビーコンとして送る。
   隣のモジュールがそれを受信器 ch (0/1/2 = 面 u/r/f) で受けると
   `NEIGHBOR,<MAC>,<ch>,<相手のID>` を PC に送る
5. PC は全モジュールの状態を `/modules` に流し続ける
6. `/servo_commands` に指令が来ると、PC は中身を検査して `module_id` のモジュールに `KRS,...` を送る

## セットアップ

```bash
git clone git@github.com:nalinally/mocube_ws.git
cd mocube_ws
git submodule update --init --recursive
colcon build
source install/setup.bash
./external/build_pathfinder.sh   # 変形計画を作るときだけ必要
```

ファームウェアの環境構築と書き込みは [firmware/README.md](firmware/README.md)。
Wi-Fi の SSID / パスワードは `firmware/mocube_main/include/WifiSecrets.h` に書きます (git 管理外)。

## 起動

```bash
ros2 run mocube_bridge device_manager
ros2 topic echo /modules
ros2 run mocube_bridge servo_teleop   # キー操作でサーボを手動で動かす (別ターミナルで)
ros2 run mocube_estimator state_estimator  # 位置推定 (/module_states と TF に出す)
ros2 run mocube_planner plan_executor --ros-args -p plan_file:=plan.json  # 変形の実行 (すぐにサーボが回る)
```

実機で位置推定の結果を RViz で見るときは、上の device_manager・state_estimator・move_server と RViz を
`ros2 launch mocube_sim real.launch.py record:=true` でまとめて起動できます。`record:=true` なら rosbag に記録し、
あとで `ros2 launch mocube_sim replay.launch.py bag:=<記録のディレクトリ>` で RViz に流して見られます
([src/mocube_sim/README.md](src/mocube_sim/README.md) の「実機で RViz を見る」)。`./tmux.sh` の `real` window にも入っています。

実機なしで試すときは `device_manager` の代わりに `ros2 run mocube_sim module_sim --ros-args -p layout_file:=plan.json` を使います
([src/mocube_sim/README.md](src/mocube_sim/README.md))。

モジュールの電源を入れると、画面に ID が大きく表示され、WiFi / PC のバッジが緑になります。
`servo_teleop` の操作方法は [src/mocube_bridge/README.md](src/mocube_bridge/README.md#servo_teleop-サーボの手動操作)。

## 通信プロトコル (UDP, ポート 5000)

1 パケット = カンマ区切りの ASCII 1 行。定義は
ファーム側 `firmware/mocube_main/src/Protocol.h`、PC 側
`src/mocube_bridge/mocube_bridge/protocol.py`。

### モジュール -> PC (サブネットへのブロードキャスト)

| パケット | 周期 / 契機 | PC の処理 |
|---|---|---|
| `REGISTER,<MAC>` | 起動時 + ID 未取得の間 2 秒ごと | 台帳登録、`ID,<id>` を返信 |
| `HEARTBEAT,<MAC>` | 1 秒ごと | 未登録なら登録、`ACK,<id>` を返信、online に |
| `NEIGHBOR,<MAC>,<ch>,<address>` | IR ビーコンを受けるたび (1 送信元あたり最大約 10 Hz/面) | 面 `FACES[ch]` の隣接を `address` に更新 |
| `SERVO,<MAC>,<stretch>,<command>` | 結果が変わったとき + 1 秒ごと | サーボごとの書き込み結果を `/modules` の `servos` に出す。失敗が新しく出たら warning、ストレッチが全台成功になったら info (起動ごとに 1 回) |
| `CUR,<MAC>,<c0>,...,<c5>` | 50 ms ごと (読めたサーボがあるときだけ) | サーボ 0..5 の電流を `/modules` の `servo_currents` に出す |
| `IMU,<MAC>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>` | 50 ms ごと | 加速度 [g] と角速度 [deg/s] を `/mocube_<id>/imu/data_raw` に出す。軸は IMU のまま |
| `IMUERR,<MAC>,<名前>=<値>,...` | IMU を 5 秒以上読めていないとき、5 秒ごと | IMU の状態を warning ログに出す |

- `<MAC>` は `DC:54:75:CB:BF:2C` 形式 (PC 側で大文字化)
- `<ch>` は 0, 1, 2 (= 面 `u`, `r`, `f`)。`<address>` は相手の ID (uint8、相手が ID 未取得なら 255)
- `<stretch>` / `<command>` はサーボ 0..5 の順に 1 文字ずつ (`o` = 返事あり / `x` = 返事なし / `-` = まだ書き込んでいない)。
  `stretch` は起動時のストレッチと電流制限 (両方に返事があれば `o`)、`command` は最後の `setPos` / `setPosWd` / `setFree` の結果 (例: `SERVO,<MAC>,oooxoo,-o-x--`)
- `<c0>..<c5>` はファームが `getCur` で読んだ ICS の電流値 (0..63 正転 / 64..127 逆転)。
  読むのは最後の指令 (`setPos` など) に返事があったサーボだけで、それ以外は `-1`
- ブロードキャストなので他のモジュールにも届くが、モジュール側は未知のコマンドとして無視する

### PC -> モジュール (送信元 IP:ポートへのユニキャスト)

| パケット | 説明 | 処理するクラス |
|---|---|---|
| `ID,<id>` | REGISTER への応答。モジュールはこの ID を採用する | `PcLink` |
| `ACK,<id>` | HEARTBEAT への応答。PC 接続中とみなし、自分の ID と違えばこの ID に切り替える | `PcLink` |
| `KRS,setPos,<servo>,<deg>` | サーボ (ICS ID 0..5) を角度指令 (-135..135 [deg], 小数可, 0 が中央)。ファームが `degPos()` で ICS の値 (3500..11500) に変換する。回転モードのサーボでは速さと向き (0 で停止) | `ServoController` |
| `KRS,setPosWd,<servo>,<deg>` | `setPos` と同じだが、1 秒更新が無ければファームが 0 にする (0 を送ると監視をやめる)。送り続ける側 (`move_server`) が使う | `ServoController` |
| `KRS,setFree,<servo>` | サーボを脱力 | `ServoController` |
| `KRS,setFreeAll` | 全サーボ (ICS ID 0..5) を脱力 | `ServoController` |
| `KRS,setCurAll,<limit>` | 全サーボの電流制限 1..63 (1 ≒ 0.1 A)。起動時の `KRS_CURRENT_LIMIT` を上書き。`device_manager` の `current_limit` が起動後最初の HEARTBEAT・REGISTER・変更のときに送る | `ServoController` |
| `IR,send,<raw>` | 32bit NEC フレームを送信 (`0x` 付き 16 進可) | `NeighborDetector` |

`KRS` は device_manager が `/servo_commands` を受けて送ります (`IR` は現在どこからも送っていません)。
ROS 側はファームの文字列コマンドを知らなくてよく、`mode` (`FREE=0` / `POSITION=1`) と角度 [deg] で指定します。

```bash
# モジュール 0 のサーボ 0 を中央 (0 deg) へ、モジュール 1 の全サーボを脱力 (servo: -1 = ALL_SERVOS)
ros2 topic pub --once /servo_commands mocube_msgs/msg/ServoCommands \
  "{commands: [{module_id: 0, servo: 0, mode: 1, angle: 0.0}, {module_id: 1, servo: -1, mode: 0}]}"
```

ROS を通さずに手で試すときは例えば:

```bash
echo -n "KRS,setPos,0,0" | nc -u -w1 <モジュールのIP> 5000
```

## 新しい機能を追加するとき

- **PC -> モジュールの新コマンド**: ファームで機能クラスに `handleCommand(const protocol::Packet&)` を作り、
  `main.cpp` で `pcLink.onCommand("XXX", ...)` に登録。`Protocol.h` とこの README の表に追記
- **それを ROS から送れるようにする** (`/servo_commands` と同じ形にそろえる):
  1. `mocube_msgs` に `module_id` を持つ型付きのメッセージ (`XxxCommand`) と、その配列 (`XxxCommands`) を作る。
     ファームの文字列 (`"setPos"` など) は ROS のメッセージに出さず、モードは定数で表す
  2. `protocol.py` に `format_xxx()` を作り、引数の範囲検査もそこで行う (範囲外は `ProtocolError`)。単体テストを書く
  3. `device_manager.py` にメッセージ -> パケットの変換関数 (`to_servo_packet` と同様) を作り、
     subscription のコールバックから `_send_to_module()` で送る
- **モジュール -> PC の新コマンド**: ファームの `Protocol.h` に `makeXxx()` を追加して `pcLink.broadcast()`。
  PC 側は `protocol.py` の `Command` に名前を足し、`device_manager.py` の `_handlers` にハンドラを登録
- **`/modules` に情報を足す**: `Module.msg` 等にフィールドを追加 → `device_registry.Device` に状態を追加
  → `device_manager.to_modules_msg()` で詰める
- **ピン・周期・ポートの変更**: ファームは `src/Config.h`、PC は device_manager の ROS パラメータ

## 症状から原因を探す

詳しくは各パッケージの README の「デバッグ」節。まずはここで当たりをつけてください。

| 症状 | まず疑うところ |
|---|---|
| モジュール画面の WiFi バッジが赤のまま (IP 欄が `No WiFi`) | SSID / パスワード (`WifiSecrets.h`)。2.4 GHz の AP か。Wi-Fi は待たずに起動するので、赤外線とサーボの表示はこの状態でも確認できる |
| 画面の ID が `--` のまま | PC に REGISTER が届いていない / 返信が届いていない。device_manager が動いているか、PC とモジュールが同じサブネットか、PC の FW で UDP 5000 が開いているか。WSL2 なら mirrored ネットワークモードが必要 (NAT だと LAN のブロードキャストが届かない) |
| ID は出るが PC バッジが赤のまま | ACK が届いていない (Wi-Fi 品質、PC の FW)。ID の食い違いは ACK で自動的に直る |
| モジュールの ID が前回と変わった | 対応表 `config/module_ids.json` を pull していない / 消した / `device_file` で別のファイルを指定した。起動ログ `Loaded N devices from <パス>` を確認 |
| `/modules` で online が true/false を行き来する | HEARTBEAT の取りこぼし (Wi-Fi 品質)。PC 側 timeout 3 秒 / 送信 1 秒なので 3 回連続で落ちると offline |
| receivers の address がずっと -1 | 隣接モジュールのビーコンが届いていない。IR の向き・距離、相手の TX (G1)、自分の RX ピン (G8/G38/G39)。モジュール画面の赤外線欄 (`u:` `r:` `f:`) が緑になるか、シリアルモニタに `IR RX` ログが出ているか |
| receivers の address が 255 | 相手モジュールがまだ ID を取得していない |
| receivers の address が自分の ID | 自分の IR TX の反射を自分の RX が受けている |
| 隣接を外しても receivers が古い値のまま | 仕様。隣接情報は上書きされるだけで消えない。`t` (受信時刻) を見て古さを判定する |
| サーボが動かない | `ros2 topic echo /modules` の `servos` を見る。`stretch` / `command` が 2 (FAILED) ならサーボから返事が無い: サーボの電源、ICS 配線 (TX/RX/EN = G5/G6/G7)、サーボ ID (0..5)。`command` が 0 のままなら `KRS` パケットが届いていない。画面のサーボ欄は「送った指令」なので動いたかどうかは分からない |
| device_manager が起動直後に落ちる | `config/module_ids.json` が壊れている (JSON エラー、ID の重複)、または UDP 5000 を他のプロセスが使っている (`Address already in use`) |

## 既知の問題 / 仕様上の注意

- 隣接情報 (`receivers`) は上書きされるだけで、ビーコンが来なくなっても消えない。これは意図した仕様で、
  device_manager では期限切れの処理をしない。`/modules` を読んで各モジュールの接続状態を推定するノードを
  別に作る予定で、「ある時刻より古い情報は無視する」判断はそのノードで `t` を見て行う方針のため
  (device_manager は受けた生の情報をそのまま流す役に留める)
- ID の正本は WS の `config/module_ids.json` (git で管理するので、どの PC でも同じ ID になる)。消すと、モジュールは次の ACK で新しく払い出された ID に切り替わる
  (前回と同じ ID になる保証はない)
- `config/module_ids.json` は新しいモジュールを登録したときだけ device_manager が書き足す。**書き足されたらコミットして push する** (別の PC で同時に別のモジュールを登録すると ID がぶつかる)
- Wi-Fi のパスワードは過去の commit 履歴には残っている
