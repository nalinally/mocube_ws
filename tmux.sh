#!/usr/bin/env bash
# mocube_ws 用の tmux セッションを開く。既にあればそれに attach する。
#
#   ./tmux.sh                 # ポートは /dev/ttyACM0
#   ./tmux.sh /dev/ttyACM1    # 書き込み・シリアルモニタのポートを指定
#   ORIGIN_ID=3 ./tmux.sh     # 原点に固定するモジュールの ID (既定は 1)。real と sim の launch に origin_id:= で渡す
#
# window:
#   claude : Claude Code
#   real   : 実機 (demo.launch.py の実機版)
#            左上 = device_manager・state_estimator・move_server・estimate_viz・RViz の launch
#                   (PlotJuggler は開かないので右下で自分で開く)。Ctrl+C で止めるとタイトルを聞かれ、
#                   rosbag と device_manager のログの名前につく。rosbag は ~/.ros/mocube/bags/[<タイトル>_]<日時>.mcap /
#            左下 = colcon build / 右上 = draw_plan (絵を描くと、今の形から似た形への計画を作って実行する) /
#            右中 = servo_teleop /
#            右下 (小) = PlotJuggler (mocube_sim/plotjuggler/mocube.xml のレイアウトで /modules をライブで見る)
#   sim    : 実機なしのシミュレータ (ROS_DOMAIN_ID=77 で実機と分ける)
#            左上 = module_sim・state_estimator・move_server・RViz の launch / 左下 = colcon build /
#            右上 = draw_plan (左上のシミュレータで実行する) / 右中 = 本当の位置 (/sim/true_states) の echo / 右下 (小) = PlotJuggler。
#            始めの形は $PLAN の計画の初期形状 (既定は cat_to_dog の猫。計画の ID1 は猫の左下。犬から始めるなら dog_to_cat)。
#            決まった計画を実行したいときは、real も sim も、右上で
#            ros2 run mocube_planner plan_executor --ros-args -p plan_file:=$PLAN
#            原点に固定するモジュールは $ORIGIN_ID (既定は ID1 で、計画の ID1 と同じ。ほかの ID にすると、sim では計画の ID1 をその ID に付け替えて置く)。
#            ペインで export ORIGIN_ID=... し直してから launch すれば、セッションを作り直さずに変えられる
#            launch を起動して RViz が開いてから、右上を実行する。draw_plan の画面は閉じるまで開いたままで、
#            実行が終わるたびに今の形から続けて描ける (real も同じ)。始めの形に戻すときは launch から起動し直す
#   pio    : 左上 = 書き込み / 左下 = シリアルモニタ / 右 = ポート確認 (WSL なら usbipd のメモ)
#            書き込み中はポートを掴めないので、モニタは Ctrl+C で止めてから書き込む
#   memo   : 落書き用
#   calib  : IMU の初期化 (1 台につき 1 回。結果は config/imu_calibration.json に残る)。real の launch を動かしたまま使う
#            上 = 水平に置いて実行 (つながっている全モジュール) / 下 = b 面を下に傾けて実行 (ids のモジュールだけ。f 面を下にするなら mode: 1)
#   camera : カメラの映像を見る (録画しない)。全モジュールの位置が決まると、位置を測って real の推定に渡す
#            real の launch を record:=true で動かすときは、launch がカメラを開くので使わない (カメラは同時に 1 つだけ)。
#            先に開いていたら Ctrl+C で止める
#
# 実行してほしいコマンドは「入力済み・未実行」にしてあるので、Enter で実行する。

set -eu

SESSION=mocube
PORT=${1:-/dev/ttyACM0}
WS=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
FW=$WS/firmware/mocube_main
# real と sim の window で使う計画 ($PLAN) と、sim の ROS_DOMAIN_ID
SIM_PLAN=$WS/src/mocube_planner/results/cat_to_dog_commands.json
SIM_DOMAIN=77
# 原点に固定するモジュールの ID (real と sim の launch の origin_id)
ORIGIN_ID=${ORIGIN_ID:-1}

if tmux has-session -t "$SESSION" 2>/dev/null; then
    if [ -n "${TMUX:-}" ]; then
        exec tmux switch-client -t "$SESSION"
    fi
    exec tmux attach -t "$SESSION"
fi

# ---- claude ----
tmux new-session -d -s "$SESSION" -n claude -c "$WS"
tmux send-keys -t "$SESSION:claude" "claude" Enter

# ---- real ----
# ペインはユーザーの pane-base-index に依存しないよう ID で扱う
REAL_MAIN=$(tmux new-window -t "$SESSION" -n real -c "$WS" -P -F '#{pane_id}')
REAL_PLAN_PANE=$(tmux split-window -t "$REAL_MAIN" -h -c "$WS" -P -F '#{pane_id}')
REAL_TELEOP=$(tmux split-window -t "$REAL_PLAN_PANE" -v -c "$WS" -P -F '#{pane_id}')
REAL_PLOT=$(tmux split-window -t "$REAL_TELEOP" -v -l 6 -c "$WS" -P -F '#{pane_id}')
REAL_BUILD=$(tmux split-window -t "$REAL_MAIN" -v -l 30% -c "$WS" -P -F '#{pane_id}')
for pane in "$REAL_MAIN" "$REAL_BUILD" "$REAL_PLAN_PANE" "$REAL_TELEOP" "$REAL_PLOT"; do
    tmux send-keys -t "$pane" "source install/setup.bash && export PLAN=$SIM_PLAN ORIGIN_ID=$ORIGIN_ID && clear" Enter
done
tmux send-keys -t "$REAL_MAIN" 'ros2 launch mocube_sim real.launch.py record:=true tilt:=true origin_id:=$ORIGIN_ID'
tmux send-keys -t "$REAL_BUILD" "colcon build && source install/setup.bash"
tmux send-keys -t "$REAL_PLAN_PANE" \
    'ros2 run mocube_planner draw_plan --initial live'
tmux send-keys -t "$REAL_TELEOP" "ros2 run mocube_bridge servo_teleop"
tmux send-keys -t "$REAL_PLOT" \
    "ros2 run mocube_sim plotjuggler_live src/mocube_sim/plotjuggler/mocube.xml"

# ---- sim ----
SIM_MAIN=$(tmux new-window -t "$SESSION" -n sim -c "$WS" -P -F '#{pane_id}')
SIM_PLAN_PANE=$(tmux split-window -t "$SIM_MAIN" -h -c "$WS" -P -F '#{pane_id}')
SIM_ECHO=$(tmux split-window -t "$SIM_PLAN_PANE" -v -c "$WS" -P -F '#{pane_id}')
SIM_PLOT=$(tmux split-window -t "$SIM_ECHO" -v -l 6 -c "$WS" -P -F '#{pane_id}')
SIM_BUILD=$(tmux split-window -t "$SIM_MAIN" -v -l 30% -c "$WS" -P -F '#{pane_id}')
for pane in "$SIM_MAIN" "$SIM_BUILD" "$SIM_PLAN_PANE" "$SIM_ECHO" "$SIM_PLOT"; do
    tmux send-keys -t "$pane" \
        "source install/setup.bash && export ROS_DOMAIN_ID=$SIM_DOMAIN PLAN=$SIM_PLAN ORIGIN_ID=$ORIGIN_ID && clear" Enter
done
tmux send-keys -t "$SIM_MAIN" \
    'ros2 launch mocube_sim demo.launch.py plan_file:=$PLAN ir_range:=0.02 run_plan:=false origin_id:=$ORIGIN_ID'
tmux send-keys -t "$SIM_BUILD" "colcon build && source install/setup.bash"
tmux send-keys -t "$SIM_PLAN_PANE" \
    'ros2 run mocube_planner draw_plan --initial live'
tmux send-keys -t "$SIM_ECHO" 'ros2 topic echo /sim/true_states'
tmux send-keys -t "$SIM_PLOT" \
    "ros2 run mocube_sim plotjuggler_live src/mocube_sim/plotjuggler/mocube.xml"

# ---- pio ----
PIO_MAIN=$(tmux new-window -t "$SESSION" -n pio -c "$FW" -P -F '#{pane_id}')
PIO_PORT=$(tmux split-window -t "$PIO_MAIN" -h -l 40% -c "$FW" -P -F '#{pane_id}')
PIO_MON=$(tmux split-window -t "$PIO_MAIN" -v -l 70% -c "$FW" -P -F '#{pane_id}')
for pane in "$PIO_MAIN" "$PIO_MON" "$PIO_PORT"; do
    tmux send-keys -t "$pane" "source $WS/firmware/activate.sh && clear" Enter
done
tmux send-keys -t "$PIO_MAIN" "pio run -t upload --upload-port $PORT"
tmux send-keys -t "$PIO_MON" "pio device monitor -p $PORT -b 115200"
tmux send-keys -t "$PIO_PORT" "pio device list" Enter
if grep -qi microsoft /proc/version; then
    tmux send-keys -t "$PIO_PORT" "cat <<'EOF'
# WSL: AtomS3 の USB を WSL に渡す (Windows の PowerShell で。attach は管理者権限)
#   usbipd list                              # BUSID を確認
#   usbipd bind --busid <busid>              # 初回だけ (管理者)
#   usbipd attach --wsl --busid <busid>
EOF" Enter
fi

# ---- memo ----
tmux new-window -t "$SESSION" -n memo -c "$WS"

# ---- calib ----
CALIB_LEVEL=$(tmux new-window -t "$SESSION" -n calib -c "$WS" -P -F '#{pane_id}')
CALIB_LEFT=$(tmux split-window -t "$CALIB_LEVEL" -v -c "$WS" -P -F '#{pane_id}')
tmux send-keys -t "$CALIB_LEVEL" "source install/setup.bash && clear" Enter
tmux send-keys -t "$CALIB_LEFT" "source install/setup.bash && clear" Enter
tmux send-keys -t "$CALIB_LEVEL" "# 1. d 面を下にして水平に置いて、動かさずに 2 秒以上待ってから Enter" Enter
tmux send-keys -t "$CALIB_LEVEL" \
    'ros2 service call /calibrate_imu mocube_msgs/srv/CalibrateImu "{mode: 0}"'
tmux send-keys -t "$CALIB_LEFT" "# 2. l 面を下にして置いて、2 秒以上待ってから Enter (ids は l 面を下にしたモジュール)" Enter
tmux send-keys -t "$CALIB_LEFT" \
    'ros2 service call /calibrate_imu mocube_msgs/srv/CalibrateImu "{mode: 3, ids: [4]}"'

# ---- camera ----
CAMERA=$(tmux new-window -t "$SESSION" -n camera -c "$WS" -P -F '#{pane_id}')
tmux send-keys -t "$CAMERA" "source install/setup.bash && clear" Enter
tmux send-keys -t "$CAMERA" "# 映像を見るだけ (録画しない)。real を record:=true で動かすときは、先に Ctrl+C で止める" Enter
tmux send-keys -t "$CAMERA" \
    "ros2 run mocube_vision camera --ros-args -p record:=false -p measure:=true"

tmux select-window -t "$SESSION:claude"
if [ -n "${TMUX:-}" ]; then
    exec tmux switch-client -t "$SESSION"
fi
exec tmux attach -t "$SESSION"
