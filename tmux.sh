#!/usr/bin/env bash
# mocube_ws 用の tmux セッションを開く。既にあればそれに attach する。
#
#   ./tmux.sh                 # ポートは /dev/ttyACM0
#   ./tmux.sh /dev/ttyACM1    # 書き込み・シリアルモニタのポートを指定
#
# window:
#   claude : Claude Code
#   ros    : 左上 = device_manager / 左下 = servo_teleop / 右上 = /modules の echo / 右下 = PlotJuggler (ライブの topic か rosbag の .mcap をグラフにする)
#   sim    : 実機なしのシミュレータ (ROS_DOMAIN_ID=77 で実機と分ける)
#            左 = module_sim・state_estimator・move_server・RViz の launch / 右上 = plan_executor /
#            右下 = 本当の位置 (/sim/true_states) の echo。計画は $PLAN (既定は l_wall_to_floor)。
#            launch を起動して RViz が開いてから、右上で計画を実行する。やり直すときは launch から起動し直す
#   real   : 実機で RViz を見る (demo.launch.py の実機版)
#            左上 = state_estimator・move_server・estimate_viz・RViz の launch (rosbag に記録, device_manager:=false) /
#            左下 = device_manager (Ctrl+C で止めるとログのタイトルを聞かれる) /
#            右上 = plan_executor / 右中 = 推定 (/module_states) の echo / 右下 = 最新の rosbag を RViz で再生。
#            ros window の device_manager とは同時に起動しない (同じ UDP ポートを使う)。
#            再生は launch を止めてから。rosbag は ~/.ros/mocube/bags/<日時>/
#   pio    : 左上 = 書き込み / 左下 = シリアルモニタ / 右 = ポート確認 (WSL なら usbipd のメモ)
#            書き込み中はポートを掴めないので、モニタは Ctrl+C で止めてから書き込む
#   memo   : 落書き用
#
# 実行してほしいコマンドは「入力済み・未実行」にしてあるので、Enter で実行する。

set -eu

SESSION=mocube
PORT=${1:-/dev/ttyACM0}
WS=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
FW=$WS/firmware/mocube_main
# sim window で使う計画と ROS_DOMAIN_ID
SIM_PLAN=$WS/src/mocube_planner/results/l_wall_to_floor_commands.json
SIM_DOMAIN=77

if tmux has-session -t "$SESSION" 2>/dev/null; then
    if [ -n "${TMUX:-}" ]; then
        exec tmux switch-client -t "$SESSION"
    fi
    exec tmux attach -t "$SESSION"
fi

# ---- claude ----
tmux new-session -d -s "$SESSION" -n claude -c "$WS"
tmux send-keys -t "$SESSION:claude" "claude" Enter

# ---- ros ----
# ペインはユーザーの pane-base-index に依存しないよう ID で扱う
ROS_MAIN=$(tmux new-window -t "$SESSION" -n ros -c "$WS" -P -F '#{pane_id}')
ROS_ECHO=$(tmux split-window -t "$ROS_MAIN" -h -c "$WS" -P -F '#{pane_id}')
ROS_PLOT=$(tmux split-window -t "$ROS_ECHO" -v -c "$WS" -P -F '#{pane_id}')
ROS_TELEOP=$(tmux split-window -t "$ROS_MAIN" -v -c "$WS" -P -F '#{pane_id}')
for pane in "$ROS_MAIN" "$ROS_TELEOP" "$ROS_ECHO" "$ROS_PLOT"; do
    tmux send-keys -t "$pane" "source install/setup.bash && clear" Enter
done
tmux send-keys -t "$ROS_MAIN" "ros2 run mocube_bridge device_manager"
tmux send-keys -t "$ROS_TELEOP" "ros2 run mocube_bridge servo_teleop"
tmux send-keys -t "$ROS_ECHO" "ros2 topic echo /modules"
tmux send-keys -t "$ROS_PLOT" "ros2 run plotjuggler plotjuggler"

# ---- sim ----
SIM_MAIN=$(tmux new-window -t "$SESSION" -n sim -c "$WS" -P -F '#{pane_id}')
SIM_PLAN_PANE=$(tmux split-window -t "$SIM_MAIN" -h -c "$WS" -P -F '#{pane_id}')
SIM_ECHO=$(tmux split-window -t "$SIM_PLAN_PANE" -v -c "$WS" -P -F '#{pane_id}')
for pane in "$SIM_MAIN" "$SIM_PLAN_PANE" "$SIM_ECHO"; do
    tmux send-keys -t "$pane" \
        "source install/setup.bash && export ROS_DOMAIN_ID=$SIM_DOMAIN PLAN=$SIM_PLAN && clear" Enter
done
tmux send-keys -t "$SIM_MAIN" \
    'ros2 launch mocube_sim demo.launch.py plan_file:=$PLAN ir_range:=0.02 run_plan:=false'
tmux send-keys -t "$SIM_PLAN_PANE" \
    'ros2 run mocube_planner plan_executor --ros-args -p plan_file:=$PLAN'
tmux send-keys -t "$SIM_ECHO" 'ros2 topic echo /sim/true_states'

# ---- real ----
REAL_MAIN=$(tmux new-window -t "$SESSION" -n real -c "$WS" -P -F '#{pane_id}')
REAL_PLAN_PANE=$(tmux split-window -t "$REAL_MAIN" -h -c "$WS" -P -F '#{pane_id}')
REAL_ECHO=$(tmux split-window -t "$REAL_PLAN_PANE" -v -c "$WS" -P -F '#{pane_id}')
REAL_REPLAY=$(tmux split-window -t "$REAL_ECHO" -v -c "$WS" -P -F '#{pane_id}')
REAL_DM=$(tmux split-window -t "$REAL_MAIN" -v -c "$WS" -P -F '#{pane_id}')
for pane in "$REAL_MAIN" "$REAL_DM" "$REAL_PLAN_PANE" "$REAL_ECHO" "$REAL_REPLAY"; do
    tmux send-keys -t "$pane" "source install/setup.bash && export PLAN=$SIM_PLAN && clear" Enter
done
tmux send-keys -t "$REAL_MAIN" 'ros2 launch mocube_sim real.launch.py record:=true device_manager:=false'
tmux send-keys -t "$REAL_DM" 'ros2 run mocube_bridge device_manager'
tmux send-keys -t "$REAL_PLAN_PANE" \
    'ros2 run mocube_planner plan_executor --ros-args -p plan_file:=$PLAN'
tmux send-keys -t "$REAL_ECHO" 'ros2 topic echo /module_states'
tmux send-keys -t "$REAL_REPLAY" \
    'ros2 launch mocube_sim replay.launch.py bag:=$(ls -d ~/.ros/mocube/bags/*/ | tail -1)'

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

tmux select-window -t "$SESSION:claude"
if [ -n "${TMUX:-}" ]; then
    exec tmux switch-client -t "$SESSION"
fi
exec tmux attach -t "$SESSION"
