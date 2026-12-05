#!/usr/bin/env bash
# Calibra a bitola efetiva da odometria de rodas (D36) no Gazebo headless: sobe o simulador como o
# `run_gazebo_mission.sh`, põe o carro por `set_pose` num trecho livre, executa a manobra de
# `tools/calibrate_odom_track.py` por `/cmd_vel` (sem a missão), mede juntas e pose real e imprime a linha
# `CALIB b_left=... b_right=... b_eff=... straight_drift_rad_per_m=... turns=8`. O CSV das curvas e os traços
# ficam em `.colcon/log/`. Encerra tudo no fim (mesmo `trap` e `pgrep` do roteiro da missão).
# Uso: tools/calibrate_odom_track.sh   (CALIB_START="x y yaw_rad" muda a pose inicial; CALIB_STEER=rad muda o esterço das curvas)
# Depois de 2 execuções: python3 tools/calibrate_odom_track.py gate <calib_*.log das 2>
set -euo pipefail

SHUTDOWN_GRACE_S=15
SETTLE_AFTER_SET_POSE_S=4
# Fora dos quarteirões: o chão do Gazebo é um único plano (o asfalto e os quarteirões de 2 cm só existem no visual
# e em `col_*`), então a leste da arena (x > 6,5) o carro faz a manobra de ~4 m sem encostar em nada.
CALIB_START="${CALIB_START:-7.5 -2.0 0.0}"
read -r START_X START_Y START_YAW <<< "$CALIB_START"

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
STAMP="$(date +%Y%m%d_%H%M%S)"
LOG_DIR="$ROOT/.colcon/log"
mkdir -p "$LOG_DIR"
WORK="$(mktemp -d)"
GAZEBO_PID=""
POSE_RECORDER_PID=""

set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
source "${TREKKING_OVERLAY:-$ROOT/install/setup.bash}"
set -u

cleanup() {
    if [[ -n "$POSE_RECORDER_PID" ]]; then kill -KILL -- "-$POSE_RECORDER_PID" 2>/dev/null || true; fi
    if [[ -n "$GAZEBO_PID" ]]; then
        kill -INT -- "-$GAZEBO_PID" 2>/dev/null || true
        for _ in $(seq 1 "$SHUTDOWN_GRACE_S"); do
            kill -0 -- "-$GAZEBO_PID" 2>/dev/null || break
            sleep 1
        done
        kill -KILL -- "-$GAZEBO_PID" 2>/dev/null || true
    fi
    rm -rf "$WORK"
    local leftovers
    leftovers="$(pgrep -af '^(gz sim|ros2 |/usr/bin/python3 /opt/ros/jazzy/bin/ros2|.*parameter_bridge|.*robot_state_publisher|.*encoder_odom)' || true)"
    echo "DIAG leftover_processes: ${leftovers:-none}"
}
trap cleanup EXIT

SHARE="$(ros2 pkg prefix --share trekking_gazebo)"
WORLD="$SHARE/worlds/trekking_mission.sdf"

GAZEBO_LOG="$LOG_DIR/gazebo_calib_$STAMP.log"
setsid ros2 launch trekking_gazebo spawn_robot.launch.py "headless:=true" "world:=$WORLD" \
    > "$GAZEBO_LOG" 2>&1 &
GAZEBO_PID=$!

wait_for_topic() {
    for _ in $(seq 1 120); do
        ros2 topic list --no-daemon 2>/dev/null | grep -qx "$1" && return 0
        sleep 1
    done
    echo "tópico $1 não apareceu em 120 s" >&2
    return 1
}
wait_for_topic /odom
wait_for_topic /joint_states
wait_for_topic /clock

POSE_TRACE="$LOG_DIR/calib_pose_$STAMP.csv"
setsid bash -c 'gz topic -e -t /world/trekking_mission/pose/info 2>/dev/null \
    | python3 -u tools/gz_pose_trace.py Margarete > "$1"' _ "$POSE_TRACE" &
POSE_RECORDER_PID=$!
sleep 3

QZ="$(python3 -c "import math,sys; print(math.sin(float(sys.argv[1]) / 2))" "$START_YAW")"
QW="$(python3 -c "import math,sys; print(math.cos(float(sys.argv[1]) / 2))" "$START_YAW")"
gz service -s /world/trekking_mission/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 3000 \
    --req "name: \"Margarete\", position: {x: $START_X, y: $START_Y, z: 0.06}, orientation: {x: 0, y: 0, z: $QZ, w: $QW}"
echo "DIAG calib_start x=$START_X y=$START_Y yaw_rad=$START_YAW"
sleep "$SETTLE_AFTER_SET_POSE_S"

JOINTS="$LOG_DIR/calib_joints_$STAMP.csv"
SEGMENTS="$LOG_DIR/calib_segments_$STAMP.csv"
RUN_LOG="$LOG_DIR/calib_$STAMP.log"
timeout 600 python3 tools/calibrate_odom_track.py run \
    --joints "$JOINTS" --segments "$SEGMENTS" ${CALIB_STEER:+--steer-rad "$CALIB_STEER"} | tee "$RUN_LOG"
sleep 2
python3 tools/calibrate_odom_track.py analyze \
    --joints "$JOINTS" --segments "$SEGMENTS" --pose "$POSE_TRACE" --csv "$LOG_DIR/calib_turns_$STAMP.csv" \
    | tee -a "$RUN_LOG"
echo "DIAG calib_log=$RUN_LOG"
