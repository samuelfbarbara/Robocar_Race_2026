#!/usr/bin/env bash
# Roda a missão completa no Gazebo sem interface gráfica: valida os SDFs, sobe o simulador,
# executa `python -m trekking_tools --mode gazebo`, imprime diagnósticos (prefixo DIAG), encerra tudo e sai com o
# código da CLI, ou com 5 se a missão terminou mas a pose real do Gazebo violou um limite da verdade de campo
# (robocar.gazebo_truth). A missão lê o `/wheel_odom` do nó de encoders (tools/encoder_odom_node.py), que o roteiro
# sobe e encerra; o `/odom` do plugin só é gravado para diagnóstico.
# Uso: tools/run_gazebo_mission.sh [--signs scripted|detector] [--gui] [--gui-engine ogre|ogre2] [--log-level NIVEL] [--sigint-after S] [--max-duration-s S] [--record-joints ARQ.csv]
set -euo pipefail

SIGNS=scripted
HEADLESS=true
SIGINT_AFTER=""
RECORD_JOINTS=""
GUI_ENGINE=ogre2
LOG_LEVEL=INFO
MAX_DURATION_ARGS=()
SHUTDOWN_GRACE_S=15
POST_RUN_RECORD_S=4
while [[ $# -gt 0 ]]; do
    case "$1" in
        --signs) SIGNS="$2"; shift 2 ;;
        --gui) HEADLESS=false; shift ;;
        --sigint-after) SIGINT_AFTER="$2"; shift 2 ;;
        --gui-engine) GUI_ENGINE="$2"; shift 2 ;;
        --log-level) LOG_LEVEL="$2"; shift 2 ;;
        --record-joints) RECORD_JOINTS="$2"; shift 2 ;;
        --max-duration-s) MAX_DURATION_ARGS=(--max-duration-s "$2"); shift 2 ;;
        *) echo "argumento desconhecido: $1" >&2; exit 64 ;;
    esac
done
[[ "$GUI_ENGINE" == ogre || "$GUI_ENGINE" == ogre2 ]] || { echo "--gui-engine deve ser ogre ou ogre2" >&2; exit 64; }
[[ "$SIGNS" == scripted || "$SIGNS" == detector ]] || { echo "--signs deve ser scripted ou detector" >&2; exit 64; }

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
STAMP="$(date +%Y%m%d_%H%M%S)"
LOG_DIR="$ROOT/.colcon/log"
mkdir -p "$LOG_DIR"
WORK="$(mktemp -d)"
GAZEBO_PID=""
POSE_RECORDER_PID=""
BACKGROUND_PIDS=()

set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
source "${TREKKING_OVERLAY:-$ROOT/install/setup.bash}"
set -u

cleanup() {
    for pid in "${BACKGROUND_PIDS[@]}"; do kill -KILL "$pid" 2>/dev/null || true; done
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

SDF_PATH="$SHARE/models" gz sdf -k "$WORLD"
xacro src/robot_description/urdf/robot.urdf.xacro > "$WORK/robot.urdf"
gz sdf -k "$WORK/robot.urdf"

SCENARIO="$WORK/scenario.json"
python3 - "$(ros2 pkg prefix --share trekking_config)/config/scenarios/gazebo_default.json" "$SCENARIO" "$SIGNS" <<'PY'
import json
import sys

source, target, signs = sys.argv[1:]
data = json.load(open(source, encoding="utf-8"))
data["sign_source"] = signs
json.dump(data, open(target, "w", encoding="utf-8"))
PY

GAZEBO_LOG="$LOG_DIR/gazebo_$STAMP.log"
setsid ros2 launch trekking_gazebo spawn_robot.launch.py "headless:=$HEADLESS" "gui_render_engine:=$GUI_ENGINE" "world:=$WORLD" \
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
ENCODER_LOG="$LOG_DIR/encoder_odom_$STAMP.log"
python3 tools/encoder_odom_node.py > "$ENCODER_LOG" 2>&1 &
BACKGROUND_PIDS+=("$!")
wait_for_topic /wheel_odom
# O tópico existir (`ros2 topic list`) não prova que as mensagens chegam: espera uma mensagem de verdade (L-023).
if ! timeout 10 ros2 topic echo --once --no-daemon --no-arr /wheel_odom > /dev/null 2>&1; then
    echo "/wheel_odom existe mas nenhuma mensagem chegou em 10 s" >&2
    exit 1
fi
# Os 3 `ros2 topic echo` são diagnóstico do desligamento seguro e só sobem com --sigint-after: ligados em toda
# execução, eles atrasavam a entrega do /wheel_odom à missão na largada (link_lost em ~metade das subidas; 0 em 6 sem eles).
if [[ -n "$SIGINT_AFTER" ]]; then
    PYTHONUNBUFFERED=1 ros2 topic echo /cmd_vel --csv > "$WORK/cmd_vel.csv" 2>/dev/null &
    BACKGROUND_PIDS+=("$!")
    PYTHONUNBUFFERED=1 ros2 topic echo /odom --csv > "$WORK/odom.csv" 2>/dev/null &
    BACKGROUND_PIDS+=("$!")
    PYTHONUNBUFFERED=1 ros2 topic echo /wheel_odom --csv > "$WORK/wheel_odom.csv" 2>/dev/null &
    BACKGROUND_PIDS+=("$!")
fi
if [[ -n "$RECORD_JOINTS" ]]; then
    # Gravador passivo das juntas traseiras para tools/calibrate_odom_track.py analyze-mission (calibração, rev. 3).
    python3 tools/calibrate_odom_track.py record --joints "$RECORD_JOINTS" \
        > "$LOG_DIR/record_joints_$STAMP.log" 2>&1 &
    BACKGROUND_PIDS+=("$!")
fi
POSE_TRACE="$LOG_DIR/pose_trace_$STAMP.csv"
setsid bash -c 'gz topic -e -t /world/trekking_mission/pose/info 2>/dev/null \
    | python3 -u tools/gz_pose_trace.py Margarete > "$1"' _ "$POSE_TRACE" &
POSE_RECORDER_PID=$!

MISSION_LOG="$LOG_DIR/mission_$STAMP.log"
timeout 900 python3 -m trekking_tools --mode gazebo \
    --scenario "$SCENARIO" --log-level "$LOG_LEVEL" "${MAX_DURATION_ARGS[@]}" > "$WORK/stdout.txt" 2> "$MISSION_LOG" &
CLI_PID=$!
if [[ -n "$SIGINT_AFTER" ]]; then
    ( sleep "$SIGINT_AFTER"; kill -INT "$CLI_PID" 2>/dev/null || true ) &
    BACKGROUND_PIDS+=("$!")
fi
CLI_EXIT=0
wait "$CLI_PID" || CLI_EXIT=$?
sleep "$POST_RUN_RECORD_S"

cat "$WORK/stdout.txt"
grep -E "event=(transition|sign_confirmed|corner_passed|failsafe)" "$MISSION_LOG" | sed 's/^/DIAG /' || true

grep -E "event=" "$MISSION_LOG" | awk '
    function seconds(clock) { split(clock, p, /[:,]/); return p[1] * 3600 + p[2] * 60 + p[3] + p[4] / 1000 }
    {
        match($0, /t_s=[0-9.]+/); sim = substr($0, RSTART + 4, RLENGTH - 4) + 0; real = seconds($2)
        if (NR == 1) {sim0 = sim; real0 = real}
        sim1 = sim; real1 = real
    }
    END {if (real1 > real0) printf "DIAG sim_s=%.2f real_s=%.2f real_time_factor=%.3f\n", sim1 - sim0, real1 - real0, (sim1 - sim0) / (real1 - real0)}'
POSE="$(timeout 10 gz topic -e -t /world/trekking_mission/pose/info -n 1 || true)"
echo "$POSE" | awk '/name: "Margarete"/ {f = 1} f && /x:|y:/ {printf "DIAG gazebo_pose %s%s\n", $1, $2} f && /orientation/ {exit}'
if [[ -n "$SIGINT_AFTER" ]]; then
    echo "DIAG last_cmd_vel: $(tail -n 1 "$WORK/cmd_vel.csv")"
    echo "DIAG odom_last_twist_linear_x: $(tail -n 1 "$WORK/odom.csv" | awk -F, '{print $48}')"
    echo "DIAG wheel_odom_last_twist_linear_x: $(tail -n 1 "$WORK/wheel_odom.csv" | awk -F, '{print $48}')"
fi
ABORT_T="$(grep -E "event=failsafe" "$MISSION_LOG" | head -n 1 | sed -n 's/.*t_s=\([0-9.]*\).*/\1/p' || true)"
if [[ -n "$ABORT_T" && -n "$SIGINT_AFTER" ]]; then
    for TOPIC in odom wheel_odom; do
        awk -F, -v t0="$ABORT_T" -v topic="$TOPIC" '
            {t = $1 + $2 / 1e9; v = $48; if (v < 0) v = -v}
            t >= t0 && !first {first = 1; printf "DIAG %s_abort_sim_t=%.3f speed_at_abort=%.4f\n", topic, t0, v}
            t >= t0 + 1.0 && !after {after = 1; printf "DIAG %s_speed_1s_after_abort=%.4f\n", topic, v}
            t >= t0 + 1.0 {seen = 1; if (v > max) max = v}
            END {if (seen) printf "DIAG %s_max_speed_after_1s=%.4f\n", topic, max; else printf "DIAG %s_max_speed_after_1s=no samples\n", topic}' "$WORK/$TOPIC.csv"
    done
    awk -F, -v t0="$ABORT_T" '
        NR > 1 && $1 > pt {v = sqrt(($2 - px) ^ 2 + ($3 - py) ^ 2) / ($1 - pt)}
        $1 >= t0 + 1.0 {seen = 1; if (v > max) max = v}
        {pt = $1; px = $2; py = $3}
        END {if (seen) printf "DIAG gazebo_max_speed_after_1s=%.4f\n", max; else print "DIAG gazebo_max_speed_after_1s=no samples"}' "$POSE_TRACE"
fi

TRUTH_EXIT=0
if [[ "$CLI_EXIT" -eq 0 ]]; then
    python3 -m trekking_tools.gazebo_truth \
        --trace "$POSE_TRACE" --log "$MISSION_LOG" --world "$WORLD" --scenario "$SCENARIO" || TRUTH_EXIT=$?
else
    echo "DIAG ground_truth skipped: a missão terminou com código $CLI_EXIT"
fi
exit "$((CLI_EXIT != 0 ? CLI_EXIT : TRUTH_EXIT))"
