#!/usr/bin/env bash
# Start one shared Gazebo world, with fleet corridor reservations when enabled.
set -eo pipefail
project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
deps_dir="${PX4_DEPS_DIR:-$project_dir/_deps}"
runtime="$deps_dir/px4_runtime_v1.17.0"
mode="${1:-both}"
gateway_args=(--port "${CLICK_NAV_PORT:-8765}")
fleet_x=(-4 -7 -1)
fleet_y=-4
dynamic_source=off
external_sensors=false
coordination_args=()
case "$mode" in
    both) ;;
    fleet)
        gateway_args+=(--fleet)
        dynamic_source="${CLICK_NAV_DYNAMIC_SOURCE:-sensor}"
        fleet_mode="${CLICK_NAV_FLEET_MODE:-concurrent}"
        case "$fleet_mode" in
            concurrent|serial) ;;
            *) echo 'CLICK_NAV_FLEET_MODE must be concurrent or serial.' >&2; exit 2 ;;
        esac
        case "$dynamic_source" in
            sensor) external_sensors=true ;;
            truth|off) ;;
            *) echo 'CLICK_NAV_DYNAMIC_SOURCE must be sensor, truth or off.' >&2; exit 2 ;;
        esac ;;
    *) echo 'Usage: bash scripts/start_click_navigation_both.sh [both|fleet]' >&2; exit 2 ;;
esac
if [[ "$external_sensors" == true ]]; then
    export LP_NUM_THREADS="${LP_NUM_THREADS:-4}"
fi
if pgrep -x px4 >/dev/null || pgrep -f '^gz sim ' >/dev/null; then
    echo 'A simulator is already running; stop it before starting the shared demo.' >&2; exit 2
fi
set +u
if [[ ! -f "$project_dir/install/local_setup.bash" ]]; then
    echo 'Build this checkout first: bash scripts/build.sh' >&2
    exit 2
fi
source "$project_dir/scripts/env.sh"
python3 "$project_dir/scripts/doctor.py"
source "$project_dir/scripts/configure_gazebo_gpu.sh"
configure_gazebo_gpu
export GZ_SIM_SERVER_CONFIG_PATH="$project_dir/config/gz_server.config"
export GZ_SIM_RESOURCE_PATH="${GZ_SIM_RESOURCE_PATH:-}:$runtime/models"
export GZ_SIM_SYSTEM_PLUGIN_PATH="${GZ_SIM_SYSTEM_PLUGIN_PATH:-}:$runtime/plugins"
cd "$project_dir"
python3 scripts/click_navigation_gateway.py --check-ports "${gateway_args[@]}"
if [[ "$mode" == fleet ]]; then
    python3 - "$project_dir" "${CLICK_NAV_KNOWN_GRID:-}" "$fleet_y" "${fleet_x[@]}" <<'PY'
import sys
from pathlib import Path

sys.path[:0] = ["src/uav_dog_nav2/scripts", "scripts"]
from click_nav_core import GridMap, resolve_navigation_grid

grid_file, _ = resolve_navigation_grid(Path(sys.argv[1]), sys.argv[2] or None)
grid = GridMap(grid_file, "drone")
y = float(sys.argv[3])
for index, x in enumerate(map(float, sys.argv[4:]), start=1):
    try:
        grid.check_takeoff((x, y))
        grid.check([x, y, 2.7], "takeoff top")
    except ValueError as exc:
        raise SystemExit(f"uav{index} takeoff site ({x:g},{y:g}): {exc}")
PY
    mkdir -p test_artifacts/click_navigation
    run_dir="$(mktemp -d "test_artifacts/click_navigation/fleet_$(date +%Y%m%d_%H%M%S)_XXXXXX")"
    if [[ "$fleet_mode" == concurrent ]]; then
        reservation_dir="$(mktemp -d /tmp/uav_dog_reservations.XXXXXX)"
        coordination_args=(--reservations "$reservation_dir/ledger.json")
    fi
else
    python3 scripts/prepare_px4_truth_model.py "$runtime/models/x500/model.sdf"
    run_dir="test_artifacts/click_navigation/shared_$(date +%Y%m%d_%H%M%S)"
    mkdir -p "$run_dir"
fi
echo "Run logs: $project_dir/$run_dir"
runtime_world="$project_dir/$run_dir/chemical_plant_v4.world"
python3 scripts/prepare_click_world.py worlds/chemical_plant_v4.world "$runtime_world"
pids=();nav_pids=();px4_pids=()
cleanup() {
    trap - EXIT INT TERM
    for pid in "${nav_pids[@]}"; do kill -INT -- "-$pid" 2>/dev/null || true; done
    for attempt in {1..200}; do
        alive=false
        for pid in "${nav_pids[@]}"; do if kill -0 "$pid" 2>/dev/null; then alive=true; fi; done
        if [[ "$alive" == false ]]; then break; fi
        sleep 0.1
    done
    for pid in "${nav_pids[@]}"; do
        if kill -0 "$pid" 2>/dev/null; then
            echo "Navigation $pid did not exit after 20 s; terminating this SITL test process." >&2
            kill -KILL -- "-$pid" 2>/dev/null || true
        fi
    done
    for pid in "${nav_pids[@]}"; do wait "$pid" 2>/dev/null || true; done
    if [[ "$mode" == both ]]; then
        while read -r px4_pid; do kill -INT "$px4_pid" 2>/dev/null || true; done < <(pgrep -f "^$runtime/bin/px4 -d" || true)
    else
        for pid in "${px4_pids[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
        for pid in "${px4_pids[@]}"; do wait "$pid" 2>/dev/null || true; done
    fi
    for pid in "${pids[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
    for pid in "${pids[@]}"; do wait "$pid" 2>/dev/null || true; done
    # The ROS launch wrapper can exit before its Gazebo child. Restrict the
    # fallback to the unique runtime world generated for this instance.
    while read -r pid command; do
        if [[ "$command" == "gz sim "* && "$command" == *" $runtime_world" ]]; then
            kill -TERM "$pid" 2>/dev/null || true
            for attempt in {1..30}; do
                if ! kill -0 "$pid" 2>/dev/null; then break; fi
                sleep .1
            done
            # Check the identity again before terminating an unresponsive
            # process so a reused PID cannot affect an unrelated process.
            command="$(ps -p "$pid" -o args=)"
            if [[ "$command" == "gz sim "* && "$command" == *" $runtime_world" ]]; then
                kill -KILL "$pid" 2>/dev/null || true
            fi
        fi
    done < <(ps -eo pid=,args=)
}
trap cleanup EXIT INT TERM
setsid ros2 launch uav_dog_sim chemical_plant.launch.py world_file:="$runtime_world" server_config:="$project_dir/config/gz_click_shared.config" gui:="${CLICK_NAV_GUI:-true}" rviz:=false keyboard:=false external_sensors:="$external_sensors" camera_sensors:=false > "$run_dir/world.log" 2>&1 &
pids+=("$!")
world_ready=false
for attempt in {1..60}; do
    if gz service -l | grep -q '/world/chemical_plant_v4/scene/info'; then world_ready=true; break; fi
    sleep 1
done
if [[ "$world_ready" != true ]]; then echo 'Gazebo did not start' >&2; exit 2; fi
# The hardware plugin discovers IMUs during initialization. Let Go2 finish
# binding its own interfaces before adding a second model with imu_sensor.
dog_control_ready=false
for attempt in {1..30}; do
    if timeout 3 ros2 control list_controllers --spin-time 0.5 2>/dev/null | grep -E '^unitree_guide_controller[[:space:]].*[[:space:]]active$' >/dev/null; then
        dog_control_ready=true;break
    fi
    sleep 1
done
if [[ "$dog_control_ready" != true ]]; then echo 'Go2 controller did not become active' >&2; exit 2; fi
start_navigation() {
    local robot="$1" platform="$2" port="$3"
    shift 3
    local extra=("$@")
    if [[ "$platform" == dog ]]; then
        extra+=(--dog-speed "${CLICK_NAV_DOG_SPEED:-0.30}" --dog-yaw-speed "${CLICK_NAV_DOG_YAW_SPEED:-0.10}")
    fi
    if [[ "${CLICK_NAV_GUI:-true}" == true ]]; then extra+=(--auto-follow); fi
    if [[ "$platform" == drone ]]; then extra+=(--require-ground-truth); fi
    if [[ "$mode" == fleet ]]; then
        extra+=(--fleet-state --dynamic-source "$dynamic_source" --log-dir "$project_dir/$run_dir/tasks/$robot" "${coordination_args[@]}")
    fi
    if [[ -n "${CLICK_NAV_KNOWN_GRID:-}" ]]; then extra+=(--known-grid "$CLICK_NAV_KNOWN_GRID"); fi
    # Vector operations for each robot are small. Avoid having four BLAS
    # worker pools compete with the Gazebo and PX4 control loops.
    setsid env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -u src/uav_dog_nav2/scripts/click_navigation.py --root "$project_dir" --platform "$platform" --shared-world --port "$port" "${extra[@]}" --ros-args -p use_sim_time:=true > "$run_dir/$robot.log" 2>&1 &
    nav_pids+=("$!")
}

bridge_topics=()
if [[ "$dynamic_source" == truth ]]; then
    bridge_topics+=('/stage3/obstacle/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry')
fi
if [[ "$mode" == fleet ]]; then
    agent="$deps_dir/agent_system_build/MicroXRCEAgent"
    setsid env LD_LIBRARY_PATH="${agent%/*}${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
        "$agent" udp4 -p 8888 > "$run_dir/xrce.log" 2>&1 &
    pids+=("$!")
    fleet_rootfs="$(mktemp -d /tmp/uav_dog_fleet_rootfs.XXXXXX)"
    dog_peers=()
    for index in "${!fleet_x[@]}"; do
        system_id=$((index + 1))
        robot="uav$system_id"
        model="x500_$index"
        topic="/$robot/ground_truth/odometry"
        sdf="$project_dir/$run_dir/$model.sdf"
        lidar_args=()
        if [[ "$dynamic_source" == sensor ]]; then
            lidar_args+=(--lidar-topic "/$robot/avoidance_lidar")
            bridge_topics+=("/$robot/avoidance_lidar/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked")
        fi
        python3 scripts/prepare_px4_truth_model.py "$runtime/models/x500/model.sdf" \
            --output "$sdf" --model-name "$model" --odom-topic "$topic" "${lidar_args[@]}"
        reply="$(gz service -s /world/chemical_plant_v4/create --reqtype gz.msgs.EntityFactory \
            --reptype gz.msgs.Boolean --timeout 10000 \
            --req "sdf_filename: \"$sdf\", name: \"$model\", allow_renaming: false, pose: {position: {x: ${fleet_x[index]}, y: $fleet_y, z: 0.2}, orientation: {w: 1}}")"
        if [[ "$reply" != *"data: true"* ]]; then echo "Failed to spawn $model: $reply" >&2; exit 2; fi
        rootfs="$fleet_rootfs/$robot"
        mkdir -p "$rootfs"
        cp -a "$runtime/rootfs/etc" "$rootfs/"
        setsid env PX4_PARAM_CBRK_SUPPLY_CHK=894281 PX4_GZ_STANDALONE=1 PX4_SYS_AUTOSTART=4001 \
            PX4_SIM_MODEL=gz_x500 PX4_GZ_WORLD=chemical_plant_v4 PX4_GZ_MODEL_NAME="$model" \
            PX4_UXRCE_DDS_PORT=8888 PX4_UXRCE_DDS_NS="$robot" \
            bash -c 'cd "$1"; shift; exec "$@"' bash "$rootfs" "$runtime/bin/px4" -d -i "$index" \
            > "$run_dir/$robot.px4.log" 2>&1 &
        px4_pids+=("$!")
        setsid python3 scripts/sitl_gcs_heartbeat.py --port "$((18570 + index))" --duration 86400 \
            > "$run_dir/$robot.gcs.log" 2>&1 &
        pids+=("$!")
        dog_peers+=(--peer "$robot=$topic")
        bridge_topics+=("$topic@nav_msgs/msg/Odometry[gz.msgs.Odometry")
    done
    start_navigation dog dog 8766 "${dog_peers[@]}"
    for index in "${!fleet_x[@]}"; do
        system_id=$((index + 1))
        robot="uav$system_id"
        peers=(--peer dog=/odom)
        for other in uav1 uav2 uav3; do
            if [[ "$other" != "$robot" ]]; then peers+=(--peer "$other=/$other/ground_truth/odometry"); fi
        done
        start_navigation "$robot" drone "$((8767 + index))" --robot-id "$robot" \
            --px4-namespace "$robot" --px4-system-id "$system_id" --model-name "x500_$index" \
            --origin-x "${fleet_x[index]}" --origin-y "$fleet_y" "${peers[@]}"
    done
else
    setsid python3 scripts/sitl_gcs_heartbeat.py --duration 86400 > "$run_dir/gcs.log" 2>&1 &
    pids+=("$!")
    setsid env PX4_PARAM_CBRK_SUPPLY_CHK=894281 PX4_GZ_MODEL_POSE='-4,-4,0.2,0,0,0' bash scripts/run_px4_in_plant.sh > "$run_dir/px4.log" 2>&1 &
    pids+=("$!")
    bridge_topics+=('/px4/ground_truth/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry')
    start_navigation dog dog 8766
    start_navigation drone drone 8767 --origin-y -4
fi
setsid ros2 run ros_gz_bridge parameter_bridge "${bridge_topics[@]}" > "$run_dir/bridge.log" 2>&1 &
pids+=("$!")
setsid python3 -u scripts/click_navigation_gateway.py "${gateway_args[@]}" > "$run_dir/gateway.log" 2>&1 &
pids+=("$!")
echo "Open http://localhost:${CLICK_NAV_PORT:-8765} — mode=$mode"
# Fail visibly if any essential process exits, rather than leaving a dead UI.
wait -n "${nav_pids[@]}" "${pids[@]}" "${px4_pids[@]}"
