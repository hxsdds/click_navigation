# Pin the selected map after loading this checkout's standalone ROS environment.
export PYTHONDONTWRITEBYTECODE=1
if [[ ! -f "$project_dir/install/local_setup.bash" ]]; then
    echo 'Build this checkout first: bash scripts/build.sh' >&2
    return 2
fi
source "$project_dir/scripts/env.sh"
deps_dir="$PX4_DEPS_DIR"

prepare_navigation_world() {
    map_pin="$project_dir/$run_dir/map_manifest.json"
    local -a args=(--pin "$map_pin")
    if [[ -n "${CLICK_NAV_MAP_MANIFEST:-}" ]]; then args+=(--manifest "$CLICK_NAV_MAP_MANIFEST"); fi
    if [[ -n "${CLICK_NAV_KNOWN_GRID:-}" ]]; then args+=(--known-grid "$CLICK_NAV_KNOWN_GRID"); fi
    python3 "$project_dir/scripts/navigation_map_runtime.py" "${args[@]}" > "$project_dir/$run_dir/map_runtime.txt"
    local -a map_values
    mapfile -t map_values < "$project_dir/$run_dir/map_runtime.txt"
    world_name="${map_values[1]}"
    dog_x="${map_values[3]}"
    dog_y="${map_values[4]}"
    dog_yaw="${map_values[5]}"
    fleet_x=("${map_values[6]}" "${map_values[8]}" "${map_values[10]}")
    fleet_y=("${map_values[7]}" "${map_values[9]}" "${map_values[11]}")
    runtime_world="$project_dir/$run_dir/$world_name.world"
    local -a world_args=()
    if [[ "${map_values[13]}" == calm ]]; then world_args+=(--calm-wind); fi
    if [[ -n "${map_values[14]:-}" ]]; then world_args+=(--material-source "${map_values[14]}"); fi
    python3 "$project_dir/scripts/prepare_click_world.py" "${map_values[0]}" "$runtime_world" "${world_args[@]}"
    echo "Map: ${map_values[12]} (${map_values[2]}); world: $world_name"
}

spawn_standalone_click_px4() {
    local sdf="$project_dir/$run_dir/x500_0.sdf"
    python3 "$project_dir/scripts/prepare_px4_truth_model.py" "$deps_dir/px4_runtime_v1.17.0/models/x500/model.sdf" --output "$sdf"
    local reply
    reply="$(gz service -s "/world/$world_name/create" --reqtype gz.msgs.EntityFactory \
        --reptype gz.msgs.Boolean --timeout 10000 \
        --req "sdf_filename: \"$sdf\", name: \"x500_0\", allow_renaming: false, pose: {position: {x: ${fleet_x[0]}, y: ${fleet_y[0]}, z: 0.2}, orientation: {w: 1}}")"
    [[ "$reply" == *"data: true"* ]] || { echo "Failed to spawn x500_0: $reply" >&2; return 1; }
}
