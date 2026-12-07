#!/usr/bin/env bash
# Run the ROS 2 planar simulation entirely from this checkout.
set -eo pipefail
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID="${SIM_ROS_DOMAIN_ID:-212}" ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
sim=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
map="$sim/../../maps/work_area/synthetic_corridor.yaml"
if [[ -n "${SIM_OUTPUT_PARENT:-}" ]]; then
    mkdir -p -- "$SIM_OUTPUT_PARENT"
fi
logs=$(mktemp -d "${SIM_OUTPUT_PARENT:-${TMPDIR:-/tmp}}/go2w-outdoor-sim.XXXXXX")
echo "Evidence: $logs"
pids=()
trap 'if (("${#pids[@]}")); then kill "${pids[@]}" 2>/dev/null || true; wait "${pids[@]}" 2>/dev/null || true; fi' EXIT
start() {
    local name="$1"
    shift
    "$@" >"$logs/$name.log" 2>&1 &
    pids+=("$!")
}
start base python3 -B "$sim/sim_base.py" --ros-args -p x:=156.5 -p y:=100.0 -p yaw:=0.0
start map ros2 run nav2_map_server map_server --ros-args -p "yaml_filename:=$map"
start planner ros2 run nav2_planner planner_server --ros-args --params-file "$sim/nav2_sim.yaml"
start controller ros2 run nav2_controller controller_server --ros-args --params-file "$sim/nav2_sim.yaml"
for node in map_server planner_server controller_server; do
    for transition in configure activate; do
        timeout 30 ros2 lifecycle set "/$node" "$transition" | tee -a "$logs/lifecycle.log"
        tail -1 "$logs/lifecycle.log" | grep -q 'Transitioning successful'
    done
done
if [[ "${SIM_RVIZ:-0}" == 1 ]]; then
    start view env GO2W_SIM_MAP="$map" python3 -B "$sim/sim_view.py"
    start rviz rviz2 -d "$sim/sim.rviz"
fi
timeout 370 python3 -B "$sim/sim_drive.py" "${1:-164.2}" "${2:-170.0}" "$logs/traj.json"
