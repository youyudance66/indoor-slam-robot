#!/usr/bin/env bash
# Plan uses a supplied live ROS graph. Simulation must use a private network.
set -eo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
mode=${1:-}
case "$mode" in plan|live|live-slam|sim|test|test-drive) ;; *) echo 'Usage: bash run.sh {plan|live|live-slam|sim|test} MAP.yaml [--no-rviz]' >&2; exit 2;; esac
if [[ "$mode" == live-slam ]]; then
    map=-
else
    map=$(realpath -e "${2:?MAP.yaml required}")
fi
if [[ "$mode" == live || "$mode" == live-slam ]]; then
    exchange=$(realpath -e "${4:?ROS session directory required}")
fi
if [[ "$mode" == sim || "$mode" == test || "$mode" == test-drive ]]; then
    if [[ $(ip -o link show | wc -l) != 1 ]] || ! ip -o link show | grep -q ' lo:'; then
        echo 'Use unshare -Urn and bring lo up first.' >&2; exit 2
    fi
    unset ROS_DISCOVERY_SERVER FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE CYCLONEDDS_URI
    export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=97 ROS_LOCALHOST_ONLY=1
fi
source /opt/ros/humble/setup.bash
if [[ "$mode" == live || "$mode" == live-slam ]]; then
    out="$exchange/nav2"
    mkdir -p "$out"
else
    out=$(mktemp -d /tmp/ros-click-nav.XXXXXX)
fi
export ROS_LOG_DIR="$out/ros"
if [[ "$mode" == test-drive ]]; then
    exchange="$out"
    if [[ ${4:-} == --web-sim ]]; then
        exchange=$(realpath -e "${5:?Simulation directory required}")
    fi
fi
ticket_args=()
ticket_dir=${exchange:-}
if [[ -n ${exchange:-} && -n ${NAV_TICKET_DIR:-} ]]; then
    ticket_dir=$(realpath -e "$NAV_TICKET_DIR")
    ticket_args=(--ticket-dir "$ticket_dir")
fi
echo "Nav2 logs: $out"
python3 -B "$here/make_params.py" "$out/params.yaml" "$map" "$mode"
pids=()
recorder_pid=
archive_collisions=()
cleanup() {
    if [[ -n "$recorder_pid" ]]; then kill -INT "$recorder_pid" 2>/dev/null || true; fi
    if ((${#pids[@]})); then kill "${pids[@]}" 2>/dev/null || true; wait "${pids[@]}" 2>/dev/null || true; fi
    if [[ -n "$recorder_pid" ]]; then wait "$recorder_pid" 2>/dev/null || true; fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
trial_odom=()
trial_bag=()
if [[ "$mode" == live-slam && ${NAV_IMU_TRIAL:-0} == 1 ]]; then
    trial_odom=(-r /odom:=/imu_trial/odom)
    trial_bag=(/imu_trial/odom)
fi
boot() {
    local package="$1" node="$2"; shift 2
    /opt/ros/humble/lib/"$package"/"$node" --ros-args -r __ns:=/demo_nav --params-file "$out/params.yaml" "${trial_odom[@]}" "$@" > "$out/$node.log" 2>&1 &
    pids+=("$!")
}
if [[ "$mode" == live-slam ]]; then
    for flag in "${@:5}"; do
        if [[ "$flag" == --record-localization ]]; then
            # This optional reader has no control topics and does not supervise Nav2.
            ros2 bag record -o "$exchange/drift_bag" --qos-profile-overrides-path "$here/drift_record_qos.yaml" \
                /scan /odom /imu/data_raw /diagnostics /robot_probe/heartbeat /tf /tf_static /demo_nav/slam_raw_map "${trial_bag[@]}" > "$out/drift_record.log" 2>&1 &
            recorder_pid=$!
            archive_collisions=(--archive-collisions)
            echo 'Localization replay recording requested: drift_bag (see nav2/drift_record.log)'
            break
        fi
    done
    /opt/ros/humble/lib/slam_toolbox/async_slam_toolbox_node --ros-args \
        --params-file "$here/../../config/slam_hand_push.yaml" \
        -r /map:=/demo_nav/slam_raw_map -r /map_updates:=/demo_nav/slam_raw_map_updates \
        -p map_update_interval:=1.0 -p minimum_travel_distance:=0.06 \
        -p minimum_travel_heading:=0.12 -p occupancy_threshold:=0.20 > "$out/slam.log" 2>&1 &
    pids+=("$!")
    python3 -Bu "$here/live_map_overlay.py" > "$out/live_map_overlay.log" 2>&1 &
    pids+=("$!")
else
    boot nav2_map_server map_server
fi
avoid_profile=0
case "$mode" in
    live|live-slam|test-drive)
        if [[ ${NAV_AUTO_AVOID:-0} == 1 && ${5:-} != --observe-only ]]; then avoid_profile=1; fi ;;
esac
if [[ "$avoid_profile" == 1 ]]; then
    # Recovery probes use the same planner, but only navigation routes reach the UI.
    boot nav2_planner planner_server -r plan:=planner_candidate
else
    boot nav2_planner planner_server
fi
if [[ "$mode" == plan || "$mode" == live ]]; then
    boot nav2_amcl amcl -r initialpose:=/initialpose
fi
turn_trial=()
if [[ "$mode" == plan ]]; then
    args=()
else
    boot nav2_controller controller_server -r cmd_vel:=chassis_cmd -r /cmd_vel:=/demo_nav/chassis_cmd
    boot nav2_behaviors behavior_server -r cmd_vel:=recovery_unused -r /cmd_vel:=/demo_nav/recovery_unused
    boot nav2_bt_navigator bt_navigator -r goal_pose:=/demo_nav/internal_goal -r /goal_pose:=/demo_nav/internal_goal
    args=(--execute)
    if [[ "$avoid_profile" == 1 ]]; then args+=(--auto-avoid); fi
    if [[ "$mode" == live || "$mode" == live-slam || "$mode" == test-drive ]]; then args+=(--exchange-dir "$exchange" "${ticket_args[@]}"); fi
    if [[ ${5:-} == --observe-only ]]; then args+=(--observe-only); fi
    if [[ -n ${NAV_TICKET_DIR:-} && ( "$mode" == live || "$mode" == live-slam ) && ${5:-} != --observe-only ]] ||
       [[ "$mode" == test-drive && ( ${4:-} == --retry || ${4:-} == --parked-recovery ) ]]; then args+=(--recover-io); fi
    if [[ ${5:-} == --web || ${4:-} == --web-test || ${4:-} == --web-test-auto || ${4:-} == --web-sim ]]; then
        args+=(--web)
        if [[ ${6:-} == --manual || ${4:-} == --web-test ]]; then args+=(--manual); fi
        for flag in "${@:5}"; do
            if [[ "$flag" == --turn-trial ]]; then turn_trial=(--turn-trial); fi
        done
        args+=("${turn_trial[@]}")
        python3 -Bu "$here/web_view.py" "$exchange" "$out/controller_server.log" "${archive_collisions[@]}" > "$out/web_view.log" 2>&1 &
        pids+=("$!")
    fi
fi
boot nav2_lifecycle_manager lifecycle_manager
python3 -Bu "$here/click_goal.py" "${args[@]}" &
pids+=("$!")
if [[ "$mode" == test-drive && ${4:-} == --web-sim ]]; then
    python3 -Bu "$here/sim_model.py" --exchange-dir "$exchange" "${ticket_args[@]}" > "$out/model.log" 2>&1 &
    pids+=("$!")
    while [[ ! -e "$exchange/finish" ]]; do
        for pid in "${pids[@]}"; do kill -0 "$pid" 2>/dev/null || exit 3; done
        sleep .15
    done
    exit
fi
if [[ "$mode" == test-drive ]]; then
    test_arg=--test
    case ${4:-} in
        --avoid-test) test_arg=--test-avoid ;;
        --reverse) test_arg=--test-reverse ;;
        --retry) test_arg=--test-retry ;;
        --parked-recovery) test_arg=--test-parked-recovery ;;
        --web-test) test_arg=--test-web-manual ;;
        --web-test-auto) test_arg=--test-web ;;
    esac
    test_options=()
    if [[ "$test_arg" == --test-avoid ]]; then test_options=("${5:?Avoidance scenario required}"); fi
    python3 -Bu "$here/sim_model.py" "$test_arg" "${test_options[@]}" --exchange-dir "$out" "${ticket_args[@]}" "${turn_trial[@]}"
    exit
fi
if [[ "$mode" == test ]]; then
    python3 -Bu "$here/sim_model.py" --test
    exit
fi
if [[ "$mode" == sim ]]; then
    python3 -Bu "$here/sim_model.py" > "$out/model.log" 2>&1 &
    pids+=("$!")
fi
if [[ ${3:-} != --no-rviz ]]; then
    rviz2 -d "$here/demo.rviz" > "$out/rviz.log" 2>&1 &
    pids+=("$!")
fi
if [[ "$mode" == live || "$mode" == live-slam ]]; then
    while [[ ! -e "$exchange/finish" && ! -e "${ticket_dir:-$exchange}/finish" ]]; do
        for pid in "${pids[@]}"; do kill -0 "$pid" 2>/dev/null || exit 3; done
        sleep .1
    done
else
    wait -n "${pids[@]}"
fi
