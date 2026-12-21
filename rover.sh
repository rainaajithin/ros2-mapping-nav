#!/usr/bin/env bash
set -euo pipefail

WS_DIR="$HOME/rover_ws"
INSTALL_SETUP="$WS_DIR/install/setup.bash"
PKG_SHARE="$WS_DIR/install/sample_rover/share/sample_rover"
WORLD_DIR="$PKG_SHARE/worlds"
MAP_DIR="$WS_DIR/maps"

set +u
source /opt/ros/jazzy/setup.bash
if [[ -f "$INSTALL_SETUP" ]]; then
  source "$INSTALL_SETUP"
fi
set -u

usage() {
  cat <<'EOF'
rover.sh - short commands for rover_ws

Usage:
  rover.sh build              Build the workspace
  rover.sh sim [world]        Start Gazebo + rover + depth camera
  rover.sh map                Depth camera -> /scan + SLAM (/map)
  rover.sh drive              Teleop keyboard (/cmd_vel)
  rover.sh nav                Nav2 while SLAM is running
  rover.sh navmap <map.yaml>  Nav2 with a saved map
  rover.sh all [world]        One-shot: sim + map + nav + RViz
  rover.sh rviz               Open RViz2
  rover.sh save [name]        Save map to ~/rover_ws/maps/<name>
  rover.sh explore            Auto-explore with explore_lite + Nav2
  rover.sh check              Show useful topics/models
  rover.sh worlds             List available worlds
  rover.sh clean              Kill stale Gazebo/ROS launch processes
  rover.sh cleanmap           Kill only mapping/SLAM processes

World names:
  room        -> room.world        (default)
  mars        -> mars.world        (add it later)
  obstacles   -> obstacles.world
  You can also pass an absolute path to any .world file.
EOF
}

resolve_world() {
  local name="${1:-room}"
  case "$name" in
    room|'')    printf '%s\n' "$WORLD_DIR/room.world" ;;
    mars)       printf '%s\n' "$WORLD_DIR/mars.world" ;;
    obstacles)  printf '%s\n' "$WORLD_DIR/obstacles.world" ;;
    /*)         printf '%s\n' "$name" ;;
    *)          printf '%s\n' "$WORLD_DIR/${name%.world}.world" ;;
  esac
}

check_world() {
  local world="$1"
  if [[ ! -f "$world" ]]; then
    echo "World file not found: $world" >&2
    echo "Add it to src/sample_rover/worlds/ then run: rover.sh build" >&2
    exit 1
  fi
}

sim_running() {
  pgrep -af '[g]z sim' >/dev/null 2>&1 || pgrep -af '[r]uby.*gz sim' >/dev/null 2>&1
}

map_running() {
  pgrep -af '[a]sync_slam_toolbox_node' >/dev/null 2>&1
}

cmd="${1:-help}"
shift || true

case "$cmd" in
  build)
    cd "$WS_DIR"
    colcon build --symlink-install
    ;;

  sim)
    if sim_running; then
      echo "Gazebo is already running. Run 'rover.sh clean' first." >&2
      exit 1
    fi
    world="$(resolve_world "${1:-room}")"
    check_world "$world"
    exec ros2 launch sample_rover gazebo.launch.py world:="$world"
    ;;

  map)
    if map_running; then
      echo "Mapping is already running. Run 'rover.sh cleanmap' first." >&2
      echo "Only ONE mapping process should exist at a time." >&2
      exit 1
    fi
    exec ros2 launch sample_rover mapping.launch.py
    ;;

  drive)
    exec ros2 run teleop_twist_keyboard teleop_twist_keyboard
    ;;

  nav)
    exec ros2 launch nav2_bringup navigation_launch.py \
      use_sim_time:=true \
      params_file:="$PKG_SHARE/config/nav2_params.yaml"
    ;;

  navmap)
    map_file="${1:?usage: rover.sh navmap /path/to/map.yaml}"
    exec ros2 launch sample_rover navigation.launch.py \
      slam:=False \
      map:="$map_file"
    ;;

  explore)
    exec ros2 run explore_lite explore --ros-args \
      --params-file "$WS_DIR/explore_params.yaml" \
      -p use_sim_time:=true
    ;;

  all)
    if sim_running; then
      echo "Gazebo is already running. Run 'rover.sh clean' first." >&2
      exit 1
    fi
    world="$(resolve_world "${1:-room}")"
    check_world "$world"
    exec ros2 launch sample_rover task1_map_plan.launch.py world:="$world"
    ;;

  rviz)
    exec rviz2
    ;;

  save)
    name="${1:-room_map}"
    mkdir -p "$MAP_DIR"
    exec ros2 run nav2_map_server map_saver_cli -f "$MAP_DIR/$name"
    ;;

  check)
    echo "Available worlds:"
    ls -1 "$WORLD_DIR" 2>/dev/null || true
    echo "ROS topics:"
    ros2 topic list | grep -E 'camera|scan|map|odom|cmd_vel|tf|clock' || true
    echo "Gazebo models:"
    gz model -l 2>/dev/null | head -30 || true
    ;;

  worlds)
    ls -1 "$WORLD_DIR" 2>/dev/null || true
    ;;

  cleanmap)
    pkill -f 'ros2 launch sample_rover mapping.launch.py' 2>/dev/null || true
    pkill -f '[d]epthimage_to_laserscan' 2>/dev/null || true
    pkill -f '[a]sync_slam_toolbox_node' 2>/dev/null || true
    echo "Cleaned mapping/SLAM processes. Gazebo was left running."
    ;;

  clean)
    pkill -f 'ros2 launch sample_rover' 2>/dev/null || true
    pkill -f 'ros2 launch nav2_bringup' 2>/dev/null || true
    pkill -f 'parameter_bridge' 2>/dev/null || true
    pkill -f 'ros_gz_sim.*create' 2>/dev/null || true
    pkill -f 'ruby.*gz sim' 2>/dev/null || true
    pkill -f 'gz sim' 2>/dev/null || true
    echo "Cleaned stale Gazebo/ROS launch processes."
    ;;

  help|-h|--help)
    usage
    ;;

  *)
    echo "Unknown command: $cmd" >&2
    usage
    exit 1
    ;;
esac
