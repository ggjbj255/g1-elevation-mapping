#!/usr/bin/env bash
set -euo pipefail

# Host-side launcher for the real G1 elevation mapping stack.
# Run this on the robot host, not inside the Docker container.

ROS_MASTER_URI="${ROS_MASTER_URI:-http://192.168.123.164:11311}"
ROS_IP="${ROS_IP:-192.168.123.164}"
ROS_HOSTNAME="${ROS_HOSTNAME:-$ROS_IP}"
CONTAINER_NAME="${CONTAINER_NAME:-elevationmap-noetic-fixed-tf}"
IMAGE_NAME="${IMAGE_NAME:-elevationmap:noetic-level}"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
HOST_PROJECT_DIR="${HOST_PROJECT_DIR:-$PROJECT_DIR}"

if [[ ! -d "$HOST_PROJECT_DIR" ]]; then
  echo "HOST_PROJECT_DIR does not exist: $HOST_PROJECT_DIR" >&2
  exit 1
fi

if ! command -v docker >/dev/null 2>&1; then
  echo "docker command not found. Run this script on the host, not inside the container." >&2
  exit 1
fi

if sudo docker ps -a --format '{{.Names}}' | grep -qx "$CONTAINER_NAME"; then
  echo "Container '$CONTAINER_NAME' already exists. Stop it first with:"
  echo "  sudo docker stop $CONTAINER_NAME"
  exit 1
fi

export ROS_MASTER_URI ROS_IP ROS_HOSTNAME

echo "Starting container: $CONTAINER_NAME"
echo "Using image:        $IMAGE_NAME"
echo "Mount project:      $HOST_PROJECT_DIR -> /home/ws/src/elevation_mapping_g1"
echo "ROS_MASTER_URI:     $ROS_MASTER_URI"
echo "ROS_IP:             $ROS_IP"

sudo docker run --rm -d \
  --name "$CONTAINER_NAME" \
  --runtime runc \
  --network host \
  --entrypoint bash \
  -e ROS_DISTRO=noetic \
  -e PROJECT_NAME=g1 \
  -e DISPLAY="${DISPLAY:-:0}" \
  -e XAUTHORITY=/tmp/.Xauthority \
  -e QT_X11_NO_MITSHM=1 \
  -e TERM="${TERM:-xterm-256color}" \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e HOST_HOME="$HOME" \
  -e PYTHONPATH="/usr/lib/python3/dist-packages" \
  -e ROS_MASTER_URI="$ROS_MASTER_URI" \
  -e ROS_IP="$ROS_IP" \
  -e ROS_HOSTNAME="$ROS_HOSTNAME" \
  -v "$HOST_PROJECT_DIR":/home/ws/src/elevation_mapping_g1 \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v "$HOME/.Xauthority":/tmp/.Xauthority \
  -w /home/ws \
  "$IMAGE_NAME" \
  -lc 'set -e
      export PATH=/usr/bin:/bin:/usr/sbin:/sbin:${PATH:-}
      export PYTHONPATH=/usr/lib/python3/dist-packages:${PYTHONPATH:-}
      export ROS_MASTER_URI="${ROS_MASTER_URI}"
      export ROS_IP="${ROS_IP}"
      export ROS_HOSTNAME="${ROS_HOSTNAME}"
      source /opt/ros/noetic/setup.bash
      source /home/ws/builds/noetic/devel/setup.bash
      roslaunch elevation_mapping_demos realsense_demo.launch'

echo "Container started. Recent roslaunch logs:"
sleep 2
sudo docker logs --tail 80 "$CONTAINER_NAME" || true

sudo docker exec -it "$CONTAINER_NAME" bash -lc '
  export PATH=/usr/bin:/bin:/usr/sbin:/sbin:${PATH:-}
  export PYTHONPATH=/usr/lib/python3/dist-packages:${PYTHONPATH:-}
  export ROS_MASTER_URI=http://192.168.123.164:11311
  export ROS_IP=192.168.123.164
  export ROS_HOSTNAME=192.168.123.164
  source /opt/ros/noetic/setup.bash
  source /home/ws/builds/noetic/devel/setup.bash
  for i in $(seq 1 30); do
    if rostopic list >/dev/null 2>&1; then
      break
    fi
    echo "Waiting for ROS master... ($i/30)"
    sleep 1
  done
  rostopic list >/dev/null

  echo "Checking Livox driver publisher..."
  for i in $(seq 1 20); do
    if rostopic info /livox/lidar 2>/dev/null | grep -q "Publishers: None"; then
      echo "Waiting for /livox/lidar publisher... ($i/20)"
      sleep 1
    else
      break
    fi
  done

  if rostopic info /livox/lidar 2>/dev/null | grep -q "Publishers: None"; then
    echo "ERROR: /livox/lidar has no publisher. Livox driver did not initialize." >&2
    echo "Nodes matching livox/laserMapping:" >&2
    rosnode list | grep -E "livox|laserMapping" >&2 || true
    echo "Check container logs from host with:" >&2
    echo "  sudo docker logs --tail 200 '"$CONTAINER_NAME"'" >&2
    exit 2
  fi

  /usr/bin/python3 /home/ws/src/elevation_mapping_g1/elevation_mapping/elevation_mapping_demos/scripts/pc_filter.py \
    _input_topic:=/cloud_registered \
    _output_topic:=/cloud_registered/filtered \
    _target_frame:=odom \
    _output_frame:=odom_level \
    _level_correction_origin_frame:=mid360_link \
    _distance_threshold:=-0.5 \
    _level_correction_enabled:=true \
    _level_correction_roll:=-0.0200 \
    _level_correction_pitch:=0.1499 \
    _level_correction_yaw:=0.0 \
    _auto_level_enabled:=true \
    _auto_level_delay:=3.0 \
    _auto_level_duration:=3.0 \
    _auto_level_timeout:=15.0 \
    _auto_level_min_samples:=20 \
    _auto_level_x_min:=0.2 \
    _auto_level_x_max:=1.8 \
    _auto_level_y_min:=-0.6 \
    _auto_level_y_max:=0.6 \
    _auto_level_z_min:=-2.0 \
    _auto_level_z_max:=-0.3 \
    _auto_level_min_cells:=40 \
    _auto_level_max_rms:=0.01 \
    _top_surface_filter_enabled:=true \
    _top_surface_resolution:=0.1 \
    _top_surface_keep_margin:=0.020
'
