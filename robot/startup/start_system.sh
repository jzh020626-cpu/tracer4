#!/bin/bash

ROBOT_ID=4
ROBOT_NS="tracer4"
BASE_WS="/home/skki/5G_slam_edge"
ROBOT_WS="/home/skki/tracer4/5G_slam_edge"
SLIDER_WS="/home/skki/ros_huatai4_pos_spe"
FORCE_WS="/home/skki/ForceSensorC++"
LOG_ROOT="$HOME/start_system_logs_${ROBOT_NS}"
START_STAGGER_SEC=15

stop_tracer_processes() {
    local signal="$1"

    pkill -"${signal}" -f "tracer_base" 2>/dev/null || true
    pkill -"${signal}" -f "listener_motor" 2>/dev/null || true
    pkill -"${signal}" -f "motor_controller_node${ROBOT_ID}" 2>/dev/null || true
    pkill -"${signal}" -f "force_sensor_node" 2>/dev/null || true
    pkill -"${signal}" -f "ekf_localization" 2>/dev/null || true
    pkill -"${signal}" -f "ekf_${ROBOT_NS}.launch.py" 2>/dev/null || true
    pkill -"${signal}" -f "ekf_node.*${ROBOT_NS}_ekf.yaml" 2>/dev/null || true
    pkill -"${signal}" -f "robot_localization.*/ekf_node.*${ROBOT_NS}_ekf.yaml" 2>/dev/null || true
    pkill -"${signal}" -x ekf_node 2>/dev/null || true
    pkill -"${signal}" -f "hipnuc_imu" 2>/dev/null || true
    pkill -"${signal}" -f "${ROBOT_NS}_IMU_publisher" 2>/dev/null || true
    pkill -"${signal}" -f "imu_topic:=/${ROBOT_NS}/IMU_data" 2>/dev/null || true
}

wait_for_time_sync() {
    local waited=0
    while [ "$waited" -lt 60 ]; do
        if [ "$(timedatectl show -p NTPSynchronized --value 2>/dev/null)" = "yes" ]; then
            echo "[System Script] system time synchronized: $(date '+%F %T %Z')"
            return 0
        fi
        sleep 1
        waited=$((waited + 1))
    done
    echo "[System Script] ERROR: time is not synchronized with 192.168.50.42." >&2
    return 1
}

cleanup() {
    echo
    echo "[System Script] stop signal received, cleaning ${ROBOT_NS} nodes..."
    stop_tracer_processes SIGINT
    sleep 2
    stop_tracer_processes 9
    sudo ip link set can1 down 2>/dev/null || true
    sudo ip link set can2 down 2>/dev/null || true
    echo "[System Script] cleanup done."
    exit 0
}

trap cleanup SIGINT SIGTERM

export ROS_DOMAIN_ID=36
export ROS_LOCALHOST_ONLY=0
export RCUTILS_LOGGING_BUFFERED_STREAM=1

if [ -f /home/skki/.fastdds/fastdds_select5G.xml ]; then
    export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    export FASTRTPS_DEFAULT_PROFILES_FILE=/home/skki/.fastdds/fastdds_select5G.xml
    export RMW_FASTRTPS_USE_QOS_FROM_XML=1
fi

wait_for_time_sync || exit 1

echo "[System Script] pre-cleaning old ${ROBOT_NS} nodes..."
stop_tracer_processes SIGINT
sleep 2
stop_tracer_processes 9
sleep 1

if [ ! -e /dev/imu ]; then
    echo "[System Script] ERROR: /dev/imu is missing. Check the IMU USB connection and udev rules." >&2
    exit 1
fi
echo "[System Script] IMU device: /dev/imu -> $(readlink -f /dev/imu)"
if [ -e /dev/force_sensor ]; then
    echo "[System Script] force device: /dev/force_sensor -> $(readlink -f /dev/force_sensor)"
else
    echo "[System Script] force sensor is not connected; its node will remain disabled."
fi

MODULE_NAME="gs_usb"
MODULE_FILE="${BASE_WS}/autostart/gs_usb6.2.ko"

if ! lsmod | grep -q "^${MODULE_NAME}[[:space:]]"; then
    sudo insmod "$MODULE_FILE" || exit 1
    sleep 0.5
fi

sudo ip link set can1 down 2>/dev/null || true
sudo ip link set can1 up type can bitrate 500000
sleep 0.5

# can2 is managed by listener_motor to avoid duplicate down/up operations.
sleep 0.5

source /opt/ros/humble/setup.bash
source "${BASE_WS}/install/setup.bash"
source "${ROBOT_WS}/install/setup.bash"
source "${SLIDER_WS}/install/setup.bash"
source "${FORCE_WS}/install/setup.bash"

LOG_DIR="${LOG_ROOT}/$(date +%F_%H%M%S)"
mkdir -p "$LOG_DIR"
echo "[System Script] log dir: $LOG_DIR"

nohup stdbuf -oL -eL ros2 launch tracer_base tracer_base.launch.py port_name:=can1 robot_id:=${ROBOT_ID} \
    >"$LOG_DIR/tracer_base.log" 2>&1 </dev/null &
echo "[System Script] waiting ${START_STAGGER_SEC}s before starting IMU..."
sleep "$START_STAGGER_SEC"

nohup stdbuf -oL -eL ros2 run hipnuc_imu talker --ros-args \
    -r __node:=tracer4_IMU_publisher \
    -p serial_port:=/dev/imu \
    -p baud_rate:=115200 \
    -p yaw_offset_deg:=0.0 \
    -p zero_yaw_on_start:=true \
    -p orientation_variance:=0.001218469679 \
    -p angular_velocity_variance:=0.000304617420 \
    -p linear_acceleration_variance:=0.04 \
    -p frame_id:=tracer4/base_link \
    -p imu_topic:=/tracer4/IMU_data \
    >"$LOG_DIR/hipnuc_imu.log" 2>&1 </dev/null &
echo "[System Script] waiting ${START_STAGGER_SEC}s before starting EKF..."
sleep "$START_STAGGER_SEC"

nohup stdbuf -oL -eL ros2 launch ekf_localization ekf_tracer4.launch.py \
    >"$LOG_DIR/ekf_localization.log" 2>&1 </dev/null &
echo "[System Script] waiting ${START_STAGGER_SEC}s before starting listener_motor..."
sleep "$START_STAGGER_SEC"

nohup stdbuf -oL -eL ros2 run motor_httx_pos_spe listener_motor --ros-args \
    -r __node:=motor_controller_node4 \
    -p tracer_id:=4 \
    -p can_interface:=can2 \
    -p command_topic:=/huatai4_pos_spe_pd \
    -p status_topic:=/huatai4_pos_spe_p \
    -p compensation_topic:=/huatai4_compensation_ref \
    >"$LOG_DIR/listener_motor.log" 2>&1 </dev/null &

if [ -e /dev/force_sensor ]; then
    echo "[System Script] waiting ${START_STAGGER_SEC}s before starting force sensor..."
    sleep "$START_STAGGER_SEC"
    nohup stdbuf -oL -eL ros2 run force_sensor_pkg force_sensor_node \
        >"$LOG_DIR/force_sensor_node.log" 2>&1 </dev/null &
else
    echo "[System Script] force_sensor_node disabled: /dev/force_sensor is missing." \
        >"$LOG_DIR/force_sensor_node.log"
fi

sleep 1
echo "[System Script] tracer_base PID:       $(pgrep -f 'tracer_base' | tr '\n' ' ')"
echo "[System Script] hipnuc_imu PID:       $(pgrep -f 'hipnuc_imu.*talker|tracer4_IMU_publisher' | tr '\n' ' ')"
echo "[System Script] ekf_localization PID: $(pgrep -f 'ekf_localization.*ekf_tracer4.launch.py|ekf_node.*tracer4_ekf.yaml' | tr '\n' ' ')"
echo "[System Script] listener_motor PID:   $(pgrep -f 'listener_motor|motor_controller_node4' | tr '\n' ' ')"
echo "[System Script] force_sensor PID:     $(pgrep -f 'force_sensor_node' | tr '\n' ' ')"
echo "[System Script] nodes started in background; script exits now."
echo "[System Script] logs: $LOG_DIR"
exit 0
