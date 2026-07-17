#!/bin/bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOG_FILE="${SCRIPT_DIR}/ekf.log"

source_ros() {
    if [ -f /opt/ros/humble/setup.bash ]; then
        # shellcheck disable=SC1091
        source /opt/ros/humble/setup.bash
    elif [ -f /opt/ros/foxy/setup.bash ]; then
        # shellcheck disable=SC1091
        source /opt/ros/foxy/setup.bash
    else
        echo "未找到 ROS2 环境 (/opt/ros/humble 或 /opt/ros/foxy)" | tee -a "${LOG_FILE}"
        exit 1
    fi
}

find_workspace() {
    local candidate

    for candidate in \
        "$(cd "${SCRIPT_DIR}/../.." 2>/dev/null && pwd)" \
        "${HOME}/ros2_ws" \
        "${HOME}/workspace" \
        "${HOME}/tracer4/5G_slam_edge" \
        "${HOME}/5G_slam_edge"
    do
        if [ -f "${candidate}/install/setup.bash" ] && [ -d "${candidate}/src/ekf_localization" ]; then
            echo "${candidate}"
            return 0
        fi
    done

    return 1
}

source_workspace() {
    local workspace="$1"
    # shellcheck disable=SC1090
    source "${workspace}/install/setup.bash"
}

check_installed_files() {
    local prefix="$1"
    local launch_file="${prefix}/share/ekf_localization/launch/ekf_tracer4.launch.py"
    local config_file="${prefix}/share/ekf_localization/config/tracer4_ekf.yaml"

    if [ ! -f "${launch_file}" ] || [ ! -f "${config_file}" ]; then
        echo "已安装的 ekf_localization 缺少 tracer4 启动文件或配置。" | tee -a "${LOG_FILE}"
        echo "请在工作空间中重新编译：colcon build --packages-select ekf_localization --symlink-install" | tee -a "${LOG_FILE}"
        exit 1
    fi
}

check_input_topics() {
    local topic_list

    if ! topic_list="$(ros2 topic list 2>/dev/null)"; then
        echo "无法获取 ROS2 话题列表，继续尝试启动 EKF。" | tee -a "${LOG_FILE}"
        return 0
    fi

    if ! grep -qx '/tracer4/odom' <<<"${topic_list}"; then
        echo "警告：未发现输入话题 /tracer4/odom" | tee -a "${LOG_FILE}"
    fi

    if ! grep -qx '/tracer4/IMU_data' <<<"${topic_list}"; then
        echo "警告：未发现输入话题 /tracer4/IMU_data" | tee -a "${LOG_FILE}"
    fi
}

main() {
    : > "${LOG_FILE}"
    echo "========== tracer4 EKF 启动 ==========" | tee -a "${LOG_FILE}"
    echo "脚本目录: ${SCRIPT_DIR}" | tee -a "${LOG_FILE}"

    source_ros

    local workspace
    if ! workspace="$(find_workspace)"; then
        echo "未找到包含 ekf_localization 的 ROS2 工作空间。" | tee -a "${LOG_FILE}"
        echo "请确认代码位于 ~/ros2_ws/src/ekf_localization 或 ~/workspace/src/ekf_localization 并已编译。" | tee -a "${LOG_FILE}"
        exit 1
    fi

    echo "使用工作空间: ${workspace}" | tee -a "${LOG_FILE}"
    source_workspace "${workspace}"

    local prefix
    if ! prefix="$(ros2 pkg prefix ekf_localization 2>/dev/null)"; then
        echo "当前环境中找不到已安装包 ekf_localization。" | tee -a "${LOG_FILE}"
        echo "请执行: cd ${workspace} && colcon build --packages-select ekf_localization --symlink-install" | tee -a "${LOG_FILE}"
        exit 1
    fi

    echo "包安装前缀: ${prefix}" | tee -a "${LOG_FILE}"
    check_installed_files "${prefix}"
    check_input_topics

    echo "启动 tracer4 EKF..." | tee -a "${LOG_FILE}"
    ros2 launch ekf_localization ekf_tracer4.launch.py 2>&1 | tee -a "${LOG_FILE}"
}

main "$@"
