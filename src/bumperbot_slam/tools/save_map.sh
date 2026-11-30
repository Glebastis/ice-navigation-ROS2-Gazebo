#!/usr/bin/env bash
# Сохранить карту slam_toolbox в .pgm + .yaml
set -euo pipefail

NAME="${1:-warehouse}"
OUT_DIR="${2:-$HOME/bumperbot_maps}"
TARGET="${OUT_DIR}/${NAME}"

mkdir -p "$OUT_DIR"

if ros2 service list 2>/dev/null | grep -q "/slam_toolbox/save_map"; then
    ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap \
        "{name: {data: '${TARGET}'}}"
else
    echo "[save_map] сервис /slam_toolbox/save_map не найден, пробую nav2_map_server" >&2
    ros2 run nav2_map_server map_saver_cli -f "${TARGET}" \
        --ros-args -p use_sim_time:=true
fi

echo "[save_map] готово: ${TARGET}.pgm + ${TARGET}.yaml"
