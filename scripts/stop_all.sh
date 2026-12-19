#!/bin/bash
# Зупинка симуляції, Cartographer і вузлів курсового проєкту
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
for p in "lib/fpv_course/mission" "lib/fpv_course/safety_monitor" \
         "cartographer_node" "cartographer_occupancy_grid_node" "fpv_course mission.launch.py" \
         "ardupilot_cartographer" "fpv_course cartographer.launch.py" "dynamic_obstacle.py"; do
    pkill -f "$p" 2>/dev/null
done
"$ROOT/stop_sim.sh"
