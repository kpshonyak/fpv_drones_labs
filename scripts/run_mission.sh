#!/bin/bash
# Один політ «з нуля»: симуляція -> Cartographer (+RViz) -> [перешкода] -> місія -> зупинка.
# Використання:
#   ./scripts/run_mission.sh                        # базовий відступ 0,8 м (Т2)
#   ./scripts/run_mission.sh margin_0_9             # експеримент з іншим відступом (Т5)
#   ./scripts/run_mission.sh margin_0_8 --static    # зі статичною перешкодою (Т3)
# Динамічну перешкоду (Т4) додають під час польоту з іншого терміналу:
#   ./scripts/spawn_obstacle.sh dynamic_obstacle -7.5 3.0
EXP="${1:-}"
STATIC="${2:-}"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
LOGS="$ROOT/logs"
mkdir -p "$LOGS" "$ROOT/results"

wait_for_topic() {   # $1 - тема, $2 - тайм-аут, с
    echo "Чекаю на $1 ..."
    if ! timeout "$2" bash -c "until ros2 topic echo $1 --once >/dev/null 2>&1; do sleep 2; done"; then
        echo "ПОМИЛКА: тема $1 не з'явилася за $2 с, дивіться $LOGS/*.log"
        "$ROOT/scripts/stop_all.sh"
        exit 1
    fi
}

"$ROOT/scripts/stop_all.sh" >/dev/null 2>&1
source "$ROOT/setup.sh" || exit 1

echo "Запуск симуляції (журнал: $LOGS/sim.log)"
"$ROOT/start_sim.sh" iris_maze rviz:=false < /dev/null > "$LOGS/sim.log" 2>&1 &
wait_for_topic /scan 180

echo "Запуск Cartographer (журнал: $LOGS/cartographer.log)"
ros2 launch fpv_course cartographer.launch.py < /dev/null > "$LOGS/cartographer.log" 2>&1 &
wait_for_topic /map 120

if [ "$STATIC" = "--static" ]; then
    "$ROOT/scripts/spawn_obstacle.sh" static_obstacle -4.6 2.5
    sleep 3
fi

cd "$ROOT" || exit 1          # результати пишуться в $ROOT/results
ros2 launch fpv_course mission.launch.py ${EXP:+experiment:="$EXP"}

echo "Місію завершено. Результати: $ROOT/results"
read -r -p "Натисніть Enter, щоб зупинити симуляцію..." _
"$ROOT/scripts/stop_all.sh"
