#!/bin/bash
# Один політ «з нуля»: симуляція -> Cartographer (+RViz) -> [перешкода] -> місія -> зупинка.
# Використання:
#   ./scripts/run_mission.sh                                 # базовий відступ 0,8 м (Т2)
#   ./scripts/run_mission.sh margin_0_9                      # інший відступ (Т5)
#   ./scripts/run_mission.sh margin_0_8 --static             # статична перешкода (Т3)
#   ./scripts/run_mission.sh margin_0_8 --dynamic            # динамічна перешкода (Т4)
#   ./scripts/run_mission.sh margin_0_8 --static --dynamic   # обидві одразу
# --static:  стовп у (-4,6; 2,5) з'являється до зльоту.
# --dynamic: стовп у (-7,5; 3,0) з'являється під час польоту до P3, коли дрон
#            розвертається вгорі коридору (scripts/dynamic_obstacle.py).
# Вручну динамічну перешкоду можна додати з іншого терміналу:
#   ./scripts/spawn_obstacle.sh dynamic_obstacle X Y
EXP=""
STATIC=0
DYNAMIC=0
for arg in "$@"; do
    case "$arg" in
        --static) STATIC=1 ;;
        --dynamic) DYNAMIC=1 ;;
        *) EXP="$arg" ;;
    esac
done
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

if [ "$STATIC" = 1 ]; then
    "$ROOT/scripts/spawn_obstacle.sh" static_obstacle -4.6 2.5
    sleep 3
fi

if [ "$DYNAMIC" = 1 ]; then
    python3 "$ROOT/scripts/dynamic_obstacle.py" > "$LOGS/dynamic_obstacle.log" 2>&1 &
    echo "Динамічна перешкода чекає на дрон (журнал: $LOGS/dynamic_obstacle.log)"
fi

cd "$ROOT" || exit 1          # результати пишуться в $ROOT/results
TAG=""
[ "$STATIC" = 1 ] && TAG="static"
[ "$DYNAMIC" = 1 ] && TAG="${TAG:+${TAG}_}dynamic"
ros2 launch fpv_course mission.launch.py ${EXP:+experiment:="$EXP"} ${TAG:+tag:="$TAG"}

echo "Місію завершено. Результати: $ROOT/results"
read -r -p "Натисніть Enter, щоб зупинити симуляцію..." _
"$ROOT/scripts/stop_all.sh"
