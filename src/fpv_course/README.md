# fpv_course - курсовий проєкт (варіант 43)

Політ дрона ArduPilot SITL у лабіринті Gazebo (`maze.sdf`): карта Cartographer за
2D LiDAR, планування A* (діагональна евристика, 8 сусідів, вага 1,0), маршрут R01
з 5 точок, перебудова шляху після появи перешкоди, автоматична посадка.

## Збирання
```
cd ~/fpv_labs
colcon build --packages-select fpv_course
source setup.sh
```

## Запуск польоту (усе одним скриптом)
```
./scripts/run_mission.sh                        # Т2: маршрут, відступ 0,8 м
./scripts/run_mission.sh margin_0_8 --static    # Т3: статична перешкода (-4,6; 2,5)
./scripts/run_mission.sh margin_0_7             # Т5: інші значення відступу
./scripts/run_mission.sh margin_0_9
```
Т4, динамічна перешкода: під час польоту до P3, з іншого терміналу:
```
./scripts/spawn_obstacle.sh dynamic_obstacle -7.5 3.0
```
Зупинка всього: `./scripts/stop_all.sh`. Журнали запуску - у `logs/`,
результати - у `results/` (`experiments.csv` - рядок метрик на кожен політ,
`*_trajectory.csv`, `*_paths.csv`, `*_events.csv` - траєкторія, шляхи, події).

## Вузли й теми
| Вузол | Читає | Публікує |
|---|---|---|
| `mission` | `/ap/v1/status`, `/odometry`, `/map`, `/fpv/*`, TF | `/ap/v1/cmd_vel`, `/fpv/path`, `/fpv/mission_state` |
| `safety_monitor` | `/scan`, `/odometry`, `/map` | `/fpv/min_obstacle_distance`, `/fpv/obstacle_too_close`, `/fpv/data_ok` |

Сервіси ArduPilot: `prearm_check`, `mode_switch`, `arm_motors`, `experimental/takeoff`.

## Структура
- `fpv_course/core/` - алгоритми без ROS 2 (карта, відступ, A*, згладжування,
  виконавець шляху, маршрут, метрики, контроль даних).
- `fpv_course/mission/` - вузол місії: машина станів, обробник на кожен стан
  (каркас - з лабораторної роботи 2).
- `fpv_course/safety/` - вузол контролю безпеки.
- `config/mission.yaml` - усі параметри; `config/experiments/` - відступи 0,7/0,8/0,9 м.
- `test/` - модульні тести.

## Тести
```
sudo apt install python3-pytest-cov      # один раз
./scripts/run_tests.sh
```
