# Курсовий проєкт: автономний політ БПЛА в лабіринті (варіант 43)

Дисципліна «Програмно-апаратне забезпечення систем рухомих об'єктів», гілка `course`.
Дрон ArduPilot SITL у світі Gazebo `maze.sdf` будує карту Cartographer за 2D LiDAR,
планує шлях A* (діагональна евристика, 8 сусідів, вага 1,0), проходить маршрут R01
з 5 точок, перебудовує шлях після появи перешкоди і сідає.
Докладний опис пакета: [src/fpv_course/README.md](src/fpv_course/README.md).

## Вимоги
- Ubuntu 22.04, ROS 2 Humble, Gazebo Sim Harmonic;
- робочий простір `~/ardu_ws` з ArduPilot SITL, `ardupilot_gz`, `ardupilot_ros`,
  `micro_ros_agent`, встановлений за інструкцією ArduPilot
  (https://ardupilot.org/dev/docs/ros2-gazebo.html);
- `ros-humble-cartographer-ros`;
- для тестів: `python3-pytest`, `python3-pytest-cov`.

Репозиторій очікується в `~/fpv_labs` (інакше задайте `WORKSPACE_FOLDER` -
каталог, у якому лежить `fpv_labs`).

## Складання
```
git clone -b course https://github.com/kpshonyak/fpv_drones_labs.git ~/fpv_labs
cd ~/fpv_labs
colcon build --packages-select fpv_course
source setup.sh
```

## Запуск (кожен політ - одна команда)
```
./scripts/run_mission.sh                        # Т1, Т2: маршрут R01, відступ 0,8 м
./scripts/run_mission.sh margin_0_8 --static    # Т3: статична перешкода (-4,6; 2,5)
./scripts/run_mission.sh margin_0_7             # Т5: відступ 0,7 м
./scripts/run_mission.sh margin_0_9             # Т5: відступ 0,9 м
```
Т4, динамічна перешкода: під час польоту, з другого терміналу (`source setup.sh`):
```
./scripts/spawn_obstacle.sh dynamic_obstacle -7.5 3.0     # або будь-які X Y
```
Автоматичний варіант Т4: ключ `--dynamic` у `run_mission.sh`.

## Зупинка
Після посадки - Enter у терміналі `run_mission.sh`; примусово - `./scripts/stop_all.sh`.
Окрему перешкоду можна прибрати: `./scripts/remove_obstacle.sh НАЗВА`.

## Перевірка
```
./scripts/run_tests.sh        # 63 модульні тести + покриття бібліотеки core
```

## Результати
- `results/experiments.csv` - рядок показників (таблиця 7 методички) на кожен політ;
- `results/<запуск>_events.csv`, `_trajectory.csv`, `_paths.csv` - події, траєкторія, шляхи;
- `logs/` - журнали запуску симуляції й Cartographer (у репозиторій не потрапляють).

## Структура
```
setup.sh, start_sim.sh, stop_sim.sh    середовище і запуск симуляції (з ЛР2)
scripts/                               запуск польоту, перешкоди, зупинка, тести
src/fpv_course/
  fpv_course/core/                     алгоритми без ROS 2: карта, відступ, A*,
                                       згладжування, виконавець шляху, метрики
  fpv_course/mission/                  вузол mission: машина станів, обробник на стан
  fpv_course/safety/                   вузол safety_monitor
  config/mission.yaml                  усі параметри; config/experiments/ - відступи
  config/cartographer/                 власна конфігурація Cartographer
  launch/                              mission.launch.py, cartographer.launch.py
  test/                                модульні тести (pytest)
```

## Запозичене
- світ `maze.sdf`, модель iris і launch-файли симуляції - пакет `ardupilot_gz`;
- запуск Cartographer і налаштування RViz - на основі `ardupilot_ros`;
- `setup.sh`, `start_sim.sh` і каркас машини станів (стани до зльоту, посадка) -
  з власної лабораторної роботи № 2.
