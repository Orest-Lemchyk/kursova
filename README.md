# Курсовий проєкт: автономна місія БПЛА з картою LiDAR і плануванням A*

Дисципліна «Програмно-апаратне забезпечення систем рухомих об'єктів».
Виконав: Лемчик Орест, ІР-34, варіант 36 (маршрут R08, A*, відступ 0.6 м, швидкість 0.7 м/с).

## Вимоги
Ubuntu 22.04, ROS 2 Humble, Gazebo Harmonic, ArduPilot SITL з `ardupilot_gz` (`~/ardu_ws`), `ros-humble-slam-toolbox`.

## Запуск
```bash
scripts/start_sim.sh                 # термінал 1: лабіринт + SITL, чекати ~2 хв (GPS)
scripts/run_mission.sh T2 0.7        # термінал 2: збирання пакета, SLAM і місія (мітка, швидкість)
scripts/check_system.sh              # термінал 3, під час місії: перевірка Т1
scripts/top_view.sh                  # камера Gazebo згори
scripts/spawn_obstacle.sh 2.4 3.0   # перешкода в довільний момент (Т4)
scripts/stop_sim.sh                  # зупинка
```

## Перевірка
```bash
scripts/run_tests.sh                 # pytest + покриття
python3 analysis/analyze.py          # таблиця і графіки з results/*.json
```
