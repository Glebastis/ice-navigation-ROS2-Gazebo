# ROS2-Gazebo: Навигация робота в снегу/на льду

## О проекте

Проект моделирует поведение мобильного робота на скользкой поверхности (снег, лёд), где возникает  
расхождение между показаниями одометрии и реальным положением робота.  

На текущем этапе реализованы **описание робота с лидаром**, **интеграция с Gazebo Classic**,  
**демо-мир (склад) и пустой мир**, **контроллер дифференциального привода с двумя режимами одометрии** (честная и шумная),  
**узел-возмутитель**, который искажает команды скорости перед отправкой в симулятор, а также **SLAM** на базе SLAM Toolbox,  
строящий карту в условиях шумной одометрии.

## Демонстрации

**RViz: расхождение одометрий.** Видно, как расходятся TF-ветки.
Одна это честная одометрия из simple_controller, вторая это шумная
из noisy_controller. Робот физически один, но система видит два разных
положения. Именно ради этого затевался проект: на скользкой поверхности
энкодеры не знают о проскальзывании, и оценка положения уходит от реальности.

![RViz demo](demos/rviz_demo.gif)

**PlotJuggler: возмущения в командах скорости.** Графики /cmd_vel и /cmd_vel_raw.
Узел-возмутитель добавляет шум, продольное проскальзывание, боковой снос и кочки.
Видно, как ровная команда от телеопа превращается в то, что получает Gazebo.
Робот виляет и сносит, хотя команда прямая.

![PlotJuggler demo](demos/plotjuggler_demo.gif)

**Gazebo: демо-мир (склад).** Мир `small_warehouse.world` из моделей AWS Robomaker  
(стеллажи, стены, паллеты, лампы). Робот заспавнен в свободном проходе.  
Есть также пустой мир `empty.world` для отладки физики без препятствий.  

**SLAM: карта склада.** SLAM Toolbox строит карту по данным лидара `/scan`.
Синяя линия - траектория робота, красная - текущее положение.  
На карте видны стеллажи, стены и проходы. SLAM на данный момент работает только на чистой одометрии, без вклуючения скользкой поверхности. Тестирование на льду + шумная одометрия в процессе.

![SLAM demo](demos/slam_demo.png)

## Стек

- Ubuntu 22.04
- ROS 2 Humble
- Gazebo Classic (Gazebo 11)
- SLAM Toolbox

## Структура репозитория (на текущий момент)
```bash
    src/
    ├── bumperbot_description/
    │   ├── CMakeLists.txt
    │   ├── package.xml
    │   ├── launch/
    │   │   ├── display.launch.py
    │   │   └── gazebo.launch.py
    │   ├── models/
    │   ├── meshes/
    │   ├── rviz/
    │   │   ├── display.rviz
    │   │   └── slam.rviz
    │   ├── urdf/
    │   │   ├── bumperbot.urdf.xacro
    │   │   └── bumperbot_gazebo.xacro
    │   └── worlds/
    ├── bumperbot_controller/
    │   ├── CMakeLists.txt
    │   ├── package.xml
    │   ├── config/
    │   │   ├── joy_config.yaml
    │   │   ├── joy_teleop.yaml
    │   │   └── perturbation_params.yaml
    │   ├── include/bumperbot_controller/
    │   │   ├── simple_controller.hpp
    │   │   ├── noisy_controller.hpp
    │   │   └── perturbation_node.hpp
    │   ├── launch/
    │   │   ├── controller.launch.py
    │   │   └── joystick_teleop.launch.py
    │   └── src/
    │       ├── simple_controller.cpp
    │       ├── noisy_controller.cpp
    │       ├── perturbation_node.cpp
    │       └── ground_truth_node.cpp
    └── bumperbot_slam/
        ├── CMakeLists.txt
        ├── package.xml
        ├── config/
        │   └── slam.yaml
        ├── launch/
        │   └── slam.launch.py
        └── rviz/
            └── slam.rviz
```

## Что сделано

### 1. Описание робота (`bumperbot_description`)

- Дифференциальный привод: два ведущих колеса и две пассивные опоры.
- `base_footprint` как точка отсчёта одометрии, `base_link` как корпус, IMU на корпусе.
- **Лидар** (`laser_link`) на высоте 0.10 м над `base_link`, чуть впереди центра.  
Публикует `/scan` (`sensor_msgs/LaserScan`), 360 лучей, 10 Гц, диапазон 0.12–10 м.  
Лидар нужен для последующего SLAM - без него SLAM Toolbox работать не сможет.  
- Инерциальные параметры заданы для каждого звена.
- Коллизии колёс заданы сферами - осознанный компромисс для упрощения контактной задачи  
  в Gazebo Classic (см. раздел «Известные ограничения»).

### 2. Интеграция с Gazebo Classic (`bumperbot_description`)

- **Дифференциальный привод**: плагин `libgazebo_ros_diff_drive.so`.
  Подписан на `/cmd_vel_raw`. Публикация одометрии и TF **отключена** -
  одометрию считает отдельный узел контроллера (см. ниже). Это позволяет
  независимо управлять тем, какую одометрию видит остальная система.
- **Публикация состояний суставов**: плагин `libgazebo_ros_joint_state_publisher.so`
  публикует `/joint_states` для обоих ведущих колёс с частотой 30 Гц.
- **IMU**: плагин `libgazebo_ros_imu_sensor.so` публикует `/imu/out`
  с гауссовым шумом на угловые скорости и линейные ускорения.
- Параметры трения колёс настроены для «сухой» поверхности (`mu1=mu2=10.0`) -
  базовая точка для дальнейшей имитации снега/льда.
- **Лидар**: плагин `libgazebo_ros_ray_sensor.so` публикует `/scan`

### 3. Демо-мир и пустой мир (`bumperbot_description`)

- `worlds/small_warehouse.world` - склад из моделей AWS Robomaker: стены, стеллажи, 
 паллеты, лампы, пол. Используется для демонстрации SLAM и навигации.
- `worlds/empty.world` - пустой мир с плоскостью и солнцем. Используется для 
 отладки физики и контроллеров без препятствий.
- Модели лежат в `models/` и устанавливаются в `share/bumperbot_description/models`. 
 `GAZEBO_MODEL_PATH` подхватывается через `<gazebo_ros gazebo_model_path="..."/>` 
 в `package.xml`, поэтому `gazebo_ros` находит модели без ручного экспорта.
- `gazebo.launch.py` принимает аргументы:
 - `world` - абсолютный путь к `.world` (по умолчанию `small_warehouse.world`);
 - `mu_wheel` - коэффициент трения колёс (по умолчанию `1.0`);
 - `spawn_x`, `spawn_y`, `spawn_z`, `spawn_yaw` - точка и курс спавна робота.


### 4. Контроллер (`bumperbot_controller`)

Пакет содержит три независимых узла, которые можно включать и выключать
через аргументы launch-файла.

#### `simple_controller` - «честная» одометрия

- Подписан на `/cmd_vel_teleop` (тип `TwistStamped`, источник - джойстик или телеоп).
- Публикует команды в топик, задаваемый параметром `output_topic`
  (по умолчанию `/cmd_vel_raw` - напрямую в Gazebo).
- Считает одометрию из `/joint_states` методом интегрирования приращений колёс.
- Публикует `/bumperbot_controller/odom` (`nav_msgs/msg/Odometry`) и TF `odom -> base_footprint`.
- Имеет watchdog: если `/cmd_vel_teleop` не приходит дольше `cmd_timeout`
  (по умолчанию 1.0 с), публикует нулевую скорость.
- Защищён от скачков в `/joint_states` при спавне: приращение колеса,
  превышающее физически возможное, игнорируется.
- Дед-зона `FI_DEADBAND`: при почти нулевых скоростях колёс одометрия
  не интегрируется, чтобы шум покоя ODE не накапливал ложный путь.

#### `noisy_controller` - «шумная» одометрия

- Подписан на тот же `/joint_states`.
- Добавляет **систематические ошибки** (завышенный радиус колеса, завышенная колея)
  и **гауссов шум на показания энкодеров** (`encoder_noise_std`).
- Публикует `/bumperbot_controller/odom_noisy` и TF `odom -> base_footprint_noisy`.
- Использует отдельное TF-дерево (`base_footprint_noisy`), чтобы обе одометрии
  можно было визуализировать одновременно в RViz.
- Параметр `publish_tf` (по умолчанию `true`) позволяет отключить публикацию TF,
  когда `odom -> base_footprint` публикует EKF.
- Параметр `child_frame_id` переключает фрейм: `base_footprint_noisy` для
  визуализации отдельной ветки в RViz, `base_footprint` - для подачи
  в `robot_localization` без TF-lookup.

#### `perturbation_node`: узел-возмутитель

- Подписан на `/cmd_vel`, публикует в `/cmd_vel_raw`.
- Вклинивается между simple_controller и Gazebo и искажает команды скорости.
- Имеет главный переключатель enabled. Когда он выключен, команды проходят без изменений.
- Реализованные механизмы возмущения (каждый с отдельным параметром):
- Гауссов шум на линейную и угловую скорость (`linear_noise_std`, `angular_noise_std`).
- Продольное проскальзывание (`slip_ratio`, `slip_threshold`). Мультипликативное затухание
  линейной скорости, имитирует пробуксовку на снегу и льду.
- Боковой снос через угловое возмущение (`lateral_slip_gain`, `lateral_slip_frequency`).
  Синусоидальный дрейф, амплитуда которого пропорциональна текущей линейной скорости.
  Имитирует виляние на скользкой поверхности.
- Кочки (`bump_rate`, `bump_duration`, `bump_magnitude`). Пуассоновский процесс с импульсными
  возмущениями, имитирует редкие неровности.
- Параметры можно менять на лету без перезапуска:
  `ros2 param set /perturbation_node slip_ratio 0.5`
- Watchdog `cmd_timeout_sec` (по умолчанию 0.5 с): если команды не приходят,
  публикуется нулевая скорость, чтобы робот не «залипал» на последней команде.
- Дед-зона: нулевая команда не возмущается, иначе шум крутит робота на месте.

#### `ground_truth_node` - эталонное положение из Gazebo

- Подписан на `/gazebo/model_states` (плагин `gazebo_ros_state` в мире).
- Публикует `/bumperbot_controller/odom_ground_truth` (`nav_msgs/msg/Odometry`) -
  **реальную** позу робота из физики Gazebo, без ошибок и шума.
- Параметр `publish_tf` (по умолчанию `false`) позволяет опубликовать TF
  `odom -> base_footprint_gt` для визуализации в RViz. Для EKF оставляйте `false`:
  TF `odom -> base_footprint` должен принадлежать только одному источнику.
- **Зачем нужен:** это эталон для количественной оценки. Сравнивая `odom`,
  `odom_noisy` и `odometry/filtered` с `odom_ground_truth`, можно измерить,
  насколько EKF приблизил оценку к реальности. Без него сравнение «на глаз»
  в RViz остаётся субъективным.
- **Не дублирует `simple_controller`:** `simple_controller` интегрирует колёсную
  одометрию и накапливает ошибку; `ground_truth_node` читает позу модели
  напрямую из Gazebo и ошибки не накапливает.

**Зачем три узла?** Это позволяет независимо управлять тем, что видит система
и как движется робот. `simple_controller` даёт эталонную одометрию. `noisy_controller`
показывает, как ошибки энкодеров искажают оценку положения без изменения физики.
`perturbation_node` искажает саму физику движения. Комбинируя их, можно воспроизвести
разные сценарии: от идеальных условий до полностью разваливающейся одометрии.

### 5. SLAM (`bumperbot_slam`)

- Пакет `bumperbot_slam` содержит конфиг `config/slam.yaml` и launch-файл `launch/slam.launch.py`.
- Используется **SLAM Toolbox** (`slam_toolbox`). Режим - `mapping` (построение карты).
- SLAM Toolbox подписан на `/scan` и использует TF `odom -> base_footprint`
  (его публикует `simple_controller` или EKF, в зависимости от режима).
- Публикует `map -> odom` и карту в `/map` (`nav_msgs/msg/OccupancyGrid`).
- Визуализация: `rviz/slam.rviz` с отображением карты, лидара, TF и траектории.
- **Важно:** SLAM Toolbox не заменяет одометрию, а дополняет её. Если одометрия
  сильно врёт (например, `noisy_controller` с большим шумом), карта будет
  расползаться. Для стабильной карты используйте EKF-выход или `simple_controller`.

### 6. Launch-файлы

- `controller.launch.py` - запуск контроллеров с аргументами:
  - `use_simple_controller` (по умолчанию `True`)
  - `use_noisy_controller` (по умолчанию `True`)
  - `use_perturbation` (по умолчанию `False`)
  - `use_ground_truth` (по умолчанию `True`)
  - `publish_tf` (по умолчанию `True`) - публикуют ли контроллеры TF
    `odom -> base_footprint`. **Для EKF ставьте `False`.**
  - `noisy_child_frame` (по умолчанию `base_footprint_noisy`) -
    в каком фрейме публикуется шумная одометрия. Для EKF ставьте
    `base_footprint`, чтобы `robot_localization` принял `/odom_noisy`
    без TF-lookup.
  - `wheel_radius`, `wheel_separation` - геометрия робота
  - `wheel_radius_error`, `wheel_separation_error` - систематические ошибки
  - `encoder_noise_std` - шум энкодеров

- `slam.launch.py` - запуск SLAM Toolbox с конфигом `slam.yaml`.

## Как запустить

1. Соберите workspace:
```bash
       colcon build
       source install/setup.bash
```

2. Запустить Gazebo Classic со спавном робота:
```bash
       # демо-мир (склад)
       ros2 launch bumperbot_description gazebo.launch.py
       # пустой мир (отладка физики)
       ros2 launch bumperbot_description gazebo.launch.py \
         world:=$(ros2 pkg prefix bumperbot_description)/share/bumperbot_description/worlds/empty.world
```

3. В отдельном терминале запустить контроллеры:
```bash
       ros2 launch bumperbot_controller controller.launch.py
```

4. Управлять роботом:
```bash
       # напрямую через топик
       ros2 topic pub /cmd_vel_teleop geometry_msgs/msg/TwistStamped \
         "{header: {frame_id: base_link}, twist: {linear: {x: 0.2}}}"

       # или с джойстика
       ros2 launch bumperbot_controller joystick_teleop.launch.py
```

5. Сравнить одометрии:
```bash
       ros2 topic echo /bumperbot_controller/odom --field pose.pose.position
       ros2 topic echo /bumperbot_controller/odom_noisy --field pose.pose.position
```

6. Запустить узел-возмутитель (физическое виляние):
```bash
ros2 launch bumperbot_controller controller.launch.py use_perturbation:=True
```

7. Проверить лидар:
```bash
bash ros2 topic echo /scan --field ranges
```

8. Сравнить с эталоном из Gazebo:
```bash
ros2 topic echo /bumperbot_controller/odom_ground_truth --field pose.pose.position
```
Это реальная поза робота в симуляции. Разница между ней и odom/odom_noisy
показывает накопленную ошибку одометрии.

9. Запустить SLAM:
```bash
ros2 launch bumperbot_slam slam.launch.py
```
Карта появится в RViz (`slam.rviz`). Для сохранения карты:
```bash
ros2 run nav2_map_server map_saver_cli -f warehouse_map
```


## Режимы работы

| Режим | use_simple | use_noisy | use_perturbation | use_ground_truth | publish_tf |
|---|---|---|---|---|---|
| Чистая одометрия | True | False | False | True | True |
| Шумная одометрия | True | True | False | True | True |
| Только возмутитель | True | False | True | True | True |
| Возмутитель + шумная | True | True | True | True | True |
| **Подготовка к EKF** | True | True | True | True | **False** |

## Известные ограничения

- **Коллизии колёс - сферы, а не цилиндры.**. При попытке заменить сферы цилиндрами проект упёрся 
  в серьёзную пробуксовку: в Gazebo Classic (ODE) контакт «цилиндр–плоскость» численно неустойчив 
  при высоких коэффициентах трения и малом шаге симуляции. Колёса крутились, но тяга не передавалась, 
  и робот либо стоял, либо двигался рывками. После возврата к сферам поведение стабилизировалось, 
  ценой небольшого «рыскания» при прямолинейном движении. Геометрическая точность коллизии здесь менее важна, 
  чем стабильность симуляции, поскольку проект исследует расхождение одометрии, а не контактную механику колеса.
- **Gazebo Classic официально EOL с января 2025.** Проект сознательно остаётся на нём
  из-за привязки к ROS 2 Humble и Ubuntu 22.04. Переход на Gazebo Sim (Ignition)
  запланирован как отдельная задача после завершения основного функционала.
- **`noisy_controller` искажает только одометрию, но не физику.** Робот в Gazebo
  движется одинаково при любом значении `encoder_noise_std`.
- perturbation_node искажает только команды скорости. Он не моделирует
  боковое проскальзывание на уровне контакта колёс с поверхностью.
  Это упрощение, достаточное для демонстрации расхождения между
  физическим и оценённым положением.

## TODO

- [x] bumperbot_controller: контроллер дифференциального привода (C++), считающий одометрию из /joint_states и публикующий TF odom -> base_footprint.
- [x] bumperbot_controller: шумный контроллер с систематическими ошибками (радиус колеса, колея) и гауссовым шумом энкодеров.
- [x] bumperbot_controller: узел-возмутитель (perturbation node) -
- [x] Демо-мир в Gazebo Classic (склад).
- [x] Пустой мир для отладки физики.
- [x] Лидар (laser_link, /scan) - необходим для SLAM.
- [x] EKF для компенсации шумной одометрии.
- [ ] Визуализация TF одометрий в RViz (конфиг display.rviz для режима сравнения).
- [x] SLAM (Graph SLAM / SLAM Toolbox) в условиях честной одометрии.
- [ ] SLAM (Graph SLAM / SLAM Toolbox) в условиях шумной одометрии.
- [ ] Переход на Gazebo Sim (Ignition). Отдельная задача, после стабилизации основного функционала.
- [x] Настройка джойстика для плавного управления (телеуправление реализовано и проверено.).
- [x] `ground_truth_node` - эталонная поза из Gazebo для количественного сравнения.

## Disclaimer
- Описание робота и конфигурация симуляции в этом проекте основаны на учебных материалах  
Antonio Brandi (лицензия Apache 2.0).

- Оригинальные авторские права принадлежат Antonio Brandi. Контактное лицо для данного  
репозитория: Глеб Бабенко (babenkogleb@gmail.com).

Изменения относительно оригинальных материалов: 
- адаптация плагинов под Gazebo Classic,  
- отключение публикации одометрии из плагина diff_drive, переименование топика команд  
- в /cmd_vel_raw, добавление параметра `output_topic` в `simple_controller`, настройка параметров трения.  
- добавление узла-возмутителя с механизмами шума, проскальзывания, бокового сноса и кочек.