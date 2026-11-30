# Карты

Сюда складываются результаты SLAM: `<имя>.pgm` + `<имя>.yaml`.

Сохранение (карта должна быть «живой», slam_toolbox запущен):

    ros2 run bumperbot_slam save_map.sh warehouse

или напрямую:

    ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap \
      "{name: {data: '/home/un/bumperbot_maps/warehouse'}}"

Запасной вариант (если сервис save_map недоступен):

    ros2 run nav2_map_server map_saver_cli -f /home/un/bumperbot_maps/warehouse \
      --ros-args -p use_sim_time:=true

Важно: каталог в install/ перезаписывается при `colcon build`, поэтому карты
пишем в $HOME, а в репозиторий копируем вручную.
