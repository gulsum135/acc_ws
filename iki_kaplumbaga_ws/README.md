# Iki Kaplumbaga ROS 2 Workspace

Bu depo icinde odev icin bagimsiz bir ROS 2 workspace bulunur.

## Kurulum (ROS 2 Humble)

```bash
sudo apt update
sudo apt install ros-humble-turtlesim ros-humble-rqt-graph
cd ~/acc_ws/iki_kaplumbaga_ws
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

## Calistirma

```bash
ros2 launch launch_py iki_kaplumbaga.launch.py
```

Hizlari komut satirindan degistirmek icin:

```bash
ros2 launch launch_py iki_kaplumbaga.launch.py hiz1:=1.0 hiz2:=2.0
```

## Kontrol

```bash
ros2 node list
ros2 topic list
ros2 run rqt_graph rqt_graph
```

Beklenen dugumler: `/kt1/sim`, `/kt2/sim`, `/kt1/daire_param`, `/kt2/daire_param`.

Varsayilan parametreler `src/launch_py/config/kaplumbaga_params.yaml` dosyasindadir. Her hareket dugumu kendi namespace'i altindaki turtlesim hiz topic'ine yayin yapar.
