# Iki Kaplumbaga Launch Dosyasi

Bu ROS 2 paketi iki turtlesim penceresini farkli namespace'ler altinda baslatir. Her kaplumbaga kendi hiz parametresiyle dairesel hareket eder.

## Gereksinimler

- ROS 2 (Humble)
- turtlesim

Kurulum:

```bash
sudo apt install ros-humble-turtlesim
```

## Derleme

Workspace ana dizininde:

```bash
cd ~/acc_ws
colcon build --packages-select launch_py
source install/setup.bash
```

## Calistirma

Varsayilan hizlarla:

```bash
ros2 launch launch_py iki_kaplumbaga.launch.py
```

Hizlari komut satirindan belirlemek icin:

```bash
ros2 launch launch_py iki_kaplumbaga.launch.py hiz1:=1.0 hiz2:=2.0
```

- `hiz1`: kt1 namespace'indeki kaplumbaganin hizi.
- `hiz2`: kt2 namespace'indeki kaplumbaganin hizi.

## Kontrol komutlari

Dugumleri listelemek:

```bash
ros2 node list
```

Beklenen dugumler:

```text
/kt1/sim
/kt2/sim
/kt1/daire_param
/kt2/daire_param
```

Topic'leri kontrol etmek:

```bash
ros2 topic list
```

Grafik arayuzunu acmak:

```bash
ros2 run rqt_graph rqt_graph
```

Grafikte iki turtlesim dugumu ve onlara hiz komutu yayinlayan iki daire_param dugumu gorulmelidir.

## Parametre dosyasi

Varsayilan hiz ve acisal hiz degerleri `config/kaplumbaga_params.yaml` dosyasinda tutulur. Launch dosyasinda verilen `hiz1` ve `hiz2` argumanlari dogrusal hiz degerlerini calisma aninda degistirir.
