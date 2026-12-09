"""AGV SLAM — robot modeli + slam_toolbox.

Pi'de (agv servisi çalışırken; servis /scan, /odom, TF ve /imu/data yayınlar):
    ros2 launch ~/agv-pi/ros/agv_slam.launch.py                 # enkoder:=auto (kalibrasyon dosyası varsa kullanır)
    ros2 launch ~/agv-pi/ros/agv_slam.launch.py enkoder:=false  # enkoderi yok say (yalnızca tarama eşleştirme)
    ros2 launch ~/agv-pi/ros/agv_slam.launch.py rviz:=true      # Pi'de ekran varsa RViz de aç

Haritayı kaydet (başka bir terminalde):
    ros2 run nav2_map_server map_saver_cli -f ~/rover_maps/sinif
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))


def _calibrated() -> bool:
    """Web arayüzündeki sihirbaz ~/.config/agv/kalibrasyon.yaml yazar; değerler doluysa enkoder hazır."""
    try:
        import yaml
        with open(os.path.expanduser("~/.config/agv/kalibrasyon.yaml"), encoding="utf-8") as f:
            e = (yaml.safe_load(f) or {}).get("encoder") or {}
        cpr = float(e.get("counts_per_rev_left") or e.get("counts_per_rev") or 0)
        return cpr > 0 and float(e.get("wheel_diameter_m") or 0) > 0
    except Exception:
        return False


def _setup(context):
    val = LaunchConfiguration("enkoder").perform(context).lower()
    enkoder = _calibrated() if val == "auto" else val in ("1", "true", "evet", "yes")
    print(f"[agv_slam] enkoder odometrisi: {'KULLANILIYOR' if enkoder else 'kullanılmıyor (yalnızca tarama eşleştirme)'}")
    rviz = LaunchConfiguration("rviz").perform(context).lower() in ("1", "true", "evet", "yes")
    with open(os.path.join(HERE, "agv.urdf"), encoding="utf-8") as f:
        urdf = f.read()
    over = {}
    if not enkoder:
        # Odometri yalnızca yön veriyor (IMU) ya da hiç yok: slam_toolbox, araç "hareket etmedi"
        # sanıp taramaları atlamasın. Konumu tamamen tarama eşleştirme bulur.
        over = {"minimum_travel_distance": 0.0, "minimum_travel_heading": 0.0, "minimum_time_interval": 0.4}
    nodes = [
        Node(package="robot_state_publisher", executable="robot_state_publisher", name="robot_state_publisher",
             output="screen", parameters=[{"robot_description": urdf}]),
        Node(package="slam_toolbox", executable="async_slam_toolbox_node", name="slam_toolbox",
             output="screen", parameters=[os.path.join(HERE, "slam_toolbox.yaml"), over]),
    ]
    if rviz:
        nodes.append(Node(package="rviz2", executable="rviz2", name="rviz2", output="screen",
                          arguments=["-d", os.path.join(HERE, "agv.rviz")]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("enkoder", default_value="auto",
                              description="auto: kalibrasyon dosyası varsa enkoder kullanılır · true · false"),
        DeclareLaunchArgument("rviz", default_value="false", description="RViz'i de aç"),
        OpaqueFunction(function=_setup),
    ])
