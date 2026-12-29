"""REAL_TEST_01 用：把 camera.launch.py 裡「不碰馬達」的節點全部開起來，當作 RL 的背景負載。

    ros2 launch ~/rl_test01/rl_load.launch.py

跟 ~/ros2_kid_rl 的 camera.launch.py 相比，少開三個：
  driver_node（馬達由 rl_deploy 的 policy_node_v3 控制，同時開會搶序列埠）
  motionpackage（這次不測動作）
  switch / IMU（rl_deploy 的 launch 自己會開）
walking_node 有開，但沒有 driver 會收它的指令，所以按網頁的走路也不會動。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('usb_cam')
    if 'ros2_kid_rl' not in os.path.realpath(share):
        raise RuntimeError(f'usb_cam 來自 {share}，不是 ros2_kid_rl —— source 的順序不對')
    unbuf = {'PYTHONUNBUFFERED': '1'}
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(share, 'launch', 'camera_only.launch.py'))),
        Node(package='walking', executable='walking_node', name='walking_strategy',
             output='screen', additional_env=unbuf),
        Node(package='walking', executable='walking_web_bridge', name='walking_web_bridge',
             output='screen', additional_env=unbuf),
        Node(package='imageprocess', executable='image', name='image_node',
             output='screen', additional_env=unbuf),
        Node(package='web_video_server', executable='web_video_server', name='web_video_server'),
        Node(package='rosbridge_server', executable='rosbridge_websocket', name='rosbridge_websocket',
             parameters=[{'port': 9090, 'address': '0.0.0.0'}], output='screen'),
    ])
