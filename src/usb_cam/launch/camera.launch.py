"""完整系統 launch：啟動 usb_cam 相機節點及其他系統節點。"""
import os
import sys
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

# 把本目錄加進 sys.path 以匯入 camera_config.py
dir_path = os.path.dirname(os.path.realpath(__file__))
sys.path.append(dir_path)

try:
    from camera_config import CameraConfig, USB_CAM_DIR
    CAMERAS = [
        CameraConfig(
            name='camera1',
            param_path=Path(USB_CAM_DIR, 'config', 'params_1.yaml'),
        )
    ]
except ImportError:
    # 防呆：找不到 camera_config 時不要直接 crash，給空清單以便其他節點仍可啟動
    print("Warning: camera_config not found, using default params.")
    CAMERAS = []


def generate_launch_description():
    # ================================================================
    # 1) 相機節點（usb_cam）
    # ================================================================
    # save_dir 指向 usb_cam/config，作為 CameraSet.ini 的 fallback 寫入位置。
    camera_nodes = [
        Node(
            package='usb_cam',
            executable='usb_cam_node',
            output='screen',
            name=camera.name,
            namespace=(camera.namespace or ''),
            parameters=[
                str(camera.param_path),
                {'save_dir': '/home/iclab/ros2_kid_rl/src/usb_cam/config'},
            ],
            remappings=(camera.remappings or []),
        )
        for camera in CAMERAS
    ]

    # ================================================================
    # 2) 走路系統核心：與原 launch 相同
    # ================================================================
    # 馬達：預設 policy_node（driver_node 的全部功能＋RL policy）。測試期間要退回原本的 driver_node：
    #   ros2 launch usb_cam camera.launch.py driver:=classic
    classic = PythonExpression(["'", LaunchConfiguration('driver'), "' == 'classic'"])
    policy_node = Node(
        package='rl_control',
        executable='policy_node',
        name='policy_node',
        output='both',
        # numpy 預設開 8 個執行緒，在 Jetson 會空轉吃掉約 6 顆 CPU，一定要限制成 1
        additional_env={'PYTHONUNBUFFERED': '1', 'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'},
        parameters=[{'baudrate': 1000000}],
        condition=UnlessCondition(classic),
    )
    driver_node = Node(
        condition=IfCondition(classic),
        package='motor_control',
        executable='driver_node',
        name='dynamixel_driver',
        output='both',   # 螢幕 + ~/.ros/log/<launch>/launch.log
        additional_env={'PYTHONUNBUFFERED': '1'},   # print 立即寫出，log 才看得到
        parameters=[{'baudrate': 1000000}],
    )

    # 搖桿：沒接搖桿就只是等著；要按 △ 才會控制。不要開：joy:=false
    joy_node = Node(
        condition=IfCondition(PythonExpression(["'", LaunchConfiguration('joy'), "' == 'true' and '", LaunchConfiguration('driver'), "' != 'classic'"])),
        package='rl_control',
        executable='joy_node',
        name='joy_node',
        output='both',
        additional_env={'PYTHONUNBUFFERED': '1'},
    )

    walking_node = Node(
        package='walking',
        executable='walking_node',
        name='walking_strategy',
        output='both',   # 螢幕 + ~/.ros/log/<launch>/launch.log
        additional_env={'PYTHONUNBUFFERED': '1'},   # print 立即寫出，log 才看得到
    )

    motion_node = Node(
        package='motionpackage',
        executable='motionpackage',
        name='motion_strategy',
        output='both',   # 螢幕 + ~/.ros/log/<launch>/launch.log
        additional_env={'PYTHONUNBUFFERED': '1'},   # print 立即寫出，log 才看得到
        parameters=[{'location': 'ar'}],
    )

    sunified_sensor_node = Node(
        package='motionpackage',
        executable='switch',
        name='unified_sensor_node',
        output='screen',
        parameters=[
            {'port': '/dev/ttyACM0'},
            {'baud': 115200},
            {'pub_hz': 50.0},
        ],
    )

    web_bridge_node = Node(
        package='walking',
        executable='walking_web_bridge',
        name='walking_web_bridge',
        output='screen',
    )

    # ================================================================
    # 3) 影像處理 + 網頁
    # ================================================================
    image_node = Node(
        package='imageprocess',
        executable='image',
        name='image_node',
        output='screen',
    )

    web_video = Node(
        package='web_video_server',
        executable='web_video_server',
        name='web_video_server',
    )

    # 網頁按鈕通訊（Port 9090）— 全系統的單一通訊口
    rosbridge_node = Node(
        package='rosbridge_server',
        executable='rosbridge_websocket',
        name='rosbridge_websocket',
        parameters=[{'port': 9090, 'address': '0.0.0.0'}],
        output='screen',
    )

    actions = (
        camera_nodes
        + [policy_node, driver_node, joy_node, walking_node, motion_node, web_bridge_node, sunified_sensor_node]
        + [image_node, web_video, rosbridge_node]
    )

    ld = LaunchDescription()
    ld.add_action(DeclareLaunchArgument('driver', default_value='policy', description='policy 或 classic（原本的 driver_node）'))
    ld.add_action(DeclareLaunchArgument('joy', default_value='true', description='true／false：要不要開搖桿控制 RL 走路'))
    ld.add_action(GroupAction(actions=actions))
    return ld
