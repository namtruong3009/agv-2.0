"""Khởi chạy SLAM/Nav2, hỗ trợ vị trí khởi tạo tùy chọn trong hệ tọa độ map với kiểu dữ liệu xác định (góc tính bằng radian)."""
import atexit
import json
import math
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition, UnlessCondition
from nav2_common.launch import RewrittenYaml


def _remove_temp(path):
    try:
        os.unlink(path)
    except FileNotFoundError:
        pass


def _start_modes(context):
    pkg_share = get_package_share_directory('robot_description')
    slam_toolbox_dir = get_package_share_directory('slam_toolbox')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    mapping = LaunchConfiguration('mapping')
    map_file = LaunchConfiguration('map_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    initial_pose = LaunchConfiguration('initial_pose').perform(context)
    source_file = os.path.join(pkg_share, 'config', 'slam_localization.yaml')

    # Giữ cách ghi đè YAML hiện có khi nạp bản đồ thông thường. Với Auto Initial Pose,
    # dùng mảng số thực kiểu double trong YAML, không dùng chuỗi chứa '[x,y,yaw]'.
    if initial_pose and UnlessCondition(mapping).evaluate(context):
        pose = json.loads(initial_pose)
        if (not isinstance(pose, list) or len(pose) != 3 or
                any(type(v) not in (int, float) or not math.isfinite(v) for v in pose)):
            raise ValueError('initial_pose must contain three finite numbers [x,y,yaw_rad]')
        with open(source_file, encoding='utf-8') as stream:
            config = yaml.safe_load(stream)
        params = config['slam_toolbox']['ros__parameters']
        params['map_file_name'] = map_file.perform(context)
        params['map_start_pose'] = [float(v) for v in pose]
        params['map_start_at_dock'] = False
        with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8',
                prefix='agv_localization_', suffix='.yaml', delete=False) as stream:
            slam_localization_config = stream.name
            atexit.register(_remove_temp, slam_localization_config)
            yaml.safe_dump(config, stream, sort_keys=False)
        print(f'Auto Initial Pose: {params["map_start_pose"]}', flush=True)
    else:
        slam_localization_config = RewrittenYaml(
            source_file=source_file,
            param_rewrites={'map_file_name': map_file},
            convert_types=False
        )

    slam_mapping_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(slam_toolbox_dir, 'launch', 'online_async_launch.py')),
        condition=IfCondition(mapping),
        launch_arguments={'use_sim_time': use_sim_time,
                          'slam_params_file': os.path.join(pkg_share, 'config', 'slam.yaml')}.items()
    )
    slam_localization_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(slam_toolbox_dir, 'launch', 'localization_launch.py')),
        condition=UnlessCondition(mapping),
        launch_arguments={'use_sim_time': use_sim_time,
                          'slam_params_file': slam_localization_config}.items()
    )
    nav2_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_bringup_dir, 'launch', 'navigation_launch.py')),
        condition=UnlessCondition(mapping),
        launch_arguments={'use_sim_time': use_sim_time,
                          'params_file': os.path.join(pkg_share, 'config', 'nav2_params.yaml')}.items()
    )
    return [slam_mapping_cmd, slam_localization_cmd, nav2_cmd]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mapping', default_value='true',
                              description='True: Mapping | False: Localization + Nav2'),
        DeclareLaunchArgument('map_file', default_value=os.path.expanduser('~/xetuhanh/maps/agv_map_v2'),
                              description='Absolute path to serialized SLAM pose graph'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('initial_pose', default_value='',
                              description='Optional JSON array [x, y, yaw_rad] in map frame'),
        OpaqueFunction(function=_start_modes),
    ])
