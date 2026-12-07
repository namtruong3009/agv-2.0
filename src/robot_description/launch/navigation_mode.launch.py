
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition, UnlessCondition

from nav2_common.launch import RewrittenYaml


def generate_launch_description():

    pkg_share = get_package_share_directory('robot_description')
    slam_toolbox_dir = get_package_share_directory('slam_toolbox')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')

    mapping = LaunchConfiguration('mapping')
    map_file = LaunchConfiguration('map_file')
    use_sim_time = LaunchConfiguration('use_sim_time')

    declare_mapping = DeclareLaunchArgument(
        'mapping',
        default_value='true',
        description='True: Mapping | False: Localization + Nav2'
    )

    declare_map_file = DeclareLaunchArgument(
        'map_file',
        default_value=os.path.expanduser(
            '~/xetuhanh/maps/agv_map_v2'
        ),
        description='Absolute path to serialized SLAM pose graph'
    )

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true'
    )

    slam_mapping_config = os.path.join(
        pkg_share, 'config', 'slam.yaml'
    )

    slam_localization_config = RewrittenYaml(
        source_file=os.path.join(
            pkg_share, 'config', 'slam_localization.yaml'
        ),
        param_rewrites={
            'map_file_name': map_file
        },
        convert_types=False
    )

    nav2_config = os.path.join(
        pkg_share, 'config', 'nav2_params.yaml'
    )

    # SLAM Mapping
    slam_mapping_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                slam_toolbox_dir,
                'launch',
                'online_async_launch.py'
            )
        ),
        condition=IfCondition(mapping),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'slam_params_file': slam_mapping_config
        }.items()
    )

    # SLAM Localization
    slam_localization_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                slam_toolbox_dir,
                'launch',
                'localization_launch.py'
            )
        ),
        condition=UnlessCondition(mapping),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'slam_params_file': slam_localization_config
        }.items()
    )

    # Navigation2
    nav2_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                nav2_bringup_dir,
                'launch',
                'navigation_launch.py'
            )
        ),
        condition=UnlessCondition(mapping),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': nav2_config
        }.items()
    )

    return LaunchDescription([
        declare_mapping,
        declare_map_file,
        declare_use_sim_time,
        slam_mapping_cmd,
        slam_localization_cmd,
        nav2_cmd
    ])
