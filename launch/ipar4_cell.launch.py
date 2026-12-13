"""Launch the Industry 4.0 cyber-physical AGV intralogistics cell."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """Create the launch description for the 3-node AGV cell."""
    odom_noise_arg = DeclareLaunchArgument(
        'odom_noise_std',
        default_value='0.008',
        description='Gaussian odometry noise standard deviation [m].',
    )
    obstacle_noise_arg = DeclareLaunchArgument(
        'obstacle_noise_std',
        default_value='0.015',
        description='Gaussian obstacle distance noise standard deviation [m].',
    )
    obstacle_pos_arg = DeclareLaunchArgument(
        'obstacle_position_m',
        default_value='4.6',
        description='Simulated obstacle position along the aisle [m].',
    )
    obstacle_appear_arg = DeclareLaunchArgument(
        'obstacle_appear_s',
        default_value='-1.0',
        description='Time when obstacle appears [s] (<0 disables obstacle).',
    )
    obstacle_clear_arg = DeclareLaunchArgument(
        'obstacle_clear_s',
        default_value='-1.0',
        description='Time when obstacle clears [s].',
    )
    fault_inject_arg = DeclareLaunchArgument(
        'fault_inject_after_s',
        default_value='-1.0',
        description='Time after which sensor fault is injected [s] (<0 disables).',
    )
    fault_clear_arg = DeclareLaunchArgument(
        'fault_clear_after_s',
        default_value='-1.0',
        description='Time after which injected sensor fault clears [s] (<0 permanent).',
    )
    fault_target_arg = DeclareLaunchArgument(
        'fault_target',
        default_value='obstacle',
        description='Sensor stream affected by fault injection (odom|obstacle|both).',
    )

    return LaunchDescription([
        odom_noise_arg,
        obstacle_noise_arg,
        obstacle_pos_arg,
        obstacle_appear_arg,
        obstacle_clear_arg,
        fault_inject_arg,
        fault_clear_arg,
        fault_target_arg,
        Node(
            package='san_de9_ipar4',
            executable='agv_simulator',
            name='agv_simulator',
            output='screen',
            parameters=[{
                'publish_rate_hz': 20.0,
                'odom_noise_std': LaunchConfiguration('odom_noise_std'),
                'obstacle_noise_std': LaunchConfiguration('obstacle_noise_std'),
                'obstacle_position_m': LaunchConfiguration('obstacle_position_m'),
                'obstacle_appear_s': LaunchConfiguration('obstacle_appear_s'),
                'obstacle_clear_s': LaunchConfiguration('obstacle_clear_s'),
                'fault_inject_after_s': LaunchConfiguration('fault_inject_after_s'),
                'fault_clear_after_s': LaunchConfiguration('fault_clear_after_s'),
                'fault_target': LaunchConfiguration('fault_target'),
                'random_seed': 42,
            }],
        ),
        Node(
            package='san_de9_ipar4',
            executable='agv_controller',
            name='agv_controller',
            output='screen',
            parameters=[{
                'stations': [2.5, 5.5, 8.0],
                'control_rate_hz': 20.0,
                'kp': 0.85,
                'max_speed': 1.0,
                'slowdown_speed': 0.35,
                'goal_tolerance_m': 0.06,
                'slowdown_zone_m': 1.60,
                'stop_zone_m': 0.75,
                'hysteresis_m': 0.09,
                'watchdog_timeout_s': 0.35,
            }],
        ),
        Node(
            package='san_de9_ipar4',
            executable='cell_supervisor',
            name='cell_supervisor',
            output='screen',
        ),
    ])
