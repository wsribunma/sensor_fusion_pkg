from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    fused_data_node = Node(
        package='sensor_fusion_pkg',
        executable='fused_data',
        name='fused_data_node',
        output='screen',
        parameters=[
            {
                # Topics
                'imu_topic': '/imu/data',
                'depth_topic': '/depth',
                'fused_vz_topic': '/vertical_velocity',

                # Kalman Filter Parameters
                'x0': 0.0,
                'p0': 1.0,
                'accel_noise_var': 0.5,
                'depth_noise_var': 0.25,

                # Robustness Parameters
                'min_dt': 1e-3,
                'max_dt': 1.0
            }
        ]
    )

    return LaunchDescription([
        fused_data_node
    ])