from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    pointcloud_topic = (
        '/world/village/model/x500_lidar_3d_penta_0/'
        'link/link/sensor/lidar_3d_v1/scan/points'
    )

    return LaunchDescription([
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=[
                pointcloud_topic
                + '@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
                '--ros-args',
                '-r',
                pointcloud_topic + ':=/drone/lidar/points',
            ],
            output='screen',
        )
    ])
