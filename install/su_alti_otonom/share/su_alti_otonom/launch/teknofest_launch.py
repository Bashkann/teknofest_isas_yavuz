import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg = get_package_share_directory('su_alti_otonom')
    world = os.path.join(pkg, 'worlds', 'parkur.world')

    # -s = server only (GUI yok, çok daha hafif)
    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-r', world],
        output='screen'
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_ros_bridge',
        arguments=[
            '/teknofest/kamera@sensor_msgs/msg/Image[gz.msgs.Image',
            '/teknofest/sonar@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/teknofest/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
        ],
        output='screen'
    )

    goruntu = Node(
        package='su_alti_otonom',
        executable='goruntu_isleme',
        name='goruntu_isleme',
        output='screen'
    )

    derinlik = Node(
        package='su_alti_otonom',
        executable='derinlik_kontrol',
        name='derinlik_kontrol',
        output='screen'
    )

    surus = Node(
        package='su_alti_otonom',
        executable='otonom_surus',
        name='otonom_surus',
        output='screen'
    )

    gorev = TimerAction(period=5.0, actions=[
        Node(
            package='su_alti_otonom',
            executable='gorev_kontrol',
            name='gorev_kontrol',
            output='screen'
        )
    ])

    dalga = Node(package='su_alti_otonom', executable='dalga_sim', name='dalga_sim', output='screen')

    return LaunchDescription([gazebo, bridge, goruntu, derinlik, surus, gorev, dalga])
