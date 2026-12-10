# ============================================================================
# 树莓派端 MPU6050 采集节点的启动文件
#
# 用法： ros2 launch vision_imu imu.launch.py
#
# 与 cam.launch.py 一样，这个文件只用于手动调试。正式运行走 systemd，
# 直接执行 install/vision_imu/lib/vision_imu/imu_node。
# ============================================================================
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    # 用替换量拼路径，不写死绝对路径：换机器、换用户名都不用改。
    params = PathJoinSubstitution(
        [FindPackageShare('vision_imu'), 'config', 'imu.yaml']
    )

    return LaunchDescription([
        Node(
            package='vision_imu',
            executable='imu_node',

            # 必须与 imu.yaml 的顶层键一致，否则参数整段被忽略
            name='vision_imu',

            output='screen',
            parameters=[params],
        ),
    ])
