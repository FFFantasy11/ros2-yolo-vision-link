# ============================================================================
# 树莓派端采集节点的启动文件
#
# 用法： ros2 launch vision_cam cam.launch.py
#
# 注意：开机自启**不走**这个文件。systemd 直接执行 install/vision_cam/lib/
#       vision_cam/cam_node —— 这样少一层 python 解释器，启动快 0.1s 左右，
#       而且日志由 journald 统一收，不需要 launch 的日志目录。
#       这个 launch 文件是给「手动调试 + 临时改参数」用的。
# ============================================================================
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    # 参数文件路径用「替换量」拼，而不是写死绝对路径：
    #   FindPackageShare('vision_cam') → install/vision_cam/share/vision_cam
    #   PathJoinSubstitution([...])    → 在启动那一刻才拼接成真实路径
    # 好处是换一台机器、换个用户名都不用改代码。
    params = PathJoinSubstitution(
        [FindPackageShare('vision_cam'), 'config', 'cam.yaml']
    )

    return LaunchDescription([
        Node(
            # package + executable 定位到 add_executable() 生成的那个程序
            package='vision_cam',
            executable='cam_node',

            # name 会覆盖节点内 rclcpp::init 时用的默认名。
            # 与 cam.yaml 的顶层键 vision_cam 必须一致，否则参数对不上：
            # yaml 是「按节点名匹配参数」的，名字不同则整段参数被忽略。
            name='vision_cam',

            # output='screen'：把节点日志直接打到终端，不用去翻 ~/.ros/log。
            # 自启时 systemd 用 StandardOutput=journal 达到同样效果。
            output='screen',

            # 传入参数文件（可以写多个，后面的覆盖前面的）
            parameters=[params],
        ),
    ])
