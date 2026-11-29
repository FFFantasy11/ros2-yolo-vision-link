"""主机端检测节点的启动文件。

用法：
    ros2 launch vision_detect detect.launch.py
    ros2 launch vision_detect detect.launch.py python_exe:=/path/to/python3
    VISION_PYTHON=/path/to/python3 ros2 launch vision_detect detect.launch.py

— 为什么这里用 ExecuteProcess 而不是普通的 Node —
普通 Node(package=..., executable=...) 会让 ROS 2 去 install/.../lib/<包名>/
下找脚本并直接执行它。而那个脚本是 colcon 用 setuptools 生成的，首行 shebang
写死了 /usr/bin/python3（系统 Python）。

本节点需要 torch / ultralytics / cv2，它们装在独立的 venv 里（系统 Python 装不下
也不该装 torch，会污染 apt 环境）。用系统 Python 启动会直接 ImportError。

所以这里显式指定「用哪个解释器 + 执行哪个脚本」：
    /path/to/venv/bin/python3  install/.../lib/vision_detect/detect_node  --ros-args ...
解释器由 python_exe 这个 launch 参数决定，默认取环境变量 VISION_PYTHON。
"""
import os

# get_package_prefix   → .../install/vision_detect           （可执行脚本在这一侧）
# get_package_share_directory → .../install/vision_detect/share/vision_detect（数据文件在这一侧）
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    # 声明成「替换量」而不是普通字符串：用户在命令行写 python_exe:=xxx 时能生效
    python_exe = LaunchConfiguration('python_exe')

    # 参数文件的真实路径（这里直接求值，因为它在启动前就确定了）
    params = os.path.join(
        get_package_share_directory('vision_detect'), 'config', 'detect.yaml'
    )

    # 被执行的脚本的绝对路径
    exe = os.path.join(
        get_package_prefix('vision_detect'), 'lib', 'vision_detect', 'detect_node'
    )

    return LaunchDescription([
        # 声明参数：默认值优先取 VISION_PYTHON 环境变量，没有再退回 ~/venv/bin/python3。
        # 这样脚本化部署（start_detect.sh 里 export VISION_PYTHON）和手动执行都能工作，
        # 而别人把 venv 建在别处时也不用改代码。
        DeclareLaunchArgument(
            'python_exe',
            default_value=os.environ.get(
                'VISION_PYTHON', os.path.expanduser('~/venv/bin/python3')
            ),
            description='带 ultralytics/torch 的解释器（可用 VISION_PYTHON 环境变量覆盖）',
        ),
        # 直接 fork 一个进程执行命令，绕过 ros2 run 的解释器假设。
        # --ros-args --params-file 是 ROS 2 的标准传参语法，节点侧用
        #   declare_parameter(...)  声明的名字会从 yaml 里取值。
        ExecuteProcess(
            cmd=[python_exe, exe, '--ros-args', '--params-file', params],
            output='screen',   # 节点日志直接打屏，方便看启动期报错
        ),
    ])
