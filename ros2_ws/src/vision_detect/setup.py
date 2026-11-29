# ============================================================================
# vision_detect 的 Python 打包脚本（ament_python 类型的包）
#
# 编译期它不做任何编译，只负责把 Python 文件、配置、网页、launch 复制到
# ros2_ws/install/vision_detect/ 下面，并登记一个可执行入口 detect_node。
# ============================================================================
from setuptools import setup

package_name = 'vision_detect'

setup(
    # 包名，必须与 package.xml 的 <name> 一致
    name=package_name,
    version='1.0.0',

    # 要安装的 Python 包（就是与 setup.py 同级的 vision_detect/ 目录）。
    # 这个目录名决定了 import 路径：import vision_detect.detect_node
    packages=[package_name],

    # data_files：把非 Python 的文件也装进 install 空间。
    # 每一项是 (装到哪, [源文件列表])，路径都相对于 install/ 的 share 根。
    data_files=[
        # ① ament 索引文件。内容就一行包名，但少了它 ros2 run / ros2 pkg 都找不到包
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        # ② 包清单，会出现在 install/vision_detect/share/vision_detect/ 下
        ('share/' + package_name, ['package.xml']),
        # ③ 参数文件：节点启动时 --params-file 指向这里
        ('share/' + package_name + '/config', ['config/detect.yaml']),
        # ④ launch 文件，供 ros2 launch vision_detect detect.launch.py 使用
        ('share/' + package_name + '/launch', ['launch/detect.launch.py']),
        # ⑤ 前端页面：detect_node 启动时通过 get_package_share_directory() 定位它
        ('share/' + package_name + '/web', ['web/index.html']),
    ],

    # 安装依赖。只声明 setuptools 是因为 numpy/torch/ultralytics 装在一个独立的
    # venv 里（见 requirements.txt），不归 colcon 管——版本冲突风险太高。
    install_requires=['setuptools'],
    zip_safe=True,

    maintainer='FFFantasy11',
    maintainer_email='FFFantasy11@users.noreply.github.com',
    description='YOLOv8 实时检测 + 网页推流节点',
    license='MIT',
    tests_require=['pytest'],

    # 入口点：生成一个名为 detect_node 的可执行脚本，内容是
    #   from vision_detect.detect_node import main; main()
    # colcon 会把它放到 install/vision_detect/lib/vision_detect/detect_node。
    #
    # 注意这个脚本的 shebang 写死为系统 python3，而本节点需要 venv 里的
    # torch/ultralytics，所以启动时要显式用 venv 解释器去执行它：
    #   ~/venv/bin/python3 install/vision_detect/lib/vision_detect/detect_node
    entry_points={
        'console_scripts': [
            'detect_node = vision_detect.detect_node:main',
        ],
    },
)
