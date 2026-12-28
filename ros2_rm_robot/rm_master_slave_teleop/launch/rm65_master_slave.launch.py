"""RM65 / RML63 III 主从遥操作系统的 ROS 2 Launch 入口。

运行方式示例：
    ros2 launch rm_master_slave_teleop rm65_master_slave.launch.py

这个文件不是按普通 Python 脚本直接执行的；``ros2 launch`` 会导入它，并调用
``generate_launch_description()``。函数返回的 ``LaunchDescription`` 描述了要声明的
启动参数和要创建的节点，ROS 2 Launch 服务随后按该描述执行这些动作。
"""

# Python 标准库：这里只用 os.path.join 跨平台拼接文件路径。
import os

# ament 索引保存已安装 ROS 2 包的 share 目录位置。不要在 launch 文件中写死
# ``src/...`` 路径，否则包安装后或换工作区后会找不到资源。
from ament_index_python.packages import get_package_share_directory
# LaunchDescription 是整个 launch 文件最终返回的“动作列表”容器。
from launch import LaunchDescription
# DeclareLaunchArgument 声明可由命令行以 ``参数名:=值`` 覆盖的启动参数。
from launch.actions import DeclareLaunchArgument, OpaqueFunction
# IfCondition 根据一个布尔表达式决定是否执行某个 Action（这里用于决定是否启动 RViz）。
from launch.conditions import IfCondition
# Command：在 launch 执行阶段运行外部命令，并把标准输出作为替换结果。
# FindExecutable：从 PATH 中查找可执行文件。
# LaunchConfiguration：引用某个 launch 参数；它是延迟求值对象，不是当前 Python 值。
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
# launch_ros 的 Node Action 用于描述要启动的 ROS 2 节点。
from launch_ros.actions import Node
# ParameterValue 可显式指定 ROS 参数类型，避免字符串 "false" 被当成真值字符串。
from launch_ros.parameter_descriptions import ParameterValue


def _launch_nodes(context):
    package_share = get_package_share_directory("rm_master_slave_teleop")
    description_share = get_package_share_directory("rm_description")
    rml63 = LaunchConfiguration("robot_model").perform(context) == "rml63_iii_6fb"
    if rml63:
        moveit_share = get_package_share_directory("rm_63_config")
        model_file = "rml_63.urdf.xacro"
        semantic_file = "rml_63_description.srdf"
        model_args = " base_type:=base_link_III link6_type:=Link6_6fb"
    else:
        moveit_share = get_package_share_directory("rm_65_config")
        model_file = "rm_65.urdf.xacro"
        semantic_file = "rm_65_description.srdf"
        model_args = " link6_type:=Link6_6fb"

    model_path = os.path.join(description_share, "urdf", model_file)
    semantic_path = os.path.join(moveit_share, "config", semantic_file)
    config_path = os.path.join(package_share, "config", "rm65_teleop.yaml")
    rviz_path = os.path.join(package_share, "rviz", "rm65_master_slave.rviz")
    bridge_config = LaunchConfiguration("bridge_config").perform(context)
    if rml63:
        bridge_parameters = [
            config_path,
            os.path.join(package_share, "config", "rml63_iii_6fb_teleop.yaml"),
        ]
        if bridge_config:
            bridge_parameters.append(bridge_config)
    else:
        bridge_parameters = [bridge_config or config_path]

    robot_description = ParameterValue(
        Command([FindExecutable(name="xacro"), " ", model_path, model_args]),
        value_type=str,
    )

    # SRDF 本身不需要 Xacro 展开，所以在生成 LaunchDescription 时直接读成字符串。
    # with 语句保证读取完成或发生异常后文件句柄都会关闭。
    with open(semantic_path, "r", encoding="utf-8") as semantic_file:
        robot_description_semantic = semantic_file.read()

    # LaunchConfiguration 不是 "dry_run"/False 之类的立即值，而是延迟替换对象。
    # 真正的值要到 LaunchDescription 执行、命令行覆盖参数解析完毕后才确定。
    output_mode = LaunchConfiguration("output_mode")
    allow_hardware_output = LaunchConfiguration("allow_hardware_output")
    canfd_abg_enabled = LaunchConfiguration("canfd_abg_enabled")
    start_rviz = LaunchConfiguration("start_rviz")
    start_master = LaunchConfiguration("start_master")

    # 启动虚拟“主臂”模型的 robot_state_publisher。
    # namespace + name 组成完整节点名：
    #   /rm_teleop/master/robot_state_publisher
    master_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        namespace="rm_teleop/master",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            {
                # 用当前机型的 URDF 根据虚拟主臂关节角发布 TF。
                "robot_description": robot_description,
                # 给该模型发布的全部 TF frame 加 master/ 前缀，避免与真实臂 TF 重名。
                "frame_prefix": "master/",
            }
        ],
        # 把节点默认订阅的相对话题 joint_states 重映射到虚拟主臂关节状态。
        # 元组格式是 (原名称, 新名称)；以 / 开头的新名称是绝对话题名。
        remappings=[("joint_states", "/rm_teleop/master/joint_states")],
    )

    # 遥操作桥：接收真实关节反馈和虚拟主臂目标，并按 output_mode 选择输出后端。
    bridge = Node(
        package="rm_master_slave_teleop",
        executable="rm_teleop_bridge",
        name="rm_teleop_bridge",
        output="screen",
        parameters=[
            # 参数列表按顺序合并。先加载 YAML 中 rm_teleop_bridge.ros__parameters，
            # 再用下面的字典覆盖/补充同名参数。因此命令行 launch 参数会覆盖 YAML
            # 里的 output_mode 和 allow_hardware_output 默认值。
            *bridge_parameters,
            {
                "robot_description": robot_description,
                "robot_description_semantic": robot_description_semantic,
                "output_mode": output_mode,
                "canfd_abg_enabled": ParameterValue(canfd_abg_enabled, value_type=bool),
                # LaunchConfiguration 通常解析为文本；显式转换为 bool，确保 C++ 节点的
                # declare_parameter<bool>() 收到真正的布尔参数，而不是字符串。
                "allow_hardware_output": ParameterValue(
                    allow_hardware_output, value_type=bool
                ),
                "require_physical_master_ready": ParameterValue(
                    LaunchConfiguration("require_physical_master_ready"), value_type=bool
                ),
            },
        ],
    )

    # RViz 关节主控节点：用真实 /joint_states 初始化虚拟主臂，在 RViz 中生成交互标记，
    # 并向桥发布 /rm_teleop/master/target。它不是硬件驱动节点。
    master = Node(
        package="rm_master_slave_teleop",
        executable="rm_rviz_joint_master",
        name="rm_rviz_joint_master",
        output="screen",
        condition=IfCondition(start_master),
        parameters=[
            # 同样先读取本节点在 YAML 中的参数，再补充运动学/语义模型字符串。
            config_path,
            {
                "robot_description": robot_description,
                "robot_description_semantic": robot_description_semantic,
            },
        ],
    )

    # RViz 是可选节点。arguments 对应命令行参数：rviz2 -d <配置文件>。
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rm_master_slave_rviz",
        output="screen",
        arguments=["-d", rviz_path],
        # start_rviz:=false 时整个 Node Action 被跳过，而不是启动后再隐藏窗口。
        condition=IfCondition(start_rviz),
    )

    nodes = [master_state_publisher, bridge, master, rviz]
    if rml63:
        display_feedback = LaunchConfiguration("start_feedback_model")
        nodes.extend([
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="rml63_feedback_state_publisher",
                parameters=[{
                    "robot_description": robot_description,
                    # The unloaded baseline rejects feedback TF older than 40 ms.
                    "publish_frequency": 100.0,
                }],
                condition=IfCondition(display_feedback),
            ),
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="rml63_master_display_offset",
                arguments=[
                    "--x", "-1.0", "--y", "0", "--z", "0",
                    "--roll", "0", "--pitch", "0", "--yaw", "0",
                    "--frame-id", "base_link", "--child-frame-id", "master/base_link",
                ],
                condition=IfCondition(display_feedback),
            ),
        ])
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "robot_model", default_value="rml63_iii_6fb",
            choices=["rml63_iii_6fb"],
            description="Robot geometry and bridge joint limits.",
        ),
        DeclareLaunchArgument(
            "output_mode", default_value="dry_run",
            choices=["dry_run", "trajectory_action", "canfd_stream"],
            description="Backend selected by the bridge; dry_run cannot move hardware.",
        ),
        DeclareLaunchArgument(
            "allow_hardware_output", default_value="false", choices=["true", "false"],
            description="First hardware interlock; service enable is still required.",
        ),
        DeclareLaunchArgument("start_rviz", default_value="true"),
        DeclareLaunchArgument("start_master", default_value="true"),
        DeclareLaunchArgument(
            "require_physical_master_ready", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument(
            "start_feedback_model", default_value="true",
            description="Publish the slave URDF and RViz display offset for RML63.",
        ),
        DeclareLaunchArgument(
            "bridge_config", default_value="",
            description="Custom bridge YAML. Applied over the model defaults for RML63.",
        ),
        DeclareLaunchArgument(
            "canfd_abg_enabled", default_value="false", choices=["true", "false"],
            description="Enable bounded ABG master target prediction in CANFD mode.",
        ),
        OpaqueFunction(function=_launch_nodes),
    ])
