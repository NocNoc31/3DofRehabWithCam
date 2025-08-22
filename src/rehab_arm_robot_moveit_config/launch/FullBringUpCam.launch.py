import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder
import yaml
from launch.actions import TimerAction
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    package_name_moveit_config = 'rehab_arm_robot_moveit_config'
    pkg_share_moveit_config = FindPackageShare(package=package_name_moveit_config).find(package_name_moveit_config)
    
    joint_limits_file_path = os.path.join(pkg_share_moveit_config, 'config', 'joint_limits.yaml')
    kinematics_file_path = os.path.join(pkg_share_moveit_config, 'config', 'kinematics.yaml')
    sensors_3d_file_path = os.path.join(pkg_share_moveit_config, 'config', 'sensors_3d.yaml')
    camera_name = LaunchConfiguration('camera_name')

    # Tham số: file vị trí ban đầu của khớp
    initial_positions_file_arg = DeclareLaunchArgument(
        "initial_positions_file",
        default_value=os.path.join(
            get_package_share_directory("rehab_arm_robot_moveit_config"),
            "config",
            "initial_positions.yaml"
        ),
        description="Path to the initial joint positions YAML file"
    )

    moveit_config = (
        MoveItConfigsBuilder("rehab_arm_robot", package_name="rehab_arm_robot_moveit_config")
        .robot_description(
            file_path="config/rehab_arm_robot.urdf.xacro",
            mappings={"initial_positions_file": LaunchConfiguration("initial_positions_file")}
        )
        .robot_description_semantic(file_path="config/rehab_arm_robot.srdf")
        .trajectory_execution(file_path="config/ros2_controllers.yaml")
        .robot_description_kinematics(file_path=kinematics_file_path)
        .joint_limits(file_path=joint_limits_file_path)
        .planning_pipelines(pipelines=["ompl"], default_planning_pipeline="ompl")
        .sensors_3d(file_path=sensors_3d_file_path)
        .to_moveit_configs()
    )


    # Build moveit_config từ MoveItConfigsBuilder
    
    #--- giai nen file moveit_controllers.yaml
    # Đọc file moveit_controllers.yaml và lấy dict move_group
    moveit_controller_yaml_file = os.path.join(
        get_package_share_directory("rehab_arm_robot_moveit_config"),
        "config",
        "moveit_controllers.yaml"
    )

    with open(moveit_controller_yaml_file, 'r') as f:
        # moveit_controller_yaml = yaml.safe_load(f)
        full_yaml = yaml.safe_load(f)
        moveit_controller_yaml = full_yaml.get("move_group", {})

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.trajectory_execution,
            moveit_config.sensors_3d,
            moveit_controller_yaml  # ✅ truyền dict chứ không truyền string path
        ]
    )
    #---
    declare_camera_name_cmd = DeclareLaunchArgument(
        name='camera_name', default_value='d435_i',
        description='Name of the camera')

    rviz_config = os.path.join(
        get_package_share_directory("rehab_arm_robot_moveit_config"),
        "config",
        "moveit.rviz"
    )
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.planning_pipelines,
            moveit_config.robot_description_kinematics
        ]
    )

    static_tf_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_transform_publisher",
        output="screen",
        arguments=["0.0", "0.0", "0.0", "0.0", "0.0", "0.0", "world", "base_link"]
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[moveit_config.robot_description]
    )

    ros2_controllers_path = os.path.join(
        get_package_share_directory("rehab_arm_robot_moveit_config"),
        "config",
        "ros2_controllers.yaml"
    )

    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[moveit_config.robot_description, ros2_controllers_path],
        output="screen",
        arguments=["--ros-args", "--log-level", "debug"]
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
        output="screen"
    )

    rehab_arm_moveit_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["rehab_arm_moveit_controller", "--controller-manager", "/controller_manager"],
        output="screen"
    )

    delayed_controllers = TimerAction(
    period=5.0,  # Delay in seconds
    actions=[
        joint_state_broadcaster_spawner,
        rehab_arm_moveit_controller_spawner
    ]
    )

    realsense_launch = Node(
        package="realsense2_camera",
        executable="realsense2_camera_node",
        name='camera',
        parameters=[
            {'pointcloud.enable': True},
            {'align_depth.enable': True},
            {'depth_module.profile': '320x240x30'}, # Hoặc '320x240x30' nếu cần
            {'color_module.profile': '320x240x30'}, # Hoặc '320x240x30' nếu cần
            {'publish_tf': True},
            {'camera_base_frame': 'camera_link'},
            # --- Các tham số để tắt IMU ---
            {'enable_accel': False}, # Tắt gia tốc kế
            {'enable_gyro': False}   # Tắt con quay hồi chuyển
            # -----------------------------
        ],
        output='screen',
    )

    static_map_to_world = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_world_broadcaster',
        output='log',
        arguments=['0', '0', '0', '0', '0', '0', 'map', 'world'] # x y z yaw pitch roll parent_frame child_frame
    )

    

    return LaunchDescription([
        initial_positions_file_arg, 
        declare_camera_name_cmd,
        realsense_launch,
        # static_tf_node,
        static_map_to_world,
        robot_state_publisher,
        ros2_control_node,
        # joint_state_broadcaster_spawner,
        # rehab_arm_moveit_controller_spawner
        delayed_controllers,
        move_group_node,
        rviz_node
    ])

