import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder
import xacro
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource

from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    # Package names
    package_name_moveit_config = 'rehab_arm_robot_moveit_config'
    package_name_des = 'rehab_arm_robot'

    # Paths
    pkg_share_moveit_config = FindPackageShare(package=package_name_moveit_config).find(package_name_moveit_config)
    pkg_share_name_des = FindPackageShare(package=package_name_des).find(package_name_des)
    urdf_file_path = os.path.join(pkg_share_moveit_config, 'config', 'rehab_arm_robot.urdf.xacro')
    srdf_model_path = os.path.join(pkg_share_moveit_config, 'config', 'rehab_arm_robot.srdf')
    moveit_controllers_file_path = os.path.join(pkg_share_moveit_config, 'config', 'moveit_controllers.yaml')
    joint_limits_file_path = os.path.join(pkg_share_moveit_config, 'config', 'joint_limits.yaml')
    kinematics_file_path = os.path.join(pkg_share_moveit_config, 'config', 'kinematics.yaml')
    rviz_config_file = os.path.join(pkg_share_moveit_config, 'config', 'moveit.rviz')
    rehab_controller_yaml = os.path.join(pkg_share_moveit_config, 'config', 'rehab_controller.yaml')
    sensors_3d_file_path = os.path.join(pkg_share_moveit_config, 'config', 'sensors_3d.yaml')

    # Launch args
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_rviz = LaunchConfiguration('use_rviz')
    camera_name = LaunchConfiguration('camera_name')

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        name='use_sim_time', default_value='false',
        description='Use simulation clock if true')

    declare_use_rviz_cmd = DeclareLaunchArgument(
        name='use_rviz', default_value='true',
        description='Whether to start RViz')

    declare_camera_name_cmd = DeclareLaunchArgument(
        name='camera_name', default_value='d435_i',
        description='Name of the camera')

    # Parse xacro to robot_description
    robot_description_content = xacro.process_file(urdf_file_path).toxml()
    robot_description = {'robot_description': robot_description_content}

    # Build moveit config
    moveit_config = (
        MoveItConfigsBuilder("rehab_arm_robot", package_name=package_name_moveit_config)
        .robot_description(file_path=urdf_file_path)
        .robot_description_semantic(file_path=srdf_model_path)
        .trajectory_execution(file_path=moveit_controllers_file_path)
        .robot_description_kinematics(file_path=kinematics_file_path)
        .joint_limits(file_path=joint_limits_file_path)
        .planning_pipelines(pipelines=["ompl"], default_planning_pipeline="ompl")
        .sensors_3d(file_path=sensors_3d_file_path)
        .to_moveit_configs()
    
    )

    # # RealSense camera launch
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

    # Nodes
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[robot_description, {'use_sim_time': use_sim_time}]
    )

    # ... (các phần khác của file launch của bạn)



    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        output="both",
        parameters=[robot_description, rehab_controller_yaml]
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster"],
        output="screen"
    )

    trajectory_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "rehab_arm_moveit_controller",
            "--param-file", rehab_controller_yaml
        ],
        output="screen"
    )

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            robot_description,
            {'use_sim_time': use_sim_time},
            {'trajectory_execution.allowed_execution_duration_scaling': 2.0},
            {'trajectory_execution.allowed_goal_duration_margin': 2.0}
        ]
    )

    rviz_node = Node(
        condition=IfCondition(use_rviz),
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_config_file],
        output="screen",
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
        ]
    )

    exit_event_handler = RegisterEventHandler(
        condition=IfCondition(use_rviz),
        event_handler=OnProcessExit(
            target_action=rviz_node,
            on_exit=EmitEvent(event=Shutdown(reason='RViz exited')),
        ),
    )

    # Launch description
    ld = LaunchDescription()
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_use_rviz_cmd)
    ld.add_action(declare_camera_name_cmd)
    ld.add_action(realsense_launch)
    # ld.add_action(octomap_mapping_launch)
    ld.add_action(static_map_to_world)
    ld.add_action(robot_state_publisher)
    ld.add_action(ros2_control_node)
    ld.add_action(joint_state_broadcaster_spawner)
    ld.add_action(trajectory_controller_spawner)
    ld.add_action(move_group_node)
    ld.add_action(rviz_node)
    ld.add_action(exit_event_handler)

    return ld