import os
import sys
import tempfile
import subprocess
import xml.etree.ElementTree as ET

from pathlib import Path

import xacro
import yaml

from ament_index_python.packages import get_package_share_directory

import launch.logging
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import (
    PythonLaunchDescriptionSource
)
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode


# The simulation starts paused and the controller_manager only runs
# its update loop (where controllers are activated) while Gazebo is
# playing. Keep the spawners waiting until Play is pressed instead of
# failing after the default 5 s switch timeout.
SPAWNER_ARGS = [
    '--controller-manager', '/controller_manager',
    '--controller-manager-timeout', '120',
    '--switch-timeout', '3600',
    '--service-call-timeout', '3610'
]


def ensure_no_running_gazebo():
    """
    A leftover Gazebo server shares the world name and the
    /controller_manager node name with the new one, so spawning and
    ros2 control calls would reach either instance at random.
    """

    result = subprocess.run(
        # Anchored: Gazebo processes are titled "ign gazebo ...";
        # avoids matching shells that merely mention the name
        ['pgrep', '-f', '^ign gazebo'],
        capture_output=True, text=True
    )

    # Instances in another ROS domain / Gazebo partition do not
    # interfere, so only those sharing ours are a conflict
    keys = ('ROS_DOMAIN_ID', 'IGN_PARTITION')
    ours = {key: os.environ.get(key, '') for key in keys}

    pids = []

    for pid in result.stdout.split():

        try:
            raw = Path(f'/proc/{pid}/environ').read_bytes()
        except OSError:
            continue

        env = dict(
            item.split(b'=', 1)
            for item in raw.split(b'\0') if b'=' in item
        )

        theirs = {
            key: env.get(key.encode(), b'').decode()
            for key in keys
        }

        if theirs == ours:
            pids.append(pid)

    if pids:
        raise RuntimeError(
            'Gazebo is already running (PIDs: '
            f'{" ".join(pids)}). Stop it first: '
            f'kill {" ".join(pids)}'
        )


def warn_if_dds_not_local():
    """
    install/setup.bash keeps DDS on loopback (agility_gazebo env hook).
    A terminal sourced before that hook existed talks over the network
    instead and cannot see terminals that have it (and vice versa).
    """

    if not os.environ.get('CYCLONEDDS_URI'):
        launch.logging.get_logger('agility_gazebo').warning(
            'CYCLONEDDS_URI is not set: this terminal sourced the '
            'workspace before the local DDS setup existed. Run '
            '"source install/setup.bash" again, or other terminals '
            '(teleop, ros2 CLI) will not see this simulation.'
        )


def launch_setup(context):

    ensure_no_running_gazebo()
    warn_if_dds_not_local()

    gazebo_dir = Path(
        get_package_share_directory('agility_gazebo')
    )

    control_dir = Path(
        get_package_share_directory('agility_control')
    )

    description_dir = Path(
        get_package_share_directory(
            'openarmx_integrated_description'
        )
    )

    # Robot configuration
    robot_name = LaunchConfiguration(
        'robot_name'
    ).perform(context)

    x = LaunchConfiguration('x').perform(context)
    y = LaunchConfiguration('y').perform(context)
    z = LaunchConfiguration('z').perform(context)
    yaw = LaunchConfiguration('yaw').perform(context)
    slam_mode = LaunchConfiguration('slam').perform(context)
    use_nav = LaunchConfiguration('nav').perform(context).lower() in (
        'true', '1', 'yes')

    # Nav2 needs map -> odom: localize in the saved map unless a SLAM mode
    # was chosen (slam:=mapping navigates while mapping)
    if use_nav and slam_mode == 'none':
        slam_mode = 'localization'

    use_slam = slam_mode != 'none'

    # Fail before starting Gazebo if the map to localize in is missing
    # (slam.launch.py checks it again when used on its own)
    if slam_mode == 'localization':
        map_path = LaunchConfiguration('map').perform(context) or str(
            Path(get_package_share_directory('agility_navigation'))
            / 'maps' / LaunchConfiguration('world').perform(context))

        if not Path(map_path + '.posegraph').is_file():
            raise RuntimeError(
                f'No saved map at {map_path}.posegraph. Build one with '
                'slam:=mapping and save it with "ros2 run '
                'agility_navigation save_map.py" (then colcon build), or '
                'pass map:=<path without extension>.')
    collision = LaunchConfiguration('collision').perform(context)
    use_cameras = LaunchConfiguration('cameras').perform(context).lower() in (
        'true', '1', 'yes')

    controllers_file = control_dir / 'config' / 'controllers.yaml'
    sensors_file = gazebo_dir / 'config' / 'sensors.yaml'
    bridge_file = gazebo_dir / 'config' / 'ros_gz_bridge.yaml'

    # Temporary simulation files
    output_dir = Path(
        tempfile.mkdtemp(prefix='agility_sim_')
    )

    original_urdf = output_dir / 'agility.urdf'
    prepared_urdf = output_dir / 'agility_prepared.urdf'
    control_urdf = output_dir / 'agility_control.urdf'
    simulation_urdf = output_dir / 'agility_sim.urdf'
    simulation_sdf = output_dir / 'agility_sim.sdf'

    # Generate original URDF from Xacro
    xacro_file = (
        description_dir
        / 'urdf'
        / 'openarmx_integrated_robot.urdf.xacro'
    )

    original_urdf.write_text(
        xacro.process_file(str(xacro_file)).toxml(),
        encoding='utf-8'
    )

    # Apply simulation corrections
    subprocess.run([
        sys.executable,
        str(gazebo_dir / 'scripts' / 'prepare_urdf.py'),
        '--input', str(original_urdf),
        '--output', str(prepared_urdf),
        '--collision', collision
    ], check=True)

    # Add simulated ros2_control and the Gazebo plugin
    subprocess.run([
        sys.executable,
        str(control_dir / 'scripts' / 'add_sim_control.py'),
        '--input', str(prepared_urdf),
        '--output', str(control_urdf),
        '--controllers', str(controllers_file)
    ], check=True)

    # Add the simulated sensors of config/sensors.yaml
    subprocess.run([
        sys.executable,
        str(gazebo_dir / 'scripts' / 'add_sim_sensors.py'),
        '--input', str(control_urdf),
        '--output', str(simulation_urdf),
        '--sensors', str(sensors_file),
        # cameras:=false leaves the RGB-D cameras out (rendering cost)
        *([] if use_cameras else ['--disable-type', 'rgbd_camera'])
    ], check=True)

    # Convert URDF to SDF
    with simulation_sdf.open('w') as sdf_file:

        subprocess.run([
            'ign', 'sdf', '-p', str(simulation_urdf)
        ], stdout=sdf_file, check=True)

    # Validate SDF
    subprocess.run([
        'ign', 'sdf', '-k', str(simulation_sdf)
    ], check=True)

    # Ensure that no movable joints were lost
    urdf_root = ET.parse(simulation_urdf).getroot()
    sdf_root = ET.parse(simulation_sdf).getroot()

    urdf_joints = {
        joint.get('name')
        for joint in urdf_root.findall('joint')
        if joint.get('type') != 'fixed'
    }

    sdf_joints = {
        joint.get('name')
        for joint in sdf_root.iter('joint')
        if joint.get('type') != 'fixed'
    }

    missing_joints = urdf_joints - sdf_joints

    if missing_joints:
        raise RuntimeError(
            f'Missing joints: {missing_joints}'
        )

    # Start Gazebo
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(gazebo_dir / 'launch' / 'gazebo.launch.py')
        ),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'headless': LaunchConfiguration('headless'),
            'run': LaunchConfiguration('run')
        }.items()
    )

    # Publishes TF and provides robot_description to the
    # gz_ros2_control plugin (same corrected URDF as the SDF)
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': simulation_urdf.read_text(
                encoding='utf-8'
            ),
            'use_sim_time': True
        }]
    )

    # Gazebo -> ROS topics (clock and sensors), see config/ros_gz_bridge.yaml
    ros_gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        parameters=[{'config_file': str(bridge_file)}]
    )

    # Spawn robot
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_agility',
        output='screen',
        arguments=[
            '-world', 'agility_world',
            '-name', robot_name,
            '-file', str(simulation_sdf),
            '-x', x,
            '-y', y,
            '-z', z,
            '-Y', yaw
        ]
    )

    # Controllers: the controller_manager is created by the
    # plugin when the robot is inserted, so wait for the spawn
    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        output='screen',
        arguments=[
            'joint_state_broadcaster',
            *SPAWNER_ARGS
        ]
    )

    motion_controllers = Node(
        package='controller_manager',
        executable='spawner',
        output='screen',
        arguments=[
            'head_controller',
            'lift_controller',
            'left_arm_controller',
            'right_arm_controller',
            'left_gripper_controller',
            'right_gripper_controller',
            'steering_controller',
            'wheel_controller',
            *SPAWNER_ARGS
        ]
    )

    # Optional RViz2: robot model and lidar point cloud on simulation time
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='log',
        # With SLAM the map frame is the fixed one
        arguments=['-d', str(gazebo_dir / 'rviz' / 'simulation.rviz'),
                   '-f', 'map' if use_slam else 'odom'],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz'))
    )

    # Optional camera point clouds, built from depth + camera_info in the
    # optical frame (the Gazebo cloud uses the wrong frame, see
    # config/ros_gz_bridge.yaml)
    sensors = yaml.safe_load(sensors_file.read_text()) or {}
    cameras = [
        name for name, sensor in sensors.items()
        if name != 'frames' and sensor.get('enabled', True)
        and sensor.get('type') == 'rgbd_camera' and use_cameras
    ]

    camera_points = ComposableNodeContainer(
        name='camera_points',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        output='screen',
        parameters=[{'use_sim_time': True}],
        composable_node_descriptions=[
            ComposableNode(
                package='depth_image_proc',
                plugin='depth_image_proc::PointCloudXyzNode',
                name=f'{camera}_points',
                parameters=[{'use_sim_time': True}],
                remappings=[
                    # Color and depth share intrinsics and frame
                    ('image_rect', f'/{camera}/depth/image_raw'),
                    ('camera_info', f'/{camera}/color/camera_info'),
                    ('points', f'/{camera}/points'),
                ]
            )
            for camera in cameras
        ],
        condition=IfCondition(LaunchConfiguration('camera_points'))
    )

    # /cmd_vel -> steering_controller and wheel_controller
    use_ekf = LaunchConfiguration('ekf').perform(context).lower() in (
        'true', '1', 'yes')

    # Also wheel odometry (/odom). The TF odom -> base_link comes from the
    # EKF when it runs, otherwise from the wheel odometry
    swerve_kinematics = Node(
        package='agility_control',
        executable='swerve_kinematics',
        output='screen',
        parameters=[{'use_sim_time': True, 'publish_tf': not use_ekf}]
    )

    # Wheel odometry + IMU gyro -> /odometry/filtered (config/ekf.yaml)
    ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[str(control_dir / 'config' / 'ekf.yaml')],
        condition=IfCondition(LaunchConfiguration('ekf'))
    )

    # Visualization only: world -> odom (or world -> map with SLAM), to
    # show /ground_truth/odom in RViz
    ground_truth_tf = Node(
        package='agility_gazebo',
        executable='ground_truth_tf.py',
        output='screen',
        parameters=[{'use_sim_time': True,
                     'frame': 'map' if use_slam else 'odom'}],
        condition=IfCondition(LaunchConfiguration('ground_truth_tf'))
    )

    # 2D mapping or localization with slam_toolbox (agility_navigation)
    slam = []
    if use_slam:
        slam.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(
                Path(get_package_share_directory('agility_navigation'))
                / 'launch' / 'slam.launch.py')),
            launch_arguments={
                'mode': slam_mode,
                'map': LaunchConfiguration('map'),
                'world': LaunchConfiguration('world'),
                'x': x, 'y': y, 'yaw': yaw
            }.items()
        ))

    # Nav2 navigation servers (agility_navigation/config/nav2.yaml)
    if use_nav:
        slam.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(
                Path(get_package_share_directory('agility_navigation'))
                / 'launch' / 'navigation.launch.py'))
        ))

    return [
        gazebo,
        robot_state_publisher,
        ros_gz_bridge,
        spawn_robot,
        swerve_kinematics,
        ekf,
        ground_truth_tf,
        rviz,
        camera_points,
        *slam,

        RegisterEventHandler(
            OnProcessExit(
                target_action=spawn_robot,
                on_exit=[joint_state_broadcaster]
            )
        ),

        RegisterEventHandler(
            OnProcessExit(
                target_action=joint_state_broadcaster,
                on_exit=[motion_controllers]
            )
        )
    ]


def generate_launch_description():

    return LaunchDescription([

        DeclareLaunchArgument(
            'robot_name',
            default_value='agility_01'
        ),

        DeclareLaunchArgument(
            'x',
            default_value='0.0'
        ),

        DeclareLaunchArgument(
            'y',
            default_value='0.0'
        ),

        DeclareLaunchArgument(
            'z',
            default_value='0.2'
        ),

        DeclareLaunchArgument(
            'yaw',
            default_value='0.0',
            description='Initial heading of the robot (rad)'
        ),

        DeclareLaunchArgument(
            'world',
            default_value='factory',
            description='World file in agility_gazebo/worlds, without '
                        '.sdf: factory (electrical maintenance hall) or empty'
        ),

        DeclareLaunchArgument(
            'rviz',
            default_value='false',
            description='Open RViz2 with the robot model and the lidar '
                        'point cloud'
        ),

        DeclareLaunchArgument(
            'ekf',
            default_value='true',
            description='Fuse wheel odometry and IMU gyro with '
                        'robot_localization (/odometry/filtered and the TF '
                        'odom -> base_link); false: TF from wheel odometry'
        ),

        DeclareLaunchArgument(
            'slam',
            default_value='none',
            choices=['none', 'mapping', 'localization'],
            description='2D lidar SLAM (agility_navigation): mapping builds '
                        'a new map (save it with save_map.py); localization '
                        'uses a saved map (map:=). Publishes map -> odom'
        ),

        DeclareLaunchArgument(
            'nav',
            default_value='false',
            description='Nav2 navigation (agility_navigation): goals from '
                        'RViz "2D Goal Pose" or go_to.py. Uses '
                        'slam:=localization unless slam is set'
        ),

        DeclareLaunchArgument(
            'map',
            default_value='',
            description='Saved map for slam:=localization, path without '
                        'extension. Default: agility_navigation/maps/<world>'
        ),

        DeclareLaunchArgument(
            'ground_truth_tf',
            default_value='false',
            description='Publish world -> odom (world -> map with slam) so '
                        '/ground_truth/odom shows in RViz next to the '
                        'odometry and SLAM poses (visualization only)'
        ),

        DeclareLaunchArgument(
            'cameras',
            default_value='true',
            description='Simulate the RGB-D cameras (D435, head camera). '
                        'false: faster simulation when they are not needed '
                        '(navigation, control)'
        ),

        DeclareLaunchArgument(
            'camera_points',
            default_value='false',
            description='Publish /<camera>/points for the RGB-D cameras, '
                        'built from their depth images (costs CPU)'
        ),

        DeclareLaunchArgument(
            'collision',
            default_value='simple',
            choices=['simple', 'mesh'],
            description='simple: boxes/cylinders fitted to the collision '
                        'meshes (real time); mesh: original meshes '
                        '(accurate contact, ~5x slower)'
        ),

        DeclareLaunchArgument(
            'headless',
            default_value='false',
            description='Run the Gazebo server without the GUI'
        ),

        DeclareLaunchArgument(
            'run',
            default_value='false',
            description='Start the simulation running instead of paused'
        ),

        OpaqueFunction(function=launch_setup)
    ])
