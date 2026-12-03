import os
import xacro

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    # Localiza o pacote original do OpenFleX
    openflex_description = get_package_share_directory(
        'openarmx_integrated_description'
    )

    # Arquivo Xacro do robô completo
    xacro_file = os.path.join(
        openflex_description,
        'urdf',
        'openarmx_integrated_robot.urdf.xacro'
    )

    # Converte Xacro para URDF
    robot_description = xacro.process_file(
        xacro_file
    ).toxml()

    # Publica a descrição e as transformações do robô
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': ParameterValue(
                robot_description,
                value_type=str
            ),
            'use_sim_time': False
        }]
    )

    # Interface gráfica para movimentar as juntas
    joint_state_publisher_gui = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        output='screen'
    )

    # Visualização do robô
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen'
    )

    return LaunchDescription([
        robot_state_publisher,
        joint_state_publisher_gui,
        rviz
    ])
