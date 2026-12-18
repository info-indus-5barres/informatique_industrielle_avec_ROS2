"""ros2_control sur le robot réel : le nœud AX-12A remplace le simulateur MuJoCo.

    ros2 launch five_bars_bringup ros2_control_real.launch.py [moteurs:=false]

  forward_position_controller --(command interface)--> MujocoTopicSystem.write()
       --/five_bars/joint_commands--> ax12_node --> AX-12A
  ax12_node --/five_bars/sim/actuated_joint_states--> MujocoTopicSystem.read()
       --> joint_state_broadcaster --/joint_state_broadcaster/joint_states

La chaîne ros2_control est EXACTEMENT celle de la simulation (même URDF, mêmes
contrôleurs, même convention d'angles) : seul le nœud au bout des topics change.

moteurs:=false lance la chaîne sans le nœud AX-12A : utile pour vérifier les
consignes publiées sur /five_bars/joint_commands avant de les envoyer au robot.

Envoyer une consigne via ros2_control :
  ros2 topic pub --once /forward_position_controller/commands std_msgs/msg/Float64MultiArray "{data: [2.492, 3.030]}"
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    moteurs = LaunchConfiguration("moteurs")
    robot_description = ParameterValue(Command([
        "xacro ", PathJoinSubstitution([FindPackageShare("five_bars_description"), "urdf", "five_bars.urdf.xacro"]),
        " ros2_control:=true"]), value_type=str)
    controllers = PathJoinSubstitution([FindPackageShare("five_bars_bringup"), "config", "controllers.yaml"])

    return LaunchDescription([
        DeclareLaunchArgument("moteurs", default_value="true", description="lancer le nœud AX-12A"),
        # Robot réel (à la place de five_bars_mujoco/sim_node)
        Node(package="five_bars_robot", executable="ax12_node", output="screen",
             condition=IfCondition(moteurs)),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": robot_description}]),
        Node(package="controller_manager", executable="ros2_control_node", output="screen",
             parameters=[controllers]),
        Node(package="controller_manager", executable="spawner", output="screen",
             arguments=["joint_state_broadcaster", "forward_position_controller",
                        "--controller-manager", "/controller_manager"]),
    ])
