#!/usr/bin/env python3
"""Dessine un cercle avec le stylo : modèle inverse -> /forward_position_controller/commands.

Fonctionne de la même façon en simulation et sur le robot réel, puisque les deux
utilisent la même chaîne ros2_control.

    ros2 run five_bars_drawing dessin_node --ros-args -p centre:="[0.025, 0.15]" -p rayon:=0.03
    ros2 run five_bars_drawing dessin_node --ros-args -p flip_a4:=true   # robot réel

Déroulé :
  1. vérifie que TOUT le cercle est atteignable avant de bouger ;
  2. lit la position actuelle des moteurs ;
  3. rejoint lentement le point de départ du cercle (interpolation articulaire) ;
  4. trace le cercle à vitesse constante, puis s'arrête sur le dernier point.
"""
import os

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from five_bars_drawing.trajectoire import (angles_cercle, charger_geometrie, interpoler,
                                           point_cercle)
from five_bars_kinematics import inverse_kinematics

JOINTS = ["joint_q1", "joint_q4"]


class DessinNode(Node):
    def __init__(self):
        super().__init__("five_bars_dessin")
        self.declare_parameter("centre", [0.025, 0.15])   # m
        self.declare_parameter("rayon", 0.03)             # m
        self.declare_parameter("duree_tour", 20.0)        # s
        self.declare_parameter("tours", 1)
        self.declare_parameter("duree_approche", 4.0)     # s
        self.declare_parameter("frequence", 50.0)         # Hz
        self.declare_parameter("flip_a4", False)          # True sur le robot réel
        self.declare_parameter("command_topic", "/forward_position_controller/commands")
        self.declare_parameter("state_topic", "/joint_state_broadcaster/joint_states")

        def p(name):
            return self.get_parameter(name).value

        self.centre = tuple(p("centre"))
        self.rayon = float(p("rayon"))
        self.duree_tour = float(p("duree_tour"))
        self.tours = int(p("tours"))
        self.duree_approche = float(p("duree_approche"))
        self.flip_a4 = bool(p("flip_a4"))
        self.geometry = charger_geometrie(os.path.join(
            get_package_share_directory("five_bars_description"), "config", "geometry.yaml"))

        if angles_cercle(self.centre, self.rayon, self.geometry, self.flip_a4) is None:
            raise ValueError(f"Cercle centre {self.centre} m, rayon {self.rayon} m : "
                             "au moins un point est inatteignable")
        self.q_debut_cercle = inverse_kinematics(*point_cercle(self.centre, self.rayon, 0.0),
                                                 self.geometry, flip_a4=self.flip_a4)

        self.q_actuel = None
        self.t0 = None
        self.termine = False
        self.cmd_pub = self.create_publisher(Float64MultiArray, p("command_topic"), 10)
        self.create_subscription(JointState, p("state_topic"), self.on_state, 10)
        self.create_timer(1.0 / float(p("frequence")), self.on_timer)
        self.get_logger().info(
            f"Cercle centre ({self.centre[0] * 1000:.0f} ; {self.centre[1] * 1000:.0f}) mm, "
            f"rayon {self.rayon * 1000:.0f} mm, coude droit {'retourné' if self.flip_a4 else 'normal'}. "
            "En attente de la position des moteurs...")

    def on_state(self, msg: JointState) -> None:
        if self.q_actuel is None and all(j in msg.name for j in JOINTS):
            self.q_actuel = [msg.position[msg.name.index(j)] for j in JOINTS]

    def publier(self, q) -> None:
        self.cmd_pub.publish(Float64MultiArray(data=list(q)))

    def on_timer(self) -> None:
        if self.termine or self.q_actuel is None:
            return
        maintenant = self.get_clock().now().nanoseconds * 1e-9
        if self.t0 is None:
            self.t0 = maintenant
            self.get_logger().info("Approche du point de départ...")
        t = maintenant - self.t0

        if t < self.duree_approche:
            self.publier(interpoler(self.q_actuel, self.q_debut_cercle, t / self.duree_approche))
            return

        s = (t - self.duree_approche) / self.duree_tour  # nombre de tours effectués
        if s >= self.tours:
            self.publier(self.q_debut_cercle)
            self.termine = True
            self.get_logger().info("Dessin terminé.")
            return
        q = inverse_kinematics(*point_cercle(self.centre, self.rayon, s % 1.0),
                               self.geometry, flip_a4=self.flip_a4)
        self.publier(q)


def main(args=None):
    rclpy.init(args=args)
    node = DessinNode()
    try:
        while rclpy.ok() and not node.termine:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
