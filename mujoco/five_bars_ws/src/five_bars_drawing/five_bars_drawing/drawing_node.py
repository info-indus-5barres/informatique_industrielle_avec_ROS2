#!/usr/bin/env python3
"""Nœud de dessin du système 5 barres.

    ros2 run five_bars_drawing drawing_node --ros-args -p shape:=circle -p size:=0.015

Le nœud parcourt une forme (cercle ou carré) dans la zone de dessin. Pour chaque point,
le modèle géométrique inverse donne les angles (q1, q4) des moteurs, publiés sur le
contrôleur de position de ros2_control :
  /forward_position_controller/commands (std_msgs/Float64MultiArray, data = [q1, q4] en rad)

Déroulement :
  1. pendant approach_time, il envoie le premier point de la forme : le stylo le rejoint ;
  2. il parcourt la forme, un tour en period secondes, loops fois (0 = sans fin) ;
  3. il s'arrête en laissant le stylo sur le dernier point.

Paramètres :
  shape          forme : circle ou square
  center_x/y     centre de la forme dans R0 (m)
  size           rayon du cercle ou demi-côté du carré (m)
  period         durée d'un tour (s)
  approach_time  durée pour rejoindre le premier point (s)
  loops          nombre de tours (0 = sans fin)
  rate           fréquence d'envoi des consignes (Hz)
  command_topic  topic de commande du contrôleur
"""
from __future__ import annotations

import os

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

from five_bars_drawing.shapes import SHAPES
from five_bars_kinematics import Geometry, inverse_kinematics

# Nombre de points testés au démarrage pour vérifier que la forme est atteignable
CHECK_SAMPLES = 400


def load_geometry() -> Geometry:
    """Géométrie du robot, lue dans five_bars_description/config/geometry.yaml."""
    path = os.path.join(get_package_share_directory("five_bars_description"), "config", "geometry.yaml")
    with open(path, encoding="utf-8") as f:
        g = yaml.safe_load(f)["geometry"]
    return Geometry(g["l0"], g["l1"], g["l2"], g["l3"], g["l4"], g["pen_dx"], g["pen_dy"])


class DrawingNode(Node):
    def __init__(self):
        super().__init__("drawing_node")
        self.declare_parameter("shape", "circle")
        self.declare_parameter("center_x", 0.05)
        self.declare_parameter("center_y", 0.15)
        self.declare_parameter("size", 0.015)
        self.declare_parameter("period", 8.0)
        self.declare_parameter("approach_time", 2.0)
        self.declare_parameter("loops", 1)
        self.declare_parameter("rate", 50.0)
        self.declare_parameter("command_topic", "/forward_position_controller/commands")
        p = lambda n: self.get_parameter(n).value  # noqa: E731

        name = p("shape")
        if name not in SHAPES:
            raise ValueError(f"forme inconnue : {name} (choix : {', '.join(SHAPES)})")
        self.shape = SHAPES[name]
        self.cx = float(p("center_x"))
        self.cy = float(p("center_y"))
        self.size = float(p("size"))
        self.period = float(p("period"))
        self.approach_time = float(p("approach_time"))
        self.loops = int(p("loops"))
        self.geometry = load_geometry()
        self.done = False

        # On vérifie toute la forme avant de bouger : pas de dessin interrompu en cours de route.
        for i in range(CHECK_SAMPLES):
            x, y = self.shape(i / CHECK_SAMPLES, self.cx, self.cy, self.size)
            if inverse_kinematics(x, y, self.geometry) is None:
                raise ValueError(f"le point ({x:.3f} ; {y:.3f}) m de la forme n'est pas atteignable")

        self.publisher = self.create_publisher(Float64MultiArray, p("command_topic"), 10)
        self.start = self.get_clock().now()
        self.timer = self.create_timer(1.0 / float(p("rate")), self.step)
        self.get_logger().info(
            f"Dessin : {name} centré en ({self.cx:.3f} ; {self.cy:.3f}) m, taille {self.size:.3f} m, "
            f"{self.loops if self.loops > 0 else 'infinité de'} tour(s) de {self.period:.1f} s")

    def step(self):
        t = (self.get_clock().now() - self.start).nanoseconds * 1e-9
        if t < self.approach_time:
            s = 0.0  # on rejoint le premier point
        else:
            lap = (t - self.approach_time) / self.period
            if self.loops > 0 and lap >= self.loops:
                self.get_logger().info("Dessin terminé.")
                self.timer.cancel()
                self.done = True
                return
            s = lap % 1.0

        x, y = self.shape(s, self.cx, self.cy, self.size)
        q = inverse_kinematics(x, y, self.geometry)
        if q is None:  # ne doit pas arriver : la forme a été vérifiée au démarrage
            self.get_logger().warn(f"point ({x:.3f} ; {y:.3f}) m inatteignable : ignoré")
            return
        self.publisher.publish(Float64MultiArray(data=[q[0], q[1]]))


def main(args=None):
    rclpy.init(args=args)
    try:
        node = DrawingNode()
    except ValueError as exc:
        rclpy.logging.get_logger("drawing_node").error(str(exc))
        rclpy.try_shutdown()
        return
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
