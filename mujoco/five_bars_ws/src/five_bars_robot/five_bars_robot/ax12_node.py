#!/usr/bin/env python3
"""Nœud du robot réel : remplace five_bars_mujoco/sim_node derrière ros2_control.

Il parle les mêmes topics que le simulateur, donc toute la chaîne ros2_control
(MujocoTopicSystem, contrôleurs) fonctionne sans modification :
  ~command_topic (std_msgs/Float64MultiArray, data = [q1, q4] en rad) -> consignes des AX-12A
  ~state_topic   (sensor_msgs/JointState : joint_q1, joint_q4)       <- positions mesurées

Sécurités :
  * à l'activation du couple, la consigne est la position actuelle (pas de saut) ;
  * une consigne hors de la plage autorisée d'un moteur est refusée en entier ;
  * vitesse et couple limités ; couple coupé à l'arrêt du nœud.

    ros2 run five_bars_robot ax12_node
"""
from dynamixel_sdk import (COMM_SUCCESS, DXL_HIBYTE, DXL_LOBYTE, GroupSyncWrite,
                           PacketHandler, PortHandler)
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from five_bars_robot.ax12 import brut_vers_q, q_vers_brut

# Table de contrôle de l'AX-12A (protocole 1.0)
ADDR_COUPLE_ACTIF = 24
ADDR_CONSIGNE = 30
ADDR_VITESSE = 32
ADDR_LIMITE_COUPLE = 34
ADDR_POSITION = 36

JOINTS = ["joint_q1", "joint_q4"]


class Ax12Node(Node):
    def __init__(self):
        super().__init__("five_bars_ax12")
        self.declare_parameter("port", "/dev/ttyUSB0")
        self.declare_parameter("baudrate", 115200)
        self.declare_parameter("ids", [1, 2])                # moteur de q1, moteur de q4
        self.declare_parameter("brut_vertical", [0, 0])      # position quand le bras est vertical
        self.declare_parameter("sens", [1, 1])               # +1 : la position augmente avec q
        self.declare_parameter("brut_min", [17, 17])         # plage autorisée (5° de marge)
        self.declare_parameter("brut_max", [1006, 633])      # ID 2 : butée mécanique vers 650
        self.declare_parameter("vitesse", 100)               # 1..1023 (0 = vitesse MAX : interdit)
        self.declare_parameter("limite_couple", 600)         # 0..1023
        self.declare_parameter("publish_rate", 50.0)
        self.declare_parameter("command_topic", "/five_bars/joint_commands")
        self.declare_parameter("state_topic", "/five_bars/sim/actuated_joint_states")

        def p(name):
            return self.get_parameter(name).value

        self.ids = list(p("ids"))
        self.brut_vertical = list(p("brut_vertical"))
        self.sens = list(p("sens"))
        self.brut_min = list(p("brut_min"))
        self.brut_max = list(p("brut_max"))
        vitesse = int(p("vitesse"))
        if not 1 <= vitesse <= 1023:
            raise ValueError("vitesse doit être entre 1 et 1023 (0 = vitesse maximale)")

        self.port = PortHandler(p("port"))
        if not self.port.openPort() or not self.port.setBaudRate(int(p("baudrate"))):
            raise RuntimeError(f"Impossible d'ouvrir {p('port')} à {p('baudrate')} bit/s")
        self.ph = PacketHandler(1.0)
        self.sync = GroupSyncWrite(self.port, self.ph, ADDR_CONSIGNE, 2)

        for dxl_id in self.ids:
            actuelle = self._lire(dxl_id)
            if actuelle is None:
                raise RuntimeError(f"Le moteur {dxl_id} ne répond pas (alimentation ? débit ?)")
            self._ecrire2(dxl_id, ADDR_LIMITE_COUPLE, int(p("limite_couple")))
            self._ecrire2(dxl_id, ADDR_VITESSE, vitesse)
            self._ecrire2(dxl_id, ADDR_CONSIGNE, actuelle)  # pas de saut
            self.ph.write1ByteTxRx(self.port, dxl_id, ADDR_COUPLE_ACTIF, 1)
        self.get_logger().info(f"AX-12A {self.ids} prêts sur {p('port')}, couple activé.")

        self.state_pub = self.create_publisher(JointState, p("state_topic"), 10)
        self.create_subscription(Float64MultiArray, p("command_topic"), self.on_command, 10)
        self.create_timer(1.0 / float(p("publish_rate")), self.on_timer)

    def _lire(self, dxl_id):
        valeur, res, err = self.ph.read2ByteTxRx(self.port, dxl_id, ADDR_POSITION)
        return valeur if res == COMM_SUCCESS else None

    def _ecrire2(self, dxl_id, adresse, valeur):
        self.ph.write2ByteTxRx(self.port, dxl_id, adresse, valeur)

    def on_command(self, msg: Float64MultiArray) -> None:
        if len(msg.data) != len(self.ids):
            self.get_logger().warn(f"Consigne ignorée : {len(msg.data)} valeurs au lieu de {len(self.ids)}")
            return
        bruts = [q_vers_brut(q, v, s) for q, v, s in zip(msg.data, self.brut_vertical, self.sens)]
        for i, b in enumerate(bruts):
            if not self.brut_min[i] <= b <= self.brut_max[i]:
                self.get_logger().warn(
                    f"Consigne refusée : {JOINTS[i]} -> position {b}, hors de "
                    f"[{self.brut_min[i]}, {self.brut_max[i]}]", throttle_duration_sec=1.0)
                return
        self.sync.clearParam()
        for dxl_id, b in zip(self.ids, bruts):
            self.sync.addParam(dxl_id, [DXL_LOBYTE(b), DXL_HIBYTE(b)])
        self.sync.txPacket()  # les deux moteurs reçoivent leur consigne en même temps

    def on_timer(self) -> None:
        bruts = [self._lire(dxl_id) for dxl_id in self.ids]
        if None in bruts:
            self.get_logger().warn("Lecture des positions impossible", throttle_duration_sec=2.0)
            return
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(JOINTS)
        msg.position = [brut_vers_q(b, v, s) for b, v, s in zip(bruts, self.brut_vertical, self.sens)]
        self.state_pub.publish(msg)

    def destroy_node(self):
        for dxl_id in self.ids:
            self.ph.write1ByteTxRx(self.port, dxl_id, ADDR_COUPLE_ACTIF, 0)
        self.port.closePort()
        self.get_logger().info("Couple coupé, moteurs relâchés.")
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Ax12Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
