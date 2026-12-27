"""Conversion entre les angles du modèle (q1, q4) et les positions des AX-12A.

Un AX-12A code sa position de 0 à 1023 sur 300°. Les 60° restants sont une zone
morte : le moteur ne peut ni y mesurer sa position ni y être commandé.

Mesures sur le robot réel :
  * bras vertical (q = 90°) -> position 0, pour les deux moteurs ;
  * la position augmente quand le bras tourne vers la gauche (q augmente).

On garde ces deux mesures en paramètres (brut_vertical, sens) pour pouvoir
recalibrer sans toucher au code.
"""
import math

UNITES_PAR_RAD = 1023 / math.radians(300)


def q_vers_brut(q: float, brut_vertical: int = 0, sens: int = 1) -> int:
    """Angle q (rad, convention du modèle) -> position AX-12A.

    Le résultat est compris entre 0 et environ 1228 : au-delà de 1023, l'angle
    tombe dans la zone morte et ne doit pas être envoyé au moteur.
    """
    tour = 2 * math.pi
    angle = (sens * (q - math.pi / 2) + brut_vertical / UNITES_PAR_RAD) % tour
    return round(angle * UNITES_PAR_RAD)


def brut_vers_q(brut: int, brut_vertical: int = 0, sens: int = 1) -> float:
    """Position AX-12A -> angle q (rad), ramené dans ]-pi, pi]."""
    q = math.pi / 2 + sens * (brut - brut_vertical) / UNITES_PAR_RAD
    return math.atan2(math.sin(q), math.cos(q))
