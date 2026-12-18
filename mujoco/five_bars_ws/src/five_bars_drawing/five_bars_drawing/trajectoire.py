"""Trajectoires du stylo et passage aux angles des moteurs (sans ROS, testable seul)."""
import math
from typing import List, Optional, Tuple

import yaml

from five_bars_kinematics import Geometry, inverse_kinematics


def charger_geometrie(chemin_yaml: str) -> Geometry:
    """Lit five_bars_description/config/geometry.yaml (source unique des longueurs)."""
    with open(chemin_yaml) as f:
        g = yaml.safe_load(f)["geometry"]
    return Geometry(g["l0"], g["l1"], g["l2"], g["l3"], g["l4"], g["pen_dx"], g["pen_dy"])


def point_cercle(centre: Tuple[float, float], rayon: float, s: float) -> Tuple[float, float]:
    """Point du cercle à l'abscisse curviligne s (0 -> 1 = un tour, sens trigonométrique)."""
    a = 2 * math.pi * s
    return centre[0] + rayon * math.cos(a), centre[1] + rayon * math.sin(a)


def angles_cercle(centre, rayon, geometry: Geometry, flip_a4: bool,
                  n: int = 360) -> Optional[List[Tuple[float, float]]]:
    """Angles (q1, q4) de n points du cercle, ou None si un point est inatteignable."""
    angles = []
    for k in range(n + 1):
        q = inverse_kinematics(*point_cercle(centre, rayon, k / n), geometry, flip_a4=flip_a4)
        if q is None:
            return None
        angles.append(q)
    return angles


def ecart_angle(a: float, b: float) -> float:
    """Plus petit écart b - a, dans ]-pi, pi] (pour passer de -179° à 179° sans faire le tour)."""
    return math.atan2(math.sin(b - a), math.cos(b - a))


def interpoler(q_depart, q_arrivee, s: float):
    """Interpolation articulaire douce (départ et arrivée à vitesse nulle), s dans [0, 1]."""
    s = min(max(s, 0.0), 1.0)
    lisse = s * s * (3 - 2 * s)
    return [a + lisse * ecart_angle(a, b) for a, b in zip(q_depart, q_arrivee)]
