"""Formes à dessiner.

Chaque forme est une fonction f(s, cx, cy, size) -> (x, y) en mètres, dans le repère R0 :
  * s est l'avancement sur un tour, de 0 (départ) à 1 (retour au départ) ;
  * (cx, cy) est le centre de la forme et size sa demi-taille
    (rayon du cercle, demi-côté du carré).
"""
from __future__ import annotations

import math
from typing import Callable, Dict, Tuple

Point = Tuple[float, float]


def circle(s: float, cx: float, cy: float, size: float) -> Point:
    """Cercle de rayon size, parcouru dans le sens trigonométrique depuis le point le plus à droite."""
    angle = 2.0 * math.pi * s
    return cx + size * math.cos(angle), cy + size * math.sin(angle)


def square(s: float, cx: float, cy: float, size: float) -> Point:
    """Carré de côté 2 * size, parcouru dans le sens trigonométrique depuis le coin en bas à gauche."""
    corners = [
        (cx - size, cy - size),
        (cx + size, cy - size),
        (cx + size, cy + size),
        (cx - size, cy + size),
    ]
    s = s % 1.0
    side = int(s * 4)          # numéro du côté en cours : 0, 1, 2 ou 3
    u = s * 4 - side           # avancement sur ce côté, de 0 à 1
    (x0, y0), (x1, y1) = corners[side], corners[(side + 1) % 4]
    return x0 + u * (x1 - x0), y0 + u * (y1 - y0)


SHAPES: Dict[str, Callable[[float, float, float, float], Point]] = {
    "circle": circle,
    "square": square,
}
