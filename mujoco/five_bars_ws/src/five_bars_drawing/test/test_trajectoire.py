"""Trajectoire du cercle et interpolation, sans ROS."""
import math
import os

import pytest

from five_bars_drawing.trajectoire import (angles_cercle, charger_geometrie, ecart_angle,
                                           interpoler, point_cercle)
from five_bars_kinematics import forward_kinematics

GEOMETRY_YAML = os.path.join(os.path.dirname(__file__), "..", "..", "five_bars_description",
                             "config", "geometry.yaml")


@pytest.fixture(scope="module")
def geometry():
    return charger_geometrie(GEOMETRY_YAML)


def test_point_cercle():
    assert point_cercle((0.0, 0.1), 0.02, 0.0) == pytest.approx((0.02, 0.1))
    assert point_cercle((0.0, 0.1), 0.02, 0.25) == pytest.approx((0.0, 0.12))


@pytest.mark.parametrize("flip_a4, centre, rayon", [
    (False, (0.05, 0.15), 0.02),   # simulation (mode du modèle MuJoCo)
    (True, (0.025, 0.15), 0.03),   # robot réel : cercle tracé le 18/12
])
def test_le_stylo_suit_le_cercle(geometry, flip_a4, centre, rayon):
    angles = angles_cercle(centre, rayon, geometry, flip_a4, n=36)
    assert angles is not None
    for k, q in enumerate(angles):
        x, y = forward_kinematics(*q, geometry)
        assert math.hypot(x - centre[0], y - centre[1]) == pytest.approx(rayon, abs=1e-9)
        assert (x, y) == pytest.approx(point_cercle(centre, rayon, k / 36), abs=1e-9)


def test_cercle_inatteignable(geometry):
    assert angles_cercle((0.025, 0.13), 0.07, geometry, flip_a4=True) is None


def test_interpolation_passe_par_le_plus_court():
    depart, arrivee = [0.0, math.radians(179)], [0.0, math.radians(-179)]
    assert ecart_angle(depart[1], arrivee[1]) == pytest.approx(math.radians(2))
    milieu = interpoler(depart, arrivee, 0.5)
    assert abs(math.atan2(math.sin(milieu[1]), math.cos(milieu[1]))) == pytest.approx(math.pi)
    assert interpoler(depart, arrivee, 0.0) == pytest.approx(depart)
