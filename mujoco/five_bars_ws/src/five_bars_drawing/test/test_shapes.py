"""Tests des formes du nœud de dessin (sans ROS ni simulation)."""
import math
import os

import pytest
import yaml

from five_bars_drawing.shapes import SHAPES, circle, square
from five_bars_kinematics import Geometry, inverse_kinematics

# Zone de dessin (m)
X_MIN, X_MAX = 0.02, 0.08
Y_MIN, Y_MAX = 0.13, 0.17

# Paramètres par défaut du nœud
CX, CY, SIZE = 0.05, 0.15, 0.015

GEOMETRY_YAML = os.path.join(
    os.path.dirname(__file__), "..", "..", "five_bars_description", "config", "geometry.yaml")


def geometry():
    with open(GEOMETRY_YAML, encoding="utf-8") as f:
        g = yaml.safe_load(f)["geometry"]
    return Geometry(g["l0"], g["l1"], g["l2"], g["l3"], g["l4"], g["pen_dx"], g["pen_dy"])


def samples(n=200):
    return [i / n for i in range(n)]


def test_circle_points_are_on_the_circle():
    for s in samples():
        x, y = circle(s, CX, CY, SIZE)
        assert math.hypot(x - CX, y - CY) == pytest.approx(SIZE)


def test_square_goes_through_its_corners():
    assert square(0.00, CX, CY, SIZE) == pytest.approx((CX - SIZE, CY - SIZE))
    assert square(0.25, CX, CY, SIZE) == pytest.approx((CX + SIZE, CY - SIZE))
    assert square(0.50, CX, CY, SIZE) == pytest.approx((CX + SIZE, CY + SIZE))
    assert square(0.75, CX, CY, SIZE) == pytest.approx((CX - SIZE, CY + SIZE))


@pytest.mark.parametrize("name", sorted(SHAPES))
def test_shape_is_closed_and_continuous(name):
    shape = SHAPES[name]
    # retour au départ en fin de tour
    assert shape(0.999999, CX, CY, SIZE) == pytest.approx(shape(0.0, CX, CY, SIZE), abs=1e-6)
    # deux points voisins restent proches : pas de saut du stylo
    points = [shape(s, CX, CY, SIZE) for s in samples()]
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        assert math.hypot(x1 - x0, y1 - y0) < 0.002


@pytest.mark.parametrize("name", sorted(SHAPES))
def test_default_shape_is_in_drawing_area_and_reachable(name):
    g = geometry()
    for s in samples():
        x, y = SHAPES[name](s, CX, CY, SIZE)
        assert X_MIN <= x <= X_MAX and Y_MIN <= y <= Y_MAX
        assert inverse_kinematics(x, y, g) is not None
