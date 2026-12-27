"""Conversions angles <-> positions AX-12A, vérifiées avec les valeurs relevées sur le robot."""
import math

import pytest

from five_bars_robot.ax12 import brut_vers_q, q_vers_brut


@pytest.mark.parametrize("q_deg, brut", [
    (90.0, 0),        # bras vertical
    (142.8, 180),     # stylo en (25 ; 160) mm, mesuré sur le robot
    (173.6, 285),
    (-170.5, 339),    # q4 au-delà de 180° : ramené dans ]-180°, 180°]
    (153.8, 218),
])
def test_q_vers_brut(q_deg, brut):
    assert q_vers_brut(math.radians(q_deg)) == brut


def test_aller_retour():
    for brut in range(0, 1024, 7):
        assert q_vers_brut(brut_vers_q(brut)) == brut


def test_zone_morte_au_dela_de_1023():
    # 10° à droite de la verticale : dans la zone morte du moteur
    assert q_vers_brut(math.radians(80.0)) > 1023


def test_sens_et_decalage():
    # moteur monté à l'envers, vertical à la position 512
    assert q_vers_brut(math.pi / 2, brut_vertical=512, sens=-1) == 512
    assert q_vers_brut(math.radians(100), brut_vertical=512, sens=-1) < 512
    assert brut_vers_q(q_vers_brut(math.radians(100), 512, -1), 512, -1) == pytest.approx(math.radians(100), abs=0.003)
