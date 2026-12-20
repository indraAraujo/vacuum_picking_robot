"""Pose de aproximação e controle de alinhamento do autodocking_server."""
import math

import pytest

pytest.importorskip('nav2_msgs')
from vacuum_cleaner.autodocking_server import approach_pose, behind_error, turn_rate  # noqa: E402


def test_frente_da_base_fica_contra_o_sentido_de_encaixe():
    # Base em (1,475; -0,77); o robô encaixa andando para -y, então a frente
    # da base fica em +y e o robô chega virado para -y.
    x, y, yaw = approach_pose(1.475, -0.77, -math.pi / 2, 0.6)
    assert (x, y) == pytest.approx((1.475, -0.17))
    assert yaw == pytest.approx(-math.pi / 2)


def test_gira_para_o_lado_da_base_e_satura():
    assert turn_rate(0.1, 1.5, 0.5) == pytest.approx(0.15)     # base à esquerda: gira à esquerda
    assert turn_rate(-0.1, 1.5, 0.5) == pytest.approx(-0.15)
    assert turn_rate(2.0, 1.5, 0.5) == 0.5
    assert turn_rate(-2.0, 1.5, 0.5) == -0.5


def test_erro_de_costas_para_a_base():
    assert behind_error(math.pi) == pytest.approx(0.0)
    assert behind_error(-math.pi + 0.1) == pytest.approx(0.1)   # base um pouco à direita atrás
    assert abs(behind_error(0.0)) == pytest.approx(math.pi)      # ainda de frente: gira 180°
