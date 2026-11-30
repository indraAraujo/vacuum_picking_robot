"""Scan de 360 graus montado com os sensores de visão (vision_scan.py)."""
import math

import numpy as np

from vacuum_cleaner.vision_scan import ScanBuilder, Sensor

W = H = 128
FOV = math.radians(90.0)
Z = 0.05


def _sensor(name, yaw, dist=0.15):
    """Sensor a ``dist`` do centro, olhando na direção ``yaw`` de base_link."""
    c, s = math.cos(yaw), math.sin(yaw)
    z = np.array([c, s, 0.0])            # eixo óptico
    y = np.array([0.0, 0.0, -1.0])       # para baixo, como na cena
    x = np.cross(y, z)
    m = np.column_stack([x, y, z, [dist * c, dist * s, Z]])
    return Sensor(name, m, W, H, FOV, 0.01, 10.0, math.radians(1.0))


def _strip(sensor, wall):
    """Profundidade da faixa para uma parede perpendicular a ``wall`` m do centro."""
    d = wall - 0.15
    return np.full(sensor.width * sensor.rows, d, np.float32).tobytes()


def test_faixa_horizontal_no_meio_da_imagem():
    s = _sensor('front', 0.0)
    assert s.row0 <= H // 2 <= s.row0 + s.rows
    assert s.rows < H // 4


def test_parede_em_frente():
    s = _sensor('front', 0.0)
    b = ScanBuilder([s], density=1.0)
    r = np.array(b.ranges([_strip(s, 2.0)]))
    a = b.angle_min + np.arange(b.n) * b.angle_increment
    frente = np.abs(a) < math.radians(40)
    assert np.allclose(r[frente], 2.0 / np.cos(a[frente]), atol=0.03)
    # Atrás não há sensor: NaN (sem medida), não +inf.
    assert np.isnan(r[np.abs(a) > math.radians(60)]).all()


def test_quatro_sensores_cobrem_360_graus():
    sensores = [_sensor(n, yaw) for n, yaw in
                (('f', 0.0), ('l', math.pi / 2), ('b', math.pi), ('r', -math.pi / 2))]
    b = ScanBuilder(sensores)
    # Com os sensores fora do centro, sobra no máximo 1 grau sem cobertura
    # bem na diagonal, entre dois sensores.
    assert all(abs(fim - ini) <= 1 for ini, fim in b.coverage_gaps())
    assert b.covered.mean() > 0.9
    # Sala quadrada de 4 m centrada no robô: cada sensor vê uma parede a 2 m.
    r = np.array(b.ranges([_strip(s, 2.0) for s in sensores]))
    a = b.angle_min + np.arange(b.n) * b.angle_increment
    esperado = 2.0 / np.maximum(np.abs(np.cos(a)), np.abs(np.sin(a)))
    # Nenhum feixe diz "livre" (+inf) com a parede ali.
    assert not np.isinf(r).any()
    eco = np.isfinite(r)
    assert eco.mean() > 0.9
    assert np.allclose(r[eco], esperado[eco], atol=0.05)


def test_sem_eco_vira_infinito():
    s = _sensor('front', 0.0)
    b = ScanBuilder([s])
    longe = np.full(s.width * s.rows, 10.0, np.float32).tobytes()
    r = np.array(b.ranges([longe]))
    assert np.isinf(r[b.covered]).all()
