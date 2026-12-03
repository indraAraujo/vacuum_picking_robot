"""Parâmetros do Nav2 por distribuição, sem ROS.

    cd ros_ws/src/vacuum_cleaner && PYTHONPATH=. python3 -m pytest test/test_distro_params.py
"""
import os

import yaml

from vacuum_cleaner.distro_params import merge, params_file

BASE = os.path.join(os.path.dirname(__file__), '..', 'config', 'nav2_params.yaml')


def _plugins(node):
    for key, value in node.items():
        if isinstance(value, dict):
            yield from _plugins(value)
        elif key == 'plugin':
            yield value


def test_merge_troca_so_o_que_esta_nas_diferencas():
    base = {'a': {'x': 1, 'y': 2}, 'b': 3}
    assert merge(base, {'a': {'y': 5}, 'c': 6}) == {'a': {'x': 1, 'y': 5}, 'b': 3, 'c': 6}
    assert base == {'a': {'x': 1, 'y': 2}, 'b': 3}


def test_humble_usa_o_arquivo_comum_sem_mudanca():
    assert params_file(BASE, 'humble') == BASE
    assert params_file(BASE, '') == BASE


def test_jazzy_tem_os_plugins_no_formato_dele_e_o_docking_server():
    path = params_file(BASE, 'jazzy')
    try:
        with open(path, encoding='utf-8') as f:
            jazzy = yaml.safe_load(f)
    finally:
        os.remove(path)
    assert all('::' in p for p in _plugins(jazzy)), list(_plugins(jazzy))
    assert jazzy['docking_server']['ros__parameters']['dock_plugins']
    with open(BASE, encoding='utf-8') as f:
        comum = yaml.safe_load(f)
    # O que não é diferença entre distribuições continua igual.
    assert jazzy['controller_server'] == comum['controller_server']
    assert jazzy['lifecycle_manager'] == comum['lifecycle_manager']
