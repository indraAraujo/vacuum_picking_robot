"""Parâmetros do Nav2 conforme a distribuição do ROS.

O Nav2 do Humble e o do Jazzy não aceitam o mesmo arquivo (os nomes de alguns
plugins e os nós que o navigation_launch.py sobe são outros). O
``nav2_params.yaml`` é o arquivo comum, e ``nav2_params_<distro>.yaml``, se
existir, traz só as diferenças daquela distribuição. Assim um ajuste no arquivo
comum vale para todo mundo.
"""
import os
import tempfile

import yaml


def merge(base, over):
    """``base`` com os valores de ``over`` por cima, dicionário a dicionário."""
    out = dict(base)
    for key, value in over.items():
        if isinstance(value, dict) and isinstance(out.get(key), dict):
            out[key] = merge(out[key], value)
        else:
            out[key] = value
    return out


def params_file(base_path, distro=None):
    """Caminho do arquivo de parâmetros a usar nesta distribuição.

    Sem arquivo de diferenças para a distribuição, é o próprio ``base_path``.
    Com ele, é um arquivo temporário com os dois juntos.
    """
    distro = os.environ.get('ROS_DISTRO', '') if distro is None else distro
    root, ext = os.path.splitext(base_path)
    over_path = f'{root}_{distro}{ext}'
    if not distro or not os.path.exists(over_path):
        return base_path
    with open(base_path, encoding='utf-8') as f:
        base = yaml.safe_load(f)
    with open(over_path, encoding='utf-8') as f:
        over = yaml.safe_load(f)
    with tempfile.NamedTemporaryFile(
            'w', prefix=f'{os.path.basename(root)}_{distro}_', suffix=ext,
            delete=False, encoding='utf-8') as f:
        yaml.safe_dump(merge(base, over), f, sort_keys=False)
    return f.name
