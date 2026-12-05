"""各launchで共有する運用地図の保存先を決める。"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_prefix


def map_path(name):
    """地図ファイル名から絶対パスを返す。ディレクトリは作成しない。

    MIRS_SIM_MAP_DIRを指定した場合は、そのディレクトリを使う。
    未指定時はsimulationのcolconインストール先と同じワークスペースの
    maps/simulationを使う。colconの配置を特定できない場合はRuntimeError。
    """
    configured = os.environ.get('MIRS_SIM_MAP_DIR', '').strip()
    if configured:
        directory = Path(os.path.expandvars(configured)).expanduser().absolute()
    else:
        prefix = Path(get_package_prefix('simulation')).absolute()
        install = next((p for p in (prefix, *prefix.parents)
                        if (p / '.colcon_install_layout').is_file()), None)
        if install is None:
            raise RuntimeError('Set MIRS_SIM_MAP_DIR: colcon install directory not found')
        directory = install.parent / 'maps' / 'simulation'
    return str(directory / name)
