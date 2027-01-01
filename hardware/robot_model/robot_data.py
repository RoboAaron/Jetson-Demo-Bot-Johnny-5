"""Loads robot.yaml. Heights can be written from a plate, such as "middle.top+20" or "upper.under-5", so parts and wires follow when a plate moves."""
import re
from pathlib import Path
import yaml


def load(path=Path(__file__).resolve().parent / 'robot.yaml', edit=None, **tops):
    """tops: plate heights to try instead of the ones in the file, such as middle=90. edit: changes the raw data before heights are worked out"""
    R = yaml.safe_load(Path(path).read_text())
    if edit:
        edit(R)
    for k, v in tops.items():
        R['plates'][k]['top'] = v

    def z(v):
        if not isinstance(v, str):
            return v
        m = re.fullmatch(r'(lower|middle|upper)\.(top|under)\s*([+-]\s*[\d.]+)?', v)
        if not m:
            raise ValueError(f'Bad height "{v}" in robot.yaml')
        p = R['plates'][m[1]]
        return p['top'] - (p['t'] if m[2] == 'under' else 0) + float((m[3] or '0').replace(' ', ''))

    for p in R['parts'].values():
        p['at'][2] = z(p['at'][2])
        if 'cg_z' in p:
            p['cg_z'] = z(p['cg_z'])
    for w in R['wires'].values():
        w['path'] = [[x, y, z(h)] for x, y, h in w['path']]
    return R
