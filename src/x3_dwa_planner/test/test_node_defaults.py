"""dwa_node's literal parameter defaults must equal dwa_core.DWAConfig."""

from dataclasses import fields
from pathlib import Path
import re

from x3_dwa_planner.dwa_core import DWAConfig

NODE = Path(__file__).resolve().parents[1] / 'x3_dwa_planner' / 'dwa_node.py'


def test_node_defaults_match_config():
    # the same pattern as declared_params() in scripts/batch_multigoal.py
    found = dict(re.findall(
        r"declare_parameter\(\s*'(\w+)'\s*,\s*([^)#\n]+?)\s*\)",
        NODE.read_text()))
    cfg = DWAConfig()
    checked = 0
    for f in fields(DWAConfig):
        if f.name == 'yaw_rate_gain':
            continue    # node: measured Gazebo value; DWAConfig: Fox's 1.0
        if f.name in found:
            value = getattr(cfg, f.name)
            literal = found[f.name]
            assert ('.' in literal) == isinstance(value, float), f.name
            assert float(literal) == value, f.name
            checked += 1
    # max_lin_vel and 16 DWA parameters (control_rate is checked below)
    assert checked == 17
    assert float(found['yaw_rate_gain']) == 0.63
    assert float(found['control_rate']) == 1.0 / cfg.dt
