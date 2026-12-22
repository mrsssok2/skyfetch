"""Gazebo-side scripts cannot run on the host (rclpy), so a name error only shows at the end of a Gazebo run
(d5 2026-12-21: `door_on` undefined after the chain finished -> record lost). Check every function's free names
resolve to a module-level name, an import, a builtin or a local (symtable, no execution)."""
import builtins
import symtable
from pathlib import Path

import pytest

from skyfetch_core import REPO_ROOT

SCRIPTS = ["scripts/s5c_hexapod.py", "scripts/s5a_grasp.py", "scripts/s4a_rig.py", "scripts/s3_doorway.py",
           "ros2_ws/src/skyfetch_uav/skyfetch_uav/mission_node.py", "ros2_ws/src/skyfetch_uav/skyfetch_uav/px4_ros.py"]


def undefined(path: Path):
    src = path.read_text()
    top = symtable.symtable(src, str(path), "exec")
    module_names = {s.get_name() for s in top.get_symbols() if s.is_assigned() or s.is_imported()}
    bad = []

    def walk(t):
        for s in t.get_symbols():
            if s.is_global() and not s.is_declared_global() and s.is_referenced():
                n = s.get_name()
                if n not in module_names and not hasattr(builtins, n):
                    bad.append((t.get_name(), t.get_lineno(), n))
        for c in t.get_children():
            walk(c)
    for c in top.get_children():
        walk(c)
    return bad


@pytest.mark.parametrize("rel", SCRIPTS)
def test_no_undefined_names(rel):
    p = REPO_ROOT / rel
    if not p.exists():
        pytest.skip(rel)
    assert undefined(p) == []


@pytest.mark.parametrize("rel", ["scripts/s5c_hexapod.py", "scripts/s5a_grasp.py", "skyfetch_mock/chain.py"])
def test_no_instance_attribute_shadows_a_method(rel):
    """d5 2026-12-22: GazeboPort.self.scan (latest LaserScan) shadowed the new scan() method -> 'tuple' not callable."""
    import ast
    tree = ast.parse((REPO_ROOT / rel).read_text())
    bad = []
    for cls in [n for n in ast.walk(tree) if isinstance(n, ast.ClassDef)]:
        methods = {f.name for f in cls.body if isinstance(f, ast.FunctionDef)}
        for node in ast.walk(cls):
            if isinstance(node, ast.Assign):
                for t in node.targets:
                    for e in (t.elts if isinstance(t, ast.Tuple) else [t]):
                        if isinstance(e, ast.Attribute) and isinstance(e.value, ast.Name) and e.value.id == "self" \
                                and e.attr in methods:
                            bad.append((cls.name, e.attr))
    assert bad == []
