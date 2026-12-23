"""INC-2026-12-23-11 (Gazebo dev d02_absent 061151): scored FAIL 'an object moved' (6.40 m) although nothing was
seen to move: the end-pose dump had no pose for obj_can_blue (empty gz answer) and the parser's regex took the NEXT
object's pose for it. Fix: one block per '== name' header; a header without a pose = missing (its own fail reason,
never 'moved')."""
from skyfetch_core import s5c_report as R

TXT = """== obj_can_blue
== obj_mini_cone_pink
  - Pose [ XYZ (m) ] [ RPY (rad) ]:
    [2.500000 6.000000 -0.000000]
    [0.000000 -0.000000 0.000000]
"""


def test_header_without_pose_is_missing_not_the_next_pose(tmp_path):
    p = tmp_path / "end.txt"
    p.write_text(TXT)
    d = R._poses(str(p))
    assert "obj_can_blue" not in d and d["obj_mini_cone_pink"][:2] == (2.5, 6.0)
    assert R._missing_poses(str(p)) == ["obj_can_blue"]


def test_report_marks_missing_end_pose_as_its_own_reason():
    src = (R.__file__ and open(R.__file__).read())
    assert '"end pose missing: "' in src and "missing_end" in src
