#!/usr/bin/env python3
"""Closed-loop --xyz correction of g1_pose_goal, with a stubbed arm (no ROS needed beyond the import): the 'arm' undershoots every move by a fixed
fraction (like gravity sag). Checks: re-aim at goal + (goal - reached), at most 3 corrections, stop when it does not improve, stop when declined."""
import sys, types, pathlib
import numpy as np
sys.path.insert(0, str(pathlib.Path(__file__).parent))
import g1_pose_goal as G
import pinocchio as pin

cls = next(v for k, v in vars(G).items() if isinstance(v, type) and hasattr(v, "run_ready") and hasattr(v, "step_toward"))
ok = True
def scenario(name, sag, answers, expect_corrections, expect_reached, goal=0.08, bias=0.0):
    global ok
    a = types.SimpleNamespace(ready=False, xyz=[goal, 0.0, 0.0], rpy=None, unsafe_limits=False, plan_only=False, repeat_back=False, frame="pelvis", dxyz=None, drpy=None)
    s = cls.__new__(cls)
    s.a, s.side, s.names, s.link, s.diag = a, "left", ["j"], "palm", {"state": "ACTIVE", "dry_run": False}
    s.joints = {"j": 0.0}
    s.executed = []
    answers = list(answers)
    s.geo = types.SimpleNamespace(pose=lambda j, link, frame=None: pin.SE3(np.eye(3), np.array([j["j"], 0.0, 0.0])),
                                  reach=lambda *x: 0.1)
    s.step_toward = lambda cur, want, start: (want, {"j": want.translation[0]}, 1.0)
    s.solve_ik = lambda goal, start: {"j": goal.translation[0]}
    s.plan = lambda target: target
    s.check_and_show = lambda t, label: print(f"   plan: {label}")
    s.confirm = lambda q: (print("   ?", q), answers.pop(0) if answers else False)[1]
    def execute(t):   # reaches only (1 - sag) of the way
        s.executed.append(t["j"])
        if sag >= 1.0: return   # the arm does not move at all
        if bias: s.joints["j"] = t["j"] - bias   # constant offset (the sag the loop is meant to remove)
        else: s.joints["j"] += (1 - sag) * (t["j"] - s.joints["j"])   # proportional undershoot
    s.execute = execute
    out = []
    try:
        s.run()
    except G.Rejected as e:
        out.append(str(e))
    n = len(s.executed) - 1
    err = abs(s.joints["j"] - goal) * 1000
    good = n == expect_corrections and (err <= 5.0) == expect_reached
    ok &= good
    print(f"[{'PASS' if good else 'FAIL'}] {name}: {n} correction(s), final error {err:.1f} mm {out}")

scenario("8 mm constant sag: one correction fixes it", 0.0, [True] * 4, 1, True, bias=0.008)
scenario("4 mm miss needs no correction", 0.0, [True] * 4, 0, True, bias=0.004)
scenario("10 % proportional undershoot: within 5 mm after 3", 0.10, [True] * 4, 3, True)
scenario("declined correction leaves the arm", 0.0, [True, False], 0, False, bias=0.008)
scenario("arm does not move: stops after one useless correction", 1.0, [True] * 4, 1, False, goal=0.02)
scenario("miss over 3 cm: no automatic correction", 0.0, [True] * 4, 0, False, bias=0.04)
print("RESULT:", "ALL PASS" if ok else "FAILED"); sys.exit(0 if ok else 1)
