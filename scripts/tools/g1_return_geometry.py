#!/usr/bin/env python3
"""Sweep of the bridge's safe return, offline (no ROS nodes): random arm poses back to the real resting engage pose. The bridge's own path check
(g1_return_check, same code as the node) picks a tier per arm; an independent implementation here (Python, pinocchio) then walks the chosen path,
following the command and sagging (q = cmd - tau_g / kp), and counts paths that bring a hand closer to the body than min(2 cm, the best clearance
reached so far). Also reports how often the FULL path without that check would have done so. Also imported by g1_return_test.py for the geometry.
Inside a g1 sim shell:   python3 scripts/tools/g1_return_geometry.py [--poses 1000]"""
import argparse, math, multiprocessing, os, subprocess, sys
import coal  # noqa: F401
import numpy as np
import pinocchio as pin
from ament_index_python.packages import get_package_share_directory

ARM = ["shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw"]
NAMES = [f"{s}_{j}_joint" for s in ("left", "right") for j in ARM]
# real resting pose on the gantry (2026-12-11 dry-run recording, hands from the 2026-12-07 bag): the hands touch the hips
REST_ARMS = [0.054684, 0.139269, -1.942403, 1.455448, -0.415841, 0.137124, 0.116079, 0.107714, -0.116259, 0.123294, 1.372517, -1.012619, 0.054085, 0.039740]
HANDS = {"left_hand_thumb_0": 0.19, "left_hand_thumb_1": 0.92, "left_hand_thumb_2": 0.72, "left_hand_middle_0": -0.25, "left_hand_middle_1": -0.08,
         "left_hand_index_0": -0.19, "left_hand_index_1": -0.02, "right_hand_thumb_0": -0.52, "right_hand_thumb_1": -0.60, "right_hand_thumb_2": -1.07,
         "right_hand_index_0": 1.32, "right_hand_index_1": 1.70, "right_hand_middle_0": 1.36, "right_hand_middle_1": 1.70}
KP, RETURN_ROLL = 40.0, 0.85


class Model:
    def __init__(self):
        share = get_package_share_directory("g1_description")
        urdf = share + "/urdf/g1_29dof_with_hand.urdf"
        self.model = pin.buildModelFromUrdf(urdf)
        self.data = self.model.createData()
        self.geom = pin.buildGeomFromUrdf(self.model, urdf, pin.GeometryType.COLLISION, package_dirs=[share.rsplit("/", 1)[0]])
        names = [g.name for g in self.geom.geometryObjects]
        body = [i for i, n in enumerate(names) if any(k in n for k in ("pelvis", "waist", "torso", "head", "logo", "hip", "knee", "ankle"))]
        for g in self.geom.geometryObjects:
            g.geometry.computeLocalAABB()
        self.pairs = {}
        for side in ("left", "right"):
            gm = self.geom.copy()
            gm.removeAllCollisionPairs()
            for h in (i for i, n in enumerate(names) if n.startswith((side + "_hand_", side + "_wrist_"))):
                for b in body:
                    gm.addCollisionPair(pin.CollisionPair(h, b))
            self.pairs[side] = (gm, pin.GeometryData(gm))
        self.qi = {n: self.model.joints[self.model.getJointId(n)].idx_q for n in self.model.names[1:]}

    def q(self, arms, hands=None):
        q = pin.neutral(self.model)
        for n, v in (hands or HANDS).items():
            q[self.qi[n + "_joint"]] = v
        for n, v in zip(NAMES, arms):
            q[self.qi[n]] = v
        return q

    def gravity(self, arms):
        g = pin.computeGeneralizedGravity(self.model, self.data, self.q(arms))
        return np.array([g[self.model.joints[self.model.getJointId(n)].idx_v] for n in NAMES])

    def sag(self, cmd):
        q = np.array(cmd)
        for _ in range(3):
            q = cmd - self.gravity(q) / KP
        return q

    def clearance(self, arms, side, cap=10.0, hands=None):
        """closest hand/wrist-to-body distance [m], at most cap; bounding spheres skip pairs that cannot be the closest"""
        gm, gd = self.pairs[side]
        pin.updateGeometryPlacements(self.model, self.data, gm, gd, self.q(arms, hands))
        bound = []
        for k, p in enumerate(gm.collisionPairs):
            c, r = [], []
            for i in (p.first, p.second):
                g = gm.geometryObjects[i].geometry
                c.append(gd.oMg[i].act(g.aabb_center))
                r.append(g.aabb_radius)
            bound.append((np.linalg.norm(c[0] - c[1]) - r[0] - r[1], k))
        best, who = cap, None
        for lb, k in sorted(bound):
            if lb >= best:
                break
            d = pin.computeDistance(gm, gd, k).min_distance
            if d < best:
                best, who = d, (gm.geometryObjects[gm.collisionPairs[k].first].name, gm.geometryObjects[gm.collisionPairs[k].second].name)
        return best, who


FULL, SHOULDER, NONE = 2, 1, 0
MARGIN, TOL = 0.02, 0.006   # the bridge allows 3 mm below; 3 mm more for the different sampling of this check


def return_path(start, engage, tiers=(FULL, FULL), step=0.02):
    """commanded arm poses along RETURNING (mirror of returnPhaseTarget in safe_return.hpp; every joint at the same speed)"""
    cmd, out, sign = np.array(start, float), [], (1, -1)
    park = [max(RETURN_ROLL, sign[s] * engage[7 * s + 1]) for s in (0, 1)]
    tiers = list(tiers)
    for s in (0, 1):
        roll = 7 * s + 1
        if not (sign[s] * cmd[roll] > park[s] + 0.1 or any(abs(cmd[i] - engage[i]) > 0.1 for i in range(7 * s, 7 * s + 7) if i != roll)):
            tiers[s] = NONE
    for phase in range(5):   # roll out | elbow, wrists | yaw | pitch | roll in to the park angle
        target = cmd.copy()
        for s in (0, 1):
            roll = 7 * s + 1
            if tiers[s] == NONE:
                continue
            if phase == 0:
                target[roll] = sign[s] * max(sign[s] * cmd[roll], park[s])
            elif tiers[s] != FULL:
                continue
            elif phase == 4:
                target[roll] = sign[s] * park[s]
            else:
                for j in ((3, 4, 5, 6), (2,), (0,))[phase - 1]:
                    target[7 * s + j] = engage[7 * s + j]
        far = np.max(np.abs(target - cmd))
        if far > 1e-6:
            for d in np.linspace(0, far, int(far / step) + 2)[1:]:
                out.append(cmd + np.clip(target - cmd, -d, d))
            cmd = target
    return out


def walk(m, start, engage, side, tiers):
    """(passes, worst clearance) of one arm along the path, following and sagging"""
    ok, worst = True, MARGIN
    path = [np.array(start, float)] + return_path(start, engage, tiers)
    for sag in (False, True):
        reached = -1e9
        for c in path:
            d = m.clearance(m.sag(c) if sag else c, ("left", "right")[side], MARGIN)[0]
            if reached > -1e8 and d < min(MARGIN, reached) - TOL:
                ok = False
            reached, worst = max(reached, d), min(worst, d)
    return ok, worst


_M = None


def _verify(case):
    global _M
    _M = _M or Model()
    pose, engage, side, tier = case
    tiers = [NONE, NONE]
    tiers[side] = tier
    ok, worst = walk(_M, pose, engage, side, tiers)
    full_ok = ok if tier == FULL else walk(_M, pose, engage, side, [FULL if i == side else NONE for i in (0, 1)])[0]
    s = ("left", "right")[side]
    start = min(_M.clearance(_M.sag(pose) if sag else pose, s, 0.05)[0] for sag in (False, True))   # following and sagging
    return ok, worst, full_ok, start


def cpp_check(cases):
    """cases: (commanded arms, engage arms) -> per case [tier left, tier right, start left, start right, ms] from the bridge's own code"""
    from ament_index_python.packages import get_package_prefix
    share = get_package_share_directory("g1_description")
    exe = get_package_prefix("g1_arm_bridge") + "/lib/g1_arm_bridge/g1_return_check"
    order = [f"{s}_hand_{f}" for s, fs in (("left", ("thumb_0", "thumb_1", "thumb_2", "middle_0", "middle_1", "index_0", "index_1")),
                                             ("right", ("thumb_0", "thumb_1", "thumb_2", "index_0", "index_1", "middle_0", "middle_1"))) for f in fs]
    text = "".join(" ".join(f"{v:.9f}" for v in (*p, *e, *(HANDS[n] for n in order))) + "\n" for p, e in cases)
    r = subprocess.run([exe, share + "/urdf/g1_29dof_with_hand.urdf", share.rsplit("/", 1)[0]], input=text, capture_output=True, text=True, check=True, timeout=1200)
    return [[float(v) for v in line.split()] for line in r.stdout.splitlines()]


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--poses", type=int, default=1000, help="poses per set")
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args()
    m = Model()
    lim = [(m.model.lowerPositionLimit[m.qi[n]], m.model.upperPositionLimit[m.qi[n]]) for n in NAMES]
    work = [(-1.5, 0.5), (0.0, 1.4), (-1.2, 1.2), (-0.3, 1.8), (-1.2, 1.2), (-0.8, 0.8), (-0.8, 0.8)]   # where an operator would put the arm
    mirror = np.array([1, -1, -1, 1, -1, 1, -1])
    rest = np.array(REST_ARMS)
    known = rest.copy()
    known[:7] = [-2.86, -1.08, 1.6, 0.86, -1.12, 0.63, -1.19]   # arm overhead behind the back: the full path takes the left wrist to the head
    failed = False
    with multiprocessing.Pool(min(20, os.cpu_count())) as pool:
        for label, front in (("front workspace", True), ("whole joint range", False), ("whole range, other engage poses", False), ("known bad pose", False)):
            for side, sn in ((0, "left"), (1, "right")):
                if label == "known bad pose" and side == 1:
                    continue
                rng = np.random.default_rng(a.seed + side)
                cases = []
                for _ in range(1 if label == "known bad pose" else a.poses):
                    pose, engage = rest.copy(), rest.copy()
                    if label == "known bad pose":
                        pose = known
                    elif front:
                        pose[7 * side:7 * side + 7] = [rng.uniform(*r) for r in work] * (mirror if side else 1)
                    else:
                        pose[7 * side:7 * side + 7] = [rng.uniform(*r) for r in lim[7 * side:7 * side + 7]]
                    if label.endswith("engage poses"):   # engaged somewhere else than the resting pose (e.g. after a restart)
                        engage[7 * side:7 * side + 7] = np.clip(rest[7 * side:7 * side + 7] + rng.uniform(-0.6, 0.6, 7), *zip(*lim[7 * side:7 * side + 7]))
                    cases.append((pose, engage))
                plans = cpp_check(cases)
                res = pool.map(_verify, [(p, e, side, int(r[side])) for (p, e), r in zip(cases, plans)], chunksize=4)
                tiers = [int(r[side]) for r in plans]
                bad = sum(not c[0] for c in res)
                clear = [c for c in res if c[3] >= MARGIN]   # clear of the body both following and sagging
                worst_clear = min((c[1] for c in clear), default=None)
                good = [t for c, t in zip(res, tiers) if c[3] >= 0.05]   # as MoveIt / g1_pose would leave an arm
                times = sorted(r[4] for r in plans)
                failed |= bad > 0
                print(f"{label}, {sn}: {len(cases)} poses | full {tiers.count(2)}, shoulder only {tiers.count(1)}, no motion {tiers.count(0)} | "
                      f"of {len(good)} starting >= 5 cm clear: full {good.count(2)}, shoulder {good.count(1)}, none {good.count(0)} | UNSAFE chosen paths {bad} | "
                      f"worst clearance from a >= 2 cm start {'-' if worst_clear is None else f'{worst_clear * 100:.1f} cm'} | "
                      f"full path unchecked would be unsafe in {sum(not c[2] for c in res)} | check time median {times[len(times) // 2]:.0f}, max {times[-1]:.0f} ms", flush=True)
    print("RESULT:", "FAILED" if failed else "ALL PASS")
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
