#!/usr/bin/env python3
"""Hand/wrist-to-body clearance along the bridge's RETURNING path, offline (no ROS nodes): random arm poses at least --start cm clear (what MoveIt
can leave behind) back to the real resting engage pose, with and without gravity sag (quasi-static q = cmd - tau_g / kp). The path logic here must
mirror startReturn() / nextReturnPhase() in g1_arm_bridge; g1_return_test.py checks the bridge itself. Also imported by that test."""
import argparse, math, sys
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

    def q(self, arms):
        q = pin.neutral(self.model)
        for n, v in HANDS.items():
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

    def clearance(self, arms, side, stop_below=-1.0):
        """closest hand/wrist-to-body distance [m]; bounding spheres skip pairs that cannot be the closest"""
        gm, gd = self.pairs[side]
        pin.updateGeometryPlacements(self.model, self.data, gm, gd, self.q(arms))
        bound = []
        for k, p in enumerate(gm.collisionPairs):
            c, r = [], []
            for i in (p.first, p.second):
                g = gm.geometryObjects[i].geometry
                c.append(gd.oMg[i].act(g.aabb_center))
                r.append(g.aabb_radius)
            bound.append((np.linalg.norm(c[0] - c[1]) - r[0] - r[1], k))
        best, who = 10.0, None
        for lb, k in sorted(bound):
            if lb >= best:
                break
            d = pin.computeDistance(gm, gd, k).min_distance
            if d < best:
                best, who = d, (gm.geometryObjects[gm.collisionPairs[k].first].name, gm.geometryObjects[gm.collisionPairs[k].second].name)
            if best < stop_below:
                break
        return best, who


def return_path(start, engage, n=12):
    """commanded arm poses along RETURNING (same phases as the bridge; every joint at the same speed)"""
    cmd, out = np.array(start, float), []
    park = [max(RETURN_ROLL, (1 if s == 0 else -1) * engage[7 * s + 1]) for s in (0, 1)]
    sign, need = (1, -1), []
    for s in (0, 1):
        roll = 7 * s + 1
        need.append(sign[s] * cmd[roll] > park[s] + 0.1 or any(abs(cmd[i] - engage[i]) > 0.1 for i in range(7 * s, 7 * s + 7) if i != roll))
    for phase in range(5):   # roll out | elbow, wrists | yaw | pitch | roll in to the park angle
        target = cmd.copy()
        for s in (0, 1):
            roll = 7 * s + 1
            if not need[s]:
                continue
            if phase == 0:
                target[roll] = sign[s] * max(sign[s] * cmd[roll], park[s])
            elif phase == 4:
                target[roll] = sign[s] * park[s]
            else:
                for j in ((3, 4, 5, 6), (2,), (0,))[phase - 1]:
                    target[7 * s + j] = engage[7 * s + j]
        far = np.max(np.abs(target - cmd))
        if far > 1e-6:
            for d in np.linspace(0, far, max(2, int(n * far) + 2))[1:]:
                out.append(cmd + np.clip(target - cmd, -d, d))
            cmd = target
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--poses", type=int, default=150, help="poses per set")
    ap.add_argument("--start", type=float, default=5.0, help="cm of clearance the start pose must have")
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args()
    m = Model()
    rng = np.random.default_rng(a.seed)
    lim = [(m.model.lowerPositionLimit[m.qi[n]], m.model.upperPositionLimit[m.qi[n]]) for n in NAMES[:7]]
    work = [(-1.5, 0.5), (0.0, 1.4), (-1.2, 1.2), (-0.3, 1.8), (-1.2, 1.2), (-0.8, 0.8), (-0.8, 0.8)]   # where an operator would put the arm
    failed = False
    for label, ranges in (("front workspace", work), ("whole joint range", lim)):
        for sag in (False, True):
            for side, s in (("left", 0), ("right", 1)):
                done, worst, bad = 0, (10.0, None, None), 0
                rng = np.random.default_rng(a.seed + s)
                while done < a.poses:
                    pose = np.array(REST_ARMS)
                    v = np.array([rng.uniform(*r) for r in ranges])
                    if side == "right":
                        v *= np.array([1, -1, -1, 1, -1, 1, -1])
                        if ranges is lim:
                            v = np.array([rng.uniform(m.model.lowerPositionLimit[m.qi[n]], m.model.upperPositionLimit[m.qi[n]]) for n in NAMES[7:]])
                    pose[7 * s:7 * s + 7] = v
                    if m.clearance(m.sag(pose) if sag else pose, side, a.start / 100)[0] < a.start / 100:
                        continue
                    done += 1
                    low = (10.0, None)
                    for c in return_path(pose, REST_ARMS):
                        d = m.clearance(m.sag(c) if sag else c, side)
                        if d[0] < low[0]:
                            low = d
                    bad += low[0] < 0.02
                    if low[0] < worst[0]:
                        worst = (low[0], low[1], np.round(pose[7 * s:7 * s + 7], 2).tolist())
                failed |= bad > 0
                print(f"{label}, {'sag' if sag else 'no sag'}, {side}: {a.poses} poses, {bad} come under 2 cm; worst {worst[0] * 100:.1f} cm {worst[1]} from {worst[2]}", flush=True)
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
