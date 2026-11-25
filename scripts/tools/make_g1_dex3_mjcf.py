#!/usr/bin/env python3
"""Generate unitree_robots/g1/g1_29dof_dex3.xml and scene_29dof_dex3.xml for unitree_mujoco.

Body = g1_29dof.xml unchanged (joints, actuators 0-28, sensors 0-94). The rubber hand is replaced by the Dex3-1 hand taken from
unitree_ros robots/g1_description/g1_29dof_with_hand.xml (the model that matches our URDF): wrist_yaw_link gets the Dex3 inertial (it
includes the palm) and palm geoms, and the finger bodies become children of the wrist_yaw_link body. Appended: 14 hand actuators
(left 29-35, right 36-42, Dex3 motor order) and matching jointpos/jointvel/jointactuatorfrc sensors after the existing sensors (so the
body sensor layout the bridge relies on is unchanged).
Usage: make_g1_dex3_mjcf.py <unitree_mujoco/unitree_robots/g1> <unitree_ros/robots/g1_description>"""
import copy, shutil, sys, os
import xml.etree.ElementTree as ET

G1, UR = sys.argv[1], sys.argv[2]
DEX3 = ["thumb_0", "thumb_1", "thumb_2", "middle_0", "middle_1", "index_0", "index_1"]
# Dex3 motors are tiny (finger inertia ~1e-5 kg m^2) and the bridge applies PD torques explicitly at 1 kHz (kd 0.1): without motor
# (reflected) inertia that is numerically unstable. These values are a simulation choice, not Unitree data.
HAND_JOINT_DYN = {"armature": "0.001", "damping": "0.02", "frictionloss": "0.01"}

body_tree = ET.parse(os.path.join(G1, "g1_29dof.xml")); R = body_tree.getroot()
H = ET.parse(os.path.join(UR, "g1_29dof_with_hand.xml")).getroot()

def find_body(root, name):
    for b in root.iter("body"):
        if b.get("name") == name: return b
    raise KeyError(name)

asset = R.find("asset"); h_asset = H.find("asset")
copied = []
for side in ("left", "right"):
    bg, bh = find_body(R, f"{side}_wrist_yaw_link"), find_body(H, f"{side}_wrist_yaw_link")
    # 1) inertial: Dex3 palm included (0.4574 kg) instead of the rubber hand (0.2546 kg)
    old = bg.find("inertial"); idx = list(bg).index(old); bg.remove(old); bg.insert(idx, copy.deepcopy(bh.find("inertial")))
    # 2) geoms: drop the rubber hand visual, add the Dex3 palm visual+collision geoms
    for g in list(bg.findall("geom")):
        if g.get("mesh") == f"{side}_rubber_hand": bg.remove(g)
    first_child_body = next((i for i, c in enumerate(bg) if c.tag == "body"), len(bg))
    pos = first_child_body
    for g in bh.findall("geom"):
        if g.get("mesh") == f"{side}_hand_palm_link":
            bg.insert(pos, copy.deepcopy(g)); pos += 1
    # 3) finger bodies (children of the wrist_yaw body in the unitree_ros model)
    for c in bh.findall("body"):
        nb = copy.deepcopy(c)
        for j in nb.iter("joint"): j.attrib.update(HAND_JOINT_DYN)
        bg.append(nb)
    # 4) mesh assets for this hand
    for m in h_asset.findall("mesh"):
        if m.get("name", "").startswith(f"{side}_hand_"):
            nm = copy.deepcopy(m)
            # unitree_mujoco already ships (different) meshes called <side>_hand_*_link.STL: never overwrite them, use a dex3_ prefix
            nm.set("file", "dex3_" + m.get("file"))
            asset.append(nm); copied.append(nm.get("file"))
            shutil.copy(os.path.join(UR, "meshes", m.get("file")), os.path.join(G1, "meshes", nm.get("file")))
# drop the (now unused) rubber hand meshes? keep them: harmless and keeps the body assets identical.

# 5) actuators 29-35 (left), 36-42 (right) in Dex3 motor order, force limit = joint actuatorfrcrange
act = R.find("actuator"); sens = R.find("sensor")
joint_rng = {j.get("name"): j.get("actuatorfrcrange") for j in R.iter("joint") if j.get("name")}
for side in ("left", "right"):
    for k in DEX3:
        jn = f"{side}_hand_{k}_joint"; lo, hi = joint_rng[jn].split()
        ET.SubElement(act, "motor", {"name": jn, "joint": jn, "ctrlrange": f"{lo} {hi}"})
for typ, suf in (("jointpos", "pos"), ("jointvel", "vel"), ("jointactuatorfrc", "torque")):
    for side in ("left", "right"):
        for k in DEX3:
            ET.SubElement(sens, typ, {"name": f"{side}_hand_{k}_{suf}", "joint": f"{side}_hand_{k}_joint"})

R.set("model", "g1_29dof_dex3")
ET.indent(body_tree, space="  ")
body_tree.write(os.path.join(G1, "g1_29dof_dex3.xml"), encoding="utf-8", xml_declaration=False)
# scene: same as scene_29dof.xml but including the hybrid body
sc = open(os.path.join(G1, "scene_29dof.xml")).read()
sc = sc.replace('<mujoco model="g1_29dof scene">', '<mujoco model="g1_29dof_dex3 scene">').replace('<include file="g1_29dof.xml"/>', '<include file="g1_29dof_dex3.xml"/>')
open(os.path.join(G1, "scene_29dof_dex3.xml"), "w").write(sc)
print(f"wrote g1_29dof_dex3.xml, scene_29dof_dex3.xml; copied {len(copied)} hand meshes")
