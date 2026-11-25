# g1_description

URDF and meshes are copied from Unitree's `unitree_ros` repository, `robots/g1_description`:
https://github.com/unitreerobotics/unitree_ros  commit 157ff950351e5f535e03c5d85a16b7d594b3dbcc (2026-11-13)
Files: `urdf/g1_29dof_with_hand.urdf` (G1 29-DoF + Dex3-1 hands, default; upstream `g1_29dof_with_hand.urdf`) and `urdf/g1_29dof.urdf` (no hands, alternative).
Changes to both: (1) mesh paths rewritten from `meshes/X` to `package://g1_description/meshes/X`; (2) simple collision primitives added to `pelvis`, `waist_yaw_link`, `waist_roll_link`, which have no collision geometry upstream (sized from their STL bounding boxes; marked with XML comments).
Only the meshes referenced by these two URDFs were copied (52 files). License: BSD 3-Clause, Copyright (c) 2016-2022 HangZhou YuShu TECHNOLOGY CO.,LTD. (see LICENSE.unitree).
