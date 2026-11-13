# WIT robot descriptions

This directory contains the canonical mechanical descriptions used by
Pinocchio, ROS2, Web visualization, MuJoCo and Isaac Sim.

```text
WIT_description/
├── urdf/
│   ├── ReBot_Arm_WIT.urdf
│   └── ReBot_Arm_DM.urdf
├── meshes/
├── SOURCE.md
└── LICENSE-CERN-OHL-W-2.0.txt
```

`WIT_description` is the only runtime copy of the mechanical assets. The
geometry was adapted from the licensed upstream model; provenance is recorded
in `SOURCE.md`. The WIT and DM variants currently share identical geometry,
so they intentionally share `meshes/` instead of duplicating binary assets.
Their URDF files remain separate because masses and joint limits differ.
Consumers must not keep package-local URDF or Mesh copies.

Each model has eight Pinocchio configuration variables: six revolute arm
joints and two prismatic finger joints.  The physical WIT arm has seven
motors. Software in `WIT_pinocchio/wit_pinocchio/mapping/wit_joint_map.py` converts
the J7 motor range from 0 to -5.7 radians into the two opposing finger
translations from 0 to 0.05 metres.

The motor masses associated with BT0511 and BT0405 are used as a first-order
correction to the upstream assembly masses. The difference is added to the
corresponding downstream link; the original centre-of-mass origins and inertia
tensors remain unchanged. See
`SOURCE.md` for the exact mapping and limitations.  Accurate dynamics still
require WIT assembly CAD mass properties or measured link-level values.  This
approximation does not change FK, IK or MeshCat kinematic playback.

The DM model is the upstream Seeed B601-DM description. Its physical motor
assignment is J4340P for J1--J3 and J4310 for J4--J7. Product and transport
metadata live in `configs/robots/dm_rebot_v1.yaml`, not in the URDF.
