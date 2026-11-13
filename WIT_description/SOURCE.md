# WIT model source

- Upstream: https://github.com/Seeed-Projects/reBot-DevArm
- Upstream path: `Rebot_Arm_description/DM`
- Imported commit: `431b02c12fb645982be6f6242e2fbd77c767c46b`
- Repository asset owner: `WIT_description`
- Geometry: unchanged from upstream
- License: see `LICENSE-CERN-OHL-W-2.0.txt`

The six revolute-joint limits in `urdf/ReBot_Arm_WIT.urdf` use the WIT Web
application limits:

| Joint | Lower rad | Upper rad | Velocity rad/s |
|---|---:|---:|---:|
| J1 | -2.618 | 2.618 | 5 |
| J2 | -3.840 | 0 | 5 |
| J3 | -3.840 | 0 | 5 |
| J4 | -1.571 | 1.571 | 3 |
| J5 | -1.571 | 1.571 | 3 |
| J6 | -3.142 | 3.142 | 3 |

The gripper geometry and its two prismatic definitions are unchanged.  Motor
J7 feedback is mapped from `[-5.7, 0]` radians to opposing finger travel in
software rather than by adding a seventh revolute joint to the URDF.

Motor assignment recorded from the supplied WIT specifications:

| Physical joints | Model | Rated torque | Specification peak torque | Reduction | Mass |
|---|---|---:|---:|---:|---:|
| J1-J3 | BT0511 | 9 Nm | 30 Nm | 42:1 | 416 g |
| J4-J7 | BT0405 | 3 Nm | 7 Nm | 10:1 | 320 +/- 3 g |

The physical model names above are separate from the legacy compatibility
profiles: J1-J3 currently use the `4340P` wire-encoding profile and J4-J7 use
the `4310` profile.  Those profiles describe protocol ranges, not the actual
WIT motor model.

The WIT URDF uses a documented first-order mass correction relative to the DM
assembly model.  The DM reference motors are approximately 375 g (4340P,
40:1) and 300 g (4310, 10:1), so 41 g is added to each of `link1`--`link3`
and 20 g is added to each of `link4`--`link6` and `end_link`.  This assigns
each motor difference to the link downstream of its joint.  Total modeled
mass therefore increases by 0.203 kg, from 4.9291 kg to 5.1321 kg.

Per the current approximation, the DM centre-of-mass origins and inertia
tensors are intentionally retained unchanged.  This is suitable for an
initial gravity-compensation estimate, where mass and centre of mass drive
the static gravity term, but it is not a CAD-derived WIT dynamic model.  The
WIT assembly should eventually be measured or exported from CAD to replace
these approximations.

Reduction ratio is hardware metadata rather than a field in this URDF (which
does not define transmissions). The 42:1 and 10:1 values are recorded in
`configs/robots/wit_rebot_v1.yaml`. The BT0405 profile's conservative
7 Nm peak value is recorded; the higher maximum/stall point in its
performance curve is not treated as an allowed command limit.

## DM B601 model source

- Product: Seeed reBot Arm B601-DM
- Upstream: https://github.com/Seeed-Projects/reBotArm_control_py
- Upstream path: `urdf/DM`
- Imported commit: `6415d43130d1e143c70dc106096a857ac5556f81`
- Imported URDF: `urdf/ReBot_Arm_DM.urdf`
- Geometry: byte-identical to the existing canonical `meshes/` assets
- License: see `LICENSE-CERN-OHL-W-2.0.txt`

The DM URDF is retained separately from the WIT URDF because it records the
original B601-DM masses and limits. Both variants share the same canonical mesh
directory. The upstream URDF velocity values are model metadata; deployment
and controller profiles must impose independently validated operating limits
before real hardware is enabled.
