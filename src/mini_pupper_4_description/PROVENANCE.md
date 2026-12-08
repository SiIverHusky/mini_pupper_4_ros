# Asset provenance

Imported from [mangdangroboticsclub/mini_pupper_4_sim](https://github.com/mangdangroboticsclub/mini_pupper_4_sim)
at commit `775bf06be9dcfcaf679d72aed88797bee606c165` (`v0.2.0`-era finalized assets).

| Destination | Source |
|---|---|
| `urdf/sku_2_urdf_fixed.urdf` | `src/mp4_sim/robot/assets/sku_2/urdf/sku_2_urdf_fixed.urdf` |
| `meshes/*.STL` | `src/mp4_sim/robot/assets/sku_2/meshes/` |
| `meshes/parts/` | `app/public/robot/sku_2/parts/` in `mpx-sandbox` at commit `96c3c8b` |
| `meshes/parts/acc_*.stl` | `src/mp4_sim/robot/assets/sku_2/parts/` at tag `v0.2.0` |
| `config/standing_joint_states.yaml` | `stand_joint_rad` in `src/mp4_sim/robot/assets/sku_2/measured/sku2_contract.json` |

Mesh references changed from `package://sku_2_urdf_fixed/meshes/` to
`package://mini_pupper_4_description/meshes/`. The original 13 meshes remain
unmodified and are used for collisions. The 36 visual meshes and material
palette come from the generated SKU2 MJCF in `mpx-sandbox`; its
`app/public/robot/sku_2/robot.xml` maps each part to its link and color.
The six `acc_*.stl` meshes (the front display and the Raspberry Pi) are
unmodified. This package's URDF does not use them:
`mini_pupper_4_mujoco`'s `urdf/mini_pupper_4.urdf.xacro` adds them as
visual-only links, with the colors of
`src/mp4_sim/robot/assets/sku_2/pupper.xml` at the same tag.
`LICENSE` and `NOTICE` are copied from the source repository.

Standing-pose joint mapping: `FR_hip/thigh/calf` maps to
`front_right_hip/leg_upper/leg_lower_joint`, with equivalent mappings for FL,
RR, and RL.
