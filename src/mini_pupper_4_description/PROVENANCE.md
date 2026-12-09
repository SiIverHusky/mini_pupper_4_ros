# Asset provenance

Imported from [mangdangroboticsclub/mini_pupper_4_sim](https://github.com/mangdangroboticsclub/mini_pupper_4_sim)
at commit `775bf06be9dcfcaf679d72aed88797bee606c165` (`v0.2.0`-era finalized assets).

| Destination | Source |
|---|---|
| `urdf/sku_2_urdf_fixed.urdf` | `src/mp4_sim/robot/assets/sku_2/urdf/sku_2_urdf_fixed.urdf` |
| `meshes/*.STL` | `src/mp4_sim/robot/assets/sku_2/meshes/` |
| `meshes/parts/`, the 36 parts the URDF uses | `app/public/robot/sku_2/parts/` in `mpx-sandbox` at commit `96c3c8b` |
| `meshes/parts/acc_*.stl` | `src/mp4_sim/robot/assets/sku_2/parts/` |
| `meshes/parts/screen_face.png` | `src/mp4_sim/robot/assets/sku_2/parts/screen_face.png` |
| `meshes/parts/display_face.dae` | `src/mp4_sim/robot/assets/sku_2/parts/base_screen_face.obj`, converted |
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
`src/mp4_sim/robot/assets/sku_2/pupper.xml`.
`screen_face.png` is unmodified. `display_face.dae` is
`base_screen_face.obj` written as Collada, so that RViz2 can texture it: the
same four vertices and texture coordinates, with a material that maps
`screen_face.png` and has the emission (0.5) of the `face` material in
`pupper.xml`. The xacro adds it as the visual-only `display_face_link`.
`LICENSE` and `NOTICE` are copied from the source repository.

Standing-pose joint mapping: `FR_hip/thigh/calf` maps to
`front_right_hip/leg_upper/leg_lower_joint`, with equivalent mappings for FL,
RR, and RL.
