# Asset provenance

Imported from [mangdangroboticsclub/mini_pupper_4_sim](https://github.com/mangdangroboticsclub/mini_pupper_4_sim)
at commit `775bf06be9dcfcaf679d72aed88797bee606c165` (`v0.2.0`-era finalized assets).

| Destination | Source |
|---|---|
| `urdf/sku_2_urdf_fixed.urdf` | `src/mp4_sim/robot/assets/sku_2/urdf/sku_2_urdf_fixed.urdf` |
| `meshes/` | `src/mp4_sim/robot/assets/sku_2/meshes/` |
| `config/standing_joint_states.yaml` | `stand_joint_rad` in `src/mp4_sim/robot/assets/sku_2/measured/sku2_contract.json` |

The 26 visual/collision mesh references changed from
`package://sku_2_urdf_fixed/meshes/` to
`package://mini_pupper_4_description/meshes/`; all other URDF content is copied
verbatim. Meshes are unmodified. `LICENSE` and `NOTICE` are copied from the
source repository.

Standing-pose joint mapping: `FR_hip/thigh/calf` maps to
`front_right_hip/leg_upper/leg_lower_joint`, with equivalent mappings for FL,
RR, and RL.
