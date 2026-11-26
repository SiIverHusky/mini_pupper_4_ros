# mini_pupper_4_policies

Use this package to locate the Mini Pupper 4+ walking and get-up policy bundles
from another ROS 2 package. This package installs policy data and calibration
contracts only. It does not provide ROS 2 nodes, an inference runtime, or a
motor driver.

## Prerequisites

Build and source the workspace:

```bash
build_ws
source ~/ros2_ws/install/setup.bash
```

Provide a separate inference application and hardware or simulation interface.
Do not use `ros2 run` to execute the policy files directly.

## Choose a policy

| Skill | Directory | Network weights |
| --- | --- | --- |
| Walking | `policies/walker/` | `policy.npz` |
| Get-up | `policies/getup/` | `policy.npz` |

Each bundle contains:

- `config.json`: training and control configuration;
- `policy.npz`: NumPy network arrays and evaluation fixtures;
- `sku2_contract.json`: servo order, joint order, policy targets, signs,
  standing poses, offsets, and tendon coefficients;
- `sku2_joint_limits.json`: measured joint limits.

Use the files from the same bundle. Do not mix one skill's weights with another
skill's contract or configuration.

## Locate installed files

Find the package share directory:

```bash
source ~/ros2_ws/install/setup.bash
ros2 pkg prefix --share mini_pupper_4_policies
```

Resolve policy paths in a launch file with `FindPackageShare` and
`PathJoinSubstitution`. Do not hard-code a user-specific workspace path.

Inspect a bundle from the source checkout:

```bash
python3 - <<'PY'
import json
from pathlib import Path
import numpy as np

bundle = Path('src/mini_pupper_4_policies/policies/walker')
config = json.loads((bundle / 'config.json').read_text())
contract = json.loads((bundle / 'sku2_contract.json').read_text())
with np.load(bundle / 'policy.npz', allow_pickle=False) as policy:
    print('Arrays:', sorted(policy.files))
    print('W0 shape:', policy['W0'].shape)
    print('Fixture observations:', policy['fixture_obs'].shape)
    print('Fixture actions:', policy['fixture_act'].shape)
print('Servo order:', contract['servo_order'])
print('Policy targets:', contract['policy_targets'])
print('Control decimation:', config['task']['decimation'])
PY
```

Run this script from the repository root with NumPy installed. It inspects
data; it does not run inference or move a robot.

## Integrate a runner

1. Load `policy.npz` with `allow_pickle=False`.
2. Implement the network using its stored arrays and metadata.
3. Match observation dimensions, history, units, normalization, and ordering.
4. Apply `sku2_contract.json` joint and policy-target ordering exactly.
5. Apply the configured action scale, signs, offsets, standing positions, and
   tendon conversion.
6. Enforce `sku2_joint_limits.json` and independent output limits.
7. Run at the timing defined by the bundle's `physics_dt` and `decimation`.
8. Compare runner outputs with `fixture_obs` and `fixture_act` before
   connecting actuators.
9. Validate the complete pipeline in simulation before a physical test.

The contracts use Mini Pupper 4+ SKU2 conventions. Do not transfer a policy to
another robot without adapting and validating its observations, actions,
calibration, and limits.

## Configure a ROS 2 consumer

Declare an execution dependency in the consumer's `package.xml`:

```xml
<exec_depend>mini_pupper_4_policies</exec_depend>
```

Use the installed share directory to construct paths. Keep inference, safety
checks, and actuator code in the consumer package.

## Prepare a physical test

1. Calibrate the robot's joint zero positions and directions.
2. Generate or review a unit-specific contract when calibration differs.
3. Support the robot and clear the surrounding area.
4. Verify observation and action ordering against the actual robot.
5. Enforce joint, velocity, and action limits outside the policy.
6. Provide an independent emergency stop and motor timeout.
7. Test the get-up and walking skills separately; do not switch policies while
   motors are active without a reviewed transition controller.

## Test bundle integrity

```bash
cd ~/ros2_ws
colcon test --packages-select mini_pupper_4_policies
colcon test-result --verbose
```

The tests check required files, JSON parsing, policy hashes, array shapes, and
finite evaluation fixtures.

See [PROVENANCE.md](PROVENANCE.md) for upstream references and the policy
license notice.
