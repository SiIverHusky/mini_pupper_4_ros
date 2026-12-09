# mini_pupper_4_description

Use this package to load the Mini Pupper 4+ URDF, publish its TF tree, and
inspect the standing model in RViz2.

## Prerequisites

Build and source the ROS 2 Jazzy workspace:

```bash
build_ws
source ~/ros2_ws/install/setup.bash
```

## Visualize the robot

Start the model, standing joint states, and RViz2:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch mini_pupper_4_description visualization.launch.py rviz:=true
```

Open RViz2 when using the Dev Container:

<http://localhost:6082/vnc.html?autoconnect=true&resize=scale>

The supplied RViz2 configuration uses `base_link` as its fixed and target
frame. It displays the robot model, TF, and joint states.

The launch file starts:

- `robot_state_publisher` with `urdf/sku_2_urdf_fixed.urdf`;
- `joint_state_publisher` with the calibrated positions in
  `config/standing_joint_states.yaml`;
- RViz2 with `rviz/mini_pupper_4.rviz` when `rviz:=true`.

The joint-state node publishes the configured standing pose at 30 Hz. It does
not provide an interactive joint slider and does not drive motors.

RViz2 renders the RobotModel through TF. The supplied configuration does not
enable a TF display. Enable **TF** in RViz2 when inspecting frames, and use
`ros2 topic echo /joint_states` to inspect individual joint values.

## Publish only the model and standing pose

```bash
ros2 launch mini_pupper_4_description visualization.launch.py rviz:=false
```

`rviz` defaults to `false`, so it can also be omitted.

## Use another joint-state source

Disable the standing-pose publisher when a simulator or hardware driver owns
`/joint_states`:

```bash
ros2 launch mini_pupper_4_description visualization.launch.py \
  publish_joint_states:=false
```

Keep `robot_state_publisher` running so joint states continue to produce TF.
Do not run multiple publishers on the same joint-state stream without a
deliberate ownership plan.

## Select simulation time or another display

```bash
ros2 launch mini_pupper_4_description visualization.launch.py \
  use_sim_time:=true rviz:=true rviz_display:=:100
```

Use `use_sim_time:=true` only when a `/clock` source is running. Display
`:100` is the RViz2 noVNC desktop and must already be started.

## Embed the model in another launch file

Include `visualization.launch.py`. Set `publish_joint_states:=false` when the
including system supplies `/joint_states`, and set `rviz:=false` when RViz2 is
managed separately.

Inspect published data:

```bash
ros2 topic echo /robot_description --once
ros2 topic echo /joint_states --once
ros2 topic list | grep '^/tf'
```

## Package contents

- `urdf/sku_2_urdf_fixed.urdf`: robot links, joints, and mesh references.
- `meshes/`: original collision STL geometry plus 36 colored visual parts in
  `meshes/parts/`, referenced through
  `package://mini_pupper_4_description/meshes/`. The yellow, dark, and gray
  material palette matches the SKU2 model in `mpx-sandbox`. The six
  `meshes/parts/acc_*.stl` files are the front display and the Raspberry Pi,
  and `meshes/parts/display_face.dae` with `screen_face.png` is the face on
  the display's screen; `mini_pupper_4_mujoco`'s
  `urdf/mini_pupper_4.urdf.xacro` uses them.
- `config/standing_joint_states.yaml`: standing joint positions and 30 Hz
  publisher settings.
- `launch/visualization.launch.py`: model, joint-state, and RViz2 launch.
- `rviz/mini_pupper_4.rviz`: RViz2 configuration.

## Test the package

```bash
cd ~/ros2_ws
colcon test --packages-select mini_pupper_4_description
colcon test-result --verbose
```

For simulated locomotion, use `mini_pupper_4_control`. For a physical robot,
use its calibrated hardware driver and safety controls.

See [PROVENANCE.md](PROVENANCE.md) for source attribution and license scope.
