# Mini Pupper 4+ policies

Finalized SKU2 walker and get-up policy bundles, preserved as data packages for
later ROS 2 deployment integration. Each bundle contains the exported NumPy
network, metadata, training configuration, calibration contract, and measured
joint limits.

Installed locations:

```text
share/mini_pupper_4_policies/policies/walker/
share/mini_pupper_4_policies/policies/getup/
```

These files are not a ROS 2 controller and this package starts no nodes. Do not
run them against servos until the deployment runner, safety checks, robot
calibration, and hardware bringup have been integrated and tested.

The exported policies are specific to the shipped SKU2 calibration. Another
physical unit may require re-exported bounds; see the upstream robot guide.
