# Provenance

The Python modules and the tests in this package are new workshop code under
the Apache-2.0 license in `LICENSE`. They use the following sources.

## Robot runner

The serial link and its protocol, the checks before arming, the gyro bias
measurement, the stand ramp, the safe stop, the firmware watch, the tilt
filter and the joint velocity filter are `mp4_rl.deploy` from
[mini_pupper_4_rl](https://github.com/mangdangroboticsclub/mini_pupper_4_rl)
at commit `64021d25e2c31798e64d59916ecb94ed6aa60041` (Apache-2.0), used from
the installed `mp4_rl` Python package. The calibration contract is loaded from
[mini_pupper_4_sim](https://github.com/mangdangroboticsclub/mini_pupper_4_sim)
at tag `v0.2.0` (Apache-2.0), installed as the `mp4_sim` Python package.
Neither is copied into this package.

## Tests

The tests drive the fake servo board `tests/cpu/fake_esp32.py` of the same
`mini_pupper_4_rl` commit, imported from a checkout given by `MP4_RL_REPO`.
It is not copied into this package.
They also use that commit's test calibration, `tests/cpu/data/sku2_contract_test.json`.

The session-style fake board `test/fake_firmware_dev.py` subclasses that fake
and follows the link rules of the servo board firmware
[minipupper_4_mcu](https://github.com/mangdangroboticsclub/minipupper_4_mcu)
(branch `firmware-dev`, `main/pi/rl_link.cc`, Apache-2.0); no firmware code is
copied. The `current` servo mode's gains are that firmware's walking preset
(`main/robot/moves_mpe.inc`).
