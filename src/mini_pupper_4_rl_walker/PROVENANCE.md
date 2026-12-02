# Provenance

The Python modules and the test script in this package are new workshop code
under the Apache-2.0 license in `LICENSE`. They use the following sources.

## Policy

The walking and get-up policies are the SKU2 walker and get-up from
[mini_pupper_4_rl](https://github.com/mangdangroboticsclub/mini_pupper_4_rl)
at commit `64021d25e2c31798e64d59916ecb94ed6aa60041` (Apache-2.0). The node
loads them from `mini_pupper_4_policies/policies/walker/` and
`policies/getup/`, where they were copied byte-for-byte; see that package's
`PROVENANCE.md`.

## Policy and observation code

The policy arithmetic, the observation assembly, the observation history, the
joint velocity filter and the action decoder are `mp4_rl.common.policy` and
`mp4_rl.common.policy_file` from the same `mini_pupper_4_rl` commit, used from
the installed `mp4_rl` Python package. The fall detector, the tilt filter, the
get-up phase clock and the switching rules and constants in `getup.py`, and
the loading and pairing of each policy folder's calibration file, are
`mp4_rl.deploy.runner` from the same commit, imported, not copied. Neither is
copied into this package.

## Comparison test

`test/parity_play.py` compares this walker with `play.py` from the
[Mini Pupper RL tutorial](https://github.com/ugsfume/mini-pupper-rl-tutorial),
which it imports from a separate checkout given on the command line.
