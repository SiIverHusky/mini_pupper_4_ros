# Stanford controller provenance

The unchanged files in `vendor/` came from the local colleague repository
`mini_pupper_4_rl`, commit
`64021d25e2c31798e64d59916ecb94ed6aa60041`, path
`mp4_rl/common/data/classic_gait/`.

That repository records their upstream source as the official
`mangdangroboticsclub/minipupper_4_mcu` repository, branch `firmware-dev`,
commit `d2720006a795360506fb29713c7fc080329fc098`, path `main/robot/`.
The last upstream change to these files is recorded as
`a8c93dd21545025baf07f977a3f322ed56faa016`.

The gait was ported from `mangdangroboticsclub/StanfordQuadruped`, whose MIT
license is retained in `licenses/StanfordQuadruped-MIT.txt`.

The ROS 2 node, calibrated tick-to-URDF mapping, launch integration, and tests
are new workshop code. The calibrated constants match
`mini_pupper_4_policies/policies/walker/sku2_contract.json`.
