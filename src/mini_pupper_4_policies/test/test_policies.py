import hashlib
import json
from pathlib import Path

import numpy as np


PACKAGE_DIR = Path(__file__).resolve().parents[1]
EXPECTED_HASHES = {
    "walker": "5f7f2d70864c377c87aef3ae7546ed9def5c7deac862e21b22644c6a083372dd",
    "getup": "6b537110f8924d66a648882b2ddc24b065a39450b718c9731f1ab57b91be5c6d",
}


def test_policy_bundles_are_complete_and_unmodified():
    for skill, expected_hash in EXPECTED_HASHES.items():
        policy_dir = PACKAGE_DIR / "policies" / skill
        for filename in (
            "config.json",
            "policy.npz",
            "sku2_contract.json",
            "sku2_joint_limits.json",
        ):
            assert (policy_dir / filename).is_file()

        policy_path = policy_dir / "policy.npz"
        assert hashlib.sha256(policy_path.read_bytes()).hexdigest() == expected_hash
        json.loads((policy_dir / "config.json").read_text())
        json.loads((policy_dir / "sku2_contract.json").read_text())
        json.loads((policy_dir / "sku2_joint_limits.json").read_text())

        with np.load(policy_path, allow_pickle=False) as policy:
            metadata = json.loads(policy["meta"].item())
            assert metadata["kind"] == ("walk" if skill == "walker" else "getup")
            assert policy["W0"].shape[0] > 0
            assert policy["fixture_obs"].shape[0] == 256
            assert policy["fixture_act"].shape[0] == 256
            assert np.isfinite(policy["fixture_obs"]).all()
            assert np.isfinite(policy["fixture_act"]).all()
