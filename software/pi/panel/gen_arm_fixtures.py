#!/usr/bin/env python3
"""Regenerate the Arm tab test fixtures from the real arm model (run after config/arm_model.json changes).

    python3 pi/panel/gen_arm_fixtures.py [path/to/arm_model.json]

Writes
  web/test_arm_model.json   a copy of the model (+ a _note), what test_arm.cjs tests against;
  web/test_arm_parity.json  armgeo.py fk() of every pose (joint points, tip, grip point, angles), what
                            test_arm_parity.cjs compares the panel's JS FK (armsim.js) with (max error 0.5 mm).
armgeo.py (tools/arm) is the reference: the same FK armtrial.py and the grab macro check with.
"""
import hashlib
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(REPO, "tools", "arm"))
import armgeo  # noqa: E402


def main(argv):
    src = argv[1] if len(argv) > 1 else os.path.join(REPO, "config", "arm_model.json")
    with open(src, "rb") as f:
        raw = f.read()
    model = json.loads(raw)
    sha = hashlib.sha1(raw).hexdigest()
    fixture = dict(model)
    fixture["_note"] = ("TEST FIXTURE: copy of config/arm_model.json (sha1 %s) made by pi/panel/gen_arm_fixtures.py. "
                        "Never served; re-run the script when the model changes." % sha[:12])
    with open(os.path.join(HERE, "web", "test_arm_model.json"), "w") as f:
        json.dump(fixture, f, indent=1)
        f.write("\n")
    poses = []
    for p in model["poses"]:
        r = armgeo.fk(model, p["us"])
        poses.append({"name": p["name"], "us": p["us"],
                      "points": {k: [round(x, 4) for x in v] for k, v in r["points"].items()},
                      "angles": {k: round(v, 4) for k, v in r["angles"].items()}})
    out = {"_note": "armgeo.py fk() of every pose in test_arm_model.json; made by pi/panel/gen_arm_fixtures.py",
           "model_sha1": sha, "poses": poses}
    with open(os.path.join(HERE, "web", "test_arm_parity.json"), "w") as f:
        json.dump(out, f, indent=1)
        f.write("\n")
    print("fixtures from %s (sha1 %s): %d poses" % (src, sha[:12], len(poses)))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
