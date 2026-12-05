"""Run the layout simulator's model past crossing X1 and replay its IR sensors into crossing_core.

    python3 crossing_with_sim.py path/to/dccex-panelworks/mqtt/layout_sim ./cx_replay

For each case (the freight at half and full throttle, clockwise and back), it prints what the
crossing did and whether the gate was down when the first car reached the road.
"""
import subprocess
import sys

sys.path.insert(0, sys.argv[1])
from layout_model import Layout  # noqa: E402

NAMES = {"X1a": "A", "X1i": "I", "X1b": "B"}


def timeline(step, forward, seconds):
    lay = Layout.load(sys.argv[1] + "/layout.json")
    lay.step(0)
    fr = lay.trains["freight"]
    fr.step = step
    fr.want_forward = forward
    lines, dt = [], 0.002
    for _ in range(int(seconds / dt)):
        for e in lay.step(dt):
            if e["type"] == "ir" and e["sensor"] in NAMES:
                lines.append(f"{int(lay.time * 1000)} {NAMES[e['sensor']]} {1 if e['covered'] else 0}")
    return lines


# must = the gate has to be down in time; the others show the limits of a 4 x 8 ft layout.
bad = 0
for step, fwd, secs, must, label in [
        (63, True, 40, True, "freight, half throttle (32.5 mph), from side a (X1a 86 in out)"),
        (126, True, 25, False, "freight, full throttle (65 mph), from side a"),
        (63, False, 30, False, "freight, half throttle, backing in from side b (X1b only 32 in out)")]:
    lines = timeline(step, fwd, secs)
    print(f"== {label}: {len(lines)} sensor changes")
    r = subprocess.run([sys.argv[2]], input="\n".join(lines) + "\n", capture_output=True, text=True)
    print(r.stdout, end="")
    if r.returncode != 0:
        print("   -> FAIL" if must else "   -> expected: not enough warning distance at this speed")
        bad += must
print("pass" if not bad else f"{bad} case(s) FAILED")
sys.exit(1 if bad else 0)
