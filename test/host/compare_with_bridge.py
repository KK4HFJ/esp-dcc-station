"""Feed the same station messages and MQTT commands to dccex_mqtt_bridge.py (the reference)
and to the station's layout_mqtt (through lm_cli), and check they publish and command the same.

    python3 compare_with_bridge.py path/to/dccex_mqtt_bridge.py ./lm_cli
"""
import importlib.util
import subprocess
import sys
import types

BRIDGE, CLI = sys.argv[1], sys.argv[2]

# Steps: ("S", station text) or ("M", topic, payload). After R, the bridge forgets what it published.
STEPS = [
    ("S", "<iDCC-EX V-5.6.6 / ESP32-S3 / esp-dcc-station G-0.3.0>"),
    ("S", "<p0 A>\n<p0 B>\n<p0>\n"),
    ("S", "<H 1 0>\n<H 2 0>\n<H 3 1>\n"),
    ("S", '<jT 2 C "Siding">'), ("S", '<jT 4 T "Siding west">'),
    ("S", "<p1 A>\n<p1 B>\n<p1>\n<p1 MAIN>\n<p1 PROG>\n"),
    ("S", "<p1 A>\n<p1 B>\n<p1>\n<p1 JOIN>\n"),
    ("S", "<p0 A>\n<p1 B>\n<p1 PROG>\n"),
    ("S", "<l 3 0 169 0>"), ("S", "<l 3 0 169 0>"), ("S", "<l 3 0 169 1>"), ("S", "<l 3 0 169 5>"),
    ("S", "<l 3 0 41 5>"), ("S", "<l 3 0 129 5>"), ("S", "<l 1225 0 255 268435456>"), ("S", "<l 1225 0 0 0>"),
    ("S", "<H 2 1>"), ("S", "<H 2 1>"), ("S", "<H 2 0>"),
    ("S", "<jI 120 4>"), ("S", "<jI -1 0>"), ("S", "<* a diagnostic *>"),
    ("M", "layout/power/set", "ON"), ("M", "layout/power/set", "off"), ("M", "layout/power/set", "JOIN"),
    ("M", "layout/power/set", "maybe"),
    ("M", "layout/turnout/2/set", "T"), ("M", "layout/turnout/2/set", "close"), ("M", "layout/turnout/7/set", "1"),
    ("M", "layout/turnout/2/set", "sideways"),
    ("M", "layout/loco/3/set", '{"speed": 40, "dir": "F"}'), ("M", "layout/loco/3/set", '{"speed":12}'),
    ("M", "layout/loco/3/set", '{"dir":"R","speed":200}'), ("M", "layout/loco/3/set", "STOP"),
    ("M", "layout/loco/3/set", "estop"), ("M", "layout/loco/99/set", "STOP"),
    ("M", "layout/loco/3/f0/set", "1"), ("M", "layout/loco/3/f2/set", "off"), ("M", "layout/loco/1225/f28/set", "ON"),
    ("M", "layout/estop/set", "now"), ("M", "layout/other/thing", "x"),
    ("R",),
    ("S", "<p1 A>\n<p0 B>\n<p1 MAIN>\n"), ("S", "<l 3 0 129 5>"), ("S", "<H 2 0>"),
]

# ---- the bridge, with MQTT and the serial link replaced by recorders ----------------------
sent, published = [], []
spec = importlib.util.spec_from_file_location("bridge", BRIDGE)
bridge = importlib.util.module_from_spec(spec)
spec.loader.exec_module(bridge)
bridge.mq.publish = lambda topic, payload, qos=0, retain=False: published.append((topic, str(payload), int(retain)))
bridge.link = types.SimpleNamespace(write=lambda b: sent.append(b.decode().strip()))


def bridge_step(step):
    published.clear(); sent.clear()
    if step[0] == "S":
        for line in step[1].replace(">", ">\n").splitlines():
            line = line.strip()
            if line.startswith("<") and line.endswith(">"):
                bridge.reply(line[1:-1].strip())
    elif step[0] == "M":
        msg = types.SimpleNamespace(topic=step[1], payload=step[2].encode())
        bridge.on_message(None, None, msg)
    elif step[0] == "R":
        bridge.last.clear()
    return [f"PUB {t} {p} {r}" for t, p, r in published] + [f"CMD {c}" for c in sent]


cli_in = "".join(("S " + s[1].replace("\n", " ") if s[0] == "S" else
                  "M " + s[1] + " " + s[2] if s[0] == "M" else "R") + "\n" for s in STEPS)
out = subprocess.run([CLI], input=cli_in, capture_output=True, text=True).stdout
ours, cur = [], []
for line in out.splitlines():
    if line == "--":
        ours.append(cur); cur = []
    else:
        cur.append(line)

fails = 0
after_reset = False
for step, mine in zip(STEPS, ours):
    ref = bridge_step(step)
    label = " ".join(step)[:70].replace("\n", " ")
    after_reset = after_reset or step[0] == "R"
    # On purpose: after a reconnect the station re-sends every f<n> topic of a loco; the bridge
    # only re-sends the loco JSON. Everything the bridge sends must still be there, in order.
    if after_reset and step[0] == "S" and step[1].startswith("<l ") and ref and mine[:len(ref)] == ref \
            and all("/f" in m.split()[1] for m in mine[len(ref):]):
        print(f"same: {label:70} + {len(mine) - len(ref)} f<n> re-sent after reconnect (intended)")
        continue
    if ref == mine:
        print(f"same: {label:70} {len(ref)} message(s)")
    else:
        fails += 1
        print(f"DIFF: {label}\n  bridge: {ref}\n  ours:   {mine}")
print(f"\n{fails} differences" if fails else f"\nall {len(STEPS)} steps publish and command the same as dccex_mqtt_bridge.py")
sys.exit(1 if fails else 0)
