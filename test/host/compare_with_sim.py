"""Send the same commands to dccex_sim.py (the reference, checked against CommandStation-EX)
and to station_cli (this project's protocol code), and compare what comes back.

    python3 compare_with_sim.py path/to/dccex_sim.py ./station_cli
"""
import os
import re
import socket
import subprocess
import sys
import time

SIM, CLI = sys.argv[1], sys.argv[2]
PORT = 2571
COMMANDS = [
    "<s>", "<1>", "<0>", "<1 MAIN>", "<0 MAIN>", "<1 PROG>", "<1 JOIN>", "<0>", "<1 BOGUS>",
    "<t 3>", "<t 3 40 1>", "<t 3>", "<t 3 0 0>", "<t 1225 126 1>", "<t 1 3 50 1>", "<t 3 -1 1>",
    "<t 3 200 1>", "<t 0 5 1>", "<t x>",
    "<F 3 0 1>", "<F 3 2 1>", "<F 3 0 0>", "<F 1225 28 1>", "<F 3 x 1>",
    "<!>",
    "<T>", "<T 2 1>", "<T 2 C>", "<T 4 T>", "<T 2 X>", "<T 9 1>", "<T 2 7>",
    "<JT>", "<JT 2>", "<JT 4>", "<JT 9>", "<JR>", "<JR 3>", "<JR 1225>", "<JR 77>", "<JG>", "<JI>",
    "<#>", "<c>", "<Q>", "<J>",
]

# Lines that legitimately differ: who we are, live current, and the trip limit.
NORMALISE = [
    (r"^<iDCC-EX V-5\.6\.6 / .*>$", "<iDCC-EX V-5.6.6 / * / *>"),
    (r"^<jI -?\d+ -?\d+>$", "<jI * *>"),
    (r"^<jG \d+ \d+>$", "<jG * *>"),
    (r"^<c CurrentMAIN \d+ C Milli 0 \d+ 1 \d+>$", "<c CurrentMAIN * C Milli 0 * 1 *>"),
]


def norm(lines):
    out = []
    for l in lines:
        for pat, rep in NORMALISE:
            l = re.sub(pat, rep, l)
        out.append(l)
    return out


def sim_transcript():
    env = dict(os.environ, DCCEX_SIM_PORT=str(PORT))
    p = subprocess.Popen([sys.executable, "-u", SIM], stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                         stderr=subprocess.DEVNULL, env=env)
    try:
        for _ in range(50):
            try:
                s = socket.create_connection(("127.0.0.1", PORT), timeout=1)
                break
            except OSError:
                time.sleep(0.1)
        s.settimeout(0.3)
        result = []
        for cmd in COMMANDS:
            s.sendall(cmd.encode())
            data = b""
            while True:
                try:
                    chunk = s.recv(4096)
                except socket.timeout:
                    break
                if not chunk:
                    break
                data += chunk
            result.append([l for l in data.decode().splitlines() if l])
        s.close()
        return result
    finally:
        p.kill()


def cli_transcript():
    out = subprocess.run([CLI], input="\n".join(COMMANDS) + "\n", capture_output=True, text=True).stdout
    result, cur = [], []
    for l in out.splitlines():
        if l == "--":
            result.append(cur)
            cur = []
        elif l:
            cur.append(l)
    return result


sim, cli = sim_transcript(), cli_transcript()
fails = 0
for cmd, a, b in zip(COMMANDS, sim, cli):
    if norm(a) == norm(b):
        print(f"same: {cmd:18} {' | '.join(a)[:90]}")
    else:
        fails += 1
        print(f"DIFF: {cmd}\n  sim: {a}\n  us:  {b}")
print(f"\n{fails} differences" if fails else f"\nall {len(COMMANDS)} commands answer the same as dccex_sim.py")
sys.exit(1 if fails else 0)
