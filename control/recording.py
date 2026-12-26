"""
recording.py - find the 200 Hz recordings in a log and summarise them.

The balance firmware records every control pass while armed and prints the recording after
it is disarmed, as lines "R,index,angle_deg,rate_dps,out_pwm,travel_counts" between
"#R,begin,N" and "#R,end,N". log_serial.py puts a PC timestamp in front of every line.

    python control/recording.py control/p4-release-1.csv
    python control/recording.py control/p4-release-1.csv --plot media/release.png
    python control/recording.py control/p4-release-1.csv --last 10     (last 10 s only)
"""

import argparse
import sys

import numpy as np

TICK_S = 0.005          # one sample per control tick, 200 Hz
COUNTS_PER_REV = 890.0


def read_log(path):
    """Returns a list of recordings: dict(settings, reason, data).
    data columns: angle_deg, rate_dps, out_pwm, travel_counts."""
    recs, settings, reason, cur, want = [], {}, "", None, 0
    with open(path, "rb") as f:                       # bytes: a log may hold corrupted parts
        lines = f.read().decode("ascii", "replace").splitlines()
    for line in lines:
        text = line.partition(",")[2]                 # drop the PC timestamp
        if text.startswith("# KP="):
            settings = {}                             # a new boot
        if text.startswith("# ") and "=" in text:
            for word in text[2:].split():
                key, eq, val = word.partition("=")
                if eq:
                    try:
                        settings[key] = float(val)
                    except ValueError:
                        pass
        elif text.startswith("#D,"):
            reason = text.split(",")[1]
        elif text.startswith("#R,begin,"):
            want, cur = int(text.split(",")[2]), []
        elif text.startswith("#R,end,") and cur is not None:
            idx = [r[0] for r in cur]
            if len(cur) != want or idx != list(range(want)):
                print(f"warning: recording incomplete, {len(cur)} of {want} samples; skipped",
                      file=sys.stderr)
            else:
                recs.append(dict(settings=dict(settings), reason=reason,
                                 data=np.array([r[1:] for r in cur], float)))
            cur = None
        elif text.startswith("R,") and cur is not None:
            f_ = text.split(",")
            try:
                cur.append((int(f_[1]), float(f_[2]), float(f_[3]), int(f_[4]), int(f_[5])))
            except (IndexError, ValueError):
                pass                                  # damaged line: caught by the count check
    # The same run can be printed twice (B1 pressed while the robot lies down).
    out = []
    for r in recs:
        if not out or not np.array_equal(out[-1]["data"], r["data"]):
            out.append(r)
    return out


def summarise(rec, last_s=None):
    d = rec["data"]
    if last_s:
        d = d[-int(last_s / TICK_S):]
    ang, rate, out, trav = d.T
    sp = rec["settings"].get("SP", 0.0)
    err = ang - sp
    print(f"  length           {len(d) * TICK_S:.2f} s, ended by: {rec['reason'] or 'unknown'}")
    print(f"  gains            " + " ".join(f"{k}={rec['settings'][k]:g}" for k in
          ("KP", "KI", "KD", "KV", "KX", "SP") if k in rec["settings"]))
    print(f"  angle            mean {ang.mean():+.2f} deg, SD {ang.std():.2f}, "
          f"range {ang.min():+.1f} to {ang.max():+.1f}")
    print(f"  command          RMS {np.sqrt((out ** 2).mean()):.0f}, peak {np.abs(out).max():.0f} counts, "
          f"at the limit {100 * (np.abs(out) >= 999).mean():.1f} % of the time")
    print(f"  wheel travel     {trav[-1] - trav[0]:+.0f} counts net, "
          f"span {trav.max() - trav.min():.0f} ({(trav.max() - trav.min()) / COUNTS_PER_REV:.2f} wheel turns)")
    if np.abs(err[-1]) > 20:                          # it fell: time the fall
        i30 = np.argmax(np.abs(err) > 30) if (np.abs(err) > 30).any() else len(err) - 1
        below = np.where(np.abs(err[:i30]) < 2.0)[0]
        if len(below):
            print(f"  fall             {(i30 - below[-1]) * TICK_S:.2f} s from 2 deg to "
                  f"{abs(err[i30]):.0f} deg of lean, wheels moved "
                  f"{trav[i30] - trav[below[-1]]:+.0f} counts, lean {err[i30]:+.0f} deg")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--last", type=float, help="use only the last N seconds")
    ap.add_argument("--plot", help="write a figure of all recordings to this file")
    a = ap.parse_args()
    recs = read_log(a.log)
    if not recs:
        sys.exit("no complete recording in this log")
    for i, r in enumerate(recs, 1):
        print(f"recording {i} of {len(recs)}")
        summarise(r, a.last)
    if a.plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(3, len(recs), figsize=(4 + 4 * len(recs), 7),
                               sharex="col", squeeze=False)
        for j, r in enumerate(recs):
            d = r["data"]
            t = np.arange(len(d)) * TICK_S
            for k, (col, name) in enumerate(((0, "angle (deg)"), (2, "command (PWM counts)"),
                                             (3, "wheel travel (counts)"))):
                ax[k][j].plot(t, d[:, col], lw=0.9)
                ax[k][j].grid(alpha=0.3)
                if j == 0:
                    ax[k][j].set_ylabel(name)
            ax[0][j].set_title(f"run {j + 1}, ended by {r['reason'] or '?'}", fontsize=9)
            ax[2][j].set_xlabel("time (s)")
        fig.tight_layout()
        fig.savefig(a.plot, dpi=150)
        print("figure:", a.plot)


if __name__ == "__main__":
    main()
