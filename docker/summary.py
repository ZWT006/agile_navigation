#!/usr/bin/env python3
"""Print the runs next to Table I of the paper and one result line."""
import json
import sys

KEYS = ("time_s", "v_ave", "w_ave", "v_max", "w_max")
PAPER = {"paper, proposed": (40.1, 1.0024, 0.5673, 1.6819, 3.0731), "paper, baseline": (111.1, 0.2468, 0.0905, 0.6012, 0.7785)}


def main():
    need, files = float(sys.argv[1]), sys.argv[2:]
    runs = []
    for name in files:
        with open(name) as f:
            runs.append(json.load(f))
    print("[demo] " + "run".ljust(18) + "".join(k.rjust(9) for k in KEYS) + "   path_m  clear_m  status")
    for name, row in PAPER.items():
        print("[demo] " + name.ljust(18) + "".join(f"{v:9.3f}" for v in row))
    for i, r in enumerate(runs, 1):
        print("[demo] " + f"run {i}".ljust(18) + "".join(f"{r[k]:9.3f}" for k in KEYS)
              + f"{r['path_m']:9.2f}{r['min_clearance_m']:9.2f}  {r['status']}, {'pass' if r['pass'] else 'fail'}")
    for name, text in (("goal", "goal reached"), ("no_collision", "body centre never inside an obstacle"),
                       ("time", "time within 25% of 40.1 s"), ("mean_speed", "mean speed within 25% of 1.00 m/s")):
        print(f"[demo] criterion: {text}: {sum(r['criteria'][name] for r in runs)}/{len(runs)}")
    yes, no = (sum(r[k] for r in runs) for k in ("smoothed_accepted", "smoothed_rejected"))
    print(f"[demo] smoothed paths rejected by the planner: {no} of {yes + no}")
    good = sum(r["pass"] for r in runs)
    print(f"[demo] {good}/{len(runs)} runs reach the goal without collision, time and mean speed within 25% of the paper")
    ok = bool(runs) and good >= need * len(runs)
    print("[demo] RESULT: " + ("PASS" if ok else "FAIL"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
