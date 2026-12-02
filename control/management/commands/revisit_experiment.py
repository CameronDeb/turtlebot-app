"""Compare revisit policies in the lab simulator (control/revisit_sim.py).

  python manage.py revisit_experiment                      # all policies, structured lab, 8 seeds x 120 sessions
  python manage.py revisit_experiment --scenario uniform   # every area changes at the same rate
  python manage.py revisit_experiment --policies ours age --seeds 4 --sessions 60
  python manage.py revisit_experiment --all-scenarios --out results.json

Prints per policy: request success, travel per request, wasted trips per request (went to a remembered spot, it
wasn't there), idle-time travel per session, total travel per session; mean +- 95 % interval over seeds.
"""

import json
import statistics as st
import time

from django.core.management.base import BaseCommand

from control import revisit_sim as rs

SCENARIOS = {
    # zone rates (moves per hour per object); None = defaults in revisit_sim.ZONES
    "structured": None,
    "uniform": {"desks": 0.08, "tables": 0.08, "shelves": 0.08, "floor": 0.08},
    "static": {"desks": 0.02, "tables": 0.01, "shelves": 0.005, "floor": 0.01},
    "busy": {"desks": 0.5, "tables": 0.2, "shelves": 0.03, "floor": 0.1},
}

VARIANTS = {
    # name: (policy, policy kwargs, run kwargs)
    "none": ("none", {}, {}),
    "age": ("age", {}, {}),
    "quality": ("quality", {}, {}),
    "ours": ("ours", {}, {}),
    "ours-nearest-search": ("ours", {"busy_search": False}, {}),
    "ours-no-touch": ("ours", {}, {"use_touched": False}),
    "ours-no-explore": ("ours", {"explore": False}, {}),
}


def summarise(rows, sessions):
    def per(key, den):
        return [r[key] / max(r[den], 1) if den else r[key] / sessions for r in rows]

    out = {
        "success": per("found", "requests"),
        "travel_per_request": per("req_travel", "requests"),
        "wasted_per_request": per("wasted", "requests"),
        "searched_per_request": per("searched", "requests"),
        "idle_travel_per_session": per("maint_travel", None),
        "total_travel_per_session": [(r["maint_travel"] + r["req_travel"] + r["home_travel"]) / sessions for r in rows],
    }
    res = {}
    for k, v in out.items():
        m = st.mean(v)
        ci = 1.96 * st.stdev(v) / len(v) ** 0.5 if len(v) > 1 else 0.0
        res[k] = (m, ci)
    return res


class Command(BaseCommand):
    help = "Compare revisit policies in the lab simulator."

    def add_arguments(self, p):
        p.add_argument("--policies", nargs="+", default=["none", "age", "quality", "ours"], choices=list(VARIANTS))
        p.add_argument("--scenario", default="structured", choices=list(SCENARIOS))
        p.add_argument("--all-scenarios", action="store_true")
        p.add_argument("--seeds", type=int, default=8)
        p.add_argument("--sessions", type=int, default=120)
        p.add_argument("--maint-budget", type=float, default=10.0)
        p.add_argument("--request-budget", type=float, default=25.0)
        p.add_argument("--out", default="")

    def handle(self, *a, **o):
        t0 = time.time()
        lab = rs.Lab()
        self.stdout.write(f"lab map loaded ({len(lab.nodes)} roadmap nodes, {time.time() - t0:.1f} s)")
        scenarios = list(SCENARIOS) if o["all_scenarios"] else [o["scenario"]]
        report = {}
        for sc in scenarios:
            self.stdout.write(f"\n== {sc}: {o['seeds']} seeds x {o['sessions']} sessions, idle budget "
                              f"{o['maint_budget']:g} m, request budget {o['request_budget']:g} m")
            self.stdout.write(f"{'policy':22s} {'success':>13s} {'m/request':>12s} {'wasted/req':>12s} "
                              f"{'searched':>10s} {'idle m/sess':>12s} {'total m/sess':>13s}")
            report[sc] = {}
            for name in o["policies"]:
                pol, pkw, rkw = VARIANTS[name]
                rows = [rs.run(lab, pol, seed, sessions=o["sessions"], maint_budget=o["maint_budget"],
                               request_budget=o["request_budget"], zone_rates=SCENARIOS[sc], policy_kw=pkw, **rkw)
                        for seed in range(1, o["seeds"] + 1)]
                s = summarise(rows, o["sessions"])
                report[sc][name] = {k: {"mean": m, "ci95": c} for k, (m, c) in s.items()}

                def f(k, fmt="{:.2f}"):
                    m, c = s[k]
                    return (fmt + "±" + fmt).format(m, c)

                self.stdout.write(f"{name:22s} {f('success'):>13s} {f('travel_per_request', '{:.1f}'):>12s} "
                                  f"{f('wasted_per_request'):>12s} {s['searched_per_request'][0]:>10.2f} "
                                  f"{f('idle_travel_per_session', '{:.1f}'):>12s} "
                                  f"{f('total_travel_per_session', '{:.1f}'):>13s}")
        self.stdout.write(f"\n({time.time() - t0:.0f} s)")
        if o["out"]:
            with open(o["out"], "w") as fh:
                json.dump({"settings": {k: o[k] for k in ("seeds", "sessions", "maint_budget", "request_budget")},
                           "results": report}, fh, indent=2)
            self.stdout.write(f"wrote {o['out']}")
