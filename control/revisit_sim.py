"""Lab simulator for the revisit policy: weeks of a changing lab in seconds, on the real lab's floor plan.

World:   the lab's lidar map (turtlebot-gs results/lidar_map/run_06_L_map.png, 8.9 x 10.1 m). Objects sit on spots
         next to furniture and walls in four areas that change at different rates (desks busy, shelves quiet).
         Between sessions objects get moved (mostly within their area); after the robot fetches something, the
         person often takes it and puts it back somewhere else later.
Robot:   starts each session on the dock; travel is the shortest path on the map (0.25 m roadmap, 0.2 m clearance).
         A look = pictures over +-60 deg (checking a spot) or all round (searching). The detector is calibrated
         on the lab's real detections: reliable to ~2.5 m, fading to 4 m; true scores ~0.66, false positives
         0.40-0.56 in ~3 % of pictures; position error 5 cm + 6 % of distance.
Session: idle-time checks with a travel budget (the policy picks which remembered objects to look at), then
         requests ("find the mug"): try remembered spots in the policy's order, then search; success = found
         within the request's travel budget.

All policies share the robot, the detector, the memory update and the search spots; only the choices differ.
Run: python manage.py revisit_experiment   (see that command for options)
"""

import heapq
import math
import os
import random
from array import array
from dataclasses import dataclass
from pathlib import Path

from . import revisit
from .revisit import Belief, ChangeModel, Spot

FINE = 0.05  # m, occupancy grid
ROAD = 0.25  # m, roadmap spacing for travel distances
CLEAR = 0.20  # m, robot centre to obstacle
HFOV = 42.0  # deg, OAK-D preview camera
CHECK_COVER = 60.0  # deg each side when checking a spot (3 pictures)
MAX_SEE = 4.0  # m
MERGE_R = 0.5  # m, same as memory.MERGE_RADIUS
FOUND_R = 0.7  # m, a sighting this close to the remembered spot confirms it
NEG_R = 2.5  # m, an expected object not seen within this distance (in view) counts as 'not there'

# the lab's lidar map lives next to this repo, in the research repo's results (override: REVISIT_LAB_MAP)
DEFAULT_MAP = Path(os.environ.get("REVISIT_LAB_MAP") or
                   Path(__file__).resolve().parents[2] / "turtlebot-gs" / "results" / "lidar_map" / "run_06_L_map.png")
MAP_ORIGIN = (-1.1026399092144086, -2.5570648967970566)
MAP_RES = 0.012500000186264515


# ---------------------------------------------------------------- the lab


class Lab:
    def __init__(self, png=DEFAULT_MAP, origin=MAP_ORIGIN, res=MAP_RES):
        from PIL import Image

        im = Image.open(png).convert("RGB")
        W, H = im.size
        px = im.load()
        k = round(FINE / res)
        self.nx, self.ny = W // k, H // k
        self.x0, self.y0 = origin
        self.occ = bytearray(self.nx * self.ny)  # 1 wall/furniture, 2 unknown, 0 free
        for i in range(self.nx):
            for j in range(self.ny):
                black = grey = 0
                for di in range(k):
                    for dj in range(k):
                        r, g, b = px[i * k + di, H - 1 - (j * k + dj)]
                        if r < 60 and g < 60:
                            black += 1
                        elif r == g == b and 150 < r < 230:
                            grey += 1
                self.occ[i * self.ny + j] = 1 if black else (2 if grey > k * k // 2 else 0)
        self._clearance()
        self._roadmap()

    # -- grids
    def cell(self, x, y):
        return int((x - self.x0) / FINE), int((y - self.y0) / FINE)

    def centre(self, i, j):
        return self.x0 + (i + 0.5) * FINE, self.y0 + (j + 0.5) * FINE

    def blocked(self, i, j):
        return not (0 <= i < self.nx and 0 <= j < self.ny) or self.occ[i * self.ny + j] != 0

    def _clearance(self):
        INF = 1e9
        n = self.nx * self.ny
        d = array("d", [INF]) * n
        heap = []
        for i in range(self.nx):
            for j in range(self.ny):
                if self.occ[i * self.ny + j]:
                    d[i * self.ny + j] = 0.0
                    heap.append((0.0, i, j))
        heapq.heapify(heap)
        steps = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0)] + [(a, b, 1.4142) for a in (-1, 1) for b in (-1, 1)]
        while heap:
            c, i, j = heapq.heappop(heap)
            if c > d[i * self.ny + j]:
                continue
            for di, dj, w in steps:
                a, b = i + di, j + dj
                if 0 <= a < self.nx and 0 <= b < self.ny and c + w < d[a * self.ny + b]:
                    d[a * self.ny + b] = c + w
                    heapq.heappush(heap, (c + w, a, b))
        self.clear = d  # in cells

    def clearance(self, x, y):
        i, j = self.cell(x, y)
        if not (0 <= i < self.nx and 0 <= j < self.ny):
            return 0.0
        return self.clear[i * self.ny + j] * FINE

    def passable(self, x, y):
        return self.clearance(x, y) >= CLEAR / FINE * FINE

    def _segment_ok(self, a, b):
        n = max(1, int(math.dist(a, b) / (FINE / 2)))
        return all(self.passable(a[0] + (b[0] - a[0]) * t / n, a[1] + (b[1] - a[1]) * t / n) for t in range(n + 1))

    def _roadmap(self):
        mx = int(self.nx * FINE / ROAD) + 1
        my = int(self.ny * FINE / ROAD) + 1
        self.rx, self.ry = mx, my
        self.node_of = {}
        self.nodes = []
        for i in range(mx):
            for j in range(my):
                p = (self.x0 + (i + 0.5) * ROAD, self.y0 + (j + 0.5) * ROAD)
                if self.passable(*p):
                    self.node_of[(i, j)] = len(self.nodes)
                    self.nodes.append(p)
        adj = [[] for _ in self.nodes]
        for (i, j), n in self.node_of.items():
            for di, dj in ((1, 0), (0, 1), (1, 1), (1, -1)):
                m = self.node_of.get((i + di, j + dj))
                if m is not None and self._segment_ok(self.nodes[n], self.nodes[m]):
                    w = math.dist(self.nodes[n], self.nodes[m])
                    adj[n].append((m, w))
                    adj[m].append((n, w))
        # keep the largest connected piece (the room the dock is in)
        comp = [-1] * len(self.nodes)
        sizes = []
        for s in range(len(self.nodes)):
            if comp[s] >= 0:
                continue
            stack, comp[s], size = [s], len(sizes), 0
            while stack:
                u = stack.pop()
                size += 1
                for v, _ in adj[u]:
                    if comp[v] < 0:
                        comp[v] = comp[s]
                        stack.append(v)
            sizes.append(size)
        main = max(range(len(sizes)), key=sizes.__getitem__)
        keep = [k for k in range(len(self.nodes)) if comp[k] == main]
        remap = {old: new for new, old in enumerate(keep)}
        self.nodes = [self.nodes[k] for k in keep]
        self.node_of = {key: remap[n] for key, n in self.node_of.items() if n in remap}
        self.adj = [[(remap[v], w) for v, w in adj[k] if v in remap] for k in keep]
        self._dist = {}

    def _field(self, src):
        f = self._dist.get(src)
        if f is not None:
            return f
        INF = float("inf")
        d = array("d", [INF]) * len(self.nodes)
        d[src] = 0.0
        heap = [(0.0, src)]
        while heap:
            c, u = heapq.heappop(heap)
            if c > d[u]:
                continue
            for v, w in self.adj[u]:
                if c + w < d[v]:
                    d[v] = c + w
                    heapq.heappush(heap, (c + w, v))
        self._dist[src] = d
        return d

    def snap(self, p):
        i, j = int((p[0] - self.x0) / ROAD), int((p[1] - self.y0) / ROAD)
        best, bd = None, float("inf")
        for r in range(0, 4):
            for di in range(-r, r + 1):
                for dj in range(-r, r + 1):
                    if max(abs(di), abs(dj)) != r:
                        continue
                    n = self.node_of.get((i + di, j + dj))
                    if n is not None:
                        d = math.dist(p, self.nodes[n])
                        if d < bd:
                            best, bd = n, d
            if best is not None:
                return best, bd
        return None, float("inf")

    def travel(self, a, b):
        na, da = self.snap(a)
        nb, db = self.snap(b)
        if na is None or nb is None:
            return float("inf")
        return self._field(na)[nb] + da + db

    def line_of_sight(self, a, b):
        n = max(1, int(math.dist(a, b) / FINE))
        for t in range(1, n):
            i, j = self.cell(a[0] + (b[0] - a[0]) * t / n, a[1] + (b[1] - a[1]) * t / n)
            if not (0 <= i < self.nx and 0 <= j < self.ny) or self.occ[i * self.ny + j] == 1:
                return False
        return True

    def viewpoints(self, target):
        """Places to look at `target` from: 0.8-1.6 m away, room for the robot, clear line of sight."""
        out = []
        for r in (0.8, 1.2, 1.6):
            for k in range(16):
                a = 2 * math.pi * k / 16
                p = (target[0] + r * math.cos(a), target[1] + r * math.sin(a))
                if self.snap(p)[1] < 0.2 and self.passable(*p) and self.line_of_sight(p, target):
                    out.append(p)
        return out


# ---------------------------------------------------------------- the changing room


ZONES = {
    # name: (rect x0, y0, x1, y1 in map metres, moves per hour per object)
    "desks": ((-1.2, 0.5, 1.3, 7.6), 0.20),
    "tables": ((1.3, 1.0, 5.0, 5.0), 0.08),
    "shelves": ((5.0, 0.5, 7.9, 7.6), 0.01),
    "floor": ((-1.2, -2.6, 7.9, 0.5), 0.04),
}

OBJECTS = [
    # label, home zone, how often it is asked for
    ("mug", "desks", 3.0), ("mug", "tables", 3.0), ("phone", "desks", 3.0), ("laptop", "desks", 2.0),
    ("headphones", "desks", 2.0), ("backpack", "floor", 2.0), ("water bottle", "tables", 1.0),
    ("book", "tables", 1.0), ("potted plant", "floor", 0.5), ("toolbox", "shelves", 0.5),
    ("drill", "shelves", 0.5), ("cardboard box", "shelves", 0.5),
]


@dataclass
class Obj:
    label: str
    zone: str
    x: float
    y: float
    away: bool = False  # taken out of the room by a person


class World:
    def __init__(self, lab, seed, zone_rates=None, spots_per_zone=10):
        self.lab = lab
        self.rng = random.Random(seed)
        self.rates = {z: (zone_rates or {}).get(z, r) for z, (_, r) in ZONES.items()}
        self.spots = {z: self._spots(rect, spots_per_zone) for z, (rect, _) in ZONES.items()}
        self.objects = []
        for label, zone, _ in OBJECTS:
            x, y = self.rng.choice(self.spots[zone])
            self.objects.append(Obj(label, zone, x, y))

    def _spots(self, rect, n):
        """Free spots right next to furniture or walls (where things get put down), spread out, each with a place
        the robot can see it from."""
        x0, y0, x1, y1 = rect
        cands = []
        lab = self.lab
        for i in range(0, lab.nx, 3):
            for j in range(0, lab.ny, 3):
                x, y = lab.centre(i, j)
                if not (x0 <= x < x1 and y0 <= y < y1) or lab.occ[i * lab.ny + j]:
                    continue
                c = lab.clearance(x, y)
                if 0.08 <= c <= 0.25 and lab.travel((x, y), (0.0, 0.0)) < 60:
                    cands.append((x, y))
        self.rng.shuffle(cands)
        out = []
        for p in cands:
            if all(math.dist(p, q) >= 0.9 for q in out) and lab.viewpoints(p):
                out.append(p)
                if len(out) >= n:
                    break
        return out

    def step(self, hours, rng):
        """People move things for `hours`."""
        for o in self.objects:
            if o.away:  # brought back, put down somewhere in its usual area
                o.x, o.y = rng.choice(self.spots[o.zone])
                o.away = False
                continue
            if rng.random() < 1.0 - math.exp(-self.rates[o.zone] * hours):
                zone = o.zone if rng.random() < 0.75 else rng.choice(list(ZONES))
                spot = rng.choice(self.spots[zone])
                o.x, o.y = spot


# ---------------------------------------------------------------- the robot's eyes


def p_detect(d):
    if d <= 2.5:
        return 0.92
    if d <= 3.5:
        return 0.75
    return 0.45 if d <= MAX_SEE else 0.0


def look(world, at, facing, cover, rng, labels):
    """-> [(label, x, y, score, true_object_or_None)] from pictures over facing +- cover deg (cover >= 180: all
    round)."""
    out = []
    lab = world.lab
    for o in world.objects:
        if o.away or o.label not in labels:
            continue
        d = math.dist(at, (o.x, o.y))
        if d > MAX_SEE or d < 0.2:
            continue
        bearing = math.degrees(math.atan2(o.y - at[1], o.x - at[0]))
        if cover < 180 and abs((bearing - facing + 180) % 360 - 180) > cover + HFOV / 2:
            continue
        if not lab.line_of_sight(at, (o.x, o.y)) or rng.random() > p_detect(d):
            continue
        score = min(0.9, max(0.25, rng.gauss(0.66 - 0.02 * d, 0.1)))
        if score < 0.40:
            continue
        s = 0.05 + 0.06 * d
        out.append((o.label, o.x + rng.gauss(0, s), o.y + rng.gauss(0, s), score, o))
    pictures = 8 if cover >= 180 else 3
    for _ in range(pictures):
        if rng.random() < 0.03 and labels:
            a = math.radians(facing + rng.uniform(-cover, cover)) if cover < 180 else rng.uniform(0, 2 * math.pi)
            d = rng.uniform(1.0, 3.5)
            p = (at[0] + d * math.cos(a), at[1] + d * math.sin(a))
            if lab.line_of_sight(at, p):
                out.append((rng.choice(sorted(labels)), p[0], p[1], rng.uniform(0.40, 0.56), None))
    return out


# ---------------------------------------------------------------- one robot, one policy


class Robot:
    def __init__(self, world, policy, dock, seed, use_touched=True):
        self.world, self.policy, self.dock = world, policy, dock
        self.rng = random.Random(seed)
        self.here = dock
        self.beliefs = []
        self.model = ChangeModel()
        self.asked = {}
        self.use_touched = use_touched
        self.offset = (0.0, 0.0)  # this session's map misalignment: the robot's map frame minus the world
        self._next_id = 1
        self.spots = []  # Spot: search places (set by run())
        self.initialised = False  # after the first survey, new entries count as "moved things turning up"
        self.stats = {"requests": 0, "infeasible": 0, "found": 0, "req_travel": 0.0, "wasted": 0,
                      "maint_travel": 0.0, "home_travel": 0.0, "checks": 0, "looks": 0, "searched": 0}

    @property
    def labels(self):
        return {label for label, _, _ in OBJECTS}

    def go(self, p, kind):
        d = self.world.lab.travel(self.here, p)
        self.here = p
        self.stats[kind] += d
        return d

    def view_of(self, b):
        vps = self.world.lab.viewpoints((b.x, b.y))
        if not vps:
            return (b.x, b.y)
        return min(vps, key=lambda v: self.world.lab.travel(self.here, v))

    def remember(self, sightings, now, at, checked_area):
        """Same rules as control.memory: a sighting is the same object as the nearest remembered one of that label
        within the merge gate (which grows with how uncertain both positions are); other copies of it that the
        sighting also explains are merged in. Then everything in view that no sighting explains is marked 'not
        there' (and the change model learns from every remembered spot it looked at)."""
        seen_ids, explained = set(), set()
        for label, x, y, score, _ in sightings:
            sig = revisit.sighting_sigma(math.dist(at, (x, y)))
            near = [b for b in self.beliefs if b.label == label and b.status != "gone"
                    and math.hypot(b.x - x, b.y - y) <= revisit.merge_gate(b.sigma, sig)]
            near.sort(key=lambda b: math.hypot(b.x - x, b.y - y))
            if near:
                b = near[0]
                if self.policy.learns and b.id not in seen_ids:
                    revisit.learn_from_check(self.model, b, now, found=True)
                b.x, b.y, b.sigma = revisit.fuse(b.x, b.y, b.sigma, x, y, sig)
                b.views += 1
                for dup in near[1:]:  # the same object remembered twice: fold the copy in
                    if dup.id in seen_ids:
                        continue
                    b.x, b.y, b.sigma = revisit.fuse(b.x, b.y, b.sigma, dup.x, dup.y, dup.sigma)
                    b.views += dup.views
                    b.best_score = max(b.best_score, dup.best_score)
                    b.view_dirs = sorted(set(b.view_dirs) | set(dup.view_dirs))
                    dup.status = "gone"
                    explained.add(dup.id)
            else:
                b = Belief(self._next_id, label, x, y, now, views=1, best_score=score, sigma=sig)
                self._next_id += 1
                self.beliefs.append(b)
                if self.initialised and self.policy.learns:
                    self.model.observe_arrival(x, y)
            b.status = "present"
            b.last_seen = b.last_checked = now
            b.best_score = max(b.best_score, score)
            vd = math.degrees(math.atan2(at[1] - b.y, at[0] - b.x)) % 360
            if all(abs((vd - v + 180) % 360 - 180) >= 20 for v in b.view_dirs):
                b.view_dirs.append(round(vd, 1))
            seen_ids.add(b.id)
        self.beliefs = [b for b in self.beliefs if b.status != "gone"]
        for b in self.beliefs:
            if b.id in seen_ids or b.id in explained or b.status != "present" or not checked_area(b):
                continue
            if self.policy.learns:
                revisit.learn_from_check(self.model, b, now, found=False)
            b.status = "missing"
            b.last_checked = now

    def look_here(self, now, facing, cover):
        ox, oy = self.offset
        s = [(lab_, x + ox, y + oy, sc, o) for lab_, x, y, sc, o in
             look(self.world, self.here, facing, cover, self.rng, self.labels)]
        here = (self.here[0] + ox, self.here[1] + oy)  # where the robot thinks it is
        lab = self.world.lab

        def in_view(b):
            d = math.dist(here, (b.x, b.y))
            if d > NEG_R or d < 0.2:
                return False
            if cover < 180:
                bearing = math.degrees(math.atan2(b.y - here[1], b.x - here[0]))
                if abs((bearing - facing + 180) % 360 - 180) > cover:
                    return False
            return lab.line_of_sight(here, (b.x, b.y))

        self.remember(s, now, here, in_view)
        return s

    def check(self, b, now, kind):
        v = self.view_of(b)
        self.go(v, kind)
        facing = math.degrees(math.atan2(b.y - v[1], b.x - v[0]))
        self.stats["checks"] += kind == "maint_travel"
        return self.look_here(now, facing, CHECK_COVER)

    def look_all_round(self, spot, now, kind):
        self.go((spot.x, spot.y), kind)
        spot.last_looked = now
        spot.looks += 1
        return self.look_here(now, 0.0, 360.0)

    def maintenance(self, now, budget):
        demand = {label: self.asked.get(label, 0) + 1.0 for label, _, _ in OBJECTS}
        left = budget
        while True:
            pick = self.policy.maintenance_pick(self.beliefs, self.spots, self.here, left, self.world.lab.travel, now,
                                                self.model, demand, view=self.view_of)
            if pick is None:
                break
            kind, item = pick
            before = self.stats["maint_travel"]
            if kind == "check":
                self.check(item, now, "maint_travel")
                if item.status == "present" and item.last_checked != now:
                    item.last_checked = now  # looked, nothing conclusive: don't pick it again this round
            else:
                self.stats["looks"] += 1
                self.look_all_round(item, now, "maint_travel")
            left -= self.stats["maint_travel"] - before + revisit.LOOK_COST
            if left <= 0:
                break

    def request(self, label, now, budget):
        self.asked[label] = self.asked.get(label, 0) + 1
        if all(o.away for o in self.world.objects if o.label == label):
            self.stats["infeasible"] += 1  # a person has it; nobody could find it (not scored)
            return False
        self.stats["requests"] += 1
        start = self.stats["req_travel"]

        def spent():
            return self.stats["req_travel"] - start

        def found_in(sightings):
            for lab_, x, y, score, obj in sightings:
                if lab_ == label and obj is not None:
                    return obj
            return None

        cands = [b for b in self.beliefs if b.label == label]
        spots = list(self.spots)
        searched = False
        while True:
            pick = self.policy.request_next(cands, spots, self.here, self.world.lab.travel, now, self.model)
            if pick is None:
                return False
            kind, item = pick
            where = self.view_of(item) if kind == "check" else (item.x, item.y)
            if spent() + self.world.lab.travel(self.here, where) > budget:
                return False
            if kind == "check":
                cands.remove(item)
                obj = found_in(self.check(item, now, "req_travel"))
                if obj is None:
                    self.stats["wasted"] += 1
            else:
                spots.remove(item)
                if not searched:
                    searched = True
                    self.stats["searched"] += 1
                obj = found_in(self.look_all_round(item, now, "req_travel"))
            if obj is not None:
                return self._deliver(obj, now, budget, spent)

    def _deliver(self, obj, now, budget, spent):
        vps = self.world.lab.viewpoints((obj.x, obj.y))
        if vps:
            self.go(min(vps, key=lambda v: self.world.lab.travel(self.here, v)), "req_travel")
        if spent() > budget:
            return False
        self.stats["found"] += 1
        if self.rng.random() < 0.5:  # the person takes it; it comes back somewhere else later
            obj.away = True
            if self.use_touched:
                for b in self.beliefs:
                    if b.label == obj.label and math.hypot(b.x - obj.x, b.y - obj.y) <= FOUND_R:
                        b.touched = now
        return True

    def home(self):
        self.go(self.dock, "home_travel")


def survey_spots(lab, n=12, seed=0):
    """Spread-out places to search from (farthest-point sampling over the roadmap)."""
    rng = random.Random(seed)
    pts = [p for p in lab.nodes if lab.clearance(*p) >= 0.45]
    out = [rng.choice(pts)]
    while len(out) < n:
        out.append(max(pts, key=lambda p: min(math.dist(p, q) for q in out)))
    return out


def session_gaps(n, rng):
    """Hours between sessions: a few a day on weekdays, overnight and weekend gaps."""
    gaps, day = [], 0
    while len(gaps) < n:
        per_day = rng.choice([2, 3, 3, 4])
        for k in range(per_day):
            gaps.append(rng.uniform(1.0, 3.5) if k else (62.0 if day % 7 == 4 else 15.0))
        day += 1
    return gaps[:n]


def run(lab, policy_name, seed, sessions=120, maint_budget=10.0, request_budget=25.0, requests_per_session=3,
        zone_rates=None, policy_kw=None, use_touched=True, map_jitter=0.0):
    """One policy, one seeded lab history. The room's changes and the requests are the same for every policy
    with the same seed (separate random streams); only what the robot does differs."""
    world = World(lab, seed, zone_rates)
    dock = lab.nodes[lab.snap((0.0, 0.0))[0]]
    robot = Robot(world, revisit.make_policy(policy_name, **(policy_kw or {})), dock, seed * 7919 + 1,
                  use_touched=use_touched)
    robot.spots = [Spot(x, y) for x, y in survey_spots(lab, seed=seed)]
    hist = random.Random(seed * 104729 + 3)  # the room and the requests
    weights = [w for _, _, w in OBJECTS]
    now = 0.0
    # day 0: one survey of the whole lab to build the memory (same for everyone)
    for s in robot.spots:
        robot.look_all_round(s, now, "maint_travel")
    robot.home()
    robot.initialised = True
    for key in ("maint_travel", "home_travel", "checks"):
        robot.stats[key] = 0 if key == "checks" else 0.0
    for gap in session_gaps(sessions, hist):
        world.step(gap, hist)
        now += gap
        if map_jitter:  # localisation on the saved map lands slightly differently each session
            robot.offset = (hist.gauss(0, map_jitter), hist.gauss(0, map_jitter))
        robot.here = dock
        robot.maintenance(now, maint_budget)
        asks = [hist.choices(OBJECTS, weights)[0][0] for _ in range(requests_per_session)]
        for label in asks:
            robot.request(label, now, request_budget)
            now += 0.05
        robot.home()
    return robot.stats
