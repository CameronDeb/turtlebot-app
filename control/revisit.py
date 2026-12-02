"""Revisit policy: which remembered objects to go back and check, and in what order to try them for a request.

The robot's object memory (ObjectMemory) says where it last saw things. The room changes while it isn't looking:
people move things, take things away, and the robot's own fetches move them. Each remembered object gets a
probability that it is still where the memory says:

    p_valid = (1 - p_false) * (1 - p_moved)

  reliability   p_false  the entry was never a real object (a detector false positive). Falls with the detection
                         score and with every independent view (the per-object version of the map-quality terms:
                         view count, viewing-angle spread, score).
  staleness     p_moved  it was real but has been moved since it was last seen:
                           1 - exp(-rate(x, y) * hours since last seen)
                         rate(x, y) is learned per area from the robot's own checks (a Gamma-Poisson estimate, so
                         busy desks and quiet shelves get different rates); recent changes nearby raise it for a
                         few hours; if the robot itself handed the object over or bumped it after it was last seen,
                         p_moved is at least TOUCHED_P.

Three policies decide where to look, all using the same robot actions (go to a viewpoint near the remembered spot,
look, record what it sees there):

  age      check the oldest entries first; for a request, try the most recently seen entry first
  quality  check the least reliable entries first (few views, one viewing direction, low score); for a request,
           try the most reliable first (the reconstruction-quality baseline)
  ours     check where the expected value per metre is highest: value = how often the object is asked for x the
           chance the memory is wrong; for a request, try entries in order of p_valid per metre, skip entries
           that are probably stale, and search the busiest areas first when nothing remembered pans out

Everything here is plain Python on plain data (Belief and Spot objects, positions in metres, times in hours), so the same
code runs in the lab simulator (revisit_sim.py) and on the robot (executor: verify / revisit / find).
"""

import math
from dataclasses import dataclass, field

TOUCHED_P = 0.6  # p_moved after the robot itself handed the object over (the person likely took it)
NEARBY_R = 1.5  # m: a change found within this distance raises the local rate for a while
NEARBY_TAU = 3.0  # h: how fast that boost fades
NEARBY_BOOST = 0.15  # /h added per recent nearby change (fades with NEARBY_TAU)
SKIP_P = 0.0  # ours: optionally never try remembered spots less likely than this (0: the p-per-metre rule decides)
P_DETECT = 0.85  # chance a look finds the object when it is in view
LOOK_COST = 0.5  # m-equivalent cost of stopping to look (turning, three pictures)


@dataclass
class Belief:
    """What the policy knows about one remembered object."""

    id: int
    label: str
    x: float
    y: float
    last_seen: float  # h
    views: int = 1
    view_dirs: list = field(default_factory=list)  # deg, object -> robot, map frame
    best_score: float = 0.5
    status: str = "present"  # present | missing
    last_checked: float | None = None  # h; last time the robot looked at the spot (found or not)
    touched: float | None = None  # h; the robot itself handed it over / bumped it
    sigma: float = 0.3  # m, position uncertainty (shrinks as sightings are fused)


MERGE_MIN = 0.5  # m: sightings closer than this are always the same object
MERGE_SIGMAS = 2.5  # ... and further apart only within this many combined standard deviations


def sighting_sigma(distance):
    """Position error of one located detection (m): 5 cm + 6 % of the distance (lab Finds, floor geometry)."""
    return 0.05 + 0.06 * (1.5 if distance is None else distance)


def merge_gate(sigma_a, sigma_b):
    """Two positions this close (m) are taken to be the same object."""
    return max(MERGE_MIN, MERGE_SIGMAS * math.hypot(sigma_a, sigma_b))


def fuse(x, y, sigma, nx, ny, nsigma):
    """Inverse-variance average of two position estimates -> (x, y, sigma)."""
    wa, wb = 1.0 / sigma ** 2, 1.0 / nsigma ** 2
    return (x * wa + nx * wb) / (wa + wb), (y * wa + ny * wb) / (wa + wb), max(0.04, (wa + wb) ** -0.5)


def spread_deg(dirs):
    """Widest angle between viewing directions (0 for one view)."""
    if len(dirs) < 2:
        return 0.0
    best = 0.0
    for i, a in enumerate(dirs):
        for b in dirs[i + 1:]:
            best = max(best, abs((a - b + 180.0) % 360.0 - 180.0))
    return best


def p_false(b):
    """Chance the entry is a detector false positive. Calibrated on the lab's real detections: wrong entries scored
    0.40-0.56, right ones mostly 0.55-0.82; an object seen again from another place is very unlikely to be a
    false positive."""
    base = min(0.7, max(0.03, 1.5 - 2.2 * b.best_score))
    views = max(1, min(b.views, 3))
    extra_dir = 0.7 if spread_deg(b.view_dirs) >= 40.0 else 1.0
    return base ** views * extra_dir


def quality_unreliability(b):
    """The reconstruction-quality baseline's score (higher = less reliable): few views, narrow viewing-angle
    spread, low detection score. Same three ingredients and weights as the map-level planner
    (revisit_planner.py: views, spread, residual) at object level."""
    views_n = min(b.views, 5) / 5.0
    spread_n = min(spread_deg(b.view_dirs), 180.0) / 180.0
    score_n = min(1.0, max(0.0, (b.best_score - 0.4) / 0.4))
    return 0.35 * (1 - views_n) + 0.35 * (1 - spread_n) + 0.30 * (1 - score_n)


class ChangeModel:
    """How often things get moved, per area of the room, learned from the robot's own checks.

    A check of a remembered spot `hours` after it was last seen tells whether the object moved at least once in
    that time (not how many times). With moves as a Poisson process at rate r, that observation has likelihood
    1 - exp(-r * hours) if it moved and exp(-r * hours) if not. The rate per CELL x CELL m square is the most
    likely r given the checks there and in the neighbouring squares (half weight), with a Gamma(2, 24 h) prior
    (about one move a day until the robot knows better). Counting moves / hours instead would badly under-estimate
    busy places: an overnight check can only ever show one move."""

    CELL = 1.5
    PRIOR_SHAPE = 2.0
    PRIOR_HOURS = 24.0

    def __init__(self):
        self.obs = {}  # (i, j) -> [(hours, moved share 0..1)]
        self.changes = []  # (x, y, when h) changes found, for the short-term boost
        self.arrivals = {}  # (i, j) -> objects found somewhere new (where moved things end up)
        self._cache = {}

    def _key(self, x, y):
        return math.floor(x / self.CELL), math.floor(y / self.CELL)

    @property
    def stats(self):
        """{cell: [checks that didn't find it, hours]} summary (for inspection and tests)."""
        return {k: [sum(1 for o in v if not o[1]), sum(o[0] for o in v)] for k, v in self.obs.items()}

    def observe(self, x, y, hours, found, p_false=0.0, p_miss=0.0, when=None):
        """A check `hours` after the object was last seen there. found: it was still there. p_false: chance the
        entry was never a real object; p_miss: chance the detector misses it when it is there. The rate fit
        weighs 'not found' between moved / never there / missed using the rate it is fitting, so a low estimate
        can't talk itself out of real moves."""
        if hours <= 0:
            return
        self.obs.setdefault(self._key(x, y), []).append((hours, bool(found), p_false, p_miss))
        self._cache.clear()
        if not found and p_false < 0.5 and when is not None:
            self.changes.append((x, y, when))

    def observe_arrival(self, x, y):
        k = self._key(x, y)
        self.arrivals[k] = self.arrivals.get(k, 0) + 1

    def arrival_weight(self, x, y, reach=3.0):
        """How many moved objects have turned up within about `reach` m of (x, y) (plus a small prior), i.e. how
        promising a look from (x, y) is when searching for something that moved."""
        r = int(math.ceil(reach / self.CELL))
        i, j = self._key(x, y)
        total = 0.0
        for di in range(-r, r + 1):
            for dj in range(-r, r + 1):
                n = self.arrivals.get((i + di, j + dj))
                if n:
                    total += n / (1.0 + max(abs(di), abs(dj)))
        return 0.5 + total

    def _fit(self, key):
        i, j = key
        data = []
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                w = 1.0 if di == dj == 0 else 0.5
                data += [(w,) + o for o in self.obs.get((i + di, j + dj), ())]

        def loglik(r):
            ll = (self.PRIOR_SHAPE - 1.0) * math.log(r) - self.PRIOR_HOURS * r
            for w, h, found, pf, pm in data:
                stay = math.exp(-r * h)
                if found:
                    ll -= w * r * h  # P(found) = (1 - pf)(1 - pm) exp(-r h); the constants don't move the fit
                else:
                    ll += w * math.log(max(1e-12, pf + (1.0 - pf) * (1.0 - stay * (1.0 - pm))))
            return ll

        lo, hi = math.log(1e-4), math.log(5.0)  # golden-section search on log rate
        g = (math.sqrt(5) - 1) / 2
        a, b = hi - g * (hi - lo), lo + g * (hi - lo)
        fa, fb = loglik(math.exp(a)), loglik(math.exp(b))
        for _ in range(40):
            if fa > fb:
                hi, b, fb = b, a, fa
                a = hi - g * (hi - lo)
                fa = loglik(math.exp(a))
            else:
                lo, a, fa = a, b, fb
                b = lo + g * (hi - lo)
                fb = loglik(math.exp(b))
        return math.exp((lo + hi) / 2)

    def rate(self, x, y, now=None):
        """Moves per hour for an object at (x, y)."""
        key = self._key(x, y)
        r = self._cache.get(key)
        if r is None:
            r = self._cache[key] = self._fit(key)
        if now is not None:
            for cx, cy, t in self.changes:
                if now >= t and math.hypot(cx - x, cy - y) <= NEARBY_R:
                    r += NEARBY_BOOST * math.exp(-(now - t) / NEARBY_TAU)
        return r


def p_moved(b, now, model):
    hours = max(0.0, now - b.last_seen)
    p = 1.0 - math.exp(-model.rate(b.x, b.y, now) * hours)
    if b.touched is not None and b.touched >= b.last_seen:
        p = max(p, TOUCHED_P)
    return p


def p_valid(b, now, model):
    if b.status != "present":
        return 0.0
    return (1.0 - p_false(b)) * (1.0 - p_moved(b, now, model))


def learn_from_check(model, b, now, found, p_miss=0.1):
    """Update the change model after looking at a remembered spot (found or not; the rate fit sorts out whether
    a miss was a move, a false positive or the detector missing it)."""
    hours = max(0.0, now - b.last_seen)
    if hours <= 0:
        return
    if b.touched is not None and b.touched >= b.last_seen:
        return  # the robot handed it over since: says nothing about how busy the area is
    if b.status != "present":
        return  # it had already been found missing: seeing it again there doesn't mean it stayed put all along
    model.observe(b.x, b.y, hours, found, p_false=p_false(b), p_miss=p_miss, when=now)


# ---------------------------------------------------------------- policies


@dataclass
class Spot:
    """A place to look all round from (searching), with when the robot last did."""

    x: float
    y: float
    last_looked: float = -1e9
    looks: int = 0


SEARCH_COST = 10.0  # m: typical cost of a search when the memory has nothing useful (sets the value of a look)


class Policy:
    """Idle time: maintenance_pick chooses the next thing to look at, either ("check", belief) - go and look at a
    remembered object - or ("look", spot) - look all round from a search spot - within the travel budget.
    Requests: request_order (remembered entries to try) then search_order (spots)."""

    name = "base"
    learns = False  # updates a change model from checks

    def maintenance_pick(self, beliefs, spots, here, budget, travel, now, model, demand, view):
        raise NotImplementedError

    def request_order(self, candidates, here, travel, now, model):
        raise NotImplementedError

    def search_order(self, spots, here, travel, now, model):
        return _nearest_tour(spots, here, travel)

    def request_next(self, candidates, spots, here, travel, now, model):
        """The next thing to do for a request, given what hasn't been tried yet: ("check", belief), ("look", spot)
        or None. Baselines: their remembered-spot order, then the search order."""
        order = self.request_order(candidates, here, travel, now, model)
        if order:
            return "check", order[0]
        rest = self.search_order(spots, here, travel, now, model)
        return ("look", rest[0]) if rest else None


def _nearest_tour(spots, here, travel):
    left, out, at = list(spots), [], here
    while left:
        nxt = min(left, key=lambda s: travel(at, (s.x, s.y)))
        out.append(nxt)
        left.remove(nxt)
        at = (nxt.x, nxt.y)
    return out


def _options(beliefs, spots, here, budget, travel, view, now):
    """Everything affordable that wasn't looked at in the last half hour: [(kind, item, where, metres)]."""
    out = []
    for b in beliefs:
        if b.status != "present" or (b.last_checked is not None and now - b.last_checked < 0.5):
            continue
        v = view(b)
        d = travel(here, v)
        if d + LOOK_COST <= budget:
            out.append(("check", b, v, d))
    for s in spots:
        if now - s.last_looked < 0.5:
            continue
        d = travel(here, (s.x, s.y))
        if d + LOOK_COST <= budget:
            out.append(("look", s, (s.x, s.y), d))
    return out


class AgePolicy(Policy):
    """Look at whatever was looked at longest ago (remembered objects and search spots alike)."""

    name = "age"

    def maintenance_pick(self, beliefs, spots, here, budget, travel, now, model, demand, view):
        def age(o):
            item = o[1]
            return item.last_looked if o[0] == "look" else max(item.last_seen, item.last_checked or -1e9)

        opts = _options(beliefs, spots, here, budget, travel, view, now)
        return min(opts, key=age)[:2] if opts else None

    def request_order(self, candidates, here, travel, now, model):
        return sorted([c for c in candidates if c.status == "present"], key=lambda b: -b.last_seen)


class QualityPolicy(Policy):
    """Look at whatever is least well observed: remembered objects with few views / one viewing direction / low
    score, and search spots looked from least often (the reconstruction-quality baseline)."""

    name = "quality"

    def maintenance_pick(self, beliefs, spots, here, budget, travel, now, model, demand, view):
        def bad(o):
            item = o[1]
            return 1.0 - min(item.looks, 5) / 5.0 if o[0] == "look" else quality_unreliability(item)

        opts = _options(beliefs, spots, here, budget, travel, view, now)
        return max(opts, key=bad)[:2] if opts else None

    def request_order(self, candidates, here, travel, now, model):
        return sorted([c for c in candidates if c.status == "present"], key=quality_unreliability)


class OursPolicy(Policy):
    """Reliability + staleness, weighed against travel. Both kinds of idle action are valued in metres of future
    driving saved, per metre driven now:
      check b   if b's memory is wrong (1 - p_valid), the next request for it would drive there for nothing:
                saves demand x (1 - p_valid) x the trip to b
      look s    for each object whose whereabouts are probably unknown, a look from s finds it with the chance
                that moved things turn up there; finding it saves a search: demand x P(unknown) x share(s) x
                SEARCH_COST"""

    name = "ours"
    learns = True

    def __init__(self, busy_search=True, skip_p=SKIP_P, explore=True, learn=True):
        self.busy_search = busy_search
        self.skip_p = skip_p
        self.explore = explore
        self.learns = learn  # False: rates stay at the prior (ablation: no per-area learning)

    def maintenance_pick(self, beliefs, spots, here, budget, travel, now, model, demand, view):
        total_demand = sum(demand.values()) or 1.0
        pv = {b.id: p_valid(b, now, model) for b in beliefs}
        # P(we don't know where any `label` is): no entry is likely right
        unknown = {}
        for label in demand:
            best = max((pv[b.id] for b in beliefs if b.label == label), default=0.0)
            unknown[label] = 1.0 - best
        lost = sum(demand[l] / total_demand * unknown[l] for l in demand)
        weights = [model.arrival_weight(s.x, s.y) for s in spots]
        wsum = sum(weights) or 1.0
        share = {id(s): w / wsum for s, w in zip(spots, weights)}
        best, best_key = None, 0.0
        for kind, item, where, d in _options(beliefs, spots, here, budget, travel, view, now):
            if kind == "check":
                p = pv[item.id]
                if p < self.skip_p:
                    continue  # requests already skip it; a check would change little
                gain = demand.get(item.label, 1.0) / total_demand * (1.0 - p) * (travel(here, where) + 2 * LOOK_COST)
            else:
                if not self.explore:
                    continue
                gain = lost * share[id(item)] * SEARCH_COST
            key = gain / (d + LOOK_COST)
            if key > best_key:
                best, best_key = (kind, item), key
        return best

    def request_next(self, candidates, spots, here, travel, now, model):
        """Remembered spots and search spots in one queue (search theory): the next action is the one with the
        best chance of finding the object per metre. A remembered spot's chance is its p_valid; the rest of the
        probability (it's somewhere else) is spread over the search spots by where moved things turn up."""
        live = [(p_valid(c, now, model), c) for c in candidates if c.status == "present"]
        live = [(p, c) for p, c in live if p >= self.skip_p]
        elsewhere = 1.0
        for p, _ in live:
            elsewhere *= 1.0 - p
        best, best_key = None, 0.0
        for p, c in live:
            key = p * P_DETECT / (travel(here, (c.x, c.y)) + LOOK_COST)
            if key > best_key:
                best, best_key = ("check", c), key
        if spots:
            w = [model.arrival_weight(s.x, s.y) if self.busy_search else 1.0 for s in spots]
            total = sum(w)
            for s, ws in zip(spots, w):
                key = elsewhere * ws / total * P_DETECT / (travel(here, (s.x, s.y)) + LOOK_COST)
                if key > best_key:
                    best, best_key = ("look", s), key
        return best

    def request_order(self, candidates, here, travel, now, model):
        live = [(p_valid(c, now, model), c) for c in candidates if c.status == "present"]
        live = [(p, c) for p, c in live if p >= self.skip_p]
        # greedy: the next spot with the most chance of success per metre (search theory's p / cost rule)
        out, at = [], here
        while live:
            p, c = max(live, key=lambda pc: pc[0] / (travel(at, (pc[1].x, pc[1].y)) + LOOK_COST))
            out.append(c)
            live.remove((p, c))
            at = (c.x, c.y)
        return out

    def search_order(self, spots, here, travel, now, model):
        if not self.busy_search:
            return _nearest_tour(spots, here, travel)
        # things that moved turn up in some places more than others: search those first, per metre
        left, out, at = list(spots), [], here
        while left:
            nxt = max(left, key=lambda s: model.arrival_weight(s.x, s.y) / (travel(at, (s.x, s.y)) + LOOK_COST))
            out.append(nxt)
            left.remove(nxt)
            at = (nxt.x, nxt.y)
        return out


class NonePolicy(AgePolicy):
    """No idle-time looking at all (reference)."""

    name = "none"

    def maintenance_pick(self, *a, **k):
        return None


POLICIES = {p.name: p for p in (NonePolicy, AgePolicy, QualityPolicy, OursPolicy)}


def make_policy(name, **kw):
    return POLICIES[name](**kw)
