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
SKIP_P = 0.12  # ours: a request skips remembered spots less likely than this and goes straight to searching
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

    Each check of a remembered spot after `hours` is an observation of that area: something moved (1 event) or not
    (0 events) over `hours` of exposure. Counts are kept per CELL x CELL m square and pooled with the neighbouring
    squares (half weight), with a weak prior of PRIOR_EVENTS moves per PRIOR_HOURS hours."""

    CELL = 1.5
    PRIOR_EVENTS = 1.0
    PRIOR_HOURS = 24.0

    def __init__(self):
        self.stats = {}  # (i, j) -> [events, hours]
        self.changes = []  # (x, y, when h) changes found, for the short-term boost
        self.arrivals = {}  # (i, j) -> objects found somewhere new (where moved things end up)

    def _key(self, x, y):
        return math.floor(x / self.CELL), math.floor(y / self.CELL)

    def observe(self, x, y, hours, moved, when=None):
        """moved: 0..1 (a soft count when 'not found' might also be a false positive or a missed detection)."""
        if hours <= 0:
            return
        s = self.stats.setdefault(self._key(x, y), [0.0, 0.0])
        s[0] += moved
        s[1] += hours
        if moved >= 0.5 and when is not None:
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

    def rate(self, x, y, now=None):
        """Moves per hour for an object at (x, y)."""
        i, j = self._key(x, y)
        ev, hr = self.PRIOR_EVENTS, self.PRIOR_HOURS
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                s = self.stats.get((i + di, j + dj))
                if s:
                    w = 1.0 if di == dj == 0 else 0.5
                    ev += w * s[0]
                    hr += w * s[1]
        r = ev / hr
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
    """Update the change model after looking at a remembered spot. 'Not found' is split between 'it moved' and
    'it was never there / the detector missed it', in proportion to their probabilities before the check."""
    hours = max(0.0, now - b.last_seen)
    if hours <= 0:
        return
    if found:
        model.observe(b.x, b.y, hours, 0.0)
        return
    pf = p_false(b)
    pm = p_moved(b, now, model)
    # P(not found) = pf + (1-pf) * (pm + (1-pm) * p_miss);  moved share of that:
    not_found = pf + (1 - pf) * (pm + (1 - pm) * p_miss)
    moved_share = (1 - pf) * pm / not_found if not_found > 0 else 0.0
    model.observe(b.x, b.y, hours, moved_share, when=now)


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

    def __init__(self, busy_search=True, skip_p=SKIP_P, explore=True):
        self.busy_search = busy_search
        self.skip_p = skip_p
        self.explore = explore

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
