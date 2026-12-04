"""The revisit policy (control/revisit.py) on the app's database: beliefs from ObjectMemory, the change model from
MemoryCheck history, demand from past Find requests, search spots from where the robot has stood.

Everything here is in the learned map's frame (or odom, when there is no map: then only odom entries are used).
"""

import math

from django.db.models import Count
from django.utils import timezone

from . import revisit
from .models import Job, MemoryCheck, ObjectMemory

SPOTS = 10  # search spots kept
SPOT_MIN_GAP = 1.2  # m between search spots
P_MISS = 0.1  # chance a check from 0.8-1.3 m misses an object that is there
TRAVEL_DETOUR = 1.3  # straight-line distance x this ~ distance along the floor (no global planner on the PC yet)


def hours(dt):
    return dt.timestamp() / 3600.0


def now_h():
    return hours(timezone.now())


def belief_of(e):
    return revisit.Belief(
        id=e.id, label=e.label, x=e.x, y=e.y, last_seen=hours(e.last_seen), views=e.views,
        view_dirs=list(e.view_dirs or []), best_score=e.best_score, status=e.status,
        last_checked=hours(e.last_checked) if e.last_checked else None,
        touched=hours(e.touched) if e.touched else None,
    )


def beliefs(frame="map", label=None):
    qs = ObjectMemory.objects.filter(frame=frame)
    if label:
        qs = qs.filter(label=label)
    return [belief_of(e) for e in qs]


def change_model(frame="map"):
    """Rebuilt from the full history each time (a few hundred rows at most)."""
    m = revisit.ChangeModel()
    for c in MemoryCheck.objects.filter(frame=frame).order_by("when"):
        m.observe(c.x, c.y, c.hours_since_seen, c.found, p_false=c.p_false, p_miss=P_MISS, when=hours(c.when))
    first = ObjectMemory.objects.filter(frame=frame).order_by("first_seen").first()
    if first is not None:
        # objects first seen well after the memory began turned up somewhere new: that's where moved things go
        for e in ObjectMemory.objects.filter(frame=frame, first_seen__gt=first.first_seen + timezone.timedelta(hours=1)):
            m.observe_arrival(e.x, e.y)
    return m


def demand():
    """How often each label has been asked for (+1 so new labels still count)."""
    asked = {}
    for j in Job.objects.filter(kind="find").values("params"):
        label = (j["params"] or {}).get("object")
        if label:
            asked[label] = asked.get(label, 0) + 1
    labels = set(ObjectMemory.objects.values_list("label", flat=True))
    return {lab: asked.get(lab, 0) + 1.0 for lab in labels | set(asked)}


def viewing_position(e):
    """Where the robot stood when it last saw entry e (map frame), from the viewing direction and distance."""
    if not e.view_dirs:
        return None
    d = e.last_distance or 1.5
    a = math.radians(e.view_dirs[-1])
    return e.x + d * math.cos(a), e.y + d * math.sin(a)


def search_spots(frame="map", dock=(0.0, 0.0)):
    """Places to look all round from: spread-out spots the robot has actually stood on (so it can get there),
    farthest-point sampled, plus near the dock. Positions in the given frame."""
    pts = [dock]
    for e in ObjectMemory.objects.filter(frame=frame):
        p = viewing_position(e)
        if p is not None:
            pts.append(p)
    spots = [pts[0]]
    while len(spots) < SPOTS:
        cand = max(pts, key=lambda p: min(math.dist(p, q) for q in spots), default=None)
        if cand is None or min(math.dist(cand, q) for q in spots) < SPOT_MIN_GAP:
            break
        spots.append(cand)
    # remember when each was last looked from (look jobs store their spot in the result)
    last = {}
    for j in Job.objects.filter(kind="revisit").exclude(result={}).order_by("id"):
        for s in (j.result or {}).get("looks", []):
            last[(round(s["x"], 1), round(s["y"], 1))] = (hours(j.created_at), s.get("n", 1))
    out = []
    for x, y in spots:
        t, n = last.get((round(x, 1), round(y, 1)), (-1e9, 0))
        out.append(revisit.Spot(x, y, last_looked=t, looks=n))
    return out


def travel(a, b):
    return math.dist(a, b) * TRAVEL_DETOUR


def record_check(entry, found, job=None, model=None, when=None, seen_before=None):
    """Log a check of a remembered object and update the entry. seen_before: when it had last been seen before this
    check (the check's own sighting already moved last_seen to now). Returns the MemoryCheck."""
    when = when or timezone.now()
    b = belief_of(entry)
    if seen_before is not None:
        b.last_seen = hours(seen_before)
    h = max(0.0, hours(when) - b.last_seen)
    share = 0.0
    pf = revisit.p_false(b)
    if not found:
        model = model or change_model(entry.frame)
        pm = revisit.p_moved(b, hours(when), model)
        not_found = pf + (1 - pf) * (pm + (1 - pm) * P_MISS)
        share = (1 - pf) * pm / not_found if not_found > 0 else 0.0
        entry.status = ObjectMemory.MISSING
    if (b.touched is not None and b.touched >= b.last_seen) or b.status != "present":
        h = 0.0  # handed over / already missing: tells nothing about how busy the area is (the fit skips h = 0)
    entry.last_checked = when
    entry.save(update_fields=["status", "last_checked"])
    return MemoryCheck.objects.create(entry=entry, label=entry.label, x=entry.x, y=entry.y, frame=entry.frame, when=when,
                                      hours_since_seen=h, found=found, moved_share=share, p_false=pf, job=job)


def chance_still_there(frame="map"):
    """{entry id: p_valid} for the memory table."""
    m = change_model(frame)
    t = now_h()
    return {b.id: revisit.p_valid(b, t, m) for b in beliefs(frame)}
