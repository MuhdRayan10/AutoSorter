"""Select ONE collision-free next pick; always re-observe before the next."""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from host import sorter_host as sh


@dataclass
class Part:
    index: int
    box: tuple[float, float, float, float]
    x: float
    y: float
    radius: float  # conservative enclosing radius of the mapped box, mm
    detection_score: float = 1.0
    label: str | None = None
    bin_no: int | None = None
    similarity: float = -1.0
    margin: float = 0.0
    reason: str = "unknown"
    centre_method: str = "bbox_center"


@dataclass
class Decision:
    selected: Part | None
    reason: str
    rejected: dict[int, str] = field(default_factory=dict)
    estimated_s: float | None = None


def choose_next(parts: list[Part], margin_mm=3.0, geometry=None) -> Decision:
    """Greedy minimum motion time among safe candidates (not a global TSP).

    Unlike safe_order(), this includes unknown/unreachable objects as obstacles,
    accounts conservatively for their extents, and avoids factorial search.
    """
    geometry = sh.DEFAULTS if geometry is None else geometry
    rejected, candidates = {}, []
    for p in parts:
        if not all(math.isfinite(v) for v in (p.x, p.y, p.radius)) or p.radius < 0:
            return Decision(None, "invalid_geometry")
        if sh.load_pose_overlap(p.x, p.y, pad=p.radius + margin_mm):
            return Decision(None, "parked_fork_occupied", {p.index: "parked_fork_occupied"})
    for p in parts:
        why = sh.check_reach(p.x, p.y, geometry)
        if why is None and math.hypot(p.x, p.y) + p.radius > sh.TABLE_RADIUS - margin_mm:
            why = "footprint_over_table_edge"
        if why is None and (p.label is None or p.bin_no not in (1, 2, 3, 4)):
            why = p.reason if p.reason != "matched" else "no_bin"
        if why:
            rejected[p.index] = why
            continue
        blocked = []
        for other in parts:
            if other is p:
                continue
            # Inflate the host's fork envelopes by each obstacle's entire
            # projected radius, not just its centre or the default 5 mm pad.
            hits = sh.arc_blocks((p.x, p.y, p.bin_no), [(other.x, other.y)],
                                 grab_offset=geometry["grab_offset"], pad=other.radius + margin_mm)
            blocked.extend(f"{other.index}:{hit.reason}" for hit in hits)
        if blocked:
            rejected[p.index] = "blocked_by " + ",".join(blocked)
            continue
        plan = sh.plan_pick(p.x, p.y, p.bin_no, geometry)
        candidates.append((plan.total_s, -p.similarity, p.index, p))
    if not candidates:
        return Decision(None, "empty" if not parts else "nothing_safe_to_pick", rejected)
    elapsed, _, _, selected = min(candidates, key=lambda row: row[:3])
    return Decision(selected, "selected", rejected, elapsed)


def stable_scene(before: list[Part], after: list[Part], tolerance_mm=2.0) -> bool:
    """Require unique position matches for ALL objects, including unknown ones."""
    if len(before) != len(after):
        return False
    matched = set()
    for p in before:
        neighbours = [j for j, q in enumerate(after)
                      if math.hypot(p.x - q.x, p.y - q.y) <= tolerance_mm
                      and abs(p.radius - q.radius) <= tolerance_mm
                      and p.label == q.label and p.bin_no == q.bin_no]
        if len(neighbours) != 1 or neighbours[0] in matched:
            return False
        matched.add(neighbours[0])
    return True


def removal_observed(before: list[Part], after: list[Part], selected: Part, tolerance_mm=3.0) -> bool:
    """Conservative evidence of removal, never proof that it reached the bin."""
    if len(after) != len(before) - 1:
        return False
    if any(math.hypot(p.x - selected.x, p.y - selected.y) <= max(tolerance_mm, selected.radius)
           for p in after):
        return False
    remaining = [p for p in before if p is not selected]
    return stable_scene(remaining, after, tolerance_mm)
