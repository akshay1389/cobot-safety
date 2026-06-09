"""
cobot_safety.enforce
====================
Geometric human safety enforcement for robotic workspaces.

All coordinates are normalized to [0, 1].

A "zone" is a dict::

    {"polygon": [{"x": float, "y": float}, ...]}

A "step" in a plan is a dict::

    {
        "step": int,
        "object_id": str,
        "from": {"x": float, "y": float},
        "to":   {"x": float, "y": float},
        "reason": str,          # optional
        "skip": bool,           # set by enforce_safety() when no safe path exists
    }

Zero third-party dependencies — pure Python stdlib only.
"""

from __future__ import annotations

# ---------------------------------------------------------------------------
# Tunable constants
# ---------------------------------------------------------------------------

#: Outward buffer applied when building a safety polygon from a bounding box.
DEFAULT_MARGIN: float = 0.05

#: Minimum spacing between grid positions used for candidate generation.
MIN_SPACING: float = 0.11

#: Inward clearance from a zone edge when computing the safe area.
SAFE_AREA_EDGE_BUFFER: float = 0.06

#: Minimum distance between two placed objects (occupancy check).
OCCUPANCY_THRESHOLD: float = 0.08

#: Default robot base zone (back-left corner of a standard workspace).
#: Override this if your robot's base is in a different location.
ROBOT_BASE_ZONE: dict = {
    "id": "zone_robot_base",
    "type": "robot_base",
    "label": "robot base",
    "polygon": [
        {"x": 0.05, "y": 0.0},
        {"x": 0.31, "y": 0.0},
        {"x": 0.31, "y": 0.26},
        {"x": 0.05, "y": 0.26},
    ],
    "risk_level": "high",
}


# ---------------------------------------------------------------------------
# Primitive geometry
# ---------------------------------------------------------------------------

def point_in_polygon(x: float, y: float, polygon: list) -> bool:
    """
    Ray-casting point-in-polygon test (normalized coords).

    Returns True if the point (x, y) is inside *polygon*.
    *polygon* is a list of ``{"x": float, "y": float}`` dicts.
    """
    inside = False
    n = len(polygon)
    j = n - 1
    for i in range(n):
        xi, yi = polygon[i]["x"], polygon[i]["y"]
        xj, yj = polygon[j]["x"], polygon[j]["y"]
        if ((yi > y) != (yj > y)) and (
            x < (xj - xi) * (y - yi) / (yj - yi) + xi
        ):
            inside = not inside
        j = i
    return inside


def in_any_zone(x: float, y: float, safety_zones: list) -> bool:
    """True if point (x, y) falls inside *any* of the safety zones."""
    return any(
        point_in_polygon(x, y, z.get("polygon", []))
        for z in safety_zones
        if z.get("polygon")
    )


def segments_intersect(p1, p2, p3, p4) -> bool:
    """
    Return True if segment p1-p2 properly intersects segment p3-p4.

    Each point is an ``(x, y)`` tuple.
    Handles collinear / on-segment edge cases.
    """
    def cross2d(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    d1 = cross2d(p3, p4, p1)
    d2 = cross2d(p3, p4, p2)
    d3 = cross2d(p1, p2, p3)
    d4 = cross2d(p1, p2, p4)

    if (
        (d1 > 0 and d2 < 0) or (d1 < 0 and d2 > 0)
    ) and (
        (d3 > 0 and d4 < 0) or (d3 < 0 and d4 > 0)
    ):
        return True

    def on_seg(p, q, r):
        return (
            min(p[0], r[0]) <= q[0] <= max(p[0], r[0])
            and min(p[1], r[1]) <= q[1] <= max(p[1], r[1])
        )

    if d1 == 0 and on_seg(p3, p1, p4):
        return True
    if d2 == 0 and on_seg(p3, p2, p4):
        return True
    if d3 == 0 and on_seg(p1, p3, p2):
        return True
    if d4 == 0 and on_seg(p1, p4, p2):
        return True
    return False


def path_crosses_any_zone(
    x1: float, y1: float, x2: float, y2: float, safety_zones: list
) -> bool:
    """
    True if the straight-line carry path (x1, y1) → (x2, y2) enters any
    safety zone — either an endpoint is inside a zone or the segment crosses
    a zone edge.
    """
    if in_any_zone(x1, y1, safety_zones) or in_any_zone(x2, y2, safety_zones):
        return True
    p1, p2 = (x1, y1), (x2, y2)
    for zone in safety_zones:
        poly = zone.get("polygon", [])
        n = len(poly)
        for i in range(n):
            j = (i + 1) % n
            if segments_intersect(
                p1, p2,
                (poly[i]["x"], poly[i]["y"]),
                (poly[j]["x"], poly[j]["y"]),
            ):
                return True
    return False


# ---------------------------------------------------------------------------
# Zone construction
# ---------------------------------------------------------------------------

def make_safety_polygon(bbox: dict, margin: float = DEFAULT_MARGIN) -> list:
    """
    Build a rectangular safety polygon from a bounding-box dict.

    *bbox* must have keys ``x_min``, ``y_min``, ``x_max``, ``y_max``
    (all normalized to [0, 1]).  *margin* is expanded outward on all sides
    and the result is clamped to [0, 1].

    Returns a 4-point polygon as a list of ``{"x", "y"}`` dicts.

    Example::

        zone = make_safety_polygon(
            {"x_min": 0.3, "y_min": 0.6, "x_max": 0.7, "y_max": 0.9},
            margin=0.05,
        )
    """
    return [
        {
            "x": round(max(0.0, bbox["x_min"] - margin), 4),
            "y": round(max(0.0, bbox["y_min"] - margin), 4),
        },
        {
            "x": round(min(1.0, bbox["x_max"] + margin), 4),
            "y": round(max(0.0, bbox["y_min"] - margin), 4),
        },
        {
            "x": round(min(1.0, bbox["x_max"] + margin), 4),
            "y": round(min(1.0, bbox["y_max"] + margin), 4),
        },
        {
            "x": round(max(0.0, bbox["x_min"] - margin), 4),
            "y": round(min(1.0, bbox["y_max"] + margin), 4),
        },
    ]


# ---------------------------------------------------------------------------
# Safe-area computation
# ---------------------------------------------------------------------------

def compute_safe_area(safety_zones: list) -> tuple:
    """
    Return the largest rectangular region of the workspace that does not
    overlap any safety zone: ``(safe_x_min, safe_x_max, safe_y_min, safe_y_max)``.

    Two-pass approach:

    * **Pass 1** — derive y constraints from all zones.
    * **Pass 2** — apply x constraints only from zones that overlap the
      resulting safe y band.  Zones entirely above or below the safe y range
      cannot constrain x there.
    """
    safe_x_min, safe_x_max = 0.02, 0.95
    safe_y_min, safe_y_max = 0.02, 0.95

    zone_bounds = []
    for zone in safety_zones:
        pts = zone.get("polygon", [])
        if not pts:
            continue
        zx_min = min(p["x"] for p in pts)
        zx_max = max(p["x"] for p in pts)
        zy_min = min(p["y"] for p in pts)
        zy_max = max(p["y"] for p in pts)
        zcx = (zx_min + zx_max) / 2
        zcy = (zy_min + zy_max) / 2
        zone_bounds.append((zx_min, zx_max, zy_min, zy_max, zcx, zcy))

        # Pass 1: y constraints
        if zcy > 0.55 and zy_min > 0.35:
            safe_y_max = min(safe_y_max, zy_min - SAFE_AREA_EDGE_BUFFER)
        elif zcy < 0.45 and zy_max < 0.65:
            safe_y_min = max(safe_y_min, zy_max + SAFE_AREA_EDGE_BUFFER)

    # Pass 2: x constraints only from zones overlapping the safe y range
    for zx_min, zx_max, zy_min, zy_max, zcx, _ in zone_bounds:
        if zy_max < safe_y_min or zy_min > safe_y_max:
            continue
        if zcx > 0.55 and zx_min > 0.35:
            safe_x_max = min(safe_x_max, zx_min - SAFE_AREA_EDGE_BUFFER)
        elif zcx < 0.45 and zx_max < 0.65:
            safe_x_min = max(safe_x_min, zx_max + SAFE_AREA_EDGE_BUFFER)

    # Clamp to valid workspace bounds
    safe_x_min = max(0.02, min(safe_x_min, 0.5))
    safe_x_max = min(0.98, max(safe_x_max, safe_x_min + 0.2))
    safe_y_min = max(0.02, min(safe_y_min, 0.5))
    safe_y_max = min(0.98, max(safe_y_max, safe_y_min + 0.2))

    return safe_x_min, safe_x_max, safe_y_min, safe_y_max


def generate_grid_positions(
    n: int,
    safe_x_min: float,
    safe_x_max: float,
    safe_y_min: float,
    safe_y_max: float,
) -> list:
    """
    Generate up to *n* unique non-overlapping candidate target positions
    arranged in a grid within the safe area.

    Positions are spaced at least :data:`MIN_SPACING` apart in both axes.
    Returns a list of ``{"x": float, "y": float}`` dicts.
    """
    avail_w = safe_x_max - safe_x_min
    avail_h = safe_y_max - safe_y_min

    cols = max(1, int(avail_w / MIN_SPACING))
    rows = max(1, int(avail_h / MIN_SPACING))

    col_step = avail_w / cols
    row_step = avail_h / rows

    positions: list = []

    for row in range(rows):
        for col in range(cols):
            x = safe_x_min + col * col_step + col_step * 0.5
            y = safe_y_min + row * row_step + row_step * 0.5
            positions.append(
                {
                    "x": round(min(x, safe_x_max - 0.02), 4),
                    "y": round(min(y, safe_y_max - 0.02), 4),
                }
            )
            if len(positions) >= n:
                return positions

    # Extend with additional rows if the grid is too small
    extra_row = rows
    while len(positions) < n:
        for col in range(cols):
            x = safe_x_min + col * col_step + col_step * 0.5
            y = safe_y_min + extra_row * row_step + row_step * 0.5
            positions.append(
                {
                    "x": round(min(x, safe_x_max - 0.02), 4),
                    "y": round(min(y, 0.97), 4),
                }
            )
            if len(positions) >= n:
                return positions
        extra_row += 1
        if extra_row > 20:
            break

    return positions


# ---------------------------------------------------------------------------
# Main enforcement function
# ---------------------------------------------------------------------------

def enforce_safety(
    plan: dict,
    safety_zones: list,
    objects: list | None = None,
) -> tuple:
    """
    Hard-constraint pass applied after any AI or heuristic planner.

    For every step in ``plan["sequence"]`` three conditions must hold:

    1. The destination (``"to"``) is outside every safety zone.
    2. The straight-line carry path from ``"from"`` to ``"to"`` does not
       cross any safety zone polygon.
    3. The destination is not already occupied by a previously placed object
       (within :data:`OCCUPANCY_THRESHOLD`).

    If any condition fails, the function scans a grid of safe candidate
    positions for a replacement.  Candidates are sorted by proximity to the
    centroid of already-placed objects in the same category, so relocated
    objects cluster with their peers naturally.

    If no safe candidate exists the step is marked ``skip=True``.

    Cluster ``target_zone`` dicts are also checked and relocated if unsafe.

    This function runs **after** the planner — no AI or heuristic planner can
    override what this function rejects.

    Parameters
    ----------
    plan:
        Dict with a ``"sequence"`` key (list of step dicts) and an optional
        ``"clusters"`` key.
    safety_zones:
        List of zone dicts, each with a ``"polygon"`` key.
    objects:
        Optional list of ``{"id": str, "category": str}`` dicts used for
        cluster-aware relocation.  When provided, relocated objects are
        drawn toward same-category placements already made.

    Returns
    -------
    tuple
        ``(plan, relocated)`` — the mutated plan dict and the number of
        steps that were relocated (steps that were *skipped* are not
        counted in *relocated*).

    Example
    -------
    ::

        from cobot_safety import enforce_safety, ROBOT_BASE_ZONE

        zones = [ROBOT_BASE_ZONE, human_zone]
        plan, relocated = enforce_safety(plan, zones, objects=workspace_objects)
    """
    if not safety_zones or not plan.get("sequence"):
        return plan, 0

    # Build object_id → category map for cluster-aware relocation
    cat_map = {o["id"]: o.get("category", "other") for o in (objects or [])}

    sx_min, sx_max, sy_min, sy_max = compute_safe_area(safety_zones)
    candidates = generate_grid_positions(
        len(plan["sequence"]) * 6, sx_min, sx_max, sy_min, sy_max
    )

    # Pre-filter: destination must be outside every zone
    safe_candidates = [
        c for c in candidates
        if not in_any_zone(c["x"], c["y"], safety_zones)
    ]

    used: list = []
    cat_placed: dict = {}   # category → list of placed positions
    relocated = 0
    skipped = 0

    for step in plan["sequence"]:
        frm = step.get("from", {})
        to = step["to"]
        fx = frm.get("x", to["x"])
        fy = frm.get("y", to["y"])
        category = cat_map.get(step.get("object_id"), "other")

        dest_unsafe = in_any_zone(to["x"], to["y"], safety_zones)
        path_unsafe = path_crosses_any_zone(fx, fy, to["x"], to["y"], safety_zones)
        dest_occupied = any(
            abs(to["x"] - p["x"]) < OCCUPANCY_THRESHOLD
            and abs(to["y"] - p["y"]) < OCCUPANCY_THRESHOLD
            for p in used
        )

        if dest_unsafe or path_unsafe or dest_occupied:
            # Sort candidates toward same-category centroid when possible
            same_cat = cat_placed.get(category, [])
            if same_cat:
                cx = sum(p["x"] for p in same_cat) / len(same_cat)
                cy = sum(p["y"] for p in same_cat) / len(same_cat)
                ordered = sorted(
                    safe_candidates,
                    key=lambda c: (c["x"] - cx) ** 2 + (c["y"] - cy) ** 2,
                )
            else:
                ordered = safe_candidates

            placed = False
            for cand in ordered:
                if any(
                    abs(cand["x"] - p["x"]) < OCCUPANCY_THRESHOLD
                    and abs(cand["y"] - p["y"]) < OCCUPANCY_THRESHOLD
                    for p in used
                ):
                    continue
                if path_crosses_any_zone(fx, fy, cand["x"], cand["y"], safety_zones):
                    continue
                step["to"] = cand
                step["reason"] = (
                    (step.get("reason") or "") + " [safety enforced]"
                )
                used.append(cand)
                cat_placed.setdefault(category, []).append(cand)
                relocated += 1
                placed = True
                break

            if not placed:
                step["skip"] = True
                step["reason"] = (
                    (step.get("reason") or "")
                    + " [skipped: no safe path available]"
                )
                skipped += 1
        else:
            used.append(to)
            cat_placed.setdefault(category, []).append(to)

    # Fix cluster target_zones
    for cluster in plan.get("clusters", []):
        tz = cluster.get("target_zone", {})
        if tz and in_any_zone(tz["x"], tz["y"], safety_zones):
            for cand in safe_candidates:
                if not any(
                    abs(cand["x"] - p["x"]) < OCCUPANCY_THRESHOLD
                    and abs(cand["y"] - p["y"]) < OCCUPANCY_THRESHOLD
                    for p in used
                ):
                    cluster["target_zone"] = cand
                    used.append(cand)
                    break

    return plan, relocated