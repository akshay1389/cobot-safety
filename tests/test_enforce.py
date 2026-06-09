"""
Tests for cobot_safety.enforce

Ported from SafeArc tests/test_enforce_safety.py and extended.
"""

from cobot_safety import (
    enforce_safety,
    point_in_polygon,
    in_any_zone,
    path_crosses_any_zone,
    segments_intersect,
    make_safety_polygon,
    compute_safe_area,
    ROBOT_BASE_ZONE,
)

# ── Fixtures ────────────────────────────────────────────────────────────────

HAND_ZONE = {
    "polygon": [
        {"x": 0.5, "y": 0.5},
        {"x": 1.0, "y": 0.5},
        {"x": 1.0, "y": 1.0},
        {"x": 0.5, "y": 1.0},
    ]
}


def make_plan(*steps):
    """Build a minimal plan dict from a list of step dicts."""
    return {"sequence": list(steps), "clusters": []}


def make_step(object_id, frm, to, category=None):
    return {
        "step": 1,
        "object_id": object_id,
        "from": frm,
        "to": to,
        **({"category": category} if category else {}),
    }


# ── Original 6 tests (ported from SafeArc) ──────────────────────────────────

def test_object_inside_zone_gets_skipped():
    step = make_step(
        "obj_001",
        frm={"x": 0.7, "y": 0.7},
        to={"x": 0.8, "y": 0.8},
    )
    plan, relocated = enforce_safety(make_plan(step), [HAND_ZONE])
    assert step.get("skip") is True
    assert relocated == 0


def test_object_outside_zone_with_safe_path_unchanged():
    step = make_step(
        "obj_002",
        frm={"x": 0.1, "y": 0.1},
        to={"x": 0.3, "y": 0.3},
    )
    plan, relocated = enforce_safety(make_plan(step), [HAND_ZONE])
    assert not step.get("skip")
    assert relocated == 0


def test_object_outside_zone_path_crosses_zone_gets_relocated():
    # safe pickup, destination inside zone → path crosses
    step = make_step(
        "obj_003",
        frm={"x": 0.1, "y": 0.1},
        to={"x": 0.8, "y": 0.8},
    )
    plan, relocated = enforce_safety(make_plan(step), [HAND_ZONE])
    assert not step.get("skip")
    assert relocated == 1


def test_destination_inside_zone_gets_relocated():
    step = make_step(
        "obj_004",
        frm={"x": 0.2, "y": 0.2},
        to={"x": 0.7, "y": 0.7},
    )
    plan, relocated = enforce_safety(make_plan(step), [HAND_ZONE])
    assert not step.get("skip")
    assert relocated == 1


def test_multiple_objects_inside_zone_all_skipped():
    steps = [
        make_step(f"obj_{i:03d}", {"x": 0.7, "y": 0.7}, {"x": 0.8, "y": 0.8})
        for i in range(3)
    ]
    plan, relocated = enforce_safety(make_plan(*steps), [HAND_ZONE, ROBOT_BASE_ZONE])
    skipped = sum(1 for s in steps if s.get("skip"))
    assert skipped == 3
    assert relocated == 0


def test_same_category_objects_cluster_together():
    objs = [
        {"id": "bev_1", "category": "beverage"},
        {"id": "bev_2", "category": "beverage"},
        {"id": "ele_1", "category": "electronics"},
    ]
    # All destinations inside zone → all get relocated
    steps = [
        make_step("bev_1", {"x": 0.1, "y": 0.1}, {"x": 0.75, "y": 0.75}),
        make_step("bev_2", {"x": 0.2, "y": 0.1}, {"x": 0.80, "y": 0.75}),
        make_step("ele_1", {"x": 0.3, "y": 0.1}, {"x": 0.70, "y": 0.80}),
    ]
    plan, relocated = enforce_safety(make_plan(*steps), [HAND_ZONE], objects=objs)
    assert relocated == 3
    bev1_to = steps[0]["to"]
    bev2_to = steps[1]["to"]
    dist = ((bev1_to["x"] - bev2_to["x"]) ** 2 + (bev1_to["y"] - bev2_to["y"]) ** 2) ** 0.5
    assert dist < 0.25, f"Beverages not clustered: dist={dist:.3f}"


# ── Additional tests ─────────────────────────────────────────────────────────

def test_empty_plan_returns_zero():
    plan, relocated = enforce_safety({"sequence": [], "clusters": []}, [HAND_ZONE])
    assert relocated == 0


def test_no_zones_returns_plan_unchanged():
    step = make_step("obj_001", {"x": 0.1, "y": 0.1}, {"x": 0.9, "y": 0.9})
    plan, relocated = enforce_safety(make_plan(step), [])
    assert not step.get("skip")
    assert relocated == 0


def test_point_in_polygon_inside():
    poly = [
        {"x": 0.0, "y": 0.0}, {"x": 1.0, "y": 0.0},
        {"x": 1.0, "y": 1.0}, {"x": 0.0, "y": 1.0},
    ]
    assert point_in_polygon(0.5, 0.5, poly) is True


def test_point_in_polygon_outside():
    poly = [
        {"x": 0.0, "y": 0.0}, {"x": 0.5, "y": 0.0},
        {"x": 0.5, "y": 0.5}, {"x": 0.0, "y": 0.5},
    ]
    assert point_in_polygon(0.8, 0.8, poly) is False


def test_segments_intersect_crossing():
    assert segments_intersect((0, 0), (1, 1), (0, 1), (1, 0)) is True


def test_segments_intersect_parallel():
    assert segments_intersect((0, 0), (1, 0), (0, 1), (1, 1)) is False


def test_make_safety_polygon_shape():
    bbox = {"x_min": 0.3, "y_min": 0.3, "x_max": 0.7, "y_max": 0.7}
    poly = make_safety_polygon(bbox, margin=0.05)
    assert len(poly) == 4
    xs = [p["x"] for p in poly]
    ys = [p["y"] for p in poly]
    assert min(xs) < 0.3   # margin pushed left
    assert max(xs) > 0.7   # margin pushed right


def test_compute_safe_area_bottom_zone():
    # Zone at the bottom — should shrink safe_y_max
    bottom_zone = {
        "polygon": [
            {"x": 0.0, "y": 0.6}, {"x": 1.0, "y": 0.6},
            {"x": 1.0, "y": 1.0}, {"x": 0.0, "y": 1.0},
        ]
    }
    sx_min, sx_max, sy_min, sy_max = compute_safe_area([bottom_zone])
    assert sy_max < 0.6


def test_robot_base_zone_is_valid():
    assert "polygon" in ROBOT_BASE_ZONE
    assert len(ROBOT_BASE_ZONE["polygon"]) == 4


if __name__ == "__main__":
    import sys
    passed = failed = 0
    fns = {k: v for k, v in sorted(globals().items())
           if k.startswith("test_") and callable(v)}
    for name, fn in fns.items():
        try:
            fn()
            print(f"  PASS  {name}")
            passed += 1
        except Exception as exc:
            print(f"  FAIL  {name}  →  {exc}")
            failed += 1
    print(f"\n{passed} passed, {failed} failed")
    sys.exit(1 if failed else 0)