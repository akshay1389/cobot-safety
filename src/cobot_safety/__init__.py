"""
cobot-safety
============
Geometric human safety enforcement for robotic workspaces.

Zero dependencies — pure Python stdlib only.

Quick start::

    from cobot_safety import enforce_safety, ROBOT_BASE_ZONE

    zones = [ROBOT_BASE_ZONE, your_human_zone]
    plan, relocated = enforce_safety(plan, zones)
"""

from cobot_safety.enforce import (
    # Main enforcement
    enforce_safety,

    # Geometry primitives
    point_in_polygon,
    in_any_zone,
    segments_intersect,
    path_crosses_any_zone,

    # Zone construction
    make_safety_polygon,

    # Safe-area helpers
    compute_safe_area,
    generate_grid_positions,

    # Constants
    DEFAULT_MARGIN,
    MIN_SPACING,
    SAFE_AREA_EDGE_BUFFER,
    OCCUPANCY_THRESHOLD,
    ROBOT_BASE_ZONE,
)

__version__ = "0.1.0"

__all__ = [
    "enforce_safety",
    "point_in_polygon",
    "in_any_zone",
    "segments_intersect",
    "path_crosses_any_zone",
    "make_safety_polygon",
    "compute_safe_area",
    "generate_grid_positions",
    "DEFAULT_MARGIN",
    "MIN_SPACING",
    "SAFE_AREA_EDGE_BUFFER",
    "OCCUPANCY_THRESHOLD",
    "ROBOT_BASE_ZONE",
]