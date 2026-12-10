"""Shared generation settings, independent of ROS, DDS and Qt."""
from dataclasses import dataclass, asdict
import math


@dataclass(frozen=True)
class TargetSettings:
    mode: str = "gradient_lift"
    orientation_window_mm: float = 40.0
    orientation_heat_t: float = 2000.0
    orientation_smoothing: int = 8
    orientation_field_displacement: bool = True
    orientation_auto_update: bool = False
    orientation_boundary_seeds: bool = False
    orientation_boundary_seed_value: float = -1.0
    source_spacing_mm: float = 3.0
    count: int = 7
    source_separation_mm: float = 38.0
    endpoint_separation_mm: float = 38.0
    width_mm: float = 42.0
    width_mode: str = "fixed"
    width_min_mm: float = 20.0
    width_max_mm: float = 40.0
    overlap_mm: float = 4.0
    height_mm: float = 20.0
    walk_distance_mm: float = 12.0
    walk_step_mm: float = 1.0
    walk_max_steps: int = 32
    walk_start_fraction: float = 0.25
    tangent_sign: float = 1.0
    clamp_to_cone: bool = False
    cone_deg: float = 45.0
    normal_continuity: bool = True
    clearance_mm: float = 0.0
    collision_enabled: bool = False
    collision_clearance_mm: float = 2.0
    collision_angle_step_deg: float = 5.0
    collision_max_angle_deg: float = 30.0
    collision_retry_neighbors: bool = False
    collision_neighbors_per_side: int = 2
    collision_goal_escape_enabled: bool = False
    collision_goal_escape_radius_mm: float = 30.0
    collision_goal_escape_opposition_deg: float = 120.0
    collision_goal_escape_max_offset_mm: float = 15.0

    orient_with_tangent: bool | None = None
    fixed_z_dir: tuple = (0., 0., 1.)
    segment_start_offset_mm: float = 0.

    def validate(self):
        if self.mode not in {"z_lift", "gradient_lift", "gradient_walk", "contour_tangent_lift", "contour_heat_lift"}:
            raise ValueError("Unsupported candidate mode")
        if self.orientation_window_mm < 0:
            raise ValueError("Contour averaging window must be >= 0")
        if self.orientation_heat_t <= 0 or not 0 <= self.orientation_smoothing <= 50 or int(self.orientation_smoothing) != self.orientation_smoothing:
            raise ValueError("Invalid orientation heat time or smoothing steps")
        if self.width_mode not in {"fixed", "field"}:
            raise ValueError("Width mode must be fixed or field")
        if self.width_mode == "field":
            if not 0 < self.width_min_mm <= self.width_max_mm or self.overlap_mm < 0:
                raise ValueError("Field widths must satisfy 0 < minimum <= maximum; overlap must be >= 0")
        for name, value in asdict(self).items():
            if isinstance(value, (float, int)) and not math.isfinite(value):
                raise ValueError(f"{name} must be finite")
        for name in ("source_spacing_mm", "width_mm", "height_mm", "walk_step_mm"):
            if getattr(self, name) <= 0:
                raise ValueError(f"{name} must be > 0")
        if (self.count < 1 or self.walk_max_steps < 1 or self.source_separation_mm < 0
                or self.endpoint_separation_mm < 0 or self.walk_distance_mm < 0):
            raise ValueError("Invalid count, walk length or spacing")
        if not 0 <= self.walk_start_fraction <= 1:
            raise ValueError("Fractions must be between 0 and 1")
        if not 0 <= self.cone_deg <= 90:
            raise ValueError("Invalid cone or deposit mode")
        if self.segment_start_offset_mm < 0 or len(self.fixed_z_dir) != 3 or not all(math.isfinite(x) for x in self.fixed_z_dir):
            raise ValueError("Invalid segment start offset or fixed axis")
        if self.tangent_sign not in {-1.0, 1.0}:
            raise ValueError("Tangent sign must be -1 or +1")
        if (self.collision_clearance_mm < 0
                or not 0 < self.collision_angle_step_deg <= 90
                or not 0 <= self.collision_max_angle_deg <= 90):
            raise ValueError("Invalid collision clearance or angular search limits")
        if not 1 <= self.collision_neighbors_per_side <= 100 or int(self.collision_neighbors_per_side) != self.collision_neighbors_per_side:
            raise ValueError("Neighbor count must be an integer between 1 and 100 per side")
        if (self.collision_goal_escape_radius_mm <= 0
                or not 90 <= self.collision_goal_escape_opposition_deg <= 180
                or self.collision_goal_escape_max_offset_mm < 0):
            raise ValueError("Invalid goal escape radius, opposition angle or maximum offset")



