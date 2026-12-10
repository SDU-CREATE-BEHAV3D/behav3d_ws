"""Startup defaults for simulation panels and display. Restart after editing."""
from dataclasses import asdict, dataclass, field
import math
from lib_scalar.target_settings import TargetSettings


@dataclass(frozen=True)
class InputOptions:
    """Startup inputs. Relative scan paths are resolved from the data root."""
    scan_mesh: str = "mesh/ScanMesh_simple_centered_30.stl"
    scan_scale: float = 0.001
    scan_yaw: float = 0.0
    field_state: str = "mesh/fields/field_state_centered_30_subdiv1.npz"
    original_field_state: str = "mesh/fields/field_state_centered_30.npz"


@dataclass(frozen=True)
class Parameters(TargetSettings):
    width_field_path: str = ""
    collision_xacro_path: str = ""
    collision_mesh_path: str = ""
    deposit_mode: str = "line"
    line_fraction: float = .22

    def validate(self):
        super().validate()
        if self.width_mode == "field" and not self.width_field_path.strip():
            raise ValueError("Select a width-field NPZ file before enabling Field mode")
        if self.deposit_mode not in {"line", "dot"} or not math.isfinite(self.line_fraction) or not 0 <= self.line_fraction <= 1:
            raise ValueError("Invalid deposit mode or line fraction")


@dataclass(frozen=True)
class SimulationOptions:
    voxel_mm: float = 3.5
    threshold: float = 0.5
    surface_step: int = 1
    padding_mm: float = 60.0
    checkpoint_every: int = 1
    max_voxels: int = 30_000_000

    def validate(self):
        if not math.isfinite(self.voxel_mm) or self.voxel_mm <= 0:
            raise ValueError("Voxel size must be finite and > 0")
        if not math.isfinite(self.threshold) or not 0 < self.threshold < 1:
            raise ValueError("Threshold must be between 0 and 1")
        if self.surface_step < 1 or self.checkpoint_every < 0 or not math.isfinite(self.padding_mm) or self.padding_mm < 0:
            raise ValueError("Invalid surface/checkpoint options")


@dataclass(frozen=True)
class DisplayOptions:
    """Display-only defaults; these never change simulation geometry."""
    run_cycles: int = 10
    goal_opacity: float = 0.25
    goal_lighting: bool = False
    orientation_tilt_range_deg: float = 45.0
    orientation_vector_spacing_mm: float = 15.0
    orientation_vector_length_mm: float = 14.4
    domain_opacity: float = 0.2
    camera_controls: str = "Rhino"
    target_axis_length_mm: float = 14.0
    target_axis_thickness: float = 1.4
    target_show_starts: bool = False
    target_show_endpoints: bool = True
    light_intensity: float = 1.2
    lighting_style: str = "Studio"
    background_color: str = "#fafafa"
    environment_color: str = "#d6d5d0"
    environment_ambient: float = 0.0
    key_light_intensity: float = 0.85
    fill_light_intensity: float = 0.36
    rim_light_intensity: float = 0.18
    surface_ambient: float = 0.2
    surface_diffuse: float = 0.7
    surface_specular: float = 0.06
    surface_specular_power: float = 28.0
    phantom_color: str = "#9ec9e5"
    phantom_opacity: float = 0.80
    collision_debug_opacity: float = 0.20
    bead_material: str = "Warm white"
    goal_edge_opacity: float = 0.1
    bead_edge_opacity: float = 0.02
    contact_shading: bool = False
    ssao_radius_mm: float = 12.0
    ssao_bias_mm: float = 0.4
    ssao_kernel_size: int = 64
    ssao_strength: float = 1.0
    layers: dict = field(default_factory=lambda: {
        "goal": True, "goal_edges": True, "goal_boundary": False, "environment": True,
        "deposits": True, "bead_edges": True, "contour": True,
        "phantom": True, "sources": True, "candidates": True,
        "paths": True, "last": True, "offset": False, "axes": False,
        "domain": False,
        "collision_debug": False,
        "target_history": True, "target_preview": True,
        "target_imported": True,
        "orientation_vectors": True, "orientation_samples": True, "orientation_tangents": False,
        "orientation_field_vectors": True, "orientation_field_seeds": False, "orientation_heat": False,
        "orientation_tilt": False,
    })
