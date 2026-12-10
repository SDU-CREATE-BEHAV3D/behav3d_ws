"""Display-only studio lighting and contact shading; scene units are meters."""
from dataclasses import replace
import pyvista as pv
from .config import DisplayOptions

DISPLAY = DisplayOptions()
PHANTOM_COLOR = DISPLAY.phantom_color
PHANTOM_OPACITY = DISPLAY.phantom_opacity
SURFACE_MATERIAL = dict(ambient=DISPLAY.surface_ambient, diffuse=DISPLAY.surface_diffuse,
    specular=DISPLAY.surface_specular, specular_power=DISPLAY.surface_specular_power)


def surface_material(settings):
    return dict(ambient=settings.surface_ambient, diffuse=settings.surface_diffuse,
                specular=settings.surface_specular, specular_power=settings.surface_specular_power)


def arctic_display(settings):
    """Apply a matte white CAD preset without changing simulation settings."""
    return replace(settings, lighting_style="Arctic", background_color="#ffffff",
        environment_color="#f6f6f6", environment_ambient=.4,
        light_intensity=1.1, key_light_intensity=.8, fill_light_intensity=.42, rim_light_intensity=.22,
        surface_ambient=.3, surface_diffuse=.7, surface_specular=0.,
        bead_material="Arctic white", contact_shading=True,
        ssao_radius_mm=18., ssao_bias_mm=.5, ssao_kernel_size=128, ssao_strength=.55,
        layers={**settings.layers, "bead_edges": False})


def configure_studio_lighting(plotter, intensity=None, settings=None):
    settings = settings or DISPLAY
    multiplier = settings.light_intensity if intensity is None else intensity
    plotter.remove_all_lights()
    positions = (((-.6, .8, 1.), (.8, .3, .6), (0., .5, -.6)) if settings.lighting_style == "Arctic"
                 else ((-.6, .8, 1.), (.8, .1, .5), (0., -.7, -.6)))
    strengths = (settings.key_light_intensity, settings.fill_light_intensity, settings.rim_light_intensity)
    for position, strength in zip(positions, strengths):
        plotter.add_light(pv.Light(position=position, focal_point=(0, 0, 0),
            color="white", intensity=strength * multiplier, light_type="camera light", positional=False))


def set_contact_shading(plotter, enabled, settings=None):
    settings = settings or DISPLAY
    if enabled:
        # SSAO darkens crevices and contacts without changing mesh geometry.
        # Recreate the pass: PyVista otherwise retains the old radius and kernel.
        plotter.disable_ssao()
        plotter.enable_ssao(radius=settings.ssao_radius_mm * 0.001,
            bias=settings.ssao_bias_mm * 0.001, kernel_size=settings.ssao_kernel_size, blur=True)
        # PyVista does not expose VTK's intensity control through enable_ssao.
        plotter.renderer._render_passes._ssao_pass.SetIntensityScale(settings.ssao_strength)
    else:
        plotter.disable_ssao()
