"""Compute nominal contact targets for objects on a known support."""

from dataclasses import dataclass
import math

from control_pkg.grasp_reference import upright_contact


@dataclass(frozen=True)
class GraspProfile:
    """Describe a measured object and its expected visible surface."""

    shape: str
    width_m: float
    depth_m: float
    height_m: float
    height_ratio: float
    tool_target_z_offset_m: float = 0.0

    def __post_init__(self):
        """Reject incomplete or inconsistent profile parameters."""
        if self.shape not in ('cylinder', 'front_face', 'flat_top'):
            raise ValueError(f'Unknown grasp profile shape: {self.shape!r}')
        if not all(math.isfinite(v) and v > 0
                   for v in (self.width_m, self.depth_m, self.height_m)):
            raise ValueError('Grasp profile dimensions must be finite and positive')
        if self.shape == 'cylinder' and not math.isclose(self.width_m, self.depth_m):
            raise ValueError('Cylinder width and depth must match')
        if not 0 < self.height_ratio < 1:
            raise ValueError('Grasp height ratio must be between zero and one')
        if (not math.isfinite(self.tool_target_z_offset_m)
                or not 0 <= self.tool_target_z_offset_m <= 0.05):
            raise ValueError('Tool target Z offset must be between zero and 0.05m')


def profile_tool_target(profile, contact_xyz):
    """Raise the commanded tool origin above the nominal object contact."""
    if len(contact_xyz) != 3 or not all(map(math.isfinite, contact_xyz)):
        raise ValueError('Expected a finite 3D contact point')
    return (contact_xyz[0], contact_xyz[1],
            contact_xyz[2] + profile.tool_target_z_offset_m)


def profile_contact(profile, surface_xyz, camera_xy, support_z, top_tolerance):
    """Estimate XYZ given the expected surface and configured object placement."""
    x, y, z = surface_xyz
    if not all(map(math.isfinite, (x, y, z, support_z, *camera_xy))):
        raise ValueError('Nonfinite surface, camera, or support coordinates')
    top_z = support_z + profile.height_m
    if profile.shape == 'flat_top':
        if abs(z - top_z) > top_tolerance:
            raise ValueError('Surface is outside the expected top height')
    else:
        if not support_z < z < top_z:
            raise ValueError('Surface is outside the object side height')
        dx, dy = x - camera_xy[0], y - camera_xy[1]
        if profile.shape == 'cylinder':
            ray_length = math.hypot(dx, dy)
            if ray_length < 1e-6:
                raise ValueError('Camera-to-surface horizontal direction is undefined')
            radius = profile.width_m / 2
            x += radius * dx / ray_length
            y += radius * dy / ray_length
        else:
            if dx <= abs(dy):
                raise ValueError('Expected the camera to face the front of the object')
            # The configured face is normal to base X when placed front-on.
            x += profile.depth_m / 2
    return upright_contact(
        (x, y), support_z, profile.height_m,
        profile.height_m * (1 - profile.height_ratio),
    )
