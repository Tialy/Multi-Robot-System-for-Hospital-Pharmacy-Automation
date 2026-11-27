"""
Hand-eye geometry for the R1 gantry.

The camera is rigidly bolted to the Y carriage and points straight down, so the
transform between pixels and the world is a plain scaled pinhole projection onto
a known horizontal plane.  There is no perspective distortion to undo because
the strips all lie on the same plane (the bin floor) at a known height.

    depth      = camera_z - plane_z
    f_px       = (image_width / 2) / tan(fov / 2)
    metres/px  = depth / f_px

Image axes map onto world axes through U_AXIS_WORLD / V_AXIS_WORLD in
r1_config.py.  Those two constants are the whole convention - if the render
comes out mirrored, flip a sign there and nothing else changes.
"""

import math

import r1_config as cfg


def camera_xy(tool_x: float, tool_y: float):
    """World XY that the camera is centred over, given the tool axis position."""
    return tool_x + cfg.CAM_OFFSET[0], tool_y + cfg.CAM_OFFSET[1]


def tool_xy_to_view(target_x: float, target_y: float):
    """Tool XY needed to put `target` in the centre of the image."""
    return target_x - cfg.CAM_OFFSET[0], target_y - cfg.CAM_OFFSET[1]


def pixel_to_world(u: float, v: float, cam_x: float, cam_y: float, plane_z: float):
    """Pixel -> world XY on the horizontal plane `plane_z`."""
    scale = cfg.metres_per_pixel(cfg.CAM_Z - plane_z)
    du = (u - cfg.CAM_WIDTH / 2.0) * scale
    dv = (v - cfg.CAM_HEIGHT / 2.0) * scale
    wx = cam_x + du * cfg.U_AXIS_WORLD[0] + dv * cfg.V_AXIS_WORLD[0]
    wy = cam_y + du * cfg.U_AXIS_WORLD[1] + dv * cfg.V_AXIS_WORLD[1]
    return wx, wy


def world_to_pixel(wx: float, wy: float, cam_x: float, cam_y: float, plane_z: float):
    """World XY -> pixel.  Exact inverse of pixel_to_world (the 2x2 image basis
    is orthonormal, so the inverse is its transpose)."""
    scale = cfg.metres_per_pixel(cfg.CAM_Z - plane_z)
    dx, dy = wx - cam_x, wy - cam_y
    du = dx * cfg.U_AXIS_WORLD[0] + dy * cfg.U_AXIS_WORLD[1]
    dv = dx * cfg.V_AXIS_WORLD[0] + dy * cfg.V_AXIS_WORLD[1]
    return cfg.CAM_WIDTH / 2.0 + du / scale, cfg.CAM_HEIGHT / 2.0 + dv / scale


def pixel_dir_to_world_yaw(du: float, dv: float) -> float:
    """Direction of a vector measured in pixels -> world yaw, wrapped to [-pi/2, pi/2).

    Strips are 180-degree symmetric, so only the axis matters, not which end is
    which.  That is why the result is wrapped into a half turn.
    """
    wx = du * cfg.U_AXIS_WORLD[0] + dv * cfg.V_AXIS_WORLD[0]
    wy = du * cfg.U_AXIS_WORLD[1] + dv * cfg.V_AXIS_WORLD[1]
    return wrap_half(math.atan2(wy, wx))


def wrap_half(a: float) -> float:
    """Wrap an angle into [-pi/2, pi/2) - the range of a symmetric axis."""
    a = (a + math.pi / 2.0) % math.pi - math.pi / 2.0
    return a


def wrist_angle_for(strip_yaw: float) -> float:
    """Fingers must close ACROSS the strip, i.e. perpendicular to its long axis."""
    return wrap_half(strip_yaw + math.pi / 2.0)


def bin_roi_polygon(bin_x: float, bin_y: float, cam_x: float, cam_y: float,
                    plane_z: float, margin: float = None):
    """Pixel polygon of a bin's inner floor, used to mask out neighbouring bins.

    Returns 4 (u, v) corners in order.
    """
    if margin is None:
        margin = cfg.ROI_MARGIN
    hx = cfg.BIN_INNER[0] / 2.0 - margin
    hy = cfg.BIN_INNER[1] / 2.0 - margin
    corners = [(bin_x - hx, bin_y - hy), (bin_x + hx, bin_y - hy),
               (bin_x + hx, bin_y + hy), (bin_x - hx, bin_y + hy)]
    return [world_to_pixel(x, y, cam_x, cam_y, plane_z) for x, y in corners]
