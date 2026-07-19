
import numpy as np


def pixel_to_unit_ray_optical(
    *,
    u_px: float,
    v_px: float,
    fx_px: float,
    fy_px: float,
    cx_px: float,
    cy_px: float,
) -> np.ndarray:
    
    ray = np.array(
        [
        (u_px - cx_px) / fx_px, # divide offset by focal length to get a relationship b/w pixel offset distance and forward distance
        (v_px - cy_px) / fy_px,
        1.0,
        ],
        dtype=float)

    return ray / np.linalg.norm(ray)



def intersect_ray_with_horizontal_plane(
    *,
    origin_enu: np.ndarray,
    direction_enu: np.ndarray,
    plane_z_enu: float,
) -> np.ndarray | None:

    """ monocular ray-plane
    function adds teh assumption of our target point laying at a known height; we then find where our viewing ray
    intersects with this plane at this z-point. Allows us to go from a 2D point to an (estimated) 3D point.

    Input: origin_enu: 3D ENU point
            direction_enu: viewing direction, 2D ENU, from pixel_to_unit_ray_optical
            plane_z_enu: target assumption being at a specified height (this is that height's plane)
            
    Output: returns a 3D ENU point""" 

    direction_z = direction_enu[2]

    if abs(direction_z) < 1e-9:
        return None


    distance_along_ray = (
        plane_z_enu - origin_enu[2]
    ) / direction_z


    if distance_along_ray <= 0.0:
        return None


    return origin_enu + distance_along_ray * direction_enu