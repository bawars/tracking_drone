import math

def get_yaw(y: float, x: float):
    return math.atan2(y, x)    

def get_standoff_point_xy(
    *,
    target_x: float, 
    target_y: float, 
    unit_direction: tuple, 
    standoff_distance: float,
    ) -> tuple[float, float]:

    standoff_x = target_x - standoff_distance * unit_direction[0]
    standoff_y = target_y - standoff_distance * unit_direction[1]

    return (standoff_x, standoff_y)


def follow_standoff_m(follow_height_m: float, view_angle_rad: float) -> float:
    """horizontal distance behind the person so the camera looks down at their feet at view_angle_rad"""

    # written as "not > 0" so NaN is rejected too
    if not follow_height_m > 0.0:
        raise ValueError(f"follow height must be positive, got {follow_height_m}")

    if not 0.0 < view_angle_rad < math.pi / 2:
        raise ValueError(f"view angle must be between 0 and 90 degrees, got {math.degrees(view_angle_rad):.1f}")

    return follow_height_m / math.tan(view_angle_rad)


def get_unit_direction(x_distance: float, y_distance: float) -> tuple[float, float] | None:

    r_distance = math.sqrt(x_distance**2 + y_distance**2)

    if r_distance < 1e-4:
        return
    
    unit_direction = (
        x_distance / r_distance,
        y_distance / r_distance,
    )

    return unit_direction



def limit_step(
    from_xy: tuple[float, float],
    to_xy: tuple[float, float],
    max_step: float,
) -> tuple[float, float]:
    """point at most max_step from from_xy along the line to to_xy; to_xy itself if it is closer"""

    dx = to_xy[0] - from_xy[0]
    dy = to_xy[1] - from_xy[1]

    distance = math.hypot(dx, dy)

    if distance <= max_step:
        return to_xy

    scale = max_step / distance

    return (
        from_xy[0] + dx * scale,
        from_xy[1] + dy * scale,
    )