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
    





def get_unit_direction(x_distance: float, y_distance: float) -> tuple[float, float] | None:

    r_distance = math.sqrt(x_distance**2 + y_distance**2)

    if r_distance < 1e-4:
        return
    
    unit_direction = (
        x_distance / r_distance,
        y_distance / r_distance,
    )

    return unit_direction