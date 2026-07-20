import numpy as np
from numpy.testing import assert_allclose


from perception.target_estimator import pixel_to_unit_ray_optical, intersect_ray_with_horizontal_plane, get_roi_centre_px


def test_principal_point_maps_to_forward_optical_ray():
    fx_px = 100.0
    fy_px = 100.0
    cx_px = 320.0
    cy_px = 240.0

    ray = pixel_to_unit_ray_optical(
    u_px=cx_px,
    v_px=cy_px,
    fx_px=fx_px,
    fy_px=fy_px,
    cx_px=cx_px,
    cy_px=cy_px,
    )

    expected_ray = np.array([0.0, 0.0, 1.0])

    assert_allclose(ray, expected_ray, atol=1e-12)



def test_pixel_one_focal_length_right_maps_to_45_degree_ray():
    fx_px = 100.0
    fy_px = 100.0
    cx_px = 320.0
    cy_px = 240.0


    ray = pixel_to_unit_ray_optical(
        u_px = cx_px + fx_px,
        v_px = cy_px,    # moving one focal length to the right --> gives unnorrmalized (1,0,1), 45dg right of optical axis.
        fx_px = fx_px,
        fy_px = fy_px,
        cx_px = cx_px,
        cy_px = cy_px,
    )

    expected_ray = np.array([1.0, 0.0, 1.0]) / np.sqrt(2.0)
    assert_allclose(ray, expected_ray, atol=1e-12)


def test_pixel_one_focal_length_down_maps_to_45_degree_ray():
    fx_px = 100.0
    fy_px = 100.0
    cx_px = 320.0
    cy_px = 240.0

    ray = pixel_to_unit_ray_optical(
        u_px=cx_px,
        v_px=cy_px + fy_px,
        fx_px=fx_px,
        fy_px=fy_px,
        cx_px=cx_px,
        cy_px=cy_px,
    )

    expected_ray = np.array([0.0, 1.0, 1.0]) / np.sqrt(2.0)

    assert_allclose(ray, expected_ray, atol=1e-12)


def test_downward_ray_intersects_target_height_plane():

    origin_enu = np.array([0.0, 0.0, 2.0])

    direction_enu = (
        np.array([1.0, 0.0, -1.0]) / np.sqrt(2.0)
    )


    intersection = intersect_ray_with_horizontal_plane(
        origin_enu = origin_enu,
        direction_enu = direction_enu,
        plane_z_enu = 1.0,
    )
    
    expected_intersection = np.array([1.0, 0.0, 1.0])

    assert intersection is not None
    assert_allclose(
        intersection,
        expected_intersection,
        atol=1e-12,
    )



def test_get_roi_centre_px():
    x_off, y_off = 100.0, 50.0
    width, height = 40.0, 20.0

    centre = get_roi_centre_px(width = width, height = height, x_offset = x_off, y_offset = y_off)

    assert centre == (120, 60)
