import math
import pytest
from pillar_camera_sim.relative_geometry import (
    Observation, observation_from_detections, estimate_relative,
)


def test_forward_and_right():
    a = Observation(800, 600, 154.0, 0.0)
    b = Observation(800, 600, 231.0, -35.0)
    result = estimate_relative(a, b, 3.0, 0.66)
    assert result['forward_m'] == pytest.approx(1.0)
    assert result['current_range_m'] == pytest.approx(2.0)
    assert result['right_m'] == pytest.approx(0.1)


def test_retreat():
    a = Observation(800, 600, 154.0, 0.0)
    b = Observation(800, 600, 77.0, 0.0)
    result = estimate_relative(a, b, 3.0, 0.66)
    assert result['forward_m'] == pytest.approx(-3.0)
    assert result['current_range_m'] == pytest.approx(6.0)


def test_initial_zero_and_unknown_scale():
    a = Observation(800, 600, 154.0, 23.0)
    result = estimate_relative(a, a)
    assert result['approach_ratio'] == result['right_ratio'] == 0
    assert result['forward_m'] is result['right_m'] is result['current_range_m'] is None


def test_forward_only_with_nonzero_initial_offset():
    a = Observation(800, 600, 154.0, 20.0)
    b = Observation(800, 600, 231.0, 30.0)
    assert estimate_relative(a, b, 3.0, .66)['right_m'] == pytest.approx(0)


def test_resolution_change():
    with pytest.raises(ValueError, match='resolution'):
        estimate_relative(Observation(800, 600, 100, 0), Observation(640, 480, 80, 0))


def test_extract_centers_order_independent():
    payload = {'image_width': 800, 'image_height': 600, 'boxes': [
        {'bbox': [480, 30, 500, 500]}, {'bbox': [300, 30, 320, 500]}]}
    obs = observation_from_detections(payload)
    assert obs.separation_px == 180 and obs.offset_px == 0


@pytest.mark.parametrize('boxes', [[], [{'bbox': [300, 20, 320, 500]}],
    [{'bbox': [0, 30, 20, 500]}, {'bbox': [400, 30, 420, 500]}],
    [{'bbox': [300, 30, 350, 500]}, {'bbox': [320, 30, 370, 500]}],
    [{'bbox': [300, 30, 320, 500]}, {'bbox': [math.nan, 30, 420, 500]}],
    [{'bbox': [300, 30, 302, 500]}, {'bbox': [304, 30, 306, 500]}]])
def test_invalid_detections(boxes):
    with pytest.raises(ValueError):
        observation_from_detections({'image_width': 800, 'image_height': 600, 'boxes': boxes})


def test_same_geometry_as_original_simulation():
    from pillar_camera_sim.geometry import project_point

    def capture(x, right):
        # Original simulation Y points left; camera right is negative world Y.
        centers = sorted(project_point(3.0, y, .825, x, -right, .9, 0,
                                       700, 700, 800, 600)[0]
                         for y in (.33, -.33))
        return Observation(800, 600, centers[1] - centers[0],
                           sum(centers) / 2 - 400)

    reference = capture(0.0, 0.12)
    current = capture(0.5, -0.08)
    result = estimate_relative(reference, current, 3.0, .66)
    assert result['forward_m'] == pytest.approx(.5)
    assert result['right_m'] == pytest.approx(-.2)
    assert result['current_range_m'] == pytest.approx(2.5)
