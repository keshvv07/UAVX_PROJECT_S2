"""ArUco plates: the GC1 site plates are read off a nadir image (id and ground position),
also through JPEG, a mirrored texture and from up to 55 m; GC1 enables them."""
import math

import pytest

cv2 = pytest.importorskip("cv2")
np = pytest.importorskip("numpy")

from uavx_swarm.camera_vision import aruco_available, aruco_plate_image, locate_aruco, locate_markers  # noqa: E402
from uavx_swarm.common import load_scenario  # noqa: E402

pytestmark = pytest.mark.skipif(not aruco_available(), reason="OpenCV without the aruco module")

FX = 320 / math.tan(0.6)                      # the uavx_quad camera: 640 px over 1.2 rad
K = (FX, FX, 320.0, 240.0)


def render(h, de, dn, marker_id, yaw=0.3, mirror=False):
    """A nadir frame from (0, 0, h) with the plate centred at (de, dn), JPEG-compressed."""
    img = np.full((480, 640, 3), (70, 110, 60), np.uint8)
    board = aruco_plate_image(marker_id, "DICT_4X4_50", 600, 0.85)
    if mirror:
        board = cv2.flip(board, 1)
    red = np.zeros((600, 600, 3), np.uint8)
    red[:] = (217, 13, 13)

    def pix(e, n):
        fwd = e * math.cos(yaw) + n * math.sin(yaw)
        left = -e * math.sin(yaw) + n * math.cos(yaw)
        return 320 - left * FX / h, 240 - fwd * FX / h

    src = np.float32([[0, 0], [599, 0], [599, 599], [0, 599]])
    for tex, side in ((red, 5.0), (board, 4.6)):
        quad = np.float32([pix(de + x, dn + y) for x, y in
                           ((-side / 2, side / 2), (side / 2, side / 2), (side / 2, -side / 2), (-side / 2, -side / 2))])
        m = cv2.getPerspectiveTransform(src, quad)
        warped = cv2.warpPerspective(tex, m, (640, 480), flags=cv2.INTER_AREA)
        mask = cv2.warpPerspective(np.full((600, 600), 255, np.uint8), m, (640, 480)) > 0
        img[mask] = warped[mask]
    ok, jpeg = cv2.imencode(".jpg", cv2.cvtColor(img, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 80])
    return cv2.cvtColor(cv2.imdecode(jpeg, cv2.IMREAD_COLOR), cv2.COLOR_BGR2RGB)


@pytest.mark.parametrize("h", [25.0, 35.0, 55.0])
@pytest.mark.parametrize("mirror", [False, True])
def test_the_plate_id_and_position_are_read(h, mirror):
    found = locate_aruco(render(h, 6.0, -4.0, 7, mirror=mirror), K, 100.0, 50.0, h, 0.3)
    assert len(found) == 1
    east, north, area, u, v, marker_id = found[0]
    assert marker_id == 7
    assert math.hypot(east - 106.0, north - 46.0) < 0.5


def test_every_id_of_the_dictionary_reads_back():
    for marker_id in (0, 9, 23, 49):
        assert locate_aruco(render(35.0, 0.0, 0.0, marker_id), K, 0, 0, 35.0, 0.0)[0][5] == marker_id


def test_the_red_plate_is_still_found_by_colour():
    found = locate_markers(render(35.0, -5.0, 3.0, 4), K, 0, 0, 35.0, 0.3)
    assert found and math.hypot(found[0][0] + 5.0, found[0][1] - 3.0) < 0.6


def test_no_plate_no_id():
    assert locate_aruco(np.full((480, 640, 3), (70, 110, 60), np.uint8), K, 0, 0, 35.0, 0.0) == []


def test_gc1_puts_aruco_plates_on_every_site():
    sc = load_scenario("gc1")
    assert sc["aruco"]["enabled"] and sc["aruco"]["dictionary"] == "DICT_4X4_50"
    assert sc["pass"]["aruco_ids"] == "read"
