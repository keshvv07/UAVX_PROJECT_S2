"""The forest GCS makes its decision from received pixels and the assigned survey."""
import base64
from types import SimpleNamespace
from unittest.mock import Mock

import cv2
import numpy as np
import pytest

from uavx_swarm.camera_vision import locate_markers


def test_camera_projection_uses_the_image_and_pose():
    rgb = np.zeros((80, 100, 3), dtype=np.uint8)
    assert not locate_markers(rgb, [100, 100, 50, 40], 20, 30, 25, 0)
    rgb[23:38, 42:59, 0] = 255
    markers = locate_markers(rgb, [100, 100, 50, 40], 20, 30, 25, 0)
    assert len(markers) == 1
    assert markers[0][:2] == pytest.approx((22.5, 30))


def test_gcs_confirms_a_received_marker_once_and_ignores_a_blank_frame(tmp_path):
    pytest.importorskip("rclpy")
    pytest.importorskip("uavx_interfaces.msg")
    from uavx_swarm.nodes.gcs import Gcs
    node = SimpleNamespace(sc={"pass": {"all_reports_relayed": True}}, pois={"P": {"owner": "uav1", "pos": (10, 20)}}, confirmed_images={},
                           events=Mock(), radio=Mock(), get_parameter=lambda _: SimpleNamespace(value=str(tmp_path)),
                           _on_report=Mock())
    uav = {"id": "uav1"}
    payload = dict(poi_id="P", pos=[10, 20, 35], yaw=0, intrinsics=[100, 100, 50, 40], capture_t=120)
    bgr = np.zeros((80, 100, 3), dtype=np.uint8)
    def deliver():
        ok, enc = cv2.imencode(".jpg", bgr)
        assert ok
        payload["jpeg"] = base64.b64encode(enc).decode("ascii")
        Gcs._inspect_image(node, uav, SimpleNamespace(hops=1), payload, 121)
    deliver()
    node.radio.send.assert_not_called()
    bgr[33:48, 43:58, 2] = 255
    deliver()
    deliver()
    node.events.emit.assert_called_once()
    node.radio.send.assert_called_once()
    assert node.radio.send.call_args.args[:2] == ("uav1", "POI_CONFIRMED")
    assert node._on_report.call_args.args[2]["estimate"] == pytest.approx((10, 20), abs=0.2)
    assert len(list((tmp_path / "images").glob("*.jpg"))) == 1
