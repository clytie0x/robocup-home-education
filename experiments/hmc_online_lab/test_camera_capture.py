"""Checks for the synthetic camera evidence, not recognition accuracy."""

import json
from xml.etree import ElementTree

from capture_camera import capture


def test_projection_evidence_is_deterministic_and_represents_fallbacks(tmp_path):
    seed = 31
    first = capture(tmp_path / "first", seed)
    second = capture(tmp_path / "second", seed)
    assert first.read_bytes() == second.read_bytes()
    artifact = json.loads(first.read_text(encoding="utf-8"))
    assert artifact["image_size_px"] == [640, 480]
    nominal, jitter, dropout, behind = artifact["frames"]
    assert nominal["source"] == jitter["source"] == "camera"
    assert nominal["camera_only_centre_error_m"] < 1e-8
    assert jitter["camera_only_centre_error_m"] > 1e-4
    assert dropout["source"] == behind["source"] == "lidar"
    assert dropout["camera_only_centre_error_m"] is None
    assert nominal["projected_front_face_bbox_xyxy_px"] == dropout["projected_front_face_bbox_xyxy_px"]
    assert behind["projected_front_face_bbox_xyxy_px"] is None
    assert behind["keypoints_px"]["centre"] is None

    for item in artifact["frames"]:
        one = first.parent / item["frame"]
        two = second.parent / item["frame"]
        assert one.read_bytes() == two.read_bytes()
        root = ElementTree.parse(one).getroot()
        assert root.attrib["width"] == "640" and root.attrib["height"] == "480"
