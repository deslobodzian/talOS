"""Python pub/sub round-trip and schema layout tests for talOS/msgs/world.fbs."""

import unittest

from talos._messages import message_type
from talos.testing import Sim
from world.ChassisAltitude import ChassisAltitude
from world.ChassisAttitude import ChassisAttitude
from world.DepthSource import DepthSource
from world.ObjectClass import ObjectClass
from world.ObjectDetection import ObjectDetection
from world.ObjectDetectionFrame import ObjectDetectionFrame
from world.Pose3d import Pose3d
from world.TrackingState import TrackingState
from world.WorldObject import WorldObject
from world.WorldState import WorldState
from world.WorldTrackerStatus import WorldTrackerStatus

ROBOT_TOML = """
[robot]
period_us = 10000
command_timeout_us = 100000

[subsystems.producer]
[subsystems.consumer]
"""


def zero_fields(cls):
    """Returns a complete zero-initialized field dictionary for `cls`."""
    mtype = message_type(cls)
    out = {}
    pos = 0
    for field in mtype.fields:
        count = mtype._arrays.get(field)
        zero = False if mtype._slot_codes[pos] == "?" else 0
        out[field] = (zero,) * count if count is not None else zero
        pos += count or 1
    return out


class WorldMessagesPythonTest(unittest.TestCase):
    # REQ-CONTRACT-07, REQ-CONTRACT-15
    def test_schema_sizes_alignments_and_hashes_match_contract(self):
        expected_layouts = (
            (ChassisAttitude, 32, 8),
            (ChassisAltitude, 32, 8),
            (Pose3d, 112, 8),
            (ObjectDetection, 44, 4),
            (ObjectDetectionFrame, 1432, 8),
            (WorldObject, 64, 8),
            (WorldState, 2072, 8),
            (WorldTrackerStatus, 16, 4),
        )
        for cls, expected_size, expected_align in expected_layouts:
            with self.subTest(cls=cls.__name__):
                mtype = message_type(cls)
                self.assertEqual(mtype.size, expected_size)
                self.assertEqual(mtype.size, cls.SizeOf())
                self.assertEqual(mtype.alignment, expected_align)
                self.assertEqual(mtype.schema_name, cls.TALOS_SCHEMA_NAME)
                self.assertEqual(mtype.schema_hash, cls.TALOS_SCHEMA_HASH)
                self.assertNotEqual(mtype.schema_hash, 0)

    # REQ-CONTRACT-14, REQ-CONTRACT-25
    def test_pose3d_pub_sub_round_trip(self):
        class PosePublisher:
            def __init__(self, node):
                self.node = node
                self.pub = node.publish(Pose3d, "/ego_pose3d/state")

            def update(self):
                self.pub.send(
                    sample_time_ns=self.node.now_ns,
                    x_m=4.25,
                    y_m=2.5,
                    z_m=0.35,
                    roll_rad=0.125,
                    pitch_rad=-0.0625,
                    yaw_rad=1.5,
                    vx_mps=1.2,
                    vy_mps=-0.4,
                    vz_mps=0.1,
                    wx_radps=0.05,
                    wy_radps=-0.03,
                    wz_radps=0.75,
                    valid=True,
                    attitude_valid=True,
                    altitude_valid=True,
                )

        class PoseSubscriber:
            def __init__(self, node):
                self.sub = node.subscribe(Pose3d, "/ego_pose3d/state")
                self.samples = []

            def update(self):
                if self.sub.value is not None:
                    self.samples.append(self.sub.value)

        sim = Sim.from_toml(ROBOT_TOML)
        sim.add(PosePublisher, "producer")
        consumer = sim.add(PoseSubscriber, "consumer")
        sim.step(0.025)

        self.assertGreaterEqual(len(consumer.samples), 1)
        latest = sim.latest(Pose3d, "/ego_pose3d/state")
        self.assertIsNotNone(latest)
        self.assertTrue(latest.valid)
        self.assertTrue(latest.attitude_valid)
        self.assertTrue(latest.altitude_valid)
        self.assertAlmostEqual(latest.x_m, 4.25)
        self.assertAlmostEqual(latest.y_m, 2.5)
        self.assertAlmostEqual(latest.z_m, 0.35)
        self.assertAlmostEqual(latest.roll_rad, 0.125)
        self.assertAlmostEqual(latest.pitch_rad, -0.0625)
        self.assertAlmostEqual(latest.yaw_rad, 1.5)
        self.assertAlmostEqual(latest.vx_mps, 1.2)
        self.assertAlmostEqual(latest.wz_radps, 0.75)

        # Missing a required field fails closed with TypeError.
        incomplete = zero_fields(Pose3d)
        del incomplete["attitude_valid"]
        with self.assertRaises(TypeError) as raised:
            message_type(Pose3d).encode(incomplete)
        self.assertIn("attitude_valid", str(raised.exception))

    # REQ-CONTRACT-15, REQ-CONTRACT-25
    def test_object_detection_frame_with_and_without_depth_round_trip(self):
        class DetectionPublisher:
            def __init__(self, node):
                self.node = node
                self.pub = node.publish(ObjectDetectionFrame,
                                        "/cam_front/event/detections")
                self.frames_sent = 0

            def update(self):
                fields = zero_fields(ObjectDetectionFrame)
                fields["sample_time_ns"] = self.node.now_ns
                fields["camera_id"] = 0x12345678
                fields["detection_count"] = 2
                fields["sequence_count"] = self.frames_sent
                fields["valid"] = True
                # Slot 0: monocular 2D detection without depth.
                fields["detections_0_confidence_frac"] = 0.875
                fields["detections_0_u_center_px"] = 640.0
                fields["detections_0_v_center_px"] = 360.0
                fields["detections_0_bbox_width_px"] = 48.0
                fields["detections_0_bbox_height_px"] = 48.0
                fields["detections_0_class_id"] = 1
                fields["detections_0_object_class"] = ObjectClass.GamePiece
                fields["detections_0_has_depth"] = False
                fields["detections_0_has_bearing"] = False
                fields["detections_0_valid"] = True
                # Slot 1: monocular detection with optional depth fusion.
                fields["detections_1_confidence_frac"] = 0.9375
                fields["detections_1_u_center_px"] = 320.0
                fields["detections_1_v_center_px"] = 240.0
                fields["detections_1_bbox_width_px"] = 120.0
                fields["detections_1_bbox_height_px"] = 96.0
                fields["detections_1_bearing_yaw_rad"] = 0.25
                fields["detections_1_bearing_pitch_rad"] = -0.125
                fields["detections_1_depth_m"] = 3.5
                fields["detections_1_depth_std_m"] = 0.125
                fields["detections_1_class_id"] = 2
                fields["detections_1_object_class"] = ObjectClass.RobotRed
                fields["detections_1_has_depth"] = True
                fields["detections_1_has_bearing"] = True
                fields["detections_1_valid"] = True
                self.pub.send(**fields)
                self.frames_sent += 1

        class DetectionSubscriber:
            def __init__(self, node):
                self.sub = node.subscribe(ObjectDetectionFrame,
                                          "/cam_front/event/detections")
                self.received = []

            def update(self):
                if self.sub.value is not None:
                    self.received.append(self.sub.value)

        sim = Sim.from_toml(ROBOT_TOML)
        sim.add(DetectionPublisher, "producer")
        consumer = sim.add(DetectionSubscriber, "consumer")
        sim.step(0.025)

        self.assertGreaterEqual(len(consumer.received), 1)
        frame = consumer.received[-1]
        self.assertTrue(frame.valid)
        self.assertEqual(frame.camera_id, 0x12345678)
        self.assertEqual(frame.detection_count, 2)
        self.assertEqual(frame.detections_0_object_class, ObjectClass.GamePiece)
        self.assertFalse(frame.detections_0_has_depth)
        self.assertFalse(frame.detections_0_has_bearing)
        self.assertTrue(frame.detections_0_valid)
        self.assertAlmostEqual(frame.detections_0_u_center_px, 640.0)
        self.assertEqual(frame.detections_1_object_class, ObjectClass.RobotRed)
        self.assertTrue(frame.detections_1_has_depth)
        self.assertTrue(frame.detections_1_has_bearing)
        self.assertTrue(frame.detections_1_valid)
        self.assertAlmostEqual(frame.detections_1_depth_m, 3.5)
        self.assertAlmostEqual(frame.detections_1_depth_std_m, 0.125)
        self.assertAlmostEqual(frame.detections_1_bearing_yaw_rad, 0.25)

    # REQ-CONTRACT-15, REQ-CONTRACT-25
    def test_world_state_pub_sub_round_trip(self):
        class WorldPublisher:
            def __init__(self, node):
                self.node = node
                self.pub = node.publish(WorldState, "/world/state")

            def update(self):
                fields = zero_fields(WorldState)
                fields["sample_time_ns"] = self.node.now_ns
                fields["object_count"] = 2
                fields["sequence_count"] = self.node.tick
                fields["valid"] = True
                fields["pose_valid"] = True
                fields["objects_0_last_seen_ns"] = self.node.now_ns
                fields["objects_0_track_id"] = 7
                fields["objects_0_class_id"] = 1
                fields["objects_0_x_m"] = 6.5
                fields["objects_0_y_m"] = 3.25
                fields["objects_0_z_m"] = 0.075
                fields["objects_0_vx_mps"] = -0.5
                fields["objects_0_vy_mps"] = 0.25
                fields["objects_0_vz_mps"] = 0.0
                fields["objects_0_yaw_rad"] = 0.5
                fields["objects_0_radius_m"] = 0.075
                fields["objects_0_confidence_frac"] = 0.9
                fields["objects_0_source_mask"] = 0b01
                fields["objects_0_object_class"] = ObjectClass.GamePiece
                fields["objects_0_tracking_state"] = TrackingState.Confirmed
                fields["objects_0_depth_source"] = DepthSource.GeometryPrior

                fields["objects_1_last_seen_ns"] = self.node.now_ns
                fields["objects_1_track_id"] = 12
                fields["objects_1_class_id"] = 3
                fields["objects_1_x_m"] = 9.0
                fields["objects_1_y_m"] = 4.5
                fields["objects_1_z_m"] = 1.25
                fields["objects_1_radius_m"] = 0.35
                fields["objects_1_confidence_frac"] = 0.85
                fields["objects_1_source_mask"] = 0b11
                fields["objects_1_object_class"] = ObjectClass.RobotBlue
                fields["objects_1_tracking_state"] = TrackingState.Tentative
                fields["objects_1_depth_source"] = (
                    DepthSource.MultiCameraTriangulation
                )
                self.pub.send(**fields)

        class WorldSubscriber:
            def __init__(self, node):
                self.sub = node.subscribe(WorldState, "/world/state")
                self.latest = None

            def update(self):
                if self.sub.value is not None:
                    self.latest = self.sub.value

        sim = Sim.from_toml(ROBOT_TOML)
        sim.add(WorldPublisher, "producer")
        consumer = sim.add(WorldSubscriber, "consumer")
        sim.step(0.025)

        self.assertIsNotNone(consumer.latest)
        state = consumer.latest
        self.assertTrue(state.valid)
        self.assertTrue(state.pose_valid)
        self.assertEqual(state.object_count, 2)
        self.assertEqual(state.objects_0_track_id, 7)
        self.assertEqual(state.objects_0_object_class, ObjectClass.GamePiece)
        self.assertEqual(state.objects_0_tracking_state,
                         TrackingState.Confirmed)
        self.assertEqual(state.objects_0_depth_source,
                         DepthSource.GeometryPrior)
        self.assertAlmostEqual(state.objects_0_x_m, 6.5)
        self.assertAlmostEqual(state.objects_0_vx_mps, -0.5)
        self.assertEqual(state.objects_1_track_id, 12)
        self.assertEqual(state.objects_1_object_class, ObjectClass.RobotBlue)
        self.assertEqual(state.objects_1_source_mask, 0b11)
        self.assertEqual(state.objects_1_depth_source,
                         DepthSource.MultiCameraTriangulation)


if __name__ == "__main__":
    unittest.main()
