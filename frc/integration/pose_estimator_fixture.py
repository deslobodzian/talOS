"""Test-only reference pose_estimator node wrapping frc.pose_estimator.

Used by //frc/pose_estimator:backend_test for --describe, --sim/--replay, and
--replay-inputs subprocess checks; robot repos define their own thin node.
"""

from frc.pose_estimator.pose_estimator import PoseEstimator  # noqa: F401
