"""Planning, camera and robot capabilities for workstation clients."""

from viewpoint.perception.cloud_geometry import (
    MIN_Z_SPAN_MM,
    OrbitView,
    OrthographicView,
    box_handles,
    estimate_food_height,
    rectangle_corners,
    resize_bounds,
)
from viewpoint.perception.cloud_io import write_ply
from viewpoint.planning import matrix_to_euler_pose
from viewpoint.robot.controller import Settings, _controller_pose_matrix, connect_robot
from viewpoint.robot.workcell import (
    INTRINSICS_KEYS,
    capture_scene,
    checked_depth_range,
    checked_intrinsics,
    import_hand_eye,
    import_scene,
    make_plan,
    open_cloud_preview,
    read_planning_config,
    read_transform_file,
    save_cloud_file,
)
from viewpoint.service.capture import collect
from viewpoint.service.settings import (
    ROBOT_ADVANCED_FIELDS,
    ROBOT_PATH,
    SAMPLING_FIELDS,
    entered_number,
    plan_summary,
    read_camera_setup,
    read_preferences,
    read_robot_config,
    save_workstation_settings,
)

__all__ = [
    "INTRINSICS_KEYS",
    "MIN_Z_SPAN_MM",
    "ROBOT_ADVANCED_FIELDS",
    "ROBOT_PATH",
    "SAMPLING_FIELDS",
    "OrbitView",
    "OrthographicView",
    "Settings",
    "_controller_pose_matrix",
    "box_handles",
    "capture_scene",
    "checked_depth_range",
    "checked_intrinsics",
    "collect",
    "connect_robot",
    "entered_number",
    "estimate_food_height",
    "import_hand_eye",
    "import_scene",
    "make_plan",
    "matrix_to_euler_pose",
    "open_cloud_preview",
    "plan_summary",
    "read_camera_setup",
    "read_planning_config",
    "read_preferences",
    "read_robot_config",
    "read_transform_file",
    "rectangle_corners",
    "resize_bounds",
    "save_cloud_file",
    "save_workstation_settings",
    "write_ply",
]
