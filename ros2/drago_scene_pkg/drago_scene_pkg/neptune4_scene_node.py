"""ROS 2 MoveIt 2 Planning Scene publisher node for the Elegoo Neptune 4 cell.

Responsibilities:
  1. Broadcasts static TF transforms ``world -> neptune4_base -> base_link`` from
     parameters in ``neptune4_cell.yaml`` so the printer's feet stay at RViz Z = 0
     while Drago can be mounted anywhere on (or beside) the printer's base.
  2. Applies the medium-detailed Elegoo Neptune 4 CollisionObjects + ObjectColors
     synchronously via ``/apply_planning_scene`` once ``move_group`` is ready.
  3. Listens on ``/neptune4/axis_position`` (geometry_msgs/Point: x, y, z in Klipper mm)
     and dynamic ROS 2 parameters so the bed, X-gantry, toolhead, and TF mounting
     offsets can all be tuned live.
"""

import math
from typing import List

from geometry_msgs.msg import Point, TransformStamped
from moveit_msgs.msg import CollisionObject, ObjectColor, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster

from drago_scene_pkg.neptune4_geometry import (
    Neptune4State,
    build_movable_scene,
    build_static_scene,
    quat_from_rpy,
)

TF_PARAMS = (
    "printer_x",
    "printer_y",
    "printer_z",
    "printer_yaw_deg",
    "drago_x",
    "drago_y",
    "drago_z",
    "drago_yaw_deg",
)


class Neptune4SceneNode(Node):
    """Publishes and updates the Elegoo Neptune 4 collision model in MoveIt 2."""

    def __init__(self) -> None:
        super().__init__("neptune4_scene_node")

        # --- Frame names (TF tree: world -> neptune4_base -> base_link) ---
        self.declare_parameter("world_frame", "world")
        self.declare_parameter("printer_frame", "neptune4_base")
        self.declare_parameter("robot_base_frame", "base_link")
        # Set publish_tf=false when robot_state_publisher already publishes
        # world -> neptune4_base -> base_link from drago_neptune4_cell.urdf.xacro.
        self.declare_parameter("publish_tf", True)

        # --- TF 1: world -> neptune4_base (printer feet sit at world Z = 0) ---
        self.declare_parameter("printer_x", 0.0)
        self.declare_parameter("printer_y", 0.0)
        self.declare_parameter("printer_z", 0.0)
        self.declare_parameter("printer_yaw_deg", 0.0)

        # --- TF 2: neptune4_base -> base_link (Drago seated on front-left of printer base) ---
        self.declare_parameter("drago_x", -0.181)
        self.declare_parameter("drago_y", -0.120)
        self.declare_parameter("drago_z", 0.062)
        self.declare_parameter("drago_yaw_deg", -90.0)

        # --- Initial Klipper axis coordinates (mm) ---
        self.declare_parameter("toolhead_x_mm", 112.5)
        self.declare_parameter("bed_y_mm", 225.0)
        self.declare_parameter("gantry_z_mm", 160.0)

        # --- Optional scene extras ---
        self.declare_parameter("include_workbench", True)
        self.declare_parameter("include_spool", True)
        self.declare_parameter("spawn_sample_part", True)
        self.declare_parameter("sample_part_x_mm", 112.5)
        self.declare_parameter("sample_part_y_mm", 112.5)
        self.declare_parameter("sample_part_size", [0.055, 0.038, 0.022])

        self._world_frame = str(self.get_parameter("world_frame").value)
        self._printer_frame = str(self.get_parameter("printer_frame").value)
        self._robot_frame = str(self.get_parameter("robot_base_frame").value)
        self._publish_tf = bool(self.get_parameter("publish_tf").value)

        self._state = Neptune4State(
            toolhead_x_mm=float(self.get_parameter("toolhead_x_mm").value),
            bed_y_mm=float(self.get_parameter("bed_y_mm").value),
            gantry_z_mm=float(self.get_parameter("gantry_z_mm").value),
        )

        # Static TF broadcaster for world -> neptune4_base -> base_link (when enabled)
        self._tf_broadcaster = StaticTransformBroadcaster(self) if self._publish_tf else None
        if self._publish_tf:
            self._broadcast_cell_tfs()

        # MoveIt 2 PlanningScene service + topic publisher
        self._apply_client = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self._scene_pub = self.create_publisher(PlanningScene, "/planning_scene", 10)

        # Moonraker-ready live axis update subscription (Point: x, y, z in Klipper mm)
        self._axis_sub = self.create_subscription(
            Point,
            "/neptune4/axis_position",
            self._on_axis_position,
            10,
        )

        # Live parameter updates (ros2 param set ...)
        self.add_on_set_parameters_callback(self._on_parameters_changed)

        # Wait until move_group's /apply_planning_scene is up, then publish full scene
        self._initial_applied = False
        self._pending_future = None
        self._param_timer = None
        self._init_timer = self.create_timer(0.5, self._try_initial_apply)

        self.get_logger().info(
            f"Neptune 4 scene node started: "
            f"{self._world_frame}->{self._printer_frame}("
            f"{self.get_parameter('printer_x').value:.3f}, "
            f"{self.get_parameter('printer_y').value:.3f}, "
            f"{self.get_parameter('printer_z').value:.3f}, "
            f"{self.get_parameter('printer_yaw_deg').value:.1f} deg), "
            f"{self._printer_frame}->{self._robot_frame}("
            f"{self.get_parameter('drago_x').value:.3f}, "
            f"{self.get_parameter('drago_y').value:.3f}, "
            f"{self.get_parameter('drago_z').value:.3f}, "
            f"{self.get_parameter('drago_yaw_deg').value:.1f} deg). "
            "Waiting for /apply_planning_scene..."
        )

    def _make_tf(
        self,
        parent: str,
        child: str,
        x: float,
        y: float,
        z: float,
        yaw_deg: float,
    ) -> TransformStamped:
        tf_msg = TransformStamped()
        tf_msg.header.stamp = self.get_clock().now().to_msg()
        tf_msg.header.frame_id = parent
        tf_msg.child_frame_id = child
        tf_msg.transform.translation.x = float(x)
        tf_msg.transform.translation.y = float(y)
        tf_msg.transform.translation.z = float(z)
        tf_msg.transform.rotation = quat_from_rpy(0.0, 0.0, math.radians(float(yaw_deg)))
        return tf_msg

    def _broadcast_cell_tfs(self) -> None:
        if self._tf_broadcaster is None:
            return
        tf_world_printer = self._make_tf(
            self._world_frame,
            self._printer_frame,
            self.get_parameter("printer_x").value,
            self.get_parameter("printer_y").value,
            self.get_parameter("printer_z").value,
            self.get_parameter("printer_yaw_deg").value,
        )
        tf_printer_drago = self._make_tf(
            self._printer_frame,
            self._robot_frame,
            self.get_parameter("drago_x").value,
            self.get_parameter("drago_y").value,
            self.get_parameter("drago_z").value,
            self.get_parameter("drago_yaw_deg").value,
        )
        self._tf_broadcaster.sendTransform([tf_world_printer, tf_printer_drago])

    def _apply_objects(
        self,
        objects: List[CollisionObject],
        colors: List[ObjectColor],
        label: str,
    ) -> None:
        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects = objects
        scene.object_colors = colors

        if self._apply_client.service_is_ready():
            req = ApplyPlanningScene.Request()
            req.scene = scene
            future = self._apply_client.call_async(req)
            future.add_done_callback(lambda f: self._on_apply_done(f, label, len(objects)))
            self._pending_future = future
        else:
            self._scene_pub.publish(scene)
            self.get_logger().warn(
                f"/apply_planning_scene unavailable; published {len(objects)} objects on /planning_scene"
            )

    def _on_apply_done(self, future, label: str, count: int) -> None:
        try:
            res = future.result()
            if res is not None and res.success:
                self.get_logger().info(f"Applied {label} ({count} collision objects) to MoveIt PlanningScene.")
            else:
                self.get_logger().error(f"ApplyPlanningScene returned success=False for {label}.")
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"ApplyPlanningScene call failed for {label}: {exc}")

    def _publish_full_scene(self) -> None:
        static_objs, static_cols = build_static_scene(
            printer_frame=self._printer_frame,
            workbench_frame=self._world_frame,
            include_workbench=bool(self.get_parameter("include_workbench").value),
            include_spool=bool(self.get_parameter("include_spool").value),
        )
        part_size = tuple(float(v) for v in self.get_parameter("sample_part_size").value)
        mov_objs, mov_cols = build_movable_scene(
            state=self._state,
            printer_frame=self._printer_frame,
            spawn_sample_part=bool(self.get_parameter("spawn_sample_part").value),
            part_x_mm=float(self.get_parameter("sample_part_x_mm").value),
            part_y_mm=float(self.get_parameter("sample_part_y_mm").value),
            part_size=part_size,
        )
        self._apply_objects(static_objs + mov_objs, static_cols + mov_cols, "full Neptune 4 scene")

    def _publish_movable_scene(self) -> None:
        part_size = tuple(float(v) for v in self.get_parameter("sample_part_size").value)
        mov_objs, mov_cols = build_movable_scene(
            state=self._state,
            printer_frame=self._printer_frame,
            spawn_sample_part=bool(self.get_parameter("spawn_sample_part").value),
            part_x_mm=float(self.get_parameter("sample_part_x_mm").value),
            part_y_mm=float(self.get_parameter("sample_part_y_mm").value),
            part_size=part_size,
        )
        self._apply_objects(mov_objs, mov_cols, "Neptune 4 movable axes")

    def _try_initial_apply(self) -> None:
        if self._initial_applied:
            self._init_timer.cancel()
            return
        self._broadcast_cell_tfs()
        if not self._apply_client.service_is_ready():
            return
        self._initial_applied = True
        self._init_timer.cancel()
        self._publish_full_scene()

    def _on_axis_position(self, msg: Point) -> None:
        self._state.toolhead_x_mm = float(msg.x)
        self._state.bed_y_mm = float(msg.y)
        self._state.gantry_z_mm = float(msg.z)
        if self._initial_applied:
            self._publish_movable_scene()

    def _on_parameters_changed(self, params) -> SetParametersResult:
        tf_changed = False
        full_changed = False
        axis_changed = False

        for p in params:
            if p.name in TF_PARAMS:
                tf_changed = True
                full_changed = True
            elif p.name in ("include_workbench", "include_spool"):
                full_changed = True
            elif p.name == "toolhead_x_mm":
                self._state.toolhead_x_mm = float(p.value)
                axis_changed = True
            elif p.name == "bed_y_mm":
                self._state.bed_y_mm = float(p.value)
                axis_changed = True
            elif p.name == "gantry_z_mm":
                self._state.gantry_z_mm = float(p.value)
                axis_changed = True
            elif p.name in ("spawn_sample_part", "sample_part_x_mm", "sample_part_y_mm", "sample_part_size"):
                axis_changed = True

        if tf_changed or full_changed or axis_changed:
            if self._param_timer is not None:
                self._param_timer.cancel()
                self.destroy_timer(self._param_timer)
            self._param_timer = self.create_timer(
                0.05,
                lambda: self._apply_param_update(tf_changed, full_changed),
            )
        return SetParametersResult(successful=True)

    def _apply_param_update(self, tf_changed: bool, full_changed: bool) -> None:
        if self._param_timer is not None:
            self._param_timer.cancel()
            self.destroy_timer(self._param_timer)
            self._param_timer = None
        if tf_changed:
            self._broadcast_cell_tfs()
        if not self._initial_applied:
            return
        if full_changed:
            self._publish_full_scene()
        else:
            self._publish_movable_scene()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Neptune4SceneNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
