"""Medium-detailed primitive geometry builder for the Elegoo Neptune 4 in MoveIt 2.

All printer sub-assemblies are expressed in the ``neptune4_base`` frame:
  +X : Printer LEFT -> RIGHT  (0 = horizontal center; touchscreen is on +X front-right)
  +Y : Printer FRONT -> BACK  (0 = base chassis center; -Y is front where bed presents)
  +Z : UP from the workbench  (0 = table surface / bottom of rubber feet)

Keeping static and movable sub-assemblies as separate CollisionObjects gives:
  1. Distinct per-assembly colors in RViz via PlanningScene.object_colors.
  2. Fast FCL collision checking using SolidPrimitive boxes & cylinders.
  3. Zero-overhead live updates of bed (Y), X-gantry (Z), and toolhead (X, Z)
     when hooked up to Moonraker later.
"""

from dataclasses import dataclass
import math
from typing import List, Tuple

from geometry_msgs.msg import Pose, Quaternion
from moveit_msgs.msg import CollisionObject, ObjectColor
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import ColorRGBA, Header


# Key Elegoo Neptune 4 physical constants (meters)
BASE_WIDTH = 0.340          # X: [-0.170, +0.170]
BASE_DEPTH = 0.350          # Y: [-0.175, +0.175]
FEET_HEIGHT = 0.012
BASE_SHELL_HEIGHT = 0.048   # Base top sits at Z = 0.060 m
BASE_TOP_Z = FEET_HEIGHT + BASE_SHELL_HEIGHT

GANTRY_Y = 0.025            # Z-pillars sit slightly behind base center
PILLAR_X = 0.168            # Pillar center X = +/- 0.168 m
GANTRY_TOP_Z = 0.515        # Overall frame height = 515 mm

NOZZLE_Y = -0.008           # Nozzle Y offset in neptune4_base frame
BED_SIZE_X = 0.235          # 235 x 235 mm magnetic PEI sheet
BED_SIZE_Y = 0.235
BED_PLATE_THICKNESS = 0.006
BED_TOP_Z = 0.098           # Top of PEI surface above table (~98 mm)

BUILD_X_MM = 225.0
BUILD_Y_MM = 225.0
BUILD_Z_MM = 265.0


@dataclass
class Neptune4State:
    """Movable axis state in Klipper millimeter coordinates."""

    toolhead_x_mm: float = 112.5   # [0, 225] mm (112.5 = center)
    bed_y_mm: float = 225.0        # [0, 225] mm (225.0 = presented forward)
    gantry_z_mm: float = 160.0     # [0, 265] mm (nozzle height above PEI bed)


def quat_from_rpy(roll: float, pitch: float, yaw: float) -> Quaternion:
    """Convert ZYX Euler angles (radians) to a ROS geometry_msgs/Quaternion."""
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    q = Quaternion()
    q.w = cr * cp * cy + sr * sp * sy
    q.x = sr * cp * cy - cr * sp * sy
    q.y = cr * sp * cy + sr * cp * sy
    q.z = cr * cp * sy - sr * sp * cy
    return q


def make_pose(
    x: float,
    y: float,
    z: float,
    roll: float = 0.0,
    pitch: float = 0.0,
    yaw: float = 0.0,
) -> Pose:
    pose = Pose()
    pose.position.x = float(x)
    pose.position.y = float(y)
    pose.position.z = float(z)
    pose.orientation = quat_from_rpy(roll, pitch, yaw)
    return pose


def make_box(sx: float, sy: float, sz: float) -> SolidPrimitive:
    prim = SolidPrimitive()
    prim.type = SolidPrimitive.BOX
    prim.dimensions = [float(sx), float(sy), float(sz)]
    return prim


def make_cylinder(height: float, radius: float) -> SolidPrimitive:
    prim = SolidPrimitive()
    prim.type = SolidPrimitive.CYLINDER
    prim.dimensions = [float(height), float(radius)]
    return prim


def make_color(obj_id: str, r: float, g: float, b: float, a: float = 1.0) -> ObjectColor:
    oc = ObjectColor()
    oc.id = obj_id
    oc.color = ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))
    return oc


def _new_object(obj_id: str, frame_id: str) -> CollisionObject:
    co = CollisionObject()
    co.id = obj_id
    co.header = Header(frame_id=frame_id)
    co.operation = CollisionObject.ADD
    return co


def _add_prim(co: CollisionObject, prim: SolidPrimitive, pose: Pose) -> None:
    co.primitives.append(prim)
    co.primitive_poses.append(pose)


def clamp_axis(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, float(val)))


def bed_center_y(bed_y_mm: float) -> float:
    """Map Klipper bed Y [0..225 mm] to bed center Y in neptune4_base frame."""
    y_clamped = clamp_axis(bed_y_mm, 0.0, BUILD_Y_MM)
    return NOZZLE_Y - (y_clamped - BUILD_Y_MM * 0.5) / 1000.0


def build_static_scene(
    printer_frame: str = "neptune4_base",
    workbench_frame: str = "base_link",
    include_workbench: bool = True,
    include_spool: bool = True,
) -> Tuple[List[CollisionObject], List[ObjectColor]]:
    """Build static CollisionObjects (workbench + Neptune 4 chassis, frame, screen, spool)."""
    objects: List[CollisionObject] = []
    colors: List[ObjectColor] = []

    # 1. Workbench surface (top at Z = -0.002 m under printer feet at world Z = 0.0)
    if include_workbench:
        wb = _new_object("workbench", workbench_frame)
        _add_prim(wb, make_box(1.00, 1.00, 0.024), make_pose(0.0, 0.0, -0.014))
        objects.append(wb)
        colors.append(make_color("workbench", 0.42, 0.44, 0.47, 0.35))

    # 2. Neptune 4 Base Chassis (dark matte slate)
    base = _new_object("neptune4_base_chassis", printer_frame)
    # 4 rubber feet
    for fx in (-0.145, 0.145):
        for fy in (-0.150, 0.150):
            _add_prim(base, make_cylinder(FEET_HEIGHT, 0.015), make_pose(fx, fy, FEET_HEIGHT * 0.5))
    # Main molded base shell (340 x 350 x 48 mm)
    _add_prim(
        base,
        make_box(BASE_WIDTH, BASE_DEPTH, BASE_SHELL_HEIGHT),
        make_pose(0.0, 0.0, FEET_HEIGHT + BASE_SHELL_HEIGHT * 0.5),
    )
    # Center Y-axis aluminum extrusion rail
    _add_prim(base, make_box(0.042, 0.370, 0.020), make_pose(0.0, -0.005, BASE_TOP_Z + 0.010))
    # Front Y-belt tensioner block + knob
    _add_prim(base, make_box(0.046, 0.028, 0.030), make_pose(0.0, -0.188, BASE_TOP_Z + 0.006))
    _add_prim(
        base,
        make_cylinder(0.018, 0.013),
        make_pose(0.0, -0.208, BASE_TOP_Z + 0.006, roll=math.pi * 0.5),
    )
    # Rear Y-stepper motor housing
    _add_prim(base, make_box(0.044, 0.044, 0.044), make_pose(0.0, 0.188, 0.052))
    # Left & right Z-stepper motors tucked behind the Z-pillars
    for sx in (-0.168, 0.168):
        _add_prim(base, make_box(0.042, 0.042, 0.042), make_pose(sx, GANTRY_Y + 0.038, BASE_TOP_Z + 0.021))
    objects.append(base)
    colors.append(make_color("neptune4_base_chassis", 0.16, 0.17, 0.20, 1.0))

    # 3. Front-Right 4.3" Magnetic Handheld Touchscreen Dock (opposite corner from Drago)
    screen_tilt = -0.70  # tilted ~40 deg back so the screen faces forward (-Y) & up (+Z)
    screen_body = _new_object("neptune4_screen_dock", printer_frame)
    # Side mounting bracket on the right face near front-right corner
    _add_prim(screen_body, make_box(0.036, 0.044, 0.024), make_pose(0.188, -0.128, 0.040))
    # Angled screen bezel
    _add_prim(
        screen_body,
        make_box(0.092, 0.016, 0.132),
        make_pose(0.232, -0.128, 0.068, roll=screen_tilt),
    )
    objects.append(screen_body)
    colors.append(make_color("neptune4_screen_dock", 0.13, 0.14, 0.17, 1.0))

    # Active display glass face (bright blue so the screen corner is unmistakable in RViz)
    screen_face = _new_object("neptune4_screen_display", printer_frame)
    _add_prim(
        screen_face,
        make_box(0.074, 0.004, 0.104),
        make_pose(0.232, -0.135, 0.074, roll=screen_tilt),
    )
    objects.append(screen_face)
    colors.append(make_color("neptune4_screen_display", 0.14, 0.56, 0.88, 1.0))

    # 4. Z-Gantry Frame (2040 uprights, top beam with LED bar, dual Z leadscrews)
    gantry_frame = _new_object("neptune4_gantry_frame", printer_frame)
    pillar_h = GANTRY_TOP_Z - BASE_TOP_Z - 0.028  # leaves room for top crossbeam
    pillar_z_center = BASE_TOP_Z + pillar_h * 0.5
    for px in (-PILLAR_X, PILLAR_X):
        # Vertical 2040 Z-pillar
        _add_prim(gantry_frame, make_box(0.024, 0.042, pillar_h), make_pose(px, GANTRY_Y, pillar_z_center))
        # Z leadscrew inside pillar
        _add_prim(
            gantry_frame,
            make_cylinder(pillar_h - 0.010, 0.0045),
            make_pose(px * 0.86, GANTRY_Y, pillar_z_center),
        )
    # Top horizontal gantry crossbeam + integrated LED lightbar lip
    _add_prim(
        gantry_frame,
        make_box(0.368, 0.046, 0.028),
        make_pose(0.0, GANTRY_Y, GANTRY_TOP_Z - 0.014),
    )
    _add_prim(
        gantry_frame,
        make_box(0.280, 0.018, 0.012),
        make_pose(0.0, GANTRY_Y - 0.024, GANTRY_TOP_Z - 0.022),
    )
    objects.append(gantry_frame)
    colors.append(make_color("neptune4_gantry_frame", 0.22, 0.24, 0.28, 1.0))

    # 5. Top Filament Spool Holder + Filament Spool (optional)
    if include_spool:
        holder = _new_object("neptune4_spool_holder", printer_frame)
        # Upright mounting bracket on top beam (slightly left of center)
        _add_prim(holder, make_box(0.028, 0.036, 0.145), make_pose(-0.040, GANTRY_Y, GANTRY_TOP_Z + 0.0725))
        # Horizontal spool shaft extending rearward (+Y)
        _add_prim(
            holder,
            make_cylinder(0.095, 0.014),
            make_pose(-0.040, GANTRY_Y + 0.055, GANTRY_TOP_Z + 0.132, roll=math.pi * 0.5),
        )
        objects.append(holder)
        colors.append(make_color("neptune4_spool_holder", 0.16, 0.17, 0.20, 1.0))

        # 1 kg Filament Spool (3DFila Orange ABS accent!)
        spool = _new_object("neptune4_filament_spool", printer_frame)
        _add_prim(
            spool,
            make_cylinder(0.064, 0.098),
            make_pose(-0.040, GANTRY_Y + 0.055, GANTRY_TOP_Z + 0.132, roll=math.pi * 0.5),
        )
        objects.append(spool)
        colors.append(make_color("neptune4_filament_spool", 0.95, 0.45, 0.05, 0.92))

    return objects, colors


def build_movable_scene(
    state: Neptune4State,
    printer_frame: str = "neptune4_base",
    spawn_sample_part: bool = True,
    part_x_mm: float = 112.5,
    part_y_mm: float = 112.5,
    part_size: Tuple[float, float, float] = (0.055, 0.038, 0.022),
) -> Tuple[List[CollisionObject], List[ObjectColor]]:
    """Build movable CollisionObjects (bed, X-gantry + aux fan bar, toolhead, sample part)."""
    objects: List[CollisionObject] = []
    colors: List[ObjectColor] = []

    x_mm = clamp_axis(state.toolhead_x_mm, 0.0, BUILD_X_MM)
    y_mm = clamp_axis(state.bed_y_mm, 0.0, BUILD_Y_MM)
    z_mm = clamp_axis(state.gantry_z_mm, 0.0, BUILD_Z_MM)

    y_bed = bed_center_y(y_mm)
    x_head = (x_mm - BUILD_X_MM * 0.5) / 1000.0
    z_nozzle = BED_TOP_Z + z_mm / 1000.0

    # 1. Heated Bed Carriage + Leveling Knobs (dark anodized metal)
    carriage = _new_object("neptune4_bed_carriage", printer_frame)
    _add_prim(carriage, make_box(0.185, 0.185, 0.008), make_pose(0.0, y_bed, BED_TOP_Z - 0.018))
    for kx in (-0.085, 0.085):
        for ky in (-0.085, 0.085):
            _add_prim(
                carriage,
                make_cylinder(0.010, 0.022),
                make_pose(kx, y_bed + ky, BED_TOP_Z - 0.025),
            )
    objects.append(carriage)
    colors.append(make_color("neptune4_bed_carriage", 0.18, 0.19, 0.22, 1.0))

    # 2. Magnetic Textured PEI Build Plate (235 x 235 mm, PEI gold)
    bed = _new_object("neptune4_bed", printer_frame)
    _add_prim(
        bed,
        make_box(BED_SIZE_X, BED_SIZE_Y, BED_PLATE_THICKNESS),
        make_pose(0.0, y_bed, BED_TOP_Z - BED_PLATE_THICKNESS * 0.5),
    )
    # Front PEI magnetic sheet pull-tab
    _add_prim(
        bed,
        make_box(0.056, 0.016, 0.004),
        make_pose(0.0, y_bed - BED_SIZE_Y * 0.5 - 0.008, BED_TOP_Z - 0.002),
    )
    objects.append(bed)
    colors.append(make_color("neptune4_bed", 0.74, 0.58, 0.22, 1.0))

    # 3. Movable X-Gantry + Iconic Neptune 4 Rear Auxiliary Cooling Fan Bar
    x_beam_z = z_nozzle + 0.065
    x_gantry = _new_object("neptune4_x_gantry", printer_frame)
    # X-axis rail extrusion
    _add_prim(x_gantry, make_box(0.352, 0.026, 0.026), make_pose(0.0, GANTRY_Y, x_beam_z))
    # Left X-stepper housing & bracket
    _add_prim(x_gantry, make_box(0.044, 0.048, 0.052), make_pose(-PILLAR_X - 0.022, GANTRY_Y, x_beam_z))
    # Right X-belt tensioner & carriage bracket
    _add_prim(x_gantry, make_box(0.038, 0.044, 0.044), make_pose(PILLAR_X + 0.018, GANTRY_Y, x_beam_z))
    # Rear 4-fan auxiliary part-cooling blower bar (mounted behind X-beam)
    _add_prim(
        x_gantry,
        make_box(0.244, 0.042, 0.052),
        make_pose(0.0, GANTRY_Y + 0.036, x_beam_z - 0.020),
    )
    objects.append(x_gantry)
    colors.append(make_color("neptune4_x_gantry", 0.25, 0.28, 0.33, 1.0))

    # 4. Direct-Drive Extruder & Cooling Shroud Toolhead
    toolhead = _new_object("neptune4_toolhead", printer_frame)
    # Main shroud + dual-gear extruder body
    _add_prim(toolhead, make_box(0.064, 0.070, 0.084), make_pose(x_head, NOZZLE_Y, z_nozzle + 0.052))
    # Lower hotend / nozzle cone approximation
    _add_prim(toolhead, make_cylinder(0.014, 0.008), make_pose(x_head, NOZZLE_Y, z_nozzle + 0.007))
    # Top filament entry PTFE collar
    _add_prim(toolhead, make_cylinder(0.016, 0.007), make_pose(x_head, NOZZLE_Y, z_nozzle + 0.102))
    objects.append(toolhead)
    colors.append(make_color("neptune4_toolhead", 0.20, 0.32, 0.44, 1.0))

    # 5. Optional Sample Printed Part sitting on the PEI bed (for visual scale & grasp tests)
    if spawn_sample_part:
        px = (clamp_axis(part_x_mm, 0.0, BUILD_X_MM) - BUILD_X_MM * 0.5) / 1000.0
        py = y_bed + (clamp_axis(part_y_mm, 0.0, BUILD_Y_MM) - BUILD_Y_MM * 0.5) / 1000.0
        sx, sy, sz = part_size
        part = _new_object("printed_part", printer_frame)
        _add_prim(part, make_box(sx, sy, sz), make_pose(px, py, BED_TOP_Z + sz * 0.5))
        objects.append(part)
        colors.append(make_color("printed_part", 1.0, 0.48, 0.05, 1.0))

    return objects, colors
