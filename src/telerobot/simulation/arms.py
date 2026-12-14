"""Model-specific MuJoCo setup for the tabletop scene."""

import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from telerobot.config import ArmConfig

SO101_JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")
# Position and velocity gains for each joint, in controller order.
REBOT_GAINS = {
    "joint1": (180, 14),
    "joint2": (240, 20),
    "joint3": (150, 10),
    "joint4": (65, 3),
    "joint5": (40, 1.6),
    "joint6": (20, .5),
}


def motor_names(cfg: ArmConfig) -> list[str]:
    """The passive reBot slide is internal to the gripper."""
    joints = REBOT_GAINS if cfg.type == "rebot" else SO101_JOINTS
    return [*joints, "gripper"]


def home_positions(cfg: ArmConfig, joints) -> dict[str, float]:
    """Initial joint positions in MuJoCo units, with the gripper closed."""
    if cfg.type == "rebot":
        # Both URDFs fold the elbow behind the base and point the gripper forward at zero.
        home = dict.fromkeys(REBOT_GAINS, 0.0)
    else:
        home = {
            "shoulder_pan": 0,
            "shoulder_lift": joints["shoulder_lift"].range[0],
            "elbow_flex": joints["elbow_flex"].range[1],
            "wrist_flex": np.deg2rad(35),
            "wrist_roll": np.deg2rad(90),
        }
    home["gripper"] = joints["gripper"].range[0]
    return home


def _servo(arm, name, kp, kv, effort):
    actuator = arm.add_actuator(name=name, target=name, trntype=mujoco.mjtTrn.mjTRN_JOINT)
    actuator.set_to_position(kp=kp, kv=kv)
    actuator.forcelimited = True
    actuator.forcerange = [-effort, effort]


def _shell(geom):
    # Contact the table and blocks while allowing adjacent links to overlap.
    geom.contype = 4
    geom.conaffinity = 3
    geom.condim = 6
    geom.friction = [.9, .008, .002]
    geom.solref = [.018, 1.4]


def _pad(body, pos, size, *, soft=False):
    # Limit contact to the gripping surfaces instead of the full mesh hull.
    body.add_geom(
        type=mujoco.mjtGeom.mjGEOM_BOX, pos=pos, size=size, rgba=[0, 0, 0, 0],
        contype=4, conaffinity=3, condim=6, friction=[1.8, .012, .002],
        solref=[.032 if soft else .021, 1.4],
    )


def _configure_so101(arm):
    arm.body("gripper_link").add_camera(
        name="wrist", pos=[.005, -.075, .012], xyaxes=[-1, -.049, 0, .048, -.96, -.27],
        fovy=72,
    )
    for geom in arm.geoms:
        if geom.meshname in {"upper_arm_so101_v1", "under_arm_so101_v1", "wrist_roll_pitch_so101_v2"}:
            _shell(geom)
    _pad(arm.body("gripper_link"), [-.016, 0, -.089], [.007, .007, .014])
    _pad(arm.body("moving_jaw_so101_v1_link"), [-.003, -.066, .019], [.007, .014, .007])
    for name in SO101_JOINTS:
        _servo(arm, name, kp=8, kv=.9, effort=1.4)
    _servo(arm, "gripper", kp=6, kv=.65, effort=.55)


def _configure_rebot(arm, cfg):
    arm.body("palm").add_camera(
        name="wrist", pos=[-.125, 0, .085], xyaxes=[0, -1, 0, .56, 0, .83], fovy=72,
    )
    for name in ("link2", "link3", "link4", "link5", "link6", "palm"):
        for geom in arm.body(name).geoms:
            _shell(geom)

    # Couple the opposing slides. Only the first is exposed to the controller.
    arm.add_equality(
        type=mujoco.mjtEq.mjEQ_JOINT, objtype=mujoco.mjtObj.mjOBJ_JOINT,
        name1="gripper_mirror", name2="gripper", solref=[.004, 1],
    )
    soft = cfg.gripper == "soft"
    if soft:
        arm.add_mesh(name="soft_finger", file="soft_finger.stl")
        arm.add_mesh(name="soft_mount", file="soft_mount.stl")
    for side, sign in (("left", 1), ("right", -1)):
        body = arm.body(f"finger_{side}_link")
        if soft:
            # One CAD part rotated 180 degrees about the approach axis.
            finger = arm.geom(f"finger_{side}_body")
            finger.meshname = "soft_finger"
            finger.quat = [1, 0, 0, 0] if sign == 1 else [0, 1, 0, 0]
            body.add_geom(type=mujoco.mjtGeom.mjGEOM_MESH, meshname="soft_mount",
                          quat=finger.quat, rgba=[.73, .84, .12, 1], contype=0, conaffinity=0)
            _pad(body, [-.007, sign * .008, 0], [.035, .006, .008], soft=True)
        else:
            _pad(body, [-.024, sign * .006, 0], [.024, .006, .010])

    for name, (kp, kv) in REBOT_GAINS.items():
        _servo(arm, name, kp, kv, effort=arm.joint(name).actfrcrange[1])
    _servo(arm, "gripper", kp=700 if soft else 1100, kv=18, effort=8)


def build_arm(cfg: ArmConfig) -> mujoco.MjSpec:
    urdf = ET.parse(cfg.urdf_path).getroot()
    for link in urdf.findall("link"):
        for collision in link.findall("collision"):
            link.remove(collision)
    ET.SubElement(ET.SubElement(urdf, "mujoco"), "compiler",
                  discardvisual="false", meshdir=str(cfg.urdf_path.parent / "assets"))
    arm = mujoco.MjSpec.from_string(ET.tostring(urdf, encoding="unicode"))
    if cfg.type == "rebot":
        _configure_rebot(arm, cfg)
    else:
        _configure_so101(arm)
    for body in arm.bodies:
        body.gravcomp = 1
    return arm
