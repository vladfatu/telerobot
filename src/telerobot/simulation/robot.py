"""MuJoCo SO101 follower for the existing VR teleoperation loop."""

import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from telerobot import PACKAGE_DIR

MODEL_DIR = PACKAGE_DIR / "simulation" / "SO101"
MOTORS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
HEIGHT, WIDTH = 480, 640
TABLE_HEIGHT = 0.72
HOME_DEGREES = {"shoulder_pan": 0, "wrist_flex": 35, "wrist_roll": 90}
BLOCK_HALF_SIZE = 0.015


def build_scene(sides):
    scene = mujoco.MjSpec.from_string("""
        <mujoco>
          <option integrator="implicitfast" cone="elliptic" impratio="5"/>
          <visual>
            <headlight ambient=".38 .38 .38" diffuse=".42 .42 .42"/>
          </visual>
          <asset>
            <texture name="studio" type="skybox" builtin="gradient" rgb1=".36 .43 .50"
                     rgb2=".16 .21 .27" width="128" height="128"/>
            <texture name="grid" type="2d" builtin="checker" rgb1=".20 .24 .27"
                     rgb2=".23 .27 .30" width="64" height="64"/>
            <material name="floor" texture="grid" texrepeat="4 4" texuniform="true"/>
            <material name="tabletop" rgba=".60 .46 .32 1" specular=".16" shininess=".18"/>
            <material name="frame" rgba=".13 .17 .20 1"/>
          </asset>
          <worldbody>
            <light pos="-.3 -.6 1.8" dir=".2 .4 -1" directional="true"/>
            <geom type="plane" size="3 3 .02" material="floor"/>
            <geom name="tabletop" type="box" pos=".12 0 .70" size=".40 .38 .02"
                  material="tabletop" conaffinity="2" condim="6" friction=".9 .008 .002"
                  solref=".018 1.4"/>
            <geom type="box" pos=".12 0 .65" size=".36 .34 .035" material="frame"/>
            <geom type="box" pos="-.20 -.30 .32" size=".025 .025 .32" material="frame"/>
            <geom type="box" pos="-.20 .30 .32" size=".025 .025 .32" material="frame"/>
            <geom type="box" pos=".44 -.30 .32" size=".025 .025 .32" material="frame"/>
            <geom type="box" pos=".44 .30 .32" size=".025 .025 .32" material="frame"/>
            <camera name="main" pos=".99 0 1.29" xyaxes="0 1 0 -.52 0 .85" fovy="48"/>
            <camera name="overview" pos="-.36 -.07 1.54"
                    xyaxes=".15 -.99 0 .86 .13 .50" fovy="42"/>
          </worldbody>
        </mujoco>
    """)
    block_offset = .16 if len(sides) == 2 else .055
    for name, y, color in (
        ("blue", -block_offset, [.05, .43, .76, 1]),
        ("coral", block_offset, [.87, .27, .18, 1]),
    ):
        block = scene.worldbody.add_body(name=f"{name}_block",
                                        pos=[.26, y, TABLE_HEIGHT + BLOCK_HALF_SIZE])
        block.add_freejoint()
        block.add_geom(
            name=f"{name}_block", type=mujoco.mjtGeom.mjGEOM_BOX,
            size=[BLOCK_HALF_SIZE] * 3, rgba=color, mass=.05,
            contype=2, conaffinity=3, condim=6, friction=[.9, .008, .002],
            solref=[.018, 1.4],
        )
    urdf = ET.parse(MODEL_DIR / "so101_new_calib.urdf").getroot()
    # Keep the colored meshes for rendering.
    for link in urdf.findall("link"):
        for collision in link.findall("collision"):
            link.remove(collision)
    ET.SubElement(ET.SubElement(urdf, "mujoco"), "compiler",
                  discardvisual="false", meshdir=str(MODEL_DIR / "assets"))
    for side in sides:
        arm = mujoco.MjSpec.from_string(ET.tostring(urdf, encoding="unicode"))
        arm.body("gripper_link").add_camera(
            name="wrist", pos=[.005, -.075, .012], xyaxes=[-1, -.049, 0, .048, -.96, -.27],
            fovy=72,
        )
        # Let the moving shells contact the scene while adjacent arm links can overlap.
        for geom in arm.geoms:
            if geom.meshname in {"upper_arm_so101_v1", "under_arm_so101_v1", "wrist_roll_pitch_so101_v2"}:
                geom.contype = 4
                geom.conaffinity = 3
                geom.condim = 6
                geom.friction = [.9, .008, .002]
                geom.solref = [.018, 1.4]
        # Match the jaw tips with contact pads. The convex hull of each
        # complete mesh includes empty space between the fingertip and pivot.
        for link, pos, size in (
            ("gripper_link", [-.016, 0, -.089], [.007, .007, .014]),
            ("moving_jaw_so101_v1_link", [-.003, -.066, .019], [.007, .014, .007]),
        ):
            arm.body(link).add_geom(
                type=mujoco.mjtGeom.mjGEOM_BOX, pos=pos, size=size, rgba=[0, 0, 0, 0],
                contype=4, conaffinity=3, condim=6, friction=[1.8, .012, .002],
                solref=[.021, 1.4],
            )
        for body in arm.bodies:
            body.gravcomp = 1
        for motor in MOTORS:
            actuator = arm.add_actuator(name=motor, target=motor,
                                        trntype=mujoco.mjtTrn.mjTRN_JOINT)
            if motor == "gripper":
                # Let the jaw yield around objects while retaining grip pressure.
                actuator.set_to_position(kp=6, kv=.65)
            else:
                actuator.set_to_position(kp=8, kv=.9)
            # Bound servo effort so a large VR target change produces a finite impact.
            torque_limit = .55 if motor == "gripper" else 1.4
            actuator.forcelimited = True
            actuator.forcerange = [-torque_limit, torque_limit]
        offset = 0 if len(sides) == 1 else (.20 if side == "left" else -.20)
        scene.attach(arm, frame=scene.worldbody.add_frame(pos=[0, offset, TABLE_HEIGHT]), prefix=f"{side}_")
    return scene.compile()


class SimArm:
    motor_names = MOTORS

    def __init__(self, model, data, side):
        self.data = data
        self.joints = {name: model.joint(f"{side}_{name}") for name in MOTORS}
        self.actuators = {name: model.actuator(f"{side}_{name}").id for name in MOTORS}
        self.reset()

    def reset(self):
        for name, joint in self.joints.items():
            if name == "elbow_flex":
                angle = joint.range[1]
            elif name in {"shoulder_lift", "gripper"}:
                angle = joint.range[0]
            else:
                angle = np.deg2rad(HOME_DEGREES[name])
            self.data.qpos[joint.qposadr[0]] = angle
            self.data.ctrl[self.actuators[name]] = angle

    def _gripper_position(self, angle):
        closed, opened = self.joints["gripper"].range
        # LeRobot reports gripper travel on a 0–100 scale.
        return float(np.clip(100 * (angle - closed) / (opened - closed), 0, 100))

    @property
    def gripper_target(self):
        return self._gripper_position(self.data.ctrl[self.actuators["gripper"]])

    def get_observation(self):
        observation = {}
        for name, joint in self.joints.items():
            angle = self.data.qpos[joint.qposadr[0]]
            if name == "gripper":
                value = self._gripper_position(angle)
            else:
                value = np.rad2deg(angle)
            observation[f"{name}.pos"] = float(value)
        return observation

    def send_action(self, action):
        for name, joint in self.joints.items():
            key = f"{name}.pos"
            if key not in action:
                continue
            if name == "gripper":
                closed, opened = joint.range
                angle = closed + (opened - closed) * action[key] / 100
            else:
                angle = np.deg2rad(action[key])
            self.data.ctrl[self.actuators[name]] = np.clip(angle, *joint.range)


class SimCamera:
    def __init__(self, robot, name):
        self.robot = robot
        self.name = name

    def async_read(self):
        return self.robot.render(self.name)


class SimRobot:
    name = "simulated_so101"
    motor_names = MOTORS

    def __init__(self, cfg):
        self.model = build_scene(cfg.arms)
        self.data = mujoco.MjData(self.model)
        self.arms = {side: SimArm(self.model, self.data, side) for side in cfg.arms}
        for side, arm in self.arms.items():
            setattr(self, f"{side}_arm", arm)
        camera_names = ["main", *(f"{side}_wrist" for side in self.arms)]
        self.cameras = {name: SimCamera(self, name) for name in camera_names}
        self.renderer = None
        self.substeps = max(1, round(1 / (cfg.fps * self.model.opt.timestep)))
        self.model.opt.timestep = 1 / (self.substeps * cfg.fps)
        self.action_features = dict.fromkeys(self.joint_observation(), float)
        self.observation_features = {
            **self.action_features,
            **dict.fromkeys(self.cameras, (HEIGHT, WIDTH, 3)),
        }

    @property
    def is_connected(self):
        return self.renderer is not None

    def connect(self):
        self.renderer = mujoco.Renderer(self.model, height=HEIGHT, width=WIDTH)
        mujoco.mj_forward(self.model, self.data)

    def disconnect(self):
        if self.renderer is not None:
            self.renderer.close()
            self.renderer = None

    def reset(self):
        mujoco.mj_resetData(self.model, self.data)
        for arm in self.arms.values():
            arm.reset()
        mujoco.mj_forward(self.model, self.data)

    def step(self):
        mujoco.mj_step(self.model, self.data, nstep=self.substeps)
        mujoco.mj_forward(self.model, self.data)

    def render(self, name):
        self.renderer.update_scene(self.data, camera=name)
        return self.renderer.render()

    def joint_observation(self):
        observation = {}
        for side, arm in self.arms.items():
            prefix = f"{side}_" if len(self.arms) > 1 else ""
            observation.update({prefix + key: val for key, val in arm.get_observation().items()})
        return observation

    def get_observation(self):
        frames = {name: cam.async_read() for name, cam in self.cameras.items()}
        return {**self.joint_observation(), **frames}

    def send_action(self, action):
        for side, arm in self.arms.items():
            if len(self.arms) == 1:
                arm.send_action(action)
            else:
                prefix = f"{side}_"
                arm.send_action({k.removeprefix(prefix): v for k, v in action.items() if k.startswith(prefix)})
