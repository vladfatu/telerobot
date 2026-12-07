"""MuJoCo SO101 follower for the existing VR teleoperation loop."""

import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from telerobot import PACKAGE_DIR

MODEL_DIR = PACKAGE_DIR / "simulation" / "SO101"
MOTORS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
HEIGHT, WIDTH = 480, 640


def build_scene(sides):
    scene = mujoco.MjSpec.from_string("""
        <mujoco>
          <option integrator="implicitfast"/>
          <asset>
            <texture name="grid" type="2d" builtin="checker" rgb1=".22 .27 .30"
                     rgb2=".29 .34 .37" width="64" height="64"/>
            <material name="floor" texture="grid" texrepeat="12 12" texuniform="true"/>
          </asset>
          <worldbody>
            <light pos="0 -1 2" dir="0 .4 -1"/>
            <geom type="plane" size="2 2 .02" material="floor"/>
            <camera name="main" pos=".72 0 .58" xyaxes="0 1 0 -.5 0 .86" fovy="51"/>
            <camera name="overview" pos="-.58 -.60 .49" xyaxes=".72 -.70 0 .27 .28 .92" fovy="50"/>
          </worldbody>
        </mujoco>
    """)
    urdf = ET.parse(MODEL_DIR / "so101_new_calib.urdf").getroot()
    # The URDF duplicates each visual mesh as a collision mesh. Use the colored
    # visuals for this free-space teleoperation scene.
    for link in urdf.findall("link"):
        for collision in link.findall("collision"):
            link.remove(collision)
    ET.SubElement(ET.SubElement(urdf, "mujoco"), "compiler",
                  discardvisual="false", meshdir=str(MODEL_DIR / "assets"))
    for side in sides:
        arm = mujoco.MjSpec.from_string(ET.tostring(urdf, encoding="unicode"))
        arm.body("gripper_link").add_camera(
            name="wrist", pos=[.064, 0, .018], xyaxes=[0, -1, 0, .91, 0, -.41], fovy=78,
        )
        for body in arm.bodies:
            body.gravcomp = 1
        for motor in MOTORS:
            actuator = arm.add_actuator(name=motor, target=motor,
                                        trntype=mujoco.mjtTrn.mjTRN_JOINT)
            actuator.set_to_position(kp=12, kv=.45)
        offset = 0 if len(sides) == 1 else (.20 if side == "left" else -.20)
        scene.attach(arm, frame=scene.worldbody.add_frame(pos=[0, offset, 0]), prefix=f"{side}_")
    return scene.compile()


class SimArm:
    motor_names = MOTORS

    def __init__(self, model, data, side):
        self.data = data
        self.joints = {name: model.joint(f"{side}_{name}") for name in MOTORS}
        self.actuators = {name: model.actuator(f"{side}_{name}").id for name in MOTORS}

    def get_observation(self):
        return {f"{name}.pos": float(np.rad2deg(self.data.qpos[joint.qposadr[0]]))
                for name, joint in self.joints.items()}

    def send_action(self, action):
        for name, joint in self.joints.items():
            key = f"{name}.pos"
            if key in action:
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
