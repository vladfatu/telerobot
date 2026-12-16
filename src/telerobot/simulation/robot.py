"""MuJoCo followers for the VR teleoperation loop."""

import mujoco
import numpy as np

from telerobot.simulation.arms import build_arm, home_positions, motor_names

HEIGHT, WIDTH = 480, 640
TABLE_HEIGHT = 0.72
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
    if any(arm.type == "rebot" for arm in sides.values()):
        # Keep the taller reBot elbows in frame.
        scene.camera("main").pos = [1.06, 0, 1.47]
        scene.camera("overview").pos = [-.52, -.09, 1.77]
        scene.camera("overview").fovy = 48
    block_offset = .16 if len(sides) == 2 else .055
    for name, y, color in (
        ("blue", -block_offset, [.05, .43, .76, 1]),
        ("coral", block_offset, [.87, .27, .18, 1]),
    ):
        block = scene.worldbody.add_body(name=f"{name}_block",
                                        pos=[.26, y, TABLE_HEIGHT + BLOCK_HALF_SIZE])
        block.add_freejoint(name=f"{name}_block")
        block.add_geom(
            name=f"{name}_block", type=mujoco.mjtGeom.mjGEOM_BOX,
            size=[BLOCK_HALF_SIZE] * 3, rgba=color, mass=.05,
            contype=2, conaffinity=3, condim=6, friction=[.9, .008, .002],
            solref=[.018, 1.4],
        )
    for side, cfg in sides.items():
        arm = build_arm(cfg)
        offset = 0 if len(sides) == 1 else (.20 if side == "left" else -.20)
        scene.attach(arm, frame=scene.worldbody.add_frame(pos=[0, offset, TABLE_HEIGHT]), prefix=f"{side}_")
    return scene.compile()


class SimArm:
    def __init__(self, model, data, side, cfg):
        self.data = data
        self.motor_names = motor_names(cfg)
        self.joints = {name: model.joint(f"{side}_{name}") for name in self.motor_names}
        self.actuators = {name: model.actuator(f"{side}_{name}").id for name in self.motor_names}
        self.home = home_positions(cfg, self.joints)
        self.reset()
        self.home_action = self.get_observation()

    def reset(self):
        for name, position in self.home.items():
            self.data.qpos[self.joints[name].qposadr[0]] = position
            self.data.ctrl[self.actuators[name]] = position

    def _gripper_position(self, position):
        closed, opened = self.joints["gripper"].range
        # LeRobot reports gripper travel on a 0–100 scale.
        return float(np.clip(100 * (position - closed) / (opened - closed), 0, 100))

    @property
    def gripper_target(self):
        return self._gripper_position(self.data.ctrl[self.actuators["gripper"]])

    def get_observation(self):
        observation = {}
        for name, joint in self.joints.items():
            position = self.data.qpos[joint.qposadr[0]]
            if name == "gripper":
                value = self._gripper_position(position)
            else:
                value = np.rad2deg(position)
            observation[f"{name}.pos"] = float(value)
        return observation

    def send_action(self, action):
        for name, joint in self.joints.items():
            key = f"{name}.pos"
            if key not in action:
                continue
            if name == "gripper":
                closed, opened = joint.range
                position = closed + (opened - closed) * action[key] / 100
            else:
                position = np.deg2rad(action[key])
            self.data.ctrl[self.actuators[name]] = np.clip(position, *joint.range)


class SimCamera:
    def __init__(self, robot, name):
        self.robot = robot
        self.name = name

    def async_read(self):
        return self.robot.render(self.name)


class SimRobot:
    def __init__(self, cfg):
        models = {f"rebot_{arm.variant}" if arm.type == "rebot" else "so101" for arm in cfg.arms.values()}
        self.name = "simulated_" + "_".join(sorted(models))
        self.model = build_scene(cfg.arms)
        self.data = mujoco.MjData(self.model)
        self.arms = {side: SimArm(self.model, self.data, side, arm) for side, arm in cfg.arms.items()}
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

    def reset_blocks(self):
        """Restore the tabletop objects without changing the arms or simulation clock."""
        for name in ("blue_block", "coral_block"):
            joint = self.data.joint(name)
            start = self.model.joint(name).qposadr[0]
            joint.qpos[:] = self.model.qpos0[start:start + 7]
            joint.qvel[:] = 0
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
