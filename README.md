# TeLeRobot

Use a Meta Quest headset to teleoperate SO-ARM101 and Seeed Studio reBot B601 (RS or DM) arms on hardware or in MuJoCo.

https://github.com/user-attachments/assets/666a8bd1-4923-46d0-863d-0c314d126301

## Prerequisites

- ### A Meta Quest headset 
I only tested with Quest 3, but it should work with Quest 2 as well. If you have a different model and want to help support it, please open an issue or submit a PR!
- ### Python 3.12+
- ### [Poetry](https://python-poetry.org/) for dependency management:
```bash
curl -sSL https://install.python-poetry.org | python3 -
``` 
> and add Poetry's bin directory in to your PATH environment variable (as suggested by the installer) 

## Install

Move to the project directory and install dependencies:
```bash
poetry install
```

## Generate SSL certificates (required for HTTPS/WebRTC):

```bash
mkdir -p ssl_cert && openssl req -x509 -newkey rsa:4096 -keyout ssl_cert/server.key -out ssl_cert/server.crt -days 365 -nodes -subj '/CN=localhost'
```

## Configuration

Telerobot reads `config.yaml` by default. You can also pass a YAML file with `telerobot run -c`. Pick a template from `examples/config/` for your setup.

| Setup | Template |
|---|---|
| Single SO arm | `examples/config/single-arm.yaml` |
| Dual SO arms (left + right) | `examples/config/dual-arms.yaml` |
| [Physical reBot B601](#physical-rebot-b601) | `examples/config/rebot-real.yaml` |
| SO101 simulation | `examples/config/simulation.yaml` |
| reBot B601 simulation | `examples/config/rebot.yaml` |

For a hardware setup, copy the matching template to `config.yaml`.

```bash
# Single arm
cp examples/config/single-arm.yaml config.yaml

# Dual arms
cp examples/config/dual-arms.yaml config.yaml
```

### Physical reBot B601

The [real-arm example](examples/config/rebot-real.yaml) starts with a single right-hand RS and no cameras. It uses LeRobot 0.7.1's built-in B601 followers. The project already includes the `rebot` extra. Follow the [first-run calibration steps](#rebot-b601-first-run) before starting VR.

- For RS, set `variant: rs` and use a native CAN channel such as `port: can0`.
- For DM, set `variant: dm` and use the Damiao serial bridge, typically `port: /dev/ttyACM0`. For native CAN, also set `can_adapter: socketcan` and use a CAN channel.
- For two arms, enable the second block and use separate ports or channels. Both sides can be RS, both DM, or one of each. Pairing an SO arm with a reBot is available in simulation only.
- The example uses the default manual limits of 20 cm/s and 100°/s per joint. It sets reset speed separately to 10°/s. The gripper command changes by up to 1% of its range per tick at full stick. The `gripper` model selection affects simulation only. LeRobot chooses the physical gripper control mode from the motor family.
- Record hardware episodes separately from simulation. Hardware datasets use LeRobot's named joints and public angles, including `gripper.pos` from 0° closed to −270° open. Dual arms add `left_` and `right_` prefixes.

#### Gravity compensation for VR

The physical example enables `gravity_compensation: true` under the arm. Existing configurations default to `false`. Use this only with a calibrated B601 mounted upright on a level surface. Secure the base, clear the workspace, support the arm and start with an empty gripper. The setting takes effect as soon as the server starts holding the arm, even before a headset connects.

MuJoCo already compensates for gravity. On hardware, TeLeRobot uses LeRobot's gravity model and the measured joint angles to add a holding torque to the six MIT motor commands. This includes idle holds and reset. The model assumes the stock arm and gripper mass. Extra payloads, different tooling or incorrect calibration can cause drift. Test a small lift first and stop if motion is unexpected. See [Seeed's guide to MIT control and gravity compensation](https://wiki.seeedstudio.com/rebot_arm_b601_rs_pinocchio_meshcat/).

### Run in simulation

The [simulation example](examples/config/simulation.yaml) sets `sim: true` and loads two SO101 arms and two movable blocks. Remove one arm entry for single-arm mode.

```bash
poetry install -E sim
poetry run telerobot run -c examples/config/simulation.yaml
```

The [reBot example](examples/config/rebot.yaml) puts a B601-RS with the standard gripper on the right controller and a B601-DM with the soft gripper on the left. To try just the RS, remove the `left` entry.

```bash
poetry run telerobot run -c examples/config/rebot.yaml
```

With `sim: true`, choose each arm independently. You can also pair a reBot with an SO101.

- Set `type: rebot` and specify `variant: rs` or `variant: dm`. Each uses its own geometry, masses, joint directions and limits.
- Set `gripper: standard` (default) or `gripper: soft` on either variant. The [soft gripper model](src/telerobot/simulation/ReBot/README.md) uses compliant contacts and rigid fingers.
- Each reBot reports `joint1.pos` through `joint6.pos` in degrees and `gripper.pos` from 0 (closed) to 100 (open). Use a separate dataset for each arm setup.

Generate the TLS certificates above before launching. On headless Linux with EGL, prefix the launch command with `MUJOCO_GL=egl`.

[Connect your headset](#connecting-the-headset), enter AR and press **Connect**. Hold the controller grip to move an arm. Use the joystick to open or close its gripper.

- **MuJoCo** shows the tabletop from behind and above. **Cameras** shows the fixed and wrist feeds.
- **Reset** restores the blocks immediately and moves each arm gradually back to its starting pose.
- Add a [`dataset` section](#dataset-recording-settings-optional) to record camera feeds, joint observations, and actions. New recordings use software H.264.

### Limit VR motion speed

Real and simulated arms using degrees default to **20 cm/s at the tool** and **100°/s per joint**. Override either value under each arm in `config.yaml`. An omitted setting keeps its default.

```yaml
arms:
  right:
    type: rebot
    variant: rs
    max_ee_speed_m_s: 0.20
    max_joint_speed_deg_s: 100
```

- `max_ee_speed_m_s` limits the straight-line distance from the measured tool position to the next commanded position. At 30 Hz, 0.20 m/s allows up to 6.67 mm per tick, including diagonal moves.
- `max_joint_speed_deg_s` limits each arm joint, including wrist rotation. At 30 Hz, 100°/s allows up to 3.33° per tick. The gripper opening has its own `gripper_speed_factor`.
- `end_effector_step_sizes` scales controller travel. Keep it unchanged to reach the same target more slowly. Without speed limits, `max_ee_step_m` rejects large target jumps. With limits enabled it sets an additional distance cap per tick.

Manual movement and reset both calculate each step from the measured joint positions. If any joint would exceed its speed limit, the controller scales all joint movements by the same factor. A stalled joint cannot accumulate a larger command over successive ticks. Reset has its own speed setting.

On a physical reBot, a very small step may provide too little corrective torque if the gravity model differs from the actual load. The arm can sag even during an upward command. Test with an empty gripper and stop if movement is unexpected.

With limits enabled, hold the grip to keep approaching the target. Releasing it cancels the remaining motion. The server stops replaying controller packets after 250 ms without fresh input.

These are VR position command limits. Actual motion depends on tracking, servo behavior and loop timing. They do not enforce physical motor speeds or apply to policy evaluation. Both settings require `use_degrees: true` (the default). Legacy SO arms using normalized units skip these defaults.

### Reset speed

**Reset** and **Save Episode** return each arm to its starting pose in small steps, even when manual VR motion has no speed limits. The cameras keep streaming throughout the move.

The default reset cap is **150°/s per joint**, or up to 5° per step at 30 Hz. To slow only the return, set `reset_joint_speed_deg_s` under the desired arm. This example limits the right arm to 60°/s.

```yaml
arms:
  right:
    type: rebot
    variant: rs
    reset_joint_speed_deg_s: 60
```

`max_joint_speed_deg_s` applies only to manual VR movement. Reset uses its own joint speed and still respects `max_ee_speed_m_s` and `max_ee_step_m`.

Both arms ignore grip and joystick input until the last arm reaches home. A physical reBot can also finish reset when all six joints stay within 2° of their starting angles for 0.25 seconds. This allows for small offsets under load. A joint outside that range restarts the settling timer.

The grippers hold their openings during the return. The joysticks work again immediately afterward. If you held a grip through reset, release it and squeeze again to move that arm from home.

Legacy SO configurations with `use_degrees: false` use a fixed reset cap of 10 normalized units per second and cannot set a degree-based speed.

### Hardware port and camera settings
At minimum, update the `port` field(s) under `arms` to match your robot's serial port or CAN channel, and the `index` field(s) under `cameras` to match your connected cameras.

#### Dataset recording settings (optional)
To record episodes to a LeRobot dataset, uncomment the `dataset` section and update the fields as follows:
- `dataset.repo_id` — the Hugging Face Hub repo where the dataset will be stored (e.g. `your-username/vr-episodes`)
- `dataset.single_task` — a string describing the task being performed in the recorded episodes (e.g. "Pick and place the cube")
- `dataset.push_to_hub` — set to true to automatically push the dataset to Hugging Face Hub on save. Run the following command to log in to your Hugging Face account before starting telerobot if you want to use this feature:
``` bash
poetry run hf auth login --token  <YOUR_HF_TOKEN> --add-to-git-credential
```

#### Other notable settings (optional):
- `regularization` — adjust to increase/decrease the smoothness of the robot's motion (higher = smoother but less responsive) A regularization of 3.0e-3 or 4.0e-3 should allow you to move the controller fast all the way to the edge of it's reach without the arm shaking, but it also means that the arm will be less responsive to small controller movements.
- `end_effector_step_sizes` — adjust to increase/decrease the robot's reach compared to the VR controller's movement (with values of { x: 0.8, y: 0.8, z: 0.8 }, the robot's end effector will move 80cm when you move the controller by 1m)

## Usage

```bash
poetry run telerobot
```

To use a custom config file:

```bash
poetry run telerobot run -c path/to/config.yaml
```

https://github.com/user-attachments/assets/1990d541-111a-41ab-a6a5-b5ea5f172b12


## Calibration

### reBot B601 first run

Secure the base, clear the workspace and support the arm whenever torque is off, including during calibration and shutdown. Check wiring and motor setup using Seeed's [RS guide](https://wiki.seeedstudio.com/rebot_b601_rs_getting_started/) or [DM guide](https://wiki.seeedstudio.com/rebot_arm_b601_dm_lerobot/). The commands here use the [built-in LeRobot follower](https://huggingface.co/docs/lerobot/main/rebot_b601#calibration). VR replaces the leader arm.

**1. Prepare the interface.** For RS on Linux, confirm the adapter name and bring it up at 1 Mbps. Replace `can0` throughout if your adapter uses a different name. Repeat this setup whenever the interface loses its configuration.

```bash
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
ip -details link show can0
```

For DM with the serial bridge, skip the CAN commands and identify the port with `poetry run lerobot-find-port`.

**2. Calibrate each follower once.** The calibration ID is the YAML `robot.id` plus `_right` or `_left`. Keep that ID stable for the same physical arm. Choose a new ID if you replace it. The example's right RS uses this command.

```bash
poetry run lerobot-calibrate --robot.type=rebot_b601_follower \
  --robot.motor_family=rs --robot.port=can0 --robot.id=rebot_b601_right
```

For the optional left DM in the example, use the following command.

```bash
poetry run lerobot-calibrate --robot.type=rebot_b601_follower \
  --robot.motor_family=dm --robot.port=/dev/ttyACM0 --robot.id=rebot_b601_left
```

At the zero prompt, support the arm and match the [folded follower zero pose](https://files.seeedstudio.com/wiki/robotics/projects/lerobot/b601dm_zeroposition.jpg) with the empty gripper fully closed. LeRobot uses this pose for both variants. **Press Enter only when all joints are correctly positioned and still.** This sets zero on all seven motors. There is no joint range sweep. If a calibration exists, Enter reuses it and `c` starts recalibration.

**3. Start VR.** Keep the arm supported at the intended starting pose and release the controller grip and stick before connecting.

```bash
poetry run telerobot run -c examples/config/rebot-real.yaml
```

LeRobot prompts for calibration on connection if the matching file is missing. TeLeRobot uses the pose measured at startup as the reset target. If a reading exceeds LeRobot's limits by more than 0.2°, startup stops. Check the physical pose, variant and calibration. Verify joint directions with small movements first. The [command limits](#limit-vr-motion-speed) cannot guarantee physical speed or prevent gravity-induced movement. Support the arm before stopping with Ctrl+C, which releases torque.

### SO-ARM101

On the first connection, follow the terminal prompts to center the arm and then move each joint through its range. Repeat for each SO arm. See the [LeRobot SO101 calibration video](https://huggingface.co/docs/lerobot/so101#calibration-video).

## Network Setup

**The laptop and the VR headset must be on the same Wi-Fi network.**

Find your laptop's local IP address:

```bash
# macOS
ipconfig getifaddr en0
```

### Allow Telerobot through UFW

If the host uses UFW (enabled by default on Omarchy), allow TCP ports `8765` for the WebXR page and `8080` for the WebSocket connection. Replace `192.168.10.25` with the host's local IP address.

```bash
sudo ufw allow proto tcp from any to 192.168.10.25 port 8080,8765 comment 'Telerobot'
sudo ufw status numbered
```

Look for the `Telerobot` comment on the `ALLOW IN` rule for both ports. The rule allows connections from any source that can reach the host IP.

## Connecting the Headset

Open the Meta Quest browser and navigate to:

```
https://<YOUR_IP>:8765
```

Replace `<YOUR_IP>` with your laptop's local IP (e.g. `192.168.1.42`).

> Since the server uses self-signed SSL certificates, the browser will show a security warning on first connection — accept it to proceed.

https://github.com/user-attachments/assets/0f598147-994a-441a-a1ba-5cb857851442


## Connecting the Arms

Press the AR button to enter WEBXR mode, then press the Connect button. 
Next you can move the arms by holding the controller's grip button and moving the controller in the desired direction. The arm will follow the controller's movement with the end effector (the gripper) matching the controller's position and rotation. Move the joystick to open and close the gripper.

https://github.com/user-attachments/assets/bc44cb32-9636-479b-9f5f-b350102e4e7e

Try to move the arms around and get a feel for how they respond to the controller's movement. You can adjust the `regularization` and `end_effector_step_sizes` settings in the config file to find a balance between responsiveness and stability that works for you.

## Dataset Recording

To record an episode, press the Record button. Perform the desired task with the robot, then press the Save Episode button to save the episode to a LeRobot dataset and repeat for the next episode. After you record all the episodes you need, you can press the Save Dataset button to save the dataset and optionally push it to Hugging Face Hub if you enabled that feature in the config.


https://github.com/user-attachments/assets/0fe03e12-4e4c-484b-948e-5e66431d1ead


## Disabling Passthrough

To record good episodes it can be helpful to see only what the robot sees without the passthrough video from the headset. To do this, you can disable the Passthrough toggle in the web interface to hide the passthrough feed and only see the robot's camera feeds. It will be harder to controll the robot this way, but you should get better results during training.


https://github.com/user-attachments/assets/31be1a9b-55e2-443f-bd87-ab5510739faa


## Deleting Episodes
To delete an episode, run the following command with the list of episodes you want to delete (you need to be logged in for `--push-to-hub` to work):

```bash
poetry run telerobot delete-episodes --repo-id <YOUR_HF_USERNAME>/vr_test_single_arm --episodes "[0, 2, 5]" --push-to-hub
```

## Evaluating a Trained Policy
To run a trained policy on the real robot, use the `eval` command. The policy can be a local directory or a Hugging Face Hub repo ID:

```bash
# From a local training output directory
poetry run telerobot eval --policy outputs/train/act_your_dataset

# From the Hugging Face Hub
poetry run telerobot eval --policy <YOUR_HF_USERNAME>/my-act-policy
```

Run multiple episodes in sequence with `--n-episodes`. Each episode needs a fixed length set with `--episode-time-s`. Between episodes you are asked to reset the scene and press Enter:

```bash
poetry run telerobot eval --policy <YOUR_HF_USERNAME>/my-act-policy --n-episodes 5 --episode-time-s 30
```

For language-conditioned policies (e.g. pi0, SmolVLA), pass a task description with `--task`:

```bash
poetry run telerobot eval --policy <YOUR_HF_USERNAME>/my-policy --task "pick up the cube and place it in the bin"
```

Use a custom robot config with `-c` and override the inference device with `--device`:

```bash
poetry run telerobot eval --policy <YOUR_HF_USERNAME>/my-act-policy -c path/to/config.yaml --device cpu
```

### Real-Time Chunking (RTC)

For flow-matching policies (SmolVLA, Pi0, Pi0.5) add `--rtc` to enable Real-Time Chunking. RTC runs the next chunk inference in the background while the robot executes the current one, blending the chunks smoothly to eliminate pauses and jerky transitions.

```bash
poetry run telerobot eval --policy <YOUR_HF_USERNAME>/my-smolvla-policy --rtc
```

Tune RTC behaviour with optional flags:

| Flag | Default | Description |
|------|---------|-------------|
| `--rtc-execution-horizon` | `10` | Steps of the previous chunk to blend with (higher = smoother, less reactive) |
| `--rtc-guidance-weight` | `10.0` | Consistency strength — lower values allow more reactivity |
| `--rtc-schedule` | `exp` | Blend schedule: `linear`, `exp`, `ones`, `zeros` |

```bash
poetry run telerobot eval --policy <YOUR_HF_USERNAME>/my-smolvla-policy \
  --rtc \
  --rtc-execution-horizon 8 \
  --rtc-guidance-weight 5.0 \
  --rtc-schedule exp
```

Press `Ctrl-C` at any time to stop the evaluation.

