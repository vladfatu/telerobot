# TeLeRobot

Use a Meta Quest headset to teleoperate physical SO-ARM101 arms or their MuJoCo simulation.

https://github.com/user-attachments/assets/666a8bd1-4923-46d0-863d-0c314d126301

## Prerequisites

- ### A Meta Quest headset 
I only tested with Quest 3, but it should work with Quest 2 as well. If you have a different model and want to help support it, please open an issue or submit a PR!
- ### Python 3.11+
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

Telerobot requires a `config.yaml` file at the project root. Ready-made templates are provided in `examples/config/` — pick the one that matches your setup:

| Setup | Template |
|---|---|
| Single arm | `examples/config/single-arm.yaml` |
| Dual arms (left + right) | `examples/config/dual-arms.yaml` |
| MuJoCo simulation | `examples/config/simulation.yaml` |

Copy the appropriate template and adjust it to your setup:

```bash
# Single arm
cp examples/config/single-arm.yaml config.yaml

# Dual arms
cp examples/config/dual-arms.yaml config.yaml
```

### Run in simulation

Install the simulation extra, generate the SSL certificates above, and launch the example directly:

```bash
poetry install -E sim
poetry run telerobot run -c examples/config/simulation.yaml
```

To make simulation the default, copy the example to `config.yaml` and run `poetry run telerobot`. The top-level `sim: true` selects MuJoCo. Omit the flag or set `sim: false` for hardware. The example loads both bundled SO101 arms. Keep just `arms.left` or `arms.right` to use a single controller. Simulation creates its cameras automatically and skips serial ports and hardware calibration.

Open the headset page, enter AR mode and press **Connect**. Hold the matching controller’s grip to move an arm and use its joystick to operate the gripper. The **MuJoCo** panel shows the whole workspace. The Cameras panel shows the fixed `main` view and a moving wrist view for each arm. Dataset recording includes those camera views when configured.

The host needs an OpenGL rendering context. On a headless Linux machine with EGL support, launch with `MUJOCO_GL=egl poetry run telerobot run -c examples/config/simulation.yaml`.

### Hardware port and camera settings
At minimum, update the `port` field(s) under `arms` to match your robot's serial port, and the `index` field(s) under `cameras` to match your connected cameras.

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
The first time you run telerobot with physical hardware, the arms will be in calibration mode. Follow the instructions in the terminal and move the arm to the middle of it's range and press enter. Then move each joint to the max and min positions and press enter. Do this for each arm.

For a more detailed explanation of the calibration process, see [this video from LeRobot](https://huggingface.co/docs/lerobot/so101#calibration-video).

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

