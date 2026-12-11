# Go2 velocity tracking (MuJoCo)

Velocity-command tracking environment for the Unitree Go2 quadruped, with a simplified URDF.

```
urdf/go2.urdf          simplified Go2 model (generated)
tools/gen_urdf.py      regenerates the URDF
go2_vel/env.py         Gymnasium env (MuJoCo, PD position control)
scripts/check_env.py   sanity checks
scripts/train.py       PPO training (stable-baselines3)
scripts/evaluate.py    command-schedule tracking evaluation (+ optional video)
```

## Setup
```
pip install mujoco gymnasium numpy
pip install stable-baselines3 torch imageio   # training / video only
python scripts/check_env.py
python scripts/train.py --timesteps 20_000_000 --envs 16 --out runs/go2_ppo
python scripts/evaluate.py --model runs/go2_ppo
```
Headless video: `MUJOCO_GL=egl python scripts/evaluate.py --model runs/go2_ppo --video out.mp4`

## Keyboard control (deploy a trained policy)
```
mjpython scripts/teleop.py --model runs/go2_ppo      # macOS (Linux/Windows: python ...)
```
The MuJoCo viewer opens with the robot standing. Keep the **terminal** focused: press **P** to deploy the policy, then hold
**W** to walk forward (release to stop). S back, A/D strafe, Q/E turn, Space stop, O stop policy, R reset, X quit.
Options: `--speed 0.6 --side 0.3 --turn 0.6`, `--pynput` for exact key press/release (see the top of `scripts/teleop.py`).

## URDF
`urdf/go2.urdf` is the model the simulation loads (regenerate with `python tools/gen_urdf.py`). It is simplified, not Unitree's
official model. Colors and the head in the viewer are visual only and do not change the physics.

## Task
- **Command**: body-frame `[vx, vy, wz]`, resampled every 5 s (5 % of samples are "stand still"). Training uses a curriculum that widens the ranges over the first 40 % of steps.
  Ranges: vx [-1, 1.5] m/s, vy [-0.6, 0.6] m/s, wz [-1.2, 1.2] rad/s.
- **Observation (47)**: base angular velocity, projected gravity, command, joint pos offset, joint vel, last action, gait clock (sin/cos, 2.5 Hz).
- **Action (12)**: joint-position offsets, `q_des = q_default + 0.35 * a`, PD with kp=60, kd=1.2 at 200 Hz sim / 50 Hz control (kp=20 was too soft: the body sagged and stood tilted).
- **Reward**: `exp(-|v_cmd - v|^2/0.1)` for linear (xy) and angular (yaw) velocity, plus penalties
  on vertical velocity, roll/pitch rates, tilt, torque, action rate, a stand-still pose term, a feet-air-time bonus, and a
  trot contact-schedule reward (diagonal feet alternate when moving; all four feet down at zero command). The gait clock and
  this reward stop the policy from settling into "stand still and ignore the command".
  Per-term values are in `info["rew/..."]`; `info["lin_vel_error"]`/`["ang_vel_error"]` give the tracking error.
- **Termination**: base touches the ground, tilt > 60 degrees, or base height < 0.12 m.

## Notes / limitations
- The URDF is **not** the official Unitree model: primitive shapes, approximate inertias. Dimensions, joint limits,
  torque/velocity limits and link masses follow published Go2 figures. For high fidelity, use Unitree's `go2_description`
  (the env loads any URDF with the same joint names via `Go2VelocityEnv(urdf_path=...)`).
- MuJoCo fuses the fixed foot joints into the calf bodies, so feet are identified by their sphere geoms.
- Gains matter: kp 50-70 with kd 1-1.5 stands level at 0.31 m; much lower sags and tilts, much higher goes unstable (explicit PD at 200 Hz).
- `runs/sandbox_3M/` is a rough 3M-step policy trained in a 2-core sandbox, only for testing `teleop.py`. It walks forward but
  tracks sideways/turning commands poorly. A full 20M-step run is needed for good tracking.
