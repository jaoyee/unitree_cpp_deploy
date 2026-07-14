# Go2 RWM proprioceptive policy deployment

The 0.5-gap experiment, simulation/real-robot log comparison, deployment
failures, and healthy no-gap baseline plan are recorded in
[`go2_rwm_0p5_sim2real_postmortem_20260711.md`](go2_rwm_0p5_sim2real_postmortem_20260711.md).

This integration deploys the 45-dimensional proprioceptive FlashSAC actors
trained with an RR calf strength scale of 0.5. The actor input is:

```text
base_ang_vel[3], projected_gravity[3], command[3],
joint_pos_rel[12], joint_vel_rel[12], last_action[12]
```

`base_lin_vel` and gait phase are not policy inputs. The actor output contains
12 normalized joint-position actions.

## Policy slots

The Go2 controller config maps four policies to the directional buttons:

| Input from FixStand | Policy directory | Experiment |
| --- | --- | --- |
| Start + Up | `logs/go2/rwm_nodr_baseline` | no-DR regression baseline |
| Start + Down | `logs/go2/rwm_half_dr_base_clean` | half-range DR, clean final policy |
| Start + Left | `logs/go2/rwm_half_dr_action_noise_clean` | half-range DR dataset with action noise, clean final policy |
| Start + Right | `logs/go2/rwm_exp1_olddr` | old-DR dataset experiment |

Each directory must contain `exported/policy.onnx` and
`params/deploy.yaml`. The ONNX signature is fixed to `[1, 45] -> [1, 12]`.
Deployment packages use ONNX IR version 9 with opset 18 for compatibility
with the robot-side ONNX Runtime; do not deploy an IR version 10 export.

## RR calf 0.5 configuration

The policy joint order is `FL, FR, RL, RR`; Unitree SDK order is
`FR, FL, RR, RL`. The deploy configuration uses the mapping
`[3,4,5,0,1,2,9,10,11,6,7,8]`. RR calf PD gains are reduced from
`kp=40, kd=2` to `kp=20, kd=1`. The matching MuJoCo scene also reduces the
RR calf actuator torque range by 0.5.

## Run

Start `unitree_mujoco` first, using its generated
`scene_rr_calf_0p5.xml`, then start the controller:

```bash
cd /root/unitree_cpp_deploy
INTERFACE=lo bash scripts/run_go2_rwm_controller.sh
```

For a real Go2, set `INTERFACE` to the robot-facing network interface. Begin
in Passive, move to FixStand with `LT + A`, and only then select a policy with
`Start + direction`. Use `LT + B` to return to Passive.

## Data collection

Each policy writes CSV files under its own `logs/` directory. Besides the
original robot telemetry, each row includes:

- `policy_name`, `policy_state_id`, `episode_step`
- `policy_obs_0` through `policy_obs_44`
- `raw_policy_action_0` through `raw_policy_action_11`
- `q_des`, measured `q`, `dq`, `tau`, motor temperature and IMU data
- foot force/contact, joystick command and `unsafe_orientation`

This is suitable for policy-comparison and real-robot trajectory collection.
Do not start directly on hardware without first checking the ONNX signature,
joint order, zero-command standing behavior and emergency transition to
Passive in MuJoCo.
