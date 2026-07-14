# Go2 RWM 0.5 Gap 实验与 Sim-to-Real 部署复盘

> 记录日期：2026-07-12
> 实验日期：2026-07-08 至 2026-07-11
> 当前状态：0.5 Gap 路线冻结为历史实验；下一步先建立无 Gap 的健康 Go2 基础版
> 最终实际测试策略：`rwm_half_dr_base_clean`
> 说明：本文区分“已由日志或代码确认的事实”“基于证据的推断”和“尚待验证的假设”。

## 1. 本文目的

这次实验原本希望验证：在 Go2 的 `RR_calf_joint` 只有 0.5 强度时，能否通过“真实 MJLab 采集数据 -> 训练 RWM -> 在冻结 RWM 中训练最终 Policy”的路线，得到既能在仿真中工作、又具备真机部署能力的最终策略。

本轮最终选择的 `rwm_half_dr_base_clean` 在 MJLab 批量评估和 C++ MuJoCo 手柄测试中是当前 0.5 DR 候选中表现最好的一路，但上真机后出现以下问题：

- 从 `FixStand` 切换到策略状态时，目标关节角与控制刚度明显变化；
- 四条腿表现得偏软，动作跟踪不够有力；
- 多次测试均在较短时间内出现明显侧倾并倒地；
- 仿真和真机表现存在显著差距。

因此，当前实验不能直接回答“加入何种 DR 最适合 0.5 Gap”。更基础的问题是：**在没有 0.5 Gap 的健康 Go2 上，这套 expert -> dataset -> RWM -> final policy pipeline 本身是否能训练出可稳定部署的 Policy。**

下一轮应先建立无 Gap 基础版，再逐步加入 0.75、0.5 等 Gap。这样才能区分：

1. pipeline 或最终 Policy 本身没有训练好；
2. DR 设计或强度不合适；
3. 0.5 Gap 过难或训练/部署语义不一致；
4. C++ 部署链路存在映射、时序或控制参数问题。

---

## 2. 当前 pipeline 的准确流程

当前使用的路线为：

```text
在真实 MJLab Go2 环境训练 expert policy
  -> 用 expert、noisy expert、medium、failure-border、random 的混合行为采集 dataset
  -> 用 dataset 离线训练 proprioceptive RWM
  -> 冻结 RWM
  -> 最终 FlashSAC policy 与冻结 RWM 交互训练
  -> 在真实 MJLab 环境评估最终 policy
  -> 导出 45 -> 12 ONNX
  -> 在 unitree_cpp_deploy 的 MuJoCo 和真机闭环中测试
```

这里有两个容易混淆的“仿真环境”：

- **真实 MJLab 环境**：MuJoCo 物理引擎直接推进机器人，用于 expert 训练、dataset 采集和最终 Policy 评估；
- **冻结 RWM 环境**：神经网络预测下一状态，最终 Policy 的主要训练发生在这里，不是真实物理仿真。

最终部署的是 actor Policy，不部署 RWM。RWM 的作用是为最终 Policy 提供训练时的 imagined interaction。

### 2.1 本轮 expert

本轮没有重新训练 friend-flat DR expert，而是复用了当前效果最好的 0.5 expert：

```text
/root/unitree_rl_mjlab_zkq/logs/repro/20260708_172301/
  go2_rr_calf_strength_0p5_flashsac_expert_proprioceptive/
  0708-172347/step97656
```

expert 的关键配置：

| 项目 | 设置 |
| --- | --- |
| Actor observation | 45 维 proprioception |
| Critic observation | 48 维，额外包含 `base_lin_vel` |
| 训练环境数 | 1024 |
| 总环境步数 | 100,000,000 |
| Batch size | 2048 |
| 默认 DR | 开启 domain randomization、push、actor observation noise |
| Gap | `RR_calf_joint=0.5` |
| Gap curriculum | 0%~10%: 1.0；10%~25%: 0.75；25%~100%: 0.5 |

这符合本轮后期确定的原则：论文关注点放在 dataset、RWM 和最终 Policy 部分，expert 只需要使用当前效果最好的版本。

---

## 3. “0.5 Gap”的代码语义

本轮所谓 `RR_calf_joint=0.5` 不是屏蔽 observation，也不是把 action 固定为 0，更不是完全禁用一个自由度。代码实际执行的是：

```text
RR calf stiffness    *= 0.5
RR calf damping      *= 0.5
RR calf effort_limit *= 0.5
```

健康 Go2 calf 的 MJLab 参数为：

```text
stiffness = 40
damping = 2
effort_limit = 45
```

0.5 后为：

```text
stiffness = 20
damping = 1
effort_limit = 22.5
```

### 3.1 训练与真机部署并不完全等价

当前 C++ 部署 YAML 对 RR calf 使用：

```text
kp = 20
kd = 1
```

但没有显式实现与训练一致的 `effort_limit=22.5`。因此：

- MJLab 训练中的 0.5 同时限制刚度、阻尼和最大 effort；
- 真机部署只通过低层位置控制增益近似削弱 RR calf；
- 两者不应被视为严格相同的 actuator failure。

如果后续继续研究 Gap，必须先明确硬件侧 Gap 的操作定义，并验证它与 MJLab 中的 `joint_strength_scales` 一致。

---

## 4. 本轮正式 2x2 实验设计

正式实验复用了同一个 0.5 expert，并构造两套 dataset/RWM 上游，再分别训练 clean-interface 与 randomized-interface 最终 Policy：

| Dataset 分支 | 冻结 RWM 交互分支 | 最终 Policy 名称 |
| --- | --- | --- |
| half friend-flat physical DR | clean | `base_final_clean` |
| half friend-flat physical DR | randomized interface | `base_final_interface` |
| half friend-flat physical DR + env action noise 0.03 | clean | `action_noise_final_clean` |
| half friend-flat physical DR + env action noise 0.03 | randomized interface | `action_noise_final_interface` |

正式运行目录：

```text
/root/unitree_rl_mjlab_model_based_broken/logs/experiments/
  go2_0p5_friend_flat_dr/formal_2x2_core_half_20260711

# 最终选用的 base RWM
/root/unitree_rl_mjlab_model_based_broken/logs/experiments/
  go2_0p5_friend_flat_dr/formal_2x2_core_half_20260711/
  collect_base/world_model/2026-07-11_03-47-45/model_5000.pt

# 最终选用的 base_final_clean Policy checkpoint
/root/unitree_rl_mjlab_model_based_broken/logs/experiments/
  go2_0p5_friend_flat_dr/formal_2x2_core_half_20260711/
  policies/base_final_clean/2026-07-11_05-11-35/step48828
```

四路正式 Policy 均为 unmasked 版本，配置中的 `policy_action_mask_indices`、`world_model_action_mask_indices` 和 `policy_observation_mask_indices` 都为空。早期 full-joint-masked 路线在可视化中更容易倒地，因此没有继续作为本轮 DR 2x2 主线；本轮结果不能用于评价新的 mask 设计。

最终 Policy 均训练 50,000,000 imagination env steps，使用 1024 个 imagination env，world-model uncertainty penalty 为 `-2.0`。

### 4.1 采集阶段实际启用的 half friend-flat physical DR

正式 launcher 指定：

```text
randomization_components = friction,mass_com,motor,push
randomization_scale = 0.5
```

实际范围如下：

| DR 项 | half-range 设置 |
| --- | --- |
| 足端摩擦 | `[0.5, 1.5]` |
| base 附加质量 | `[-0.5, 0.5] kg` |
| 非 base link 质量缩放 | `[0.95, 1.05]` |
| base COM offset | 每轴 `[-0.015, 0.015] m` |
| PD stiffness/damping scale | `[0.95, 1.05]` |
| motor zero offset | `[-0.0175, 0.0175] rad` |
| motor strength scale | `[0.9, 1.1]` |
| push interval | `4 s` |
| push linear velocity | XY 每轴 `[-0.2, 0.2]` |
| push angular velocity | `[-0.3, 0.3]` |
| actuator delay | `0..2` physics steps，即约 `0..10 ms` |
| restitution | 未映射，未用未经验证的 `solref` 近似 |

dataset metadata 中通用开关保留了 `use_observation_noise=true`，但正式运行的 `randomization_components` 和 manifest 的 `active_components` 均不包含 `observation`。因此，分析时应以 active manifest 为准，不能仅看通用布尔开关。

### 4.2 采集 action-noise 分支

两套 dataset 的唯一区别是 env.step 前的 action interface：

| 设置 | Base dataset | Action-noise dataset |
| --- | ---: | ---: |
| `env_action_noise_std` | 0.00 | 0.03 |
| action bias | 0 | 0 |
| action scale | `[1,1]` | `[1,1]` |
| action delay | 0 | 0 |
| dataset 中保存的 action | post-interface action | post-interface action |

### 4.3 最终 frozen-RWM interface DR

randomized-interface 分支使用：

```text
action Gaussian noise std = 0.02
persistent action bias std = 0.005
persistent action scale = [0.95, 1.05]
action delay = 0..1 policy step
joint-position observation bias = [-0.035, 0.035]
observation noise profile = friend
```

clean 分支上述值全部关闭。

---

## 5. Dataset 质量对比

两套 dataset 都包含 `1,000,448` 条 transition，1024 个并行环境，45 维 state、12 维 action、4 维 contact 和 1 维 termination。

行为混合目标为：

```text
expert         45%
noisy expert   25%
medium         10%
failure-border 15%
random          5%
```

命令覆盖包括 stand、纯 X、纯 Y、纯 yaw、XY、X+yaw、Y+yaw 和 XY+yaw。

| Dataset 指标 | Base | Action noise 0.03 |
| --- | ---: | ---: |
| transitions | 1,000,448 | 1,000,448 |
| mean reward | 52.375 | 54.602 |
| mean episode length | 386.658 | 402.578 |
| termination count | 275 | 258 |
| collection time | 32.22 s | 33.02 s |

单看 collection reward 和 episode length，action-noise dataset 没有退化，甚至略高。但这不代表它更适合训练 RWM，因为 collector 分配和命令计数也存在采样随机差异，最终还要看 RWM 误差和最终 Policy。

---

## 6. RWM 质量对比

| RWM 指标 | Base RWM | Action-noise RWM | 更优方向 |
| --- | ---: | ---: | --- |
| 1-step MSE | 0.07625 | 0.08137 | Base |
| 8-step MSE | 0.10350 | 0.09593 | Action noise |
| 32-step MSE | 0.15848 | 0.14912 | Action noise |
| 100-step MSE | 0.69948 | 0.75627 | Base |
| trajectory autoregressive error | 0.23942 | 0.23364 | Action noise，差异很小 |
| contact accuracy | 0.93362 | 0.93359 | 基本相同 |
| termination accuracy | 0.99984 | 0.99984 | 相同 |
| epistemic-error correlation | 0.54397 | 0.48018 | Base |

结论：action noise 0.03 没有让 RWM 在所有 horizon 上一致变好。它改善了 8/32-step 指标，但恶化了 1/100-step 指标和 uncertainty-error correlation。不能仅凭某一个 rollout horizon 判定 action noise 有效。

更重要的是，100-step MSE 已达到约 `0.70~0.76`，说明长 horizon imagined rollout 仍存在明显累积误差。最终 Policy 可能利用 RWM 的系统性误差，而这种行为在真实 MJLab 或真机中不会成立。

---

## 7. 四个最终 Policy 的 MJLab 批量评估

以下结果来自 3 个种子 `123,456,789`。`clean` 是干净 MJLab 环境，`friend_flat` 是随机化评估环境。

### 7.1 Clean MJLab

| Policy | Mean return | Mean episode length | Terminations | Velocity XY error | Yaw error | Terminations / 1000 env steps |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `base_final_clean` | **2.278** | **132.865** | **756.7** | **0.1286** | **0.0937** | **5.911** |
| `action_noise_final_clean` | 0.631 | 103.131 | 1003.3 | 0.1470 | 0.1338 | 7.839 |
| `base_final_interface` | -0.086 | 94.584 | 1176.0 | 0.2258 | 0.1427 | 9.188 |
| `action_noise_final_interface` | -0.980 | 79.087 | 1422.3 | 0.2613 | 0.1808 | 11.112 |

### 7.2 Friend-flat MJLab

| Policy | Mean return | Mean episode length | Terminations | Velocity XY error | Yaw error | Terminations / 1000 env steps |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `base_final_clean` | **0.0066** | **89.985** | **1216.3** | **0.1761** | **0.1330** | **9.503** |
| `action_noise_final_clean` | -0.417 | 83.929 | 1345.0 | 0.1884 | 0.1910 | 10.508 |
| `base_final_interface` | -0.691 | 82.412 | 1370.3 | 0.2567 | 0.1795 | 10.706 |
| `action_noise_final_interface` | -1.056 | 78.500 | 1425.3 | 0.2837 | 0.2167 | 11.135 |

### 7.3 对 2x2 的直接结论

1. `base_final_clean` 在 2x2 的 clean 和 friend-flat 两种评估中都是最好的一路；
2. dataset collection 额外加 action noise 0.03 后，最终 Policy 反而明显变差；
3. frozen-RWM interface DR 在当前强度下造成更严重的性能下降；
4. 即使是组内最好的 `base_final_clean`，在 friend-flat 环境下也只有接近 0 的 return，且 termination rate 很高；
5. 因此它只是“当前 0.5 候选中最好”，不是“已经达到真机部署标准”。

---

## 8. 无新 DR 的历史基线与 DR component matrix

历史 no-DR final Policy 在 clean 0.5 MJLab 中反而具有更高回报：

| 条件 | Mean return | Mean episode length | Terminations / 1000 env steps |
| --- | ---: | ---: | ---: |
| clean | 2.882 | 147.027 | 5.156 |
| friction | 0.091 | 95.790 | 8.503 |
| mass + COM | 1.659 | 126.314 | 6.346 |
| motor | 1.872 | 131.100 | 5.927 |
| push | 2.849 | 146.776 | 5.068 |
| observation | 2.952 | 149.098 | 4.865 |
| delay | 3.141 | 152.734 | 4.643 |
| full | -0.339 | 88.852 | 9.641 |
| core physical DR | -0.520 | 86.170 | 10.109 |
| half core physical DR | 0.004 | 93.310 | 8.904 |
| half core physical DR + obs | 0.048 | 94.175 | 9.161 |

这组结果说明：

- observation noise、push 和当前 delay 单独施加时并不是主要破坏项；
- friction 是单项中最明显的退化来源；
- mass/COM 与 motor 也有影响，但单独施加时没有 combined physical DR 严重；
- 多种 physical DR 组合后出现明显非线性退化；
- 0.5 Gap Policy 本身对物理参数分布变化较敏感。

这不证明 DR 不应该使用。它只说明不能把朋友项目中的 DR 范围直接搬入当前 RWM pipeline，并期待最终 Policy 自动获得同等鲁棒性。

---

## 9. 为什么最终选择 `rwm_half_dr_base_clean`

部署时四个方向键映射为：

| FSM 状态 | Policy 包 | 实验含义 |
| --- | --- | --- |
| `Velocity_Up` | `rwm_nodr_baseline` | 无新 DR 历史基线 |
| `Velocity_Down` | `rwm_half_dr_base_clean` | half physical DR dataset + clean final interface |
| `Velocity_Left` | `rwm_half_dr_action_noise_clean` | half physical DR + collection action noise 0.03 |
| `Velocity_Right` | `rwm_exp1_olddr` | old-DR dataset 实验 |

实际进一步测试选用 `rwm_half_dr_base_clean`，理由是：

1. 它是正式 2x2 中 clean 与 randomized MJLab 评估都最好的策略；
2. 它避免了当前已经观察到明显退化的 final interface DR；
3. 它避免了没有带来最终收益的 collection action noise 0.03；
4. 它仍保留了采集阶段的 half friend-flat physical DR，符合面向 sim-to-real 的实验目标。

需要强调：选择依据是“相对最优”，不是“达到绝对安全阈值”。正式评估中它仍有较高 termination rate，这本应在真机前被视为风险信号。

---

## 10. 最终部署 Policy 的接口与控制参数

### 10.1 ONNX 接口

Actor 输入固定为 45 维：

```text
base_ang_vel[3]
projected_gravity[3]
velocity_commands[3]
joint_pos_rel[12]
joint_vel_rel[12]
last_action[12]
```

Actor 不输入 `base_lin_vel`，输出 12 维 normalized joint-position action。

动作转换为：

```text
q_des = raw_action * 0.25 + default_joint_pos
```

策略控制周期为：

```text
step_dt = 0.02 s = 50 Hz
```

### 10.2 部署增益

健康腿部署增益：

```text
hip:   kp=20, kd=1
thigh: kp=20, kd=1
calf:  kp=40, kd=2
```

RR calf 0.5 部署增益：

```text
RR calf: kp=20, kd=1
```

而 `FixStand` 使用：

```text
hip:   kp=60, kd=5
thigh: kp=80, kd=4
calf:  kp=80, kd=4
```

从 `FixStand` 切入 Policy 时，控制增益会突然显著降低：

- hip kp 降至约 1/3；
- thigh kp 降至约 1/4；
- 普通 calf kp 降至约 1/2；
- RR calf kp 降至约 1/4。

这与真机观察到的“腿软”高度一致，但不是唯一原因。

### 10.3 站姿切换

`FixStand` 的正常末端姿态约为每条腿：

```text
[hip=0.0, thigh=0.8, calf=-1.5]
```

Policy 默认姿态约为：

```text
left:  [hip=-0.1, thigh=0.9, calf=-1.8]
right: [hip=+0.1, thigh=0.9, calf=-1.8]
```

切换时同时发生姿态目标变化和增益变化。如果没有 q_des/gain ramp，会产生明显瞬态。

### 10.4 ONNX IR 兼容问题

最初导出为 ONNX IR 10，而机器人侧运行时最高支持 IR 9。现已正式修复为：

```text
ONNX IR = 9
opset = 18
input = [1,45]
output = [1,12]
```

四个 Policy 已重新导出并验证。对 100 组相同输入，原 IR 10 与新 IR 9 输出最大差异为 `0.0`；PyTorch/ONNX parity 误差约为 `1e-6`。因此 IR 版本是加载兼容问题，不是腿软或倒地的动力学原因。

`rwm_half_dr_base_clean` 当前 IR 9 ONNX SHA256：

```text
cf75342af7cfc5d30c77bc4348036d3f2d3fa30d50b919e6c67cf625e0a3cfe9
```

---

## 11. MuJoCo 与真机日志说明

### 11.1 数据文件

| 环境 | 文件 | SHA256 | 文件大小 |
| --- | --- | --- | ---: |
| C++ MuJoCo 手柄测试 | `run_data_2026-07-11_17-53-36.csv` | `6b3c61b813ac1b3b6e74f03c053ab5928bbdf1f477a0ddd5e386f96835d4571b` | 504,626,368 B |
| 真机测试 | `run_data_2026-07-11_21-44-31.csv` | `c3f7b6bfd7a30765d0b86f8735e041e64964b22bbeb48b15b02e07b4c71b0cf3` | 991,386 B |

### 11.2 日志格式差异

MuJoCo 文件有 147 列，包含：

```text
policy_name, policy_state_id, episode_step,
policy_obs_0..44, raw_policy_action_0..11,
unsafe_orientation, q_des, q, dq, tau, IMU, command 等
```

真机文件只有 86 列，不包含 policy identity、policy observation、raw actor output 和 unsafe flag。这表明真机当时运行的是增强 logger 重新编译前的 C++ binary。

当前源代码相对旧 binary 的主要差异是增加观测和动作记录，本身不应改变 Policy 输出；但由于真机日志缺少关键字段，无法从日志独立证明以下内容：

- 真机实际加载的 ONNX 哈希；
- 真机实际输入给 Policy 的 45 维 observation；
- raw action 是否与 MuJoCo 一致；
- 真机实际 FSM policy name。

真机 Policy 身份目前依赖两项证据：用户确认使用 `rwm_half_dr_base_clean`，以及配置中 `Velocity_Down` 对应该目录。

### 11.3 数据处理方法

本文的 CSV 统计采用以下规则：

1. 真机最后一行是未写完的截断行，统计时删除；
2. 相邻时间差大于 1 秒视为一次退出/重新进入 Policy，分成独立 session；
3. `q_des` 是 Policy 内部关节顺序，`q/dq/tau` 是 Unitree SDK 顺序；比较时使用：

```text
joint_ids_map = [3,4,5,0,1,2,9,10,11,6,7,8]
```

4. `moving command` 定义为 joystick 任一轴绝对值大于 0.05；
5. `upright` 分析窗口定义为 `max(|roll|, |pitch|) <= 0.5 rad`；
6. `0.7 rad` 只作为离线“大姿态事件”诊断阈值，不等同于源码 termination 条件。

---

## 12. MuJoCo 与真机数据对比

### 12.1 数据覆盖

| 指标 | C++ MuJoCo | 真机 |
| --- | ---: | ---: |
| 完整数据行 | 459,740 | 1,502 |
| Session 数 | 10 | 4 |
| 去除长间隔后的 active duration | 4,859.56 s | 30.80 s |
| Median logging dt | 10.7 ms | 20.9 ms |
| 最大时间间隔 | 5,438.30 s | 52.06 s |

MuJoCo 中第 10 个 session 持续约 4,319.7 秒，几乎全部是零命令静止状态。因此，直接比较全文件平均值会严重偏向“MuJoCo 很稳定”，必须同时看 moving/upright 子集。

### 12.2 全量统计

| 指标 | C++ MuJoCo | 真机 |
| --- | ---: | ---: |
| mapped joint tracking MAE | 0.0816 rad | 0.1388 rad |
| mapped joint tracking P95 | 0.1768 rad | 0.3197 rad |
| joint velocity abs mean | 0.0223 | 0.2506 |
| joint velocity abs P95 | 0.0071 | 1.1182 |
| estimated torque abs mean | 2.3959 | 3.4607 |
| roll/pitch abs P95 | 0.0223 rad | 0.3118 rad |
| max roll/pitch | 1.5929 rad | 2.0546 rad |

全量 dq 不能直接公平比较，因为 MuJoCo 长时间静止段占 88% 以上。

### 12.3 Moving + upright 子集

| 指标 | C++ MuJoCo | 真机 | 观察 |
| --- | ---: | ---: | --- |
| 样本行 | 16,680 | 610 | 真机样本较少 |
| joint tracking MAE | 0.1173 rad | 0.1436 rad | 真机约高 22% |
| joint velocity abs mean | 0.4766 | 0.3127 | 真机动作响应更慢 |
| estimated torque abs mean | 2.9379 | 3.5878 | 真机估计 torque 更高 |
| roll/pitch abs P95 | 0.0924 rad | 0.1515 rad | 真机姿态摆动约高 64% |

在命令和姿态条件更接近的子集中，真机表现为：更大的关节跟踪误差、更低的关节运动速度、更高的估计 torque 和更大的机体倾角。这与“控制偏软、跟不上目标”的主观观察一致。

但两份日志的命令分布、采样频率和物理环境并不相同，因此这些数值用于定位问题，不应作为严格性能 benchmark。

### 12.4 真机四个 session

| Session | 时长 | 首次超过 0.7 rad 的时间 | 最大 roll/pitch | 首帧 q_des | 结果 |
| --- | ---: | ---: | ---: | --- | --- |
| 1 | 1.54 s | 1.151 s | 2.055 rad | 12 维全 0 | 快速倒地 |
| 2 | 8.43 s | 8.119 s | 1.977 rad | 正常非零 | 倒地 |
| 3 | 16.23 s | 15.718 s | 2.003 rad | 正常非零 | 倒地 |
| 4 | 4.60 s | 4.234 s | 1.667 rad | 正常非零 | 倒地 |

四次 session 均发生明显大姿态/倒地事件。第 1 次首帧 `q_des` 全 0，首帧平均关节误差达到 0.710 rad，这是明确的状态切入问题；但后面三次首帧 q_des 正常仍然倒地，所以首帧全 0 不是唯一根因。

四次首次超过 0.7 rad 时，记录到的 joystick command 都已经接近 0；但 session 2~4 在此前约 1 秒内仍出现过最大约 0.50~0.76 的命令。因此只能说失稳常发生在命令减小或释放之后，不能把后三次简单归类为“纯零命令站立时倒地”。

### 12.5 MuJoCo 的“看起来可以”需要重新解释

MuJoCo logger 中 `unsafe_orientation` 始终为 0，但源码阈值是：

```text
limit_angle = 2.0 rad ~= 114.6 deg
```

MJLab 训练环境的 fell-over 阈值是 70 度，而部署端要倾斜到约 114.6 度才触发 Passive。MuJoCo 日志实际出现过 7 个 `roll/pitch > 0.7 rad` 的大姿态区间，最大 roll 达到 1.593 rad。它们没有被 `unsafe_orientation` 标记，只是因为部署阈值过宽。

因此，MuJoCo 的结论应写成：

- 能长时间保持零命令站立；
- 某些短程手柄控制看起来可用；
- 但运动 session 中仍存在明显大姿态事件；
- 不能把 `unsafe_orientation=0` 当作“完全稳定”。

---

## 13. 关节层面的观察

在 moving + upright 子集中，真机最大 tracking error 不在 RR calf，而在 FR thigh：

| Joint | MuJoCo MAE | 真机 MAE |
| --- | ---: | ---: |
| FL hip | 0.0798 | 0.1112 |
| FL thigh | 0.1120 | 0.1836 |
| FL calf | 0.1526 | 0.1777 |
| FR hip | 0.1002 | 0.1402 |
| FR thigh | 0.1234 | **0.2712** |
| FR calf | 0.1880 | 0.1609 |
| RL hip | 0.1039 | 0.0881 |
| RL thigh | 0.0816 | 0.0767 |
| RL calf | 0.1870 | 0.1525 |
| RR hip | 0.0878 | 0.0881 |
| RR thigh | 0.0808 | 0.1395 |
| RR calf | 0.1105 | 0.1339 |

这说明真机问题不是简单的“只有 0.5 RR calf 跟不上”。更可能是全局控制带宽、姿态切换、观测/时序或真实接触动力学共同作用。

### 13.1 关节顺序仍需硬验证

训练 XML 中 joint 顺序为：

```text
FL, FR, RL, RR
```

当前部署 `joint_ids_map` 也按这个内部顺序构造。但辅助文件 `broken_go2.py` 中的 `GO2_ACTION_JOINT_NAMES` 写成：

```text
FR, FL, RR, RL
```

该常量主要用于 mask/index 辅助逻辑，当前 unmasked Policy 不一定受影响；但这种不一致必须通过单关节 action pulse 和 observation pulse 测试消除，而不能只依赖注释判断。

---

## 14. 根因分析与证据等级

### 14.1 已确认问题

#### A. 当前不是健康 Go2 基础版

expert、dataset、RWM、final Policy 和 deploy YAML 都围绕 RR calf 0.5 构建。没有健康关节的同 pipeline 真机基线，因此无法判断失败来自 pipeline 还是 Gap。

#### B. 组内最好 Policy 仍未达到部署前门槛

`base_final_clean` 在 friend-flat MJLab 中 return 接近 0，termination rate 约 9.50/1000 env steps。部署决策使用了相对排名，而没有设置足够严格的绝对安全门槛。

#### C. Policy 状态切入存在目标与增益突变

FixStand 到 Policy 同时改变 q_des offset 和 kp/kd。真机第一个 session 的首帧 q_des 还是全 0。该瞬态足以造成快速失稳。

#### D. 训练 Gap 与真机 Gap 语义不完全一致

训练缩放 kp、kd 和 effort limit；真机只缩放 kp/kd。

#### E. 安全阈值过宽

MJLab fell-over 为 70 度，C++ 部署端为 2 rad。当前阈值不能及时保护真机，也掩盖了 MuJoCo 中的大姿态事件。

#### F. 真机 logger 不是当前增强版本

真机无法记录 Policy 输入和 raw action，使 sim/real 闭环对齐缺少关键证据。

### 14.2 高可信推断

#### A. “腿软”主要来自低增益和真实执行带宽不足

Policy kp/kd 远低于 FixStand；真机 moving/upright 时 joint tracking error 更高、joint velocity 更低，但 estimated torque 更高。这是低闭环带宽或实际 actuator/PD 不匹配的典型表现。

#### B. 0.5 Gap 放大了整个 pipeline 的难度

no-DR Policy 在 clean 0.5 MJLab 还能得到 2.88 return，但加入 combined physical DR 后接近 0 或为负。说明 Gap 与 physical DR 组合后的分布跨度已很大。

#### C. RWM 长 horizon 误差可能被最终 Policy 利用

100-step MSE 约 0.7，且最终 Policy 在 RWM 中训练 50M steps。当前结果符合“RWM 内可优化、真实 MJLab 和真机不稳定”的 model exploitation 风险，但还缺少逐 rollout 对齐证据，不能把它写成唯一根因。

#### D. 当前 interface DR 过强或注入方式不合适

两套上游数据下，randomized-interface Policy 都明显差于 clean-interface Policy。这证明当前配置有害，但不能推出所有 action/obs DR 都有害。

### 14.3 尚未证实、必须专门验证

- Policy action 与真实电机顺序是否逐维完全一致；
- 45 维 observation 每一维在 MJLab、C++ MuJoCo、真机之间是否数值同义；
- IMU quaternion 顺序、符号和坐标系是否完全一致；
- joystick command 的比例、符号、deadzone 是否与训练命令一致；
- 50 Hz Policy thread 在真机上的实际 jitter 和 missed deadline；
- 真机低层 kp/kd、torque saturation 与 MJLab actuator 模型的对应关系；
- 足端摩擦、机身质量、COM 和电机零偏中哪个是真实差距的主要来源。

### 14.4 已基本排除

- **ONNX IR 9/10 导致动作变化**：相同输入下输出差异为 0；
- **只有 RR calf 单关节导致全部异常**：真机最大 tracking error 出现在 FR thigh，表现是全局性的；
- **仅仅是第一个 q_des 全 0**：后续三个 session 首帧正常仍倒地。

---

## 15. 本轮实验能够和不能够支持的结论

### 15.1 能够支持

1. 当前 2x2 中，half physical DR dataset + clean final interface 是最佳组合；
2. collection action noise 0.03 没有提升最终 Policy；
3. 当前 final interface DR 明显损害最终 Policy；
4. `rwm_half_dr_base_clean` 能在 C++ MuJoCo 中长时间零命令站立；
5. 同一部署候选在真机四次测试中均失稳；
6. 直接从 0.5 Gap 开始做 sim-to-real，导致 pipeline、Gap 和部署链路问题相互混杂。

### 15.2 不能支持

1. 不能说 friend-flat DR 本身无效；
2. 不能说 RWM 算法本身无法部署；
3. 不能说 0.5 Gap 一定不可解；
4. 不能说 `rwm_half_dr_base_clean` 已经适合真机；
5. 不能用当前日志严格比较真机与 MuJoCo 的 velocity tracking，因为没有统一记录真实 base linear velocity；
6. 不能在没有健康基础版的情况下，把失败归因于 DR 或 Gap 中的任意单项。

---

## 16. 下一轮：无 Gap 健康 Go2 基础版

下一轮目标不是立即继续搜索 DR，而是回答：

> 当所有关节健康、训练与部署控制参数一致时，这套 RWM pipeline 能否得到一个在 MJLab、C++ MuJoCo 和真机上都稳定的最终 Policy？

### 16.1 必须固定的核心设置

```text
RR_calf_joint strength = 1.0
所有 joint strength = 1.0
关闭 actuator damage curriculum
不做 action mask / observation mask
Actor observation = 同样的 45-dim proprioception
Action scale = 0.25
Policy step_dt = 0.02 s
同样的 reward、command range、dataset mixture、RWM architecture、Policy architecture
```

### 16.2 建议分成两个健康基线

#### H0：Healthy clean pipeline sanity baseline

```text
使用与当前 expert 相同训练配方、但所有 joint strength=1.0 且无 damage curriculum 的 healthy expert
-> 关闭 friend-flat physical DR、push、observation corruption 和 action-interface noise 的 clean dataset
-> normal RWM
-> clean frozen-RWM interface final policy
-> clean MJLab / C++ MuJoCo / 真机
```

目的：先确认算法和部署链路在没有额外 physical DR、没有 Gap 时可以工作。H0 与 H1 必须复用同一个 healthy expert，避免 expert 差异污染 collection DR 对比。

#### H1：Healthy sim-to-real baseline

```text
复用同一个 healthy expert
-> half friend-flat physical DR dataset
-> normal RWM
-> clean frozen-RWM interface final policy
-> clean + friend-flat MJLab / C++ MuJoCo / 真机
```

目的：只引入当前 0.5 组内表现最好的 DR 路线，验证 physical DR 是否在健康机器人上提升 sim-to-real。

第一轮不要同时恢复以下变量：

- collection action noise 0.03；
- final frozen-RWM interface DR；
- 0.5 Gap；
- masked Policy。

这些因素在当前实验中没有表现出收益，会妨碍健康基线定位。

### 16.3 健康版部署参数

健康版不能复用当前写死 0.5 的 deploy template。至少需要：

```text
所有 calf kp = 40
所有 calf kd = 2
不生成 RR calf half torque scene
metadata 中 rr_calf_strength_scale = 1.0
独立 policy_name 和 policy_dir
```

当前 exporter metadata 和默认 deploy template 都带有 0.5 语义，必须参数化后再导出健康 Policy。

### 16.4 后续 Gap 梯度

只有 H0/H1 通过真机门槛后，再逐步加入：

```text
G0: strength = 1.0
G1: strength = 0.75
G2: strength = 0.5
```

每一级都应重新建立：

```text
matched expert -> matched dataset -> matched RWM -> matched final policy -> matched deploy config
```

不能只替换 deploy YAML 的 kp/kd 来代表完整 Gap。

---

## 17. 下一轮部署前硬性门槛

### 17.1 Policy 与模型门槛

- ONNX IR 9、opset 18；
- PyTorch/ONNX parity max error `< 1e-5`；
- 记录 checkpoint、config、git commit、ONNX SHA256；
- 45 维 observation 和 12 维 action 的逐维 schema 固化；
- 单关节 action pulse 验证 12 个输出的实际电机关节；
- 单传感器/姿态 pulse 验证 observation 顺序、符号和尺度。

### 17.2 MJLab 门槛

- 至少 3 个种子；
- clean 与目标 DR 环境分别评估；
- 不只比较相对排名，要设置绝对 termination 门槛；
- stand、前进、后退、横移、左右转、混合命令分别报告；
- 长 horizon RWM rollout 误差和真实 MJLab rollout 对齐；
- 若仍有大量 non-timeout termination，不进入真机。

### 17.3 C++ MuJoCo 门槛

- 使用与真机相同的 C++ binary、config 和 ONNX；
- 增强 147 列 logger 必须启用；
- 至少包含：5 分钟零命令、各方向 60 秒、连续命令切换；
- 不允许出现 `q_des` 全 0 的状态切入帧；
- q_des 和 kp/kd 使用 0.5~1.0 秒平滑 ramp；
- 分析阈值建议先用 `|roll|` 或 `|pitch| > 0.5 rad` 预警；
- 不再使用 2.0 rad 作为唯一安全阈值。

### 17.4 真机门槛

- 吊架、安全绳和急停人员到位；
- 首先只测试 healthy H0；
- 先零命令站立，再使用 `0.05~0.1 m/s` 小命令；
- 每次只改变一个命令轴；
- 状态切换必须从当前实测 q 平滑过渡到 Policy q_des；
- 实时监控姿态、q tracking error、dq、torque 和控制周期 jitter；
- 每次运行日志必须包含 policy name、ONNX hash、raw obs、raw action；
- 任一姿态、跟踪或温度门槛触发后立即回 Passive。

---

## 18. 建议的下一轮对照表

| 实验 | Gap | Collection DR | Collection action noise | Final interface DR | 目的 |
| --- | ---: | --- | ---: | --- | --- |
| H0 | 1.0 | clean，关闭额外 physical DR | 0 | clean | 验证 pipeline 与部署链路本身 |
| H1 | 1.0 | half friend physical | 0 | clean | 验证健康 Go2 的 sim-to-real DR |
| G1 | 0.75 | 与 H1 相同 | 0 | clean | Gap 渐进实验 |
| G2 | 0.5 | 与 H1 相同 | 0 | clean | 与本轮 0.5 结果对照 |

只有当 H0 成功而 H1 失败时，才重点回到 DR 强度；当 H0 在真机也失败时，应优先修复部署接口、控制过渡、映射与 Policy 质量，不应继续扩大 DR 搜索。

---

## 19. 关键 artifact 索引

### 19.1 本地

```text
run_data_2026-07-11_17-53-36.csv  # C++ MuJoCo
run_data_2026-07-11_21-44-31.csv  # 真机

unitree_cpp_deploy/deploy/robots/go2/config/config.yaml
unitree_cpp_deploy/docs/go2_rwm_proprioceptive_deploy.md

unitree_rl_mjlab_model_based_broken/
  deploy/robots/go2/config/policy/velocity/
    rwm_proprioceptive_0p5_rr_calf/params/deploy.yaml
  scripts/export_flashsac_go2_proprioceptive.py
  scripts/reinforcement_learning/go2_0p5_proprioceptive/FRIEND_FLAT_DR_2X2.md
```

### 19.2 4090 训练服务器

```text
/root/unitree_rl_mjlab_model_based_broken/logs/experiments/
  go2_0p5_friend_flat_dr/formal_2x2_core_half_20260711

/root/unitree_rl_mjlab_model_based_broken/logs/evals/
  go2_0p5_friend_flat_dr/formal_2x2_core_half_20260711/
  selected_core_half_eval_20260711

/root/unitree_rl_mjlab_model_based_broken/logs/deploy/go2/
  rwm_nodr_baseline
  rwm_half_dr_base_clean
  rwm_half_dr_action_noise_clean
  rwm_exp1_olddr

/root/unitree_cpp_deploy/logs/go2/
  rwm_nodr_baseline
  rwm_half_dr_base_clean
  rwm_half_dr_action_noise_clean
  rwm_exp1_olddr
```

---

## 20. 最终结论

本轮不是无效实验。它明确排除了几条不合适的路线，并暴露了部署前评估体系中的缺口：

- 当前 0.5 组内，`base_final_clean` 是正确的相对选择；
- collection action noise 0.03 和当前 final interface DR 都没有带来收益；
- DR 与 0.5 Gap 组合后，Policy 的绝对稳定性仍不足；
- MuJoCo 长时间静止不等同于运动稳定，更不等同于真机可部署；
- 真机失败不仅涉及 DR，还包括 Gap 语义、状态切换、控制增益、安全阈值和可观测性不足；
- 当前没有健康 Go2 的完整 pipeline + 真机基线，因此无法分离 pipeline 质量与 Gap 难度。

下一步最合理的工作不是继续在 0.5 上叠加更多 DR，而是先完成 **healthy H0/H1**。只有健康版通过 MJLab、C++ MuJoCo 和真机三级验证后，再按 1.0 -> 0.75 -> 0.5 的顺序加入 Gap。这样下一次出现性能差异时，才能判断差异到底来自 Policy、DR、RWM、Gap 还是部署接口。
