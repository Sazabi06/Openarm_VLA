# OpenArm VLA 完整指南：目标 + 路线图

---

# Part 1: 你到底在做什么？(Big Picture)

## 传统机器人 vs VLA 机器人

### 你已经理解的：传统控制

```
人类写代码定义每一步:
  1. 移动到坐标 (0.3, 0.1, 0.2)
  2. 打开夹爪
  3. 下降到 z=0.05
  4. 关闭夹爪
  5. 抬起到 z=0.3
  6. 移动到 (0.5, 0.2, 0.2)
  7. 打开夹爪
```

**问题**：
- 每个新任务都要重新编程
- 物体位置稍有变化就失败
- 换一个杯子形状就不行了
- 完全没有泛化能力

### 你即将实现的：VLA (Vision-Language-Action)

```
人类用自然语言说一句话:
  "把桌上的红色杯子放到盘子里"

VLA 模型看相机画面 + 理解语言指令:
  → 自动输出 14 个关节角度 (左臂7 + 右臂7) + 2 个夹爪位置
  → 每 0.1 秒输出一次
  → 直到任务完成
```

**本质区别**：

| | 传统控制 | VLA |
|---|---|---|
| **输入** | 硬编码坐标 | 相机图像 + 语言指令 |
| **决策者** | 人类程序员 | 神经网络 |
| **适应性** | 零 (写死的) | 高 (从数据学习) |
| **新任务** | 重新编程 | 录几十个示范就行 |

## VLA 是怎么工作的？

```mermaid
graph LR
    A["📷 相机图像<br>(你看到什么)"] --> D["🧠 VLA 模型<br>(Pi0 / ACT)"]
    B["💬 语言指令<br>(你想做什么)"] --> D
    C["🦾 关节角度<br>(手臂在哪)"] --> D
    D --> E["🎯 动作输出<br>14个关节角 + 2个夹爪"]
    E --> F["🤖 OpenArm 执行"]
    F -->|"0.1秒后"| A
```

**循环**：看 → 想 → 动 → 看 → 想 → 动 ... (每秒 10-15 次)

## 你的最终产品是什么？

### Demo 1: 你对着机器人说 "把杯子放到盘子里"

```
1. 你按下"开始"按钮
2. 相机拍到桌面画面 (杯子 + 盘子)
3. VLA 模型在 GPU 上推理 (~50ms)
4. 输出: "左臂关节应该移到 [0.1, 0.8, 0.2, -1.0, 0.3, 0.5, 0.1]"
5. 机械臂移动到目标位置
6. 重复步骤 2-5, 直到杯子在盘子里
7. 整个过程 ~15 秒, 完全自主
```

### Demo 2: 你换一个不同的杯子，换一个位置

```
传统控制: ❌ 失败 (坐标不对了)
VLA 控制: ✅ 仍然成功 (因为它是看着图像做决策的)
```

### Demo 3: 你说 "把杯子递给我"

```
传统控制: ❌ 没有这个程序
VLA 控制: ✅ 如果训练数据里有类似动作的示范, 它能泛化
```

## 但是 VLA 不是开箱即用的......

VLA 模型需要**被你教会**。教的方式就是：

```
你 (老师)                         机器人 (学生)
   |                                  |
   |--- 用 VR 操控机器人做任务 -----→ | (录像 + 关节数据)
   |--- 做 50-200 次 ---------------→ | (积累训练数据)
   |                                  |
   |--- 训练神经网络 ←--------------- | (GPU 跑几小时)
   |                                  |
   |--- "拿起杯子" ----------------→ | (机器人自己做!)
```

这就是你接下来要做的全部事情。

---

# Part 2: 详细执行计划

## 总览

```
Phase 0: 环境搭建          ███░░░░░░░  Week 1 前半
Phase 1: 机器人通信验证      █████░░░░░  Week 1 后半
Phase 2: 数据采集 (VR遥操)  ██████░░░░  Week 2
Phase 3: 模型训练           ████████░░  Week 3
Phase 4: 推理部署           ██████████  Week 4
```

---

## Phase 0: 环境搭建 (Day 1-2)

### 目标
在 Ubuntu laptop 上安装所有软件，确保能编译运行。

### Step 0.1: 安装 LeRobot

```bash
# 创建工作目录
mkdir -p ~/openarm_ws/src
cd ~/openarm_ws/src

# 克隆 LeRobot
git clone https://github.com/huggingface/lerobot.git
cd lerobot

# 创建 Python 虚拟环境
python3 -m venv ~/lerobot_venv
source ~/lerobot_venv/bin/activate

# 安装 LeRobot (含 Damiao 电机 + Pi0 支持)
pip install -e ".[damiao,pi]"
```

### Step 0.2: 安装 RealSense

```bash
# ROS2 RealSense 包
sudo apt install ros-humble-realsense2-camera ros-humble-realsense2-description

# 验证相机
realsense-viewer   # 应该能看到 D435i 的画面
```

### Step 0.3: 安装 CAN 工具

```bash
sudo apt install can-utils
```

### Step 0.4: 克隆你的 VLA 仓库

```bash
cd ~/openarm_ws/src
git clone https://github.com/Sazabi06/openarm_VLA.git
```

### ✅ Deliverable 0
- [ ] `python -c "from lerobot.motors.damiao import DamiaoMotorsBus; print('OK')"` 输出 OK
- [ ] `realsense-viewer` 能看到 D435i 画面
- [ ] `openarm_VLA` 代码在本地

---

## Phase 1: 机器人通信验证 (Day 2-3)

### 目标
确认 CAN 通信正常，电机能读写，相机能发布 ROS2 话题。

### Step 1.1: 配置 CAN 总线

```bash
# 插入 USB2CANFD-X2 适配器

# 配置 CAN FD (5Mbps 数据速率)
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 1000000 dbitrate 5000000 fd on
sudo ip link set can0 up

# 如果有第二个 CAN 口 (右臂)
sudo ip link set can1 down
sudo ip link set can1 type can bitrate 1000000 dbitrate 5000000 fd on
sudo ip link set can1 up

# 或用 LeRobot 工具:
lerobot-setup-can --mode=setup --interfaces=can0,can1
```

### Step 1.2: 测试电机通信

```bash
# 扫描电机
lerobot-setup-can --mode=test --interfaces=can0,can1

# 期望输出:
# can0: Motor 0x01 (joint_1): ✓ FOUND
# can0: Motor 0x02 (joint_2): ✓ FOUND
# ... 所有 7 个关节都应该找到
```

### Step 1.3: 标定相机

```bash
# 启动 D435i
ros2 launch realsense2_camera rs_launch.py \
  camera_name:=head_camera \
  enable_color:=true \
  enable_depth:=true \
  color_module.color_profile:=640x480x30

# 在另一个终端验证话题
ros2 topic list | grep camera
# 应该看到:
# /head_camera/color/image_raw
# /head_camera/depth/image_rect_raw
# /head_camera/color/camera_info
```

### Step 1.4: 标定 OpenArm

```bash
source ~/lerobot_venv/bin/activate

# 标定左臂
lerobot-calibrate \
  --robot.type=openarm_follower \
  --robot.port=can0 \
  --robot.side=left \
  --robot.id=openarm_left

# 标定右臂
lerobot-calibrate \
  --robot.type=openarm_follower \
  --robot.port=can1 \
  --robot.side=right \
  --robot.id=openarm_right
```

### ✅ Deliverable 1
- [ ] 所有 14 个电机 (7左 + 7右) 通信正常
- [ ] 相机话题正常发布 RGB + Depth
- [ ] 两条臂都完成标定
- [ ] 手动移动机械臂时，`sync_read("Present_Position")` 数值变化正确

---

## Phase 2: 数据采集 (Day 4-7)

### 目标
录制 50-100 个 "pick and place" 的示范动作。

### 数据采集方式选择

| 方式 | 准备时间 | 体验 | 推荐度 |
|---|---|---|---|
| **反驱录制 (Kinesthetic)** | 立即 | 手动移动臂，精度一般 | ✅ **先用这个** |
| **Pico VR 遥操** | ~1 周移植 | 最直觉，双臂方便 | 🔜 Week 3 后 |
| **Phone 遥操** | ~2 天适配 | 单臂可用，双臂困难 | 🟡 备选 |

### Step 2.1: 准备任务场景

```
桌面布置:
┌─────────────────────────────────┐
│                                 │
│   [红色方块]    [小碗]          │
│                                 │
│         ┌─────────┐             │
│         │ OpenArm │             │
│         │  双臂   │             │
│         └─────────┘             │
│                                 │
│        [D435i 头部相机]         │
└─────────────────────────────────┘

任务: 左臂拾起红色方块, 放进小碗
```

### Step 2.2: 反驱录制 (先用这个)

```bash
# 终端 1: 启动相机
ros2 launch realsense2_camera rs_launch.py \
  camera_name:=head_camera \
  color_module.color_profile:=424x240x15

# 终端 2: 录制数据集
source ~/lerobot_venv/bin/activate

HF_HUB_OFFLINE=1 python lerobot/scripts/record.py \
  --robot-path lerobot/configs/robot/openarm_bimanual.yaml \
  --out-dir ~/openarm_data/pick_place_v1 \
  --repo-id local/pick_place_v1 \
  --push-to-hub 0 \
  --num-episodes 50 \
  --fps 15
```

### 录制技巧

> [!TIP]
> **数据质量比数量重要！**
> - 每个 episode 保持 **一致的抓取风格**
> - 方块起始位置做 **5 种变化** (中间、左前、右前、左后、右后)
> - 每个位置录 **10 个 episodes**
> - 确保方块在相机画面中 **清晰可见**
> - 动作要 **流畅**，不要犹豫

### ✅ Deliverable 2
- [ ] 录制了 ≥50 个 episodes
- [ ] 每个 episode 包含: 相机图像序列 + 14个关节角序列 + 2个夹爪位置
- [ ] 数据保存在 `~/openarm_data/pick_place_v1/`
- [ ] 可以用 `lerobot-replay` 回放验证动作正确

---

## Phase 3: 训练模型 (Day 8-10)

### 目标
在 RTX 5080 上训练 ACT 模型，验证它能学会 pick-and-place。

### Step 3.1: 训练 ACT (推荐先做)

```bash
source ~/lerobot_venv/bin/activate

lerobot-train \
  --dataset.repo_id=local/pick_place_v1 \
  --policy.type=act \
  --output_dir=~/openarm_models/act_pick_place \
  --job_name=act_pick_place_v1 \
  --policy.device=cuda \
  --batch_size=32 \
  --steps=50000
```

**训练时间**: RTX 5080 上约 2-4 小时

### Step 3.2: (进阶) 微调 Pi0

```bash
lerobot-train \
  --dataset.repo_id=local/pick_place_v1 \
  --policy.type=pi0 \
  --policy.pretrained_path=lerobot/pi0_base \
  --policy.train_expert_only=true \
  --policy.gradient_checkpointing=true \
  --policy.dtype=bfloat16 \
  --output_dir=~/openarm_models/pi0_pick_place \
  --policy.device=cuda \
  --batch_size=8 \
  --steps=3000
```

**训练时间**: RTX 5080 上约 4-8 小时

### ✅ Deliverable 3
- [ ] ACT 模型训练完成，checkpoint 保存在 `~/openarm_models/act_pick_place/checkpoints/last/`
- [ ] Training loss 收敛 (下降到稳定值)
- [ ] (可选) Pi0 微调完成

---

## Phase 4: 推理部署 (Day 11-14)

### 目标
让机器人**自主执行** pick-and-place 任务。

### Step 4.1: 本地推理测试 (Ubuntu Laptop)

```bash
# 终端 1: 启动相机
ros2 launch realsense2_camera rs_launch.py \
  camera_name:=head_camera \
  color_module.color_profile:=424x240x15

# 终端 2: 运行推理
source ~/lerobot_venv/bin/activate

HF_HUB_OFFLINE=1 lerobot-record \
  --robot.type=openarm_follower \
  --robot.port=can0 \
  --robot.side=left \
  --robot.id=openarm_left \
  --robot.skip_send_action=false \
  --policy.path="~/openarm_models/act_pick_place/checkpoints/last/pretrained_model" \
  --policy.device=cuda \
  --dataset.repo_id=local/eval_pick_place \
  --dataset.num_episodes=10
```

### Step 4.2: 评估成功率

```
测试 10 次:
  成功: ✅✅✅❌✅✅❌✅✅✅
  成功率: 8/10 = 80%

如果成功率 < 50%:
  → 回到 Phase 2, 录更多数据 (100+ episodes)
  → 检查数据质量 (动作是否一致)
  → 增加训练步数

如果成功率 > 70%:
  → 继续增加任务难度 (不同物体、不同位置)
  → 开始部署到 Jetson Thor
```

### Step 4.3: (进阶) 部署到 Jetson Thor

```bash
# 在 Thor 上安装 LeRobot
pip install -e ".[damiao]"

# 复制训练好的模型到 Thor
scp -r ~/openarm_models/act_pick_place user@thor:/home/user/models/

# 在 Thor 上运行推理 (连接 CAN 和相机)
lerobot-record \
  --robot.type=openarm_follower \
  --policy.path="/home/user/models/act_pick_place/checkpoints/last/pretrained_model" \
  --policy.device=cuda
```

### ✅ Deliverable 4
- [ ] 机器人能**自主**拾起方块放入碗中
- [ ] 成功率 ≥ 70%
- [ ] 录制了 demo 视频 🎥
- [ ] (可选) 在 Jetson Thor 上独立运行

---

## Milestone 总览

```mermaid
graph TD
    M0["✅ Milestone 0<br>环境就绪<br>LeRobot + RealSense + CAN"] --> M1
    M1["✅ Milestone 1<br>通信验证<br>14电机 + 3相机 OK"] --> M2
    M2["✅ Milestone 2<br>数据采集<br>50+ episodes 录制完成"] --> M3
    M3["✅ Milestone 3<br>模型训练<br>ACT loss 收敛"] --> M4
    M4["🏆 Milestone 4<br>自主执行!<br>成功率 ≥70%"]
    
    M4 --> E1["🔜 扩展 1<br>Pico VR 遥操<br>更好的数据采集"]
    M4 --> E2["🔜 扩展 2<br>Pi0.5 微调<br>语言指令控制"]
    M4 --> E3["🔜 扩展 3<br>Jetson Thor 部署<br>独立运行"]
```

---

## 常见问题

### Q: VLA 和 MoveIt/IK 有什么关系？
**A:** 完全不同的路线。MoveIt 需要你给一个精确的目标位姿，它帮你算轨迹。VLA 直接从图像输出关节角度，不需要目标位姿，不需要 IK，不需要运动规划。

### Q: 训练需要多少数据？
**A:** 简单任务 (拾放) 50-100 个 episodes。复杂任务 (倒水、折衣服) 200-500 个 episodes。

### Q: 训练需要多长时间？
**A:** ACT: 2-4 小时 (RTX 5080)。Pi0 微调: 4-8 小时。Pi0.5 全量训练: 需要 A100 级别。

### Q: 推理速度够吗？
**A:** ACT: ~10ms/帧 = 100Hz (远超需要)。Pi0: ~50-100ms/帧 = 10-20Hz (够用)。

### Q: 如果失败怎么办？
**A:** 99% 的问题是数据质量。解决方法: (1) 录更多数据 (2) 保持动作一致 (3) 确保相机角度好 (4) 物体清晰可见。
