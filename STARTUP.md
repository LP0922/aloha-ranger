# 明天开跑清单

> 一句话：`~/iqr/robot_up.sh` → rviz 给位姿 → `mission.py pick` 选点 → `mission.py run`。
>
> 这份清单对应 **2026-11-19 晚** 的全部改动。所有改动下次启动自动生效，不需要额外操作。
>
> **2026-11-26** 在第一章末尾补了「上装升降柱」一节。它跟导航是两套独立系统，要用才看。

---

## 一、启动（5 条命令）

```bash
# 0. 底盘 CAN 总线（重启后 / 拔插 USB-CAN 后必须做，要 sudo 密码）
rosrun ranger_bringup setup_can2usb.bash

# 1. 全量启动（雷达 + 滤波 + 融合 + 导航 + 底盘 + rviz），约 45 秒
~/iqr/robot_up.sh

# 2. 看链路是否完整（应该全绿，结论: 定位链路完整）
~/iqr/robot_up.sh status

# 3. 如果没有 rviz 画面（物理屏上），单独开
DISPLAY=:0 ~/iqr/start_rviz.sh bg

# 4. 全部停掉（收工/重启用）
~/iqr/robot_down.sh
```

`setup_can2usb.bash` 里是 `sudo modprobe gs_usb` + `sudo ip link set can0 up`，**没有免密 sudo，脚本替你跑不了**。
can0 一旦 UP 会一直保持，只有重启或拔插 USB-CAN 后才需要再来一次。`robot_up.sh` 第 0 步会检查，没 UP 直接中止并提示。

> 底盘节点 `/ranger_base_node` 在 `navigation_4wd.launch` 里（包含 `ranger_mini_v2.launch`），
> **不用单独起**。它发的 `/ranger_base_node/odom` 是融合节点的预测源，缺了融合就退化成纯 rf2o。

`robot_up.sh` 默认 `FUSE=1`：rf2o 让出 `/odom` 和 TF，由 `odom_fusion.py` 发布融合位姿。

想退回原厂纯激光里程计：`FUSE=0 ~/iqr/robot_up.sh`（必须先 `robot_down.sh`）。

### ⚠ 不要手敲 `open_lidar.launch` 起导航

```bash
roslaunch ranger_bringup open_lidar.launch     # ❌ 默认参数，rf2o 占着 /odom 和 TF
```

这样起之后如果再跑 `odom_fusion.py`，`/odom` 会有**两个发布者**（rf2o + 融合），TF 也双发，rviz 里车会在两个位置之间跳，move_base 的里程计抖。要手动起就必须带参数：

```bash
roslaunch ranger_bringup open_lidar.launch \
  scan_topic:=/scan_filtered rf2o_odom_topic:=/odom_rf2o rf2o_publish_tf:=false
```

验证方法：`rostopic info /odom` 只能有一个 Publisher。

### 上装升降柱（要用才起）

升降柱跟导航是**两套独立系统**：串口 Modbus，不走 CAN，`robot_up.sh` 也不会起它。
完整排查记录见 `notes.md` 最后一节「上装升降柱 lifting_ctrl（2026-11-26 修复）」。

```bash
# 必须先进 aloha 环境：这台机 /usr/bin/python3 没装 pyserial，直接跑会死在 import serial
conda activate aloha
source ~/cobot_magic/lifting_ws/devel/setup.bash
roslaunch lifting_ctrl start_motor.launch
```

`roscore` 要有。它和导航共用同一个 master，`robot_up.sh` 已经起着就不用再开。

```bash
rosservice call /lifter_1/LiftingMotorService "{val: 300, mode: 0}"   # 升到 300mm
rosservice call /lifter_1/LiftingMotorService "{val: 0,   mode: 0}"   # 回底部
rosservice call /lifter_1/LiftingMotorService "{val: 0,   mode: -6}"  # 零点清零（到底后执行）
rosservice call /lifter_1/LiftingMotorService "{val: 0,   mode: -2}"  # 急停
rostopic echo /lifter_1/LiftMotorStatePub    # backHeight / initState / downLimit / fpsError
```

| mode | 作用 |
|---|---|
| `0` | 位置控制，`val` = 目标高度 mm（行程 0~730） |
| `1` | 重新触发限位初始化（向下碰下限位） |
| `-2` / `-3` | 急停 / 清错误帧率 |
| `-4` / `-7` | 恒速 mm/s / 恒速 rpm |
| `-6` | 零点清零（多圈+单圈，**到底后**再执行） |

三条必须知道的：

1. **`initMode` 必须是 0**。下限位开关是坏的：柱子物理上已经在最底部，`downLimit`
   仍然读 `False`。留着 `1` 会永远卡在"未完成初始化"，所有指令回 `-14`。
   配置在 `scripts/config/1_lifting_motor_config.json`（**只读带电机号前缀的那个**）。
2. **别在初始化过程中发位置指令**。服务回调第一行 `self.mode = req.mode` 会把 mode
   改掉，初始化循环的条件 `if self.mode == 1` 就永久失效，之后全部 `-14`。
   补救：发 `{val: 0, mode: 1}` 重新触发。`initMode: 0` 时不会碰到这个坑。
3. **`Unable to communicate with master!` 是 roscore 没起**，不是服务名或参数错。
4. **每次上电先降到底再 `mode:-6` 清零**。整机断电后驱动器多圈计数从 0 重新开始，
   物理位置不动 —— 上电读 0 并不代表在底部（实测 150mm 处断电，上电读 0，往下走 150mm 才到底）。

---

## 二、启动后必须做的一件事：给初始位姿

AMCL 每次启动都从 `(0,0,0)` 开始，粒子撒错位置。

在 rviz 里点 **2D Pose Estimate**，在地图上按住往车头方向拖一下，让绿色点云和地图墙线重合。

> 判定标准：`/scan` 的红点和地图黑线贴合。差 10cm 以上就重新给一次。

---

## 三、跑任务（三步）

```bash
# 1. 选点：在 rviz 里用 Publish Point 点地图
python3 ~/iqr/mission.py pick --name m1

#    点两下 = 一段「导航去 + 倒车回」，朝向自动算
#    要点一下生成一段平移：
python3 ~/iqr/mission.py pick-shift --name m1

# 2. 检查选得对不对
python3 ~/iqr/mission.py show --name m1

#    点错了撤掉
python3 ~/iqr/mission.py undo --name m1

# 3. 执行
python3 ~/iqr/mission.py run --name m1 --dry-run   # 先看计划，不动车
python3 ~/iqr/mission.py run --name m1             # 真跑（5 秒倒计时，Ctrl+C 停）
```

**选的点会在 rviz 里实时显示**：蓝球=起点，橙球=终点，蓝线=路径，橙方块=平移目标。
（今晚已给 `slam.rviz` 加了 `MissionPoints` 显示项，话题 `/mission_points`，默认开启。）

---

## 四、首次上车建议顺序

不要一上来就整条任务跑。按这个顺序：

| 步骤 | 命令 | 看什么 |
|---|---|---|
| 1 | `mission.py run --name m1 --dry-run` | 打印的计划和你设想的一致吗 |
| 2 | 只留一段往返的任务，真跑 | 去程到位、record 存盘、倒车是否回得来 |
| 3 | 再加一段平移 | 平移方向对不对（`+` 应该是往左挪） |
| 4 | 完整任务 | 段与段之间衔接是否顺畅 |

倒车速度觉得快就降：`mission.py run --name m1 --speed 0.12`。

---

## 五、今晚改了什么（明天别惊讶）

### 导航占地（这是能让 1m 通道跑通的关键）

| 项 | 旧 | 新 |
|---|---|---|
| footprint 宽 | 0.80m | **0.55m**（Y ±0.275） |
| footprint 长 | 1.00m | 0.81m |
| inflation_radius | 0.6 | **0.35** |

依据：底盘实测 **长 0.760 × 宽 0.503 × 高 0.879**。箱体（宽 0.757）是撑大 footprint 的元凶，已按拆除处理。
宽度按车主要求取 0.55m（比实测底盘宽 0.503 留 2.5cm/侧），长度仍按 0.81m。

**1m 通道每侧余量：10cm → 22.5cm。**

### 模型

四个 xacro 全部统一成 **11 link 纯底盘**：base_link + 4 轮 + 4 转向轮 + 雷达 + 前视相机。
箱体 `box_link`、升降柱 `lifting_link`、顶视相机 `top_camera_link`、机械臂全部移除。
原文件都有 `.bak.<时间戳>` 备份。

`C2165/meshes/base_link_chassis.STL` 是新裁的纯底盘 mesh（43MB），`c2165.SLDASM.urdf` 已指过去。

### 修掉的两个坑

1. **`robot_down.sh` 原来不杀 `fuse` 会话** → 融合节点会残留，下次启动混乱。已补会话清理 + `pkill odom_fusion`。
2. **`start_rviz.sh` 原来用点云配置** `display_point_cloud_ROS1.rviz`，那份只有 Grid + PointCloud2，**地图都不显示**，没法选点。已改成导航用的 `slam.rviz`。

### 倒车走直线（retrace.py）

原来 B→A 倒车会先拐一下。原因不是控制律，是**末点比车的真实停车位置早 15cm**
（纵向 +9cm、横向 −12cm）：采点是 10cm 一步，move_base 报成功后车还在刹车，
再加上最后那一下停车小动作。倒车前视只有 0.3m，15cm 就被放大成 21° 的偏角。

| 改法 | 效果（离线验证，用实车录的那条轨迹） |
|---|---|
| 录完补停车点（到位后多采 0.8s，末点=真实停车位姿） | 起步偏角 16.6° → 消除斜追 |
| 贴线跟踪（`--straight auto`，目标钉在拟合直线上） | 摆头 14.6° → 6.6° |
| 两个一起 | 起步偏角 2.6°、全程横向 0.4cm |

`retrace.py show` 现在会打「直线度」，偏离 ≤8cm 且弯曲系数 ≤1.05 就自动贴线；
弯道轨迹自动退回按点跟踪，不用手动切。验证脚本 `~/iqr/verify_straight.py`。

### 正交模式：直行 / 后退 / 横移（mission.py）

`pick` 走 move_base，两点一斜车就跟着拐。新加一组命令，把路线拆成三种基本
动作，车头全程锁在道路轴向上：

```bash
python3 ~/iqr/mission.py pick-axis --name loop1        # 点两点定义道路正方向
python3 ~/iqr/mission.py pick-sweep --name loop1       # 点一次 A，之后无限点下去
python3 ~/iqr/mission.py pick-rect --name loop1        # 一次一段：A、B、C 三下
python3 ~/iqr/mission.py pick-rect-shift --name loop1  # 点一下：纯横移
```

`pick-sweep` 是扫道主力，**段数不限**：

```
A、B、C  -> 第 1 段：A 导航到 B、倒回 A、横移到 C
D、E     -> 第 2 段：C 导航到 D、倒回 C、横移到 E
F、G     -> 第 3 段：E 导航到 F、倒回 E、横移到 G ...
```

起点自动接上一段落点，中途退出再进来也能接着排，不会把字母点乱。

`pick-rect` 生成的是 **往返换道**：

```
A ──① 导航 u──> B
↑                │
└──② 倒车 u──────┘
│
└──③ 横移 v──> C
```

① A→B 走 **move_base 导航**（能绕障碍，终点朝向锁轴向）；② 倒回 A、
③ 横移换道走闭环，不经导航。车停在 C，车头朝向前后不变。下一段接着
从 C 走，「导航 -> 后退 -> 横移」反复循环就是扫道。

倒车距离取导航**实际走了多远**，所以导航停早停晚都回得到 A。不想走
导航加 `--no-nav`，A→B 退回闭环直行（更直，但不避障）。

| 控制量 | 值 |
|---|---|
| 角速度上限 | 0.15 rad/s（≈8.6°/s） |
| 横向纠偏转头角 | ≤6° 截断 |
| 起步歪 >12° | 报错停，让你摆车，不自动甩 |

不录轨迹、不调 retrace：A→B 交给 move_base，倒车和横移用 odom 闭环。
车头全程不动。
验证脚本 `~/iqr/verify_rect.py`（10 组，最大歪头 8°，终点横偏 ≤2cm）。

### 倒车停在哪（到点精度）

倒车是朝轨迹首点做绝对位置闭环，不是走固定米数，所以模板短一点不影响终点。
真正决定停在哪的是 `--stop-dist`，原来默认 **0.30** —— 等于每次倒车都在离
起点 30cm 处报到位，紧接着的平移就从那个偏了 30cm 的位置起算。

| 配置 | 实际停在离起点 |
|---|---|
| 旧：0.30，不减速 | 27.5cm |
| 现用：0.10 + 末段 0.5m 线性减速 | **9.5cm** |

同时贴线模式的到点判定改成看**沿轨迹方向的投影**。只用直线距离的话，车横向
偏 15cm 时这个距离最小也就 15cm，容差收到 10cm 就永远降不下去，车会顺着线
一直往外倒。验证脚本 `~/iqr/verify_reverse_stop.py`。

`mission.py` 倒车结束会打 `倒车结束，距设定起点 0.09m`，超过 30cm 转 warn。

### 横移 90°（以前只能走 82°）

查驱动 `ranger_messenger.cpp` / `ranger_params.hpp`：

```
linear.y != 0                        -> PARALLEL（和 linear.x 无关）
steer = atan(vy / vx)，上限 1.570 rad = 89.95°
RangerMiniV2Params::max_steer_angle_parallel = 1.570
```

`linear.x` 只参与算舵角，给 0.2mm/s 就够。旧代码里 `SHIFT_MAX_ANGLE = 82`
是脚本自己卡的，1.83m 的纯侧移因此多走 25cm 纵向；现在落在 89.93°，
纵向只多 0.2cm。顺带 obliqued 方向（>82°）也不再被截断。

实车核对脚本：`python3 ~/iqr/test_shift90.py --side both --dist 0.30`
（会真的动车，30cm，低速；`--check` 只看不动）。

### rviz

`slam.rviz` 加了一个 `rviz/MarkerArray` 显示，话题 `/mission_points`，名字 `MissionPoints`。备份在同目录 `.bak.<时间戳>`。

---

## 六、出问题怎么回退

| 症状 | 处理 |
|---|---|
| `can0` 不存在 / `state DOWN` | 跑一次 `rosrun ranger_bringup setup_can2usb.bash`，再 `ip link show can0` 确认 `state UP` |
| 底盘不动、`/ranger_base_node` 缺失 | 先查 CAN（上面一条），再看 `tmux attach -t nav` 的报错 |
| `/odom` 有两个发布者 | rf2o 没让出话题。`robot_down.sh` 后重跑 `robot_up.sh`，别手敲 `open_lidar.launch` |
| 车不动、move_base 报 `No valid plan` | 检查 footprint 是否被老进程覆盖：`~/iqr/robot_up.sh status`，必要时 `robot_down.sh` 再 `robot_up.sh` |
| `/odom` 没数据 | 融合节点挂了。`rosnode list \| grep odom_fusion`，没的话看 tmux 会话 `fuse` 的报错 |
| 定位乱跳 | 重新给 2D Pose Estimate。还跳就 `FUSE=0` 退回原厂看是不是融合的问题 |
| 倒车段撞墙 | 降低 `--speed`，或加 `--safe-dist 0.45` 让安全框更保守 |
| 倒车还是先拐一下 | `retrace.py show --name <段名>` 看「直线度」。若不是直线（>8cm）说明这条轨迹确实有弯，属正常；要强制贴线加 `--straight on` |
| 倒车停在离起点几十厘米 | 看日志 `倒车结束，距设定起点 X.XXm`。确认 `--stop-dist` 是 0.10（`mission.py` 里 `REVERSE_STOP_DIST`），别被老进程的 0.30 顶上 |
| 平移落点总往前偏 | 先跑 `test_shift90.py --side both --dist 0.30` 看实测角。若实测角明显小于 89.9°，说明这台车固件的舵角被截了，把 `SHIFT_VX_MIN` 按实测回填 |
| 升降柱服务返回 `-14` | 初始化没完成（`initState: False`）。确认 `1_lifting_motor_config.json` 的 `initMode` 是 0，再发 `{val:0, mode:1}` 重触发 |
| 升降柱返回 0/-1 但电机不动 | `backSpeed` 恒 0、电流 0.1A → 驱动器没收到指令，查 `notes.md` 里 `MotorSetPosCtrl`（寄存器 `0x0002 = 0xD0`）那条 |
| 一切都不对 | `~/iqr/robot_down.sh` 然后 `FUSE=0 ~/iqr/robot_up.sh`，回到原厂纯激光 |

---

## 七、如果要重建地图

footprint 改了**不影响已有地图**，老地图可以继续用。

真要重建（环境变了才需要）：

```bash
# 0. 底盘 CAN（推车/遥控要用底盘，必须通）
rosrun ranger_bringup setup_can2usb.bash
# 注意：建图不能用 robot_up.sh，它把 scan_topic 指到 /scan_filtered，
# 而 gmapping 读 /scan。建图走原厂默认参数：
roslaunch ranger_bringup open_lidar.launch
roslaunch ranger_bringup ranger_mini_v2.launch   # 底盘，遥控用
roslaunch ranger_bringup gmapping.launch
roslaunch ranger_bringup scan_full.launch    # 可选，/scan_full 全向扫描
# rviz 里走一圈，然后：
rosrun map_server map_saver -f ~/iqr/map_new
```

建完把 `map_new.pgm` / `map_new.yaml` 放进 map_server 的加载路径，再改 launch 里的地图名。

建图期间底盘同样要通（`setup_can2usb.bash` + `ranger_mini_v2.launch`），建图要用遥控或导航推着车走：

```bash
roslaunch ranger_bringup ranger_mini_v2.launch     # 单独起底盘，用来遥控
```

建完图记得 `robot_down.sh` 再 `robot_up.sh` 一次，别让建图那套参数留在跑（gmapping 发的 `map→odom` 会跟 amcl 抢）。

---

## 八、还没验证的部分（明天会知道的）

1. 融合节点在**运动状态**下的表现：打滑实际多少、转弯时 `k_yaw=0.50` 够不够快
2. `mission.py` 的**完整真车链路**：record 与 goal 的时序、倒车段衔接
3. 横移纠偏在**倒车语境**下的方向符号（日志里 `+8cm` 应该是往左挪）
4. PARALLEL → DUAL_ACKERMAN 的模式切换延迟
5. **倒车直线度只在离线仿真里验过**（`verify_straight.py`）。实车要看的是：
   `补停车点：末点前移 XX cm` 这行有没有出现、倒车起步还有没有那一下拐
6. **横移 89.93° 只有代码依据，没实测**（ROS 已关，没法跑）。下次上电先跑
   `test_shift90.py --side both --dist 0.30`，看实测角是不是真的到 89~90°

前三条都在日志里能看到，跑的时候留意 tmux 会话 `fuse` 和 `nav`。

---

## 九、文件位置

```
~/iqr/
├── robot_up.sh          启动（FUSE 开关）
├── robot_down.sh        停止
├── start_rviz.sh        单独开 rviz（已修成 slam.rviz）
├── mission.py           任务编排 + 选点        ★ 明天主要用这个
├── retrace.py           record / forward / reverse
├── odom_fusion.py       底盘 + rf2o 融合
├── side_move.py         定距横移
├── nav_lateral_guard.py 横移看门狗
├── scan_median_filter.py 激光中值滤波
├── notes.md             mission.py 详细手册 + 升降柱排查记录
├── STARTUP.md           本文件
├── verify_*.py          离线验证（不连车就能跑）
└── mission_<name>.json  任务文件
    traj_<name>.json     轨迹文件
```

改过的远端原厂文件（都有 `.bak.<时间戳>` 备份）：

```
ranger_bringup/param/4wd/costmap_common_params.yaml   footprint / inflation_radius
ranger_bringup/launch/open_lidar.launch               scan_topic / rf2o 参数
ranger_bringup/rviz/slam.rviz                         + MissionPoints 显示
C2165/urdf/c2165.SLDASM.urdf                          指向纯底盘 mesh
split_aloha_mid_360/urdf/*.xacro                      四个入口全改 11 link
```
