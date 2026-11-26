#!/bin/bash
F=/home/agilex/cobot_magic/lifting_ws/src/lifting_ctrl/scripts/lifting_motor_ctrl.py

echo "=== 备份 ==="
cp $F /tmp/lifting_motor_ctrl.py.bak.$(date +%Y%m%d_%H%M%S) && echo "已备份"

echo "=== 打补丁：MotorConfigInit 里补上 MotorSetPosCtrl() ==="
/home/agilex/miniconda3/envs/aloha/bin/python - <<'EOF'
p = "/home/agilex/cobot_magic/lifting_ws/src/lifting_ctrl/scripts/lifting_motor_ctrl.py"
src = open(p, encoding="utf-8").read()

old = """    def MotorConfigInit(self):
        # 开启电机
        self.StartCtrlMotor()
        # 电机设置绝对位置模式
        self.MotorSetAbsoluteMode()"""
new = """    def MotorConfigInit(self):
        # 开启电机
        self.StartCtrlMotor()
        # 电机设置绝对位置模式
        self.MotorSetAbsoluteMode()
        # >>> 补丁：切到 PC 串口控制模式（寄存器 0x0002=0xD0），否则驱动器停在外部PLC模式不执行指令
        self.MotorSetPosCtrl()"""

if "self.MotorSetPosCtrl()" in src:
    print("补丁已存在，跳过")
elif old not in src:
    print("!! 未匹配到 MotorConfigInit 原文，未修改")
else:
    open(p, "w", encoding="utf-8").write(src.replace(old, new, 1))
    print("补丁写入成功")
EOF

echo "=== 确认 ==="
grep -n "MotorSetPosCtrl\|MotorSetAbsoluteMode" $F | head -6

echo "=== 重启节点 ==="
tmux kill-session -t lift 2>/dev/null
sleep 2
tmux new-session -d -s lift "source /home/agilex/miniconda3/etc/profile.d/conda.sh && conda activate aloha && source /opt/ros/noetic/setup.bash && source /home/agilex/cobot_magic/lifting_ws/devel/setup.bash && roslaunch lifting_ctrl start_motor.launch > /tmp/lifter_run.log 2>&1"
sleep 10

source /opt/ros/noetic/setup.bash
source /home/agilex/cobot_magic/lifting_ws/devel/setup.bash

echo "=== 重启后状态 ==="
timeout 8 rostopic echo -n1 /lifter_1/LiftMotorStatePub 2>&1 | grep -E "initState|backHeight|backPos|backSpeed|backCurrent|reachTargetPos"

echo "=== 发指令：升到 150mm ==="
timeout 25 rosservice call /lifter_1/LiftingMotorService "{val: 150, mode: 0}" 2>&1 | head -3
sleep 6
echo "=== 指令后状态 ==="
timeout 8 rostopic echo -n1 /lifter_1/LiftMotorStatePub 2>&1 | grep -E "backHeight|backPos|backSpeed|targetHeight|backCurrent|reachTargetPos"
