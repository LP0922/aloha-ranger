# -*- coding: utf-8 -*-
"""
1) mode:-6 两个回调：清零后回读状态再判应答（原来按旧缓存判，必然 -1）
2) ModeCtrl 的 mode==-6：清零已由回调完成，这里只退出模式，避免 50Hz 反复写寄存器
"""
import os
import shutil
import time

P = os.path.expanduser('~/cobot_magic/lifting_ws/src/lifting_ctrl/scripts/lifting_ctrl_service_node.py')
bak = P + '.bak.' + time.strftime('%m%d%H%M%S')
s = open(P, encoding='utf-8').read()

# ---- 回调 1（12 空格缩进） ----
old1 = """            elif(req.mode == -6):
                if(self.target_speed ==0 ):
                    self.ctrl.MotorClearPosZero()
                else:
                    resp = -15
                if(abs(self.motor_states.back_pos) <= 1):
                    resp = 1
                else:
                    resp = -1"""
new1 = """            elif(req.mode == -6):
                if(self.target_speed == 0):
                    self.ctrl.MotorClearPosZero()
                    # 补丁 1126：清零后必须回读，否则应答仍按旧 back_pos 判成 -1
                    self.motor_states = self.ctrl.ReadMotorData()
                    if(isinstance(self.motor_states, C_LiftingMotorCtrl.motor_msg)
                       and abs(self.motor_states.back_pos) <= 1):
                        resp = 1
                    else:
                        resp = -1
                else:
                    resp = -15"""

# ---- 回调 2（16 空格缩进） ----
old2 = """                elif(req.mode == -6):
                    if(self.target_speed ==0 ):
                        self.ctrl.MotorClearPosZero()
                    else:
                        resp = -15
                    if(abs(self.motor_states.back_pos) <= 1):
                        resp = 1
                    else:
                        resp = -1"""
new2 = """                elif(req.mode == -6):
                    if(self.target_speed == 0):
                        self.ctrl.MotorClearPosZero()
                        # 补丁 1126：清零后必须回读，否则应答仍按旧 back_pos 判成 -1
                        self.motor_states = self.ctrl.ReadMotorData()
                        if(isinstance(self.motor_states, C_LiftingMotorCtrl.motor_msg)
                           and abs(self.motor_states.back_pos) <= 1):
                            resp = 1
                        else:
                            resp = -1
                    else:
                        resp = -15"""

# ---- ModeCtrl ----
old3 = """        if(self.mode == -6 and self.fps_error <= 1):# -4指令用来运动i电机指定速度
            self.ctrl.MotorClearPosZero()"""
new3 = """        if(self.mode == -6 and self.fps_error <= 1):# 位置清零已由服务回调完成，这里只退出该模式
            # 补丁 1126：原来每轮(50Hz)都重发清零，串口被打满，改为一次性
            self.mode = 0"""

for i, (o, n) in enumerate([(old1, new1), (old2, new2), (old3, new3)], 1):
    c = s.count(o)
    assert c == 1, '第 %d 处锚点匹配数=%d，未修改' % (i, c)

shutil.copy2(P, bak)
s = s.replace(old1, new1).replace(old2, new2).replace(old3, new3)
open(P, 'w', encoding='utf-8').write(s)

print('备份 ->', bak)
print('--- 校验 ---')
s2 = open(P, encoding='utf-8').read()
print('回读后判应答出现次数:', s2.count('清零后必须回读'))
print('ModeCtrl 一次性:', s2.count('位置清零已由服务回调完成'))
print('残余 50Hz 清零:', s2.count('self.mode == -6 and self.fps_error <= 1'))
