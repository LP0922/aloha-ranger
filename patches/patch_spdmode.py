#!/usr/bin/env python3
# 补丁：MotorMoveSpd 自动切速度模式，MotorMovePos 自动切位置模式
import shutil
import time

P = '/home/agilex/cobot_magic/lifting_ws/src/lifting_ctrl/scripts/lifting_motor_ctrl.py'
s = open(P, encoding='utf-8').read()
bak = P + '.bak.' + time.strftime('%m%d%H%M%S')
shutil.copy(P, bak)
print('备份:', bak)

# --- 1. MotorMoveSpd 开头加模式检查 ---
old1 = """    def MotorMoveSpd(self, motor_speed:int):
        '''
        830abs电机以指定速度移动
        '''
"""
new1 = old1 + """        if getattr(self, 'cur_ctrl_mode', None) != 'spd':
            self.MotorSetSpdCtrl()
"""
assert s.count(old1) == 1, 'MotorMoveSpd 锚点不唯一'
s = s.replace(old1, new1)

# --- 2. MotorMovePos 开头加模式检查 ---
old2 = """    def MotorMovePos(self, pause:int):
        '''
        运动电机
        '''
"""
new2 = old2 + """        if getattr(self, 'cur_ctrl_mode', None) != 'pos':
            self.MotorSetPosCtrl()
"""
assert s.count(old2) == 1, 'MotorMovePos 锚点不唯一'
s = s.replace(old2, new2)

# --- 3. 两个 Set*Ctrl 记录当前模式 ---
old3 = """        txlist = [self.__motor_id, 0x06, 0x00, 0x02, 0x00, 0xC4]
        rxdata =  self.__deal_data.DealAllData(txlist, 6, True, self.__port_name)"""
new3 = old3 + """
        self.cur_ctrl_mode = 'spd'"""
assert s.count(old3) == 1, 'MotorSetSpdCtrl 锚点不唯一'
s = s.replace(old3, new3)

old4 = """        txlist = [self.__motor_id, 0x06, 0x00, 0x02, 0x00, 0xD0]"""
if s.count(old4) != 1:
    raise SystemExit('MotorSetPosCtrl 锚点不唯一')
idx = s.index(old4)
seg_end = s.index('self.__port_name)', idx) + len('self.__port_name)')
s = s[:seg_end] + "\n        self.cur_ctrl_mode = 'pos'" + s[seg_end:]

open(P, 'w', encoding='utf-8').write(s)
print('补丁写入完成')

# --- 验证 ---
for kw in ["cur_ctrl_mode != 'spd'", "cur_ctrl_mode != 'pos'", "cur_ctrl_mode = 'spd'", "cur_ctrl_mode = 'pos'"]:
    print('  %-32s -> %d 处' % (kw, s.count(kw)))
print('语法检查:')
import py_compile
py_compile.compile(P, doraise=True)
print('  OK')
