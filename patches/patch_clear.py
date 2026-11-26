# -*- coding: utf-8 -*-
"""
修正 830 版 MotorClearPosZero():
  原实现只写 0x4B(单圈)，多圈累计值清不掉 -> back_pos 仍为负几十万 -> 服务返回 -1
  改成与 LiftLimitInit 一致：0x4C(多圈) + 0x4B(单圈)，并回读校验、同步 target
"""
import os
import re
import shutil
import time

P = os.path.expanduser('~/cobot_magic/lifting_ws/src/lifting_ctrl/scripts/lifting_motor_ctrl.py')
bak = P + '.bak.' + time.strftime('%m%d%H%M%S')

old = """    def MotorClearPosZero(self):
        '''
        电机位置清零
        '''
        # 01 06 00 4C 00 00 48 1D #多圈清零
        txlist = [self.__motor_id, 0x06, 0x00, 0x4B, 0x00, 0x00]
        rxdata =  self.__deal_data.DealAllData(txlist, 6, True, self.__port_name)
        print(self.__motor_id, " 号电机进行清零指令，注意这个指令失电失效，每次上电初始化都会执行")
        if isinstance(self.__motor_msgs, self.motor_msg):
            if(self.__motor_msgs.back_pos == 0):
                return True
        else: return False"""

new = """    def MotorClearPosZero(self):
        '''
        电机位置清零（多圈 + 单圈，与 LiftLimitInit 保持一致）
        >>> 补丁 1126：原实现只写 0x4B(单圈)，多圈累计值仍在，back_pos 不会归零
        '''
        # 先清多圈 0x4C，再清单圈 0x4B
        for reg in (0x4C, 0x4B):
            txlist = [self.__motor_id, 0x06, 0x00, reg, 0x00, 0x00]
            self.__deal_data.DealAllData(txlist, 6, True, self.__port_name)
        self._target_height = 0
        self.__motor_msgs = self.ReadMotorData()
        print(self.__motor_id, " 号电机进行清零指令(多圈+单圈)，注意这个指令失电失效，每次上电初始化都会执行")
        if isinstance(self.__motor_msgs, self.motor_msg):
            return (self.__motor_msgs.back_pos == 0)
        return False"""

s = open(P, encoding='utf-8').read()
assert s.count(old) == 1, '锚点匹配数=%d，未修改' % s.count(old)

shutil.copy2(P, bak)
s = s.replace(old, new)
open(P, 'w', encoding='utf-8').write(s)

print('备份 ->', bak)
# 复核
s2 = open(P, encoding='utf-8').read()
print('0x4C 出现次数:', s2.count('0x00, 0x4C'))
m = re.search(r'def MotorClearPosZero.*?return False', s2, re.S)
print('--- 修改后的方法 ---')
print(m.group(0))
