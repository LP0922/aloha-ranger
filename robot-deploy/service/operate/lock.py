'''
Author: Mr_Yao 2316718372@qq.com
Date: 2025-04-15 18:38:54
LastEditors: Mr_Yao 2316718372@qq.com
LastEditTime: 2025-05-18 01:13:30
FilePath: /py_mock/service/operate/reset.py
Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
'''
from utils.params import equ_params
import time

# 技能所属设必须定义备
EQUIPMENT_NAME = "system"

# 必须进行函数定义可为空
REMARK="程序上锁操作，可为任意字符串"

# 必须进行参数定义
PARAMS_DEFINITION = {
     "lock_key": {"type": str, "description": "锁的名称"},
}

# 必须声明主函数
def main(params,equ_manager,equ_logger,equ_params):   

    # 打印参数
    # print(f"params: {params}")

    # 调用reset方法软件状态重置
    equ_params.lock(params['lock_key']);
    time.sleep(3)
    # 设置状态为空闲
    equ_manager.set_equ_status(status="idle")
