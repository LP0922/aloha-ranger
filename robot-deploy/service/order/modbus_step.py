'''
Author: Mr_Yao 2316718372@qq.com
Date: 2025-04-15 16:03:40
LastEditors: Mr_Yao 2316718372@qq.com
LastEditTime: 2025-05-18 01:14:05
FilePath: /py_mock/service/skill1.py
Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
'''
import time

# 必须定义技能所属设备
EQUIPMENT_NAME = "modbus_step"

# 必须进行技能定义可为空
REMARK="modbus步骤执行器"

# 必须进行参数定义
PARAMS_DEFINITION = {
        "config":{"type":dict,"description":"modbus配置","required":True},
        "params":{"type":dict,"description":"参数配置","mock":"{}","required":True},
}
# 必须声明main函数
def main(params: dict,equ_manager,equ_logger,equ_params) -> None:

    config = params.get("config")
    params = params.get("params")

    equ_logger.info(f"modbus配置: {config}")
    equ_logger.info(f"参数配置: {params}")

    # 如果参数校验通过，继续执行主程序逻辑
    # 模拟技能执行指定时间
    time.sleep(2)

    # 技能执行成功后调用此函数
    equ_manager.success()