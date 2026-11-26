'''
Author: Mr_Yao 2316718372@qq.com
Date: 2025-04-15 16:03:40
LastEditors: Mr_Yao 2316718372@qq.com
LastEditTime: 2025-05-18 01:14:40
FilePath: /py_mock/service/skill1.py
Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
'''
import time

# 必须定义技能所属设备
EQUIPMENT_NAME = "utils"

# 必须进行技能定义可为空
REMARK="一个定时器延迟程序"

# 必须进行参数定义
PARAMS_DEFINITION = {
    "time": {"type": int, "description": "模拟技能执行的时间（秒）。必须是整数。","min":3,"max":30,"mock":5,"required":True},
    # "dict": {"type": dict, "description": "字典数据","required":True,"mock":{"a":1}},
    # "list": {"type": list, "description": "列表数据","required":True},
    # "bool": {"type": bool, "description": "布尔值","required":True},
    # "float": {"type": float, "description": "浮点数","required":True},
    # "str": {"type": str, "description": "字符串","required":True}
}

# 必须声明结果返回
RESULT_RETURN = {
    "time": {"type": int, "description": "返回执行的时间"}
}

# 必须声明main函数
def main(params: dict,equ_manager,equ_logger,equ_params) -> None:

    # 如果参数校验通过，继续执行主程序逻辑
    # 模拟技能执行指定时间
    # equ_logger.info('一条节点执行信息')
    # equ_logger.warning('一条节点执行信息')
    # equ_logger.debug('一条节点执行信息')
    # equ_logger.critical('一条节点执行信息')
    # equ_logger.error('一条节点执行信息')
    # equ_logger.info('一条节点执行信息')

    print(params)

    # 执行循环
    for i in range(params['time']):
        equ_logger.warning(f"正在执行消息 {i + 1}/{params['time']}...")
        time.sleep(1)  # 每条消息间隔 1 秒

    # 技能执行成功后调用此函数
    # equ_manager.success()

    res = {
        "time": params['time'],
    }

    # 设置结果的返回
    equ_manager.success(result=res,detail=f"定时{params['time']}秒任务已完成")
    # equ_manager.failed(detail=f"定时{params['time']}秒任务发生错误！")