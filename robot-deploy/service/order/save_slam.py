'''
Author: Mr_Yao 2316718372@qq.com
Date: 2025-04-15 16:03:40
LastEditors: Mr_Yao 2316718372@qq.com
LastEditTime: 2025-05-18 01:14:51
FilePath: /py_mock/service/skill1.py
Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
'''
import time

# 技能所属设必须定义备
EQUIPMENT_NAME = "ros"

# 必须进行技能定义可为空
REMARK="模拟保存地图"

# 必须进行参数定义
PARAMS_DEFINITION = {
    "map_name": {"type": str, "description": "保存地图的名称","required":True},
    "cmd": {"type": str, "description": "保存地图的命令","required":True},
    # "dict": {"type": dict, "description": "字典数据","required":True,"mock":{"a":1}},
    # "list": {"type": list, "description": "列表数据","required":True},
    # "bool": {"type": bool, "description": "布尔值","required":True},
    # "float": {"type": float, "description": "浮点数","required":True},
    # "str": {"type": str, "description": "字符串","required":True}
}
# 必须声明main函数
def main(params: dict,equ_manager,equ_logger,equ_params) -> None:


    # 如果参数校验通过，继续执行主程序逻辑
    # 模拟技能执行指定时间
    time.sleep(3)


    # 技能执行成功后调用此函数
    equ_manager.success(result=params)   
    # equ_manager.failed('故障信息')   