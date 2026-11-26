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
EQUIPMENT_NAME = "utils"

# 必须进行技能定义可为空
REMARK="库位更新技能"

# 必须进行参数定义
PARAMS_DEFINITION = {
    "location_config": {
        "type": dict,
        "required": True,
        "description": "库位配置"
    },
    "calc":{
        "type": str,
        "required": True,
        "description": "计算方式",
        "mock": "-",
        "options": [
            {"value": "+", "label": "加"},
            {"value": "-", "label": "减"},
            {"value": "*", "label": "乘"},
            {"value": "/", "label": "除"},
            {"value": "=", "label": "等于"}
        ]
    },
    "value": {
        "type": str,
        "required": True,
        "description": "库位值"
    }
}
# 必须声明main函数
def main(params: dict,equ_manager,equ_logger,equ_params) -> None:
    location_config = params.get("location_config")
    value = params.get("value")
    calc = params.get("calc")
    
    location = location_config.get("name")
    location_type = location_config.get("type")
    location_unit = location_config.get("unit")
    
    if location_type == "int":
        value = int(value)
    elif location_type == "float":
        value = float(value)
    elif location_type == "str":
        value = str(value)
    
    old_value = equ_params.get_path(f'/location/{location}/value')

    equ_logger.info(f"库位{location}的旧值为{old_value} {location_unit}")

    if calc == "+":
        value = old_value + value
    elif calc == "-":
        value = old_value - value
    elif calc == "*":
        value = old_value * value
    elif calc == "/":
        value = old_value / value

    equ_params.update_path(f'/location/{location}/value', value)

    new_value = equ_params.get_path(f'/location/{location}/value')

    equ_logger.info(f"库位{location}的新值为{new_value} {location_unit}")

    # 如果参数校验通过，继续执行主程序逻辑
    # 模拟技能执行指定时间
    # time.sleep(3)

    # 技能执行成功后调用此函数
    equ_manager.success()   