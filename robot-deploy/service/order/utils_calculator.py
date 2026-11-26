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
REMARK="计算器"

# 必须进行参数定义
PARAMS_DEFINITION = {
    "a": {"type": float, "description": "第一个数","required":True},
    "operator": {"type": str, "description": "计算规则","required":True,"options":[{"label":"+","value":"+"},{"label":"-","value":"-"},{"label":"*","value":"*"},{"label":"/","value":"/"}], "control": "select","allowDynamicParam": False,},
    "x": {"type": float, "description": "第二个数","required":True}
}

RESULT_RETURN = {
    "result": {"type": float, "description": "result","required":True}
}

# 必须声明main函数
def main(params: dict,equ_manager,equ_logger,equ_params) -> None:


    result = 0
    if params.get("op") == "+":
        result = params.get("a") + params.get("b")
    elif params.get("op") == "-":
        result = params.get("a") - params.get("b")
    elif params.get("op") == "*":
        result = params.get("a") * params.get("b")
    elif params.get("op") == "/":
        result = params.get("a") / params.get("b")

    # 技能执行成功后调用此函数
    equ_manager.success(result=result)   