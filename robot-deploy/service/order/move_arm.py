'''
Author: Mr_Yao 2316718372@qq.com
Date: 2025-04-15 16:03:40
LastEditors: Mr_Yao 2316718372@qq.com
LastEditTime: 2025-05-18 01:14:51
FilePath: /py_mock/service/skill1.py
Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
'''
import time
from utils.arm_point_transformation import transform_points_group,transform_single_point
# 技能所属设必须定义备
EQUIPMENT_NAME = "arm"

# 必须进行技能定义可为空
REMARK="将机械臂移动到指定位置"

# 必须进行参数定义
PARAMS_DEFINITION = {
    "manage": {"type": str, "description": "线程服务名称","required":True},
    "points": {"type": dict, "description": "点列表","required":True}
}

# 必须声明结果返回
RESULT_RETURN = {
    "points": {"type": dict, "description": "点列表"}
}
# 必须声明main函数
def main(params: dict,equ_manager,equ_logger,equ_params) -> None:

    manage = params["manage"]
    points = params["points"]

    equ_logger.info(f"manage: {manage}")
    equ_logger.info(f"points: {points}")

    # 将点位组转换为实际点位坐标
    points = transform_points_group(points)
    equ_logger.info(f"points: {points}")
    # 如果参数校验通过，继续执行主程序逻辑
    # 模拟技能执行指定时间
    time.sleep(3)

    res = {
        "manage": manage,
        "points": points
    }

    # 技能执行成功后调用此函数
    equ_manager.success(result=res)