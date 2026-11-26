import random
from utils.arm_point_transformation import transform_points_group,transform_single_point
# 技能所属设必须定义备
EQUIPMENT_NAME = "arm"

# 必须进行函数定义可为空
REMARK="运行机械臂点位移动"

# 必须声明参数定义
PARAMS_DEFINITION = {
    "p": {"type": dict, "description": "目标点坐标"},
}

# 必须声明结果返回
RESULT_RETURN = {
    "p": {"type": dict, "description": "目标点坐标"},
}

# 必须声明主函数
def main(params,equ_manager,equ_logger,equ_params):
    # 打印参数
    # print(f"params: {params}")
    p = params.get("p")

    # 单个点位转换为实际点位坐标
    p = transform_single_point(p)
    equ_logger.info(f"p: {p}")
    # 设置状态为空闲
    equ_manager.set_equ_status(status="idle",result=p)