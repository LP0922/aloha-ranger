import random

# 技能所属设必须定义备
EQUIPMENT_NAME = "arm"

# 必须进行函数定义可为空
REMARK="获取机械臂当前笛卡尔坐标位置"

# 必须声明参数定义
PARAMS_DEFINITION = {}

# 必须声明结果返回
RESULT_RETURN = {
    "joint1": {"type": float, "description": "x坐标"},
    "joint2": {"type": float, "description": "y坐标"},
    "joint3": {"type": float, "description": "z坐标"},
    "joint4": {"type": float, "description": "rx坐标"},
    "joint5": {"type": float, "description": "ry坐标"},
    "joint6": {"type": float, "description": "rz坐标"},
}

# 必须声明主函数
def main(params,equ_manager,equ_logger,equ_params):
    # 打印参数
    # print(f"params: {params}")
    mock_point = {
        "joint1": random.uniform(0, 100),
        "joint2": random.uniform(0, 100),
        "joint3": random.uniform(0, 100),
        "joint4": random.uniform(0, 100),
        "joint5": random.uniform(0, 100),
        "joint6": 100.11
    }

    # 设置状态为空闲
    equ_manager.set_equ_status(status="idle",result=mock_point)