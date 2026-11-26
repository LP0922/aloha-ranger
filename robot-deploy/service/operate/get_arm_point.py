import random

# 技能所属设必须定义备
EQUIPMENT_NAME = "arm"

# 必须进行函数定义可为空
REMARK="获取机械臂当前笛卡尔坐标位置"

# 必须声明参数定义
PARAMS_DEFINITION = {}

# 必须声明结果返回
RESULT_RETURN = {
    "x": {"type": float, "description": "x坐标"},
    "y": {"type": float, "description": "y坐标"},
    "z": {"type": float, "description": "z坐标"},
    "rx": {"type": float, "description": "rx坐标"},
    "ry": {"type": float, "description": "ry坐标"},
    "rz": {"type": float, "description": "rz坐标"},
}

# 必须声明主函数
def main(params,equ_manager,equ_logger,equ_params):

    # manager = params.get("manager")
    # 打印参数
    # print(f"params: {params}")
    mock_point = {
        "x": random.uniform(0, 100),
        "y": random.uniform(0, 100),
        "z": random.uniform(0, 100),
        "rx": random.uniform(0, 100),
        "ry": random.uniform(0, 100),
        "rz": random.uniform(0, 100)
    }

    # 设置状态为空闲
    equ_manager.set_equ_status(status="idle",result=mock_point)