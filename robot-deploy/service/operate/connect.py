import random

# 技能所属设必须定义备
EQUIPMENT_NAME = "system"

# 必须进行函数定义可为空
REMARK="设备连接程序"

# 必须声明参数定义
PARAMS_DEFINITION = {
    "type": {"type": str, "description": "设备类型"},
    "config": {"type": dict, "description": "设备配置"}
}

# 必须声明结果返回
RESULT_RETURN = {}

# 必须声明主函数
def main(params,equ_manager,equ_logger,equ_params):
    # 打印参数
    # print(f"params: {params}")
    config = params.get("config")
    type = params.get("type")
    name = config.get("name")
    equ_logger.info(f"开始连接设备: {name} {type}")

    if type == "dobot":
        equ_manager.set_equ_status(status="idle",result=config)
    elif type == "modbusTCP":
        equ_manager.set_equ_status(status="idle",result=config)
    elif type == "modbusRTU":
        equ_manager.set_equ_status(status="idle",result=config)
    else:
        equ_manager.set_equ_status(status="failed",message=f"设备类型不存在: {type}")
