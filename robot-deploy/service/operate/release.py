'''
Author: Mr_Yao 2316718372@qq.com
Date: 2025-01-15 18:38:54
LastEditors: Mr_Yao 2316718372@qq.com
LastEditTime: 2025-01-15 18:38:54
FilePath: /py_workstation_app/service/operate/release_non_running.py
Description: 释放所有不在运行中的设备实例，system除外
'''
from utils.state import release_non_running_managers, get_manager_count

# 技能所属设备必须定义
EQUIPMENT_NAME = "system"

# 必须进行函数定义可为空
REMARK = "释放所有不在运行中的设备实例，system除外"

# 必须进行参数定义
PARAMS_DEFINITION = {}

# 必须声明结果返回
RESULT_RETURN = {
    "success": {"type": bool, "description": "操作是否成功"},
    "released_devices": {"type": list, "description": "成功释放的设备列表"},
    "skipped_devices": {"type": list, "description": "跳过的设备列表（运行中的设备）"},
    "errors": {"type": list, "description": "错误信息列表"},
    "before_count": {"type": int, "description": "释放前的设备实例数量"},
    "after_count": {"type": int, "description": "释放后的设备实例数量"}
}

# 必须声明主函数
def main(params, equ_manager, equ_logger, equ_params):
    """
    释放所有不在运行中的设备实例，system除外
    
    运行中的设备状态包括：busy、failed
    非运行中的设备状态包括：idle
    """
    
    # 记录释放前的设备实例数量
    before_count_info = get_manager_count()
    before_count = before_count_info["total_count"]
    
    # equ_logger.info(f"开始释放非运行中设备实例，当前设备实例数量: {before_count}")
    # equ_logger.info(f"当前设备列表: {before_count_info['device_names']}")
    
    # 调用释放非运行中设备实例的函数
    result = release_non_running_managers()
    
    # 记录释放后的设备实例数量
    after_count_info = get_manager_count()
    after_count = after_count_info["total_count"]
    
    # 记录操作结果
    # equ_logger.info(f"释放操作完成:")
    # equ_logger.info(f"  - 成功释放设备: {result['released_devices']}")
    # equ_logger.info(f"  - 跳过设备: {[item['device'] for item in result['skipped_devices']]}")
    # equ_logger.info(f"  - 释放前设备数量: {before_count}")
    # equ_logger.info(f"  - 释放后设备数量: {after_count}")
    
    if result["errors"]:
        equ_logger.error(f"释放过程中出现错误: {result['errors']}")
    
    # 构建返回结果
    return_result = {
        "success": result["success"],
        "released_devices": result["released_devices"],
        "skipped_devices": result["skipped_devices"],
        "errors": result["errors"],
        "before_count": before_count,
        "after_count": after_count
    }
    
    # 根据结果设置设备状态
    if result["success"]:
        equ_manager.set_equ_status(status="idle",result=return_result)
    else:
        equ_manager.set_equ_status(status="idle",result=return_result,code="1103")

