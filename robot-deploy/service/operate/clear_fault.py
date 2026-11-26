'''
Author: Mr_Yao 2316718372@qq.com
Date: 2025-04-15 18:38:54
LastEditors: Mr_Yao 2316718372@qq.com
LastEditTime: 2025-05-18 01:13:53
FilePath: /py_mock/service/operate/reset.py
Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
'''
from utils.state import clear_fault_info

# 技能所属设必须定义备
EQUIPMENT_NAME = "system"

# 必须进行函数定义可为空
REMARK="程序重置操作"

# 必须进行参数定义
PARAMS_DEFINITION = {
    "manager_name": {"type": str, "description": "设备名称"}
}

# 必须声明结果返回
RESULT_RETURN = {}


# 必须声明主函数
def main(params,equ_manager,equ_logger,equ_params):
    # 打印参数
    # print(f"params: {params}")

    # 获取manager_name参数，如果不存在或为空则设为None（清除所有设备故障）
    manager_name = params.get('manager_name')
    # 调用reset方法软件状态重置
    equ_manager.reset();
    if not manager_name or manager_name.strip() == "":
        manager_name = None
        # 调用clear_fault_info方法软件状态重置
        result = clear_fault_info()
    else:
        result = clear_fault_info(manager_name)
    
    # 根据结果设置设备状态
    if result["success"]:
        
        equ_manager.set_equ_status(status="idle")       
    else:
        error_msg = f"清除故障信息失败: {', '.join(result['errors'])}"