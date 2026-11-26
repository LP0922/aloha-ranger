'''
Author: Mr_Yao 2316718372@qq.com
Date: 2025-04-15 18:38:54
LastEditors: Mr_Yao 2316718372@qq.com
LastEditTime: 2025-05-18 01:13:53
FilePath: /py_mock/service/operate/reset.py
Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
'''

from utils.params import get_base_url
import requests
import time

# 技能所属设必须定义备
EQUIPMENT_NAME = "system"

# 必须进行函数定义可为空
REMARK="调用本地的技能执行"

# 必须进行参数定义
PARAMS_DEFINITION = {
    "skill_name": {"type": str, "description": "技能名称","required":True},
    "params": {"type": dict, "description": "技能参数","mock":{},"required":True},
    "timeout_time": {"type": int, "description": "超时时间","mock":13000,"required":False}
}

# 必须声明结果返回
RESULT_RETURN = {
   
}


# 必须声明主函数
def main(params,equ_manager,equ_logger,equ_params):
    # 打印参数
    # print(f"params: {params}")

    # 调用reset方法软件状态重置
    skill_name = params.get("skill_name")
    params = params.get("params")
    timeout_time = params.get("timeout_time", 13000)
    # 使用统一的base_url配置
    base_url = get_base_url()
    task_id = f"operate_{int(time.time())}"         
    request_data = {"key_name": skill_name, "params": params, "task_id": task_id}

    response = requests.post(f"{base_url}/api/order", json=request_data, timeout=timeout_time)
    if response.status_code == 200:
        result = response.json()
        if result.get("success"):
            return result
        else:
            equ_logger.error(f"技能 {skill_name} 执行失败: {result.get('detail')}")
            equ_manager.set_equ_status(status="idle")
    else:
        equ_logger.error(f"接口调用失败，状态码: {response.status_code}")
        equ_manager.set_equ_status(status="idle")
    # 设置状态为空闲
    # equ_manager.set_equ_status(status="idle")