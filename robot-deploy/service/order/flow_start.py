'''
Author: Mr_Yao 2316718372@qq.com
Date: 2025-04-15 16:03:40
LastEditors: Mr_Yao 2316718372@qq.com
LastEditTime: 2025-05-18 01:14:40
FilePath: /py_mock/service/flow_start.py
Description: 启动流程技能 - 调用本地模块启动流程，获取流程状态，判断流程是否结束
'''
import time
import json
from typing import Dict, Any
from utils.flow_executor_manager import flow_executor_manager
from utils.state import release_manager


# 必须定义技能所属设备
EQUIPMENT_NAME = "flow"

# 必须进行技能定义可为空
REMARK="启动流程"

# 参数定义
PARAMS_DEFINITION = {
    "flow_name": {"type": str, "description": "流程名称"},
    "flow_params": {"type": dict, "description": "流程参数", "default": "{}"},
}

# 必须声明结果返回
RESULT_RETURN = {}

# 必须声明main函数
def main(params: dict, equ_manager, equ_logger, equ_params) -> None:
    """
    启动流程并监控执行状态
    
    Args:
        params: 技能参数
        equ_manager: 设备管理器
        equ_logger: 日志记录器
        equ_params: 设备参数
    """
    try:
        # 获取参数
        flow_name = params['flow_name']
        flow_params = params.get('flow_params', {})
        manage = params.get('manage')
        
        # 固定配置
        wait_for_completion = True
        timeout = None  # 无超时
        check_interval = 0.3  # 1秒检查一次
        
        equ_logger.info(f"开始启动流程: {flow_name}")
        equ_logger.info(f"流程参数: {json.dumps(flow_params, ensure_ascii=False)}")
        
        # 1. 启动流程
        start_result = start_flow_local(flow_name, flow_params, equ_logger)
        if not start_result['success']:
            equ_manager.failed(detail=f"启动流程失败: {start_result['detail']}")
            return
        
        equ_logger.info(f"流程启动成功: {flow_name}")
        
        # 2. 等待流程完成
        equ_logger.info(f"开始监控流程执行状态，检查间隔: {check_interval}秒")
        
        start_time = time.time()
        last_status = None
        last_node_status = {}  # 缓存每个节点的状态
        
        while True:
            # 获取流程状态
            status_result = get_flow_status_local(flow_name, equ_logger)
            if not status_result['success']:
                equ_logger.warning(f"获取流程状态失败: {status_result['detail']}")
                time.sleep(check_interval)
                continue
            
            current_status = status_result['data']
            flow_status = current_status.get('status', 'unknown')
            flow_result = current_status.get('result', {})
            
            # 获取当前运行节点信息
            current_node = current_status.get('current_node', 'unknown')
            nodes = current_status.get('nodes', {})
            
            # 检查节点状态变化并记录
            if current_node in nodes:
                node_info = nodes[current_node]
                node_status = node_info.get('status', 'unknown')
                node_feedbacks = node_info.get('execution_info', {}).get('feedbacks', '')
                
                # 构建节点状态标识（只包含状态，不包含可能变化的反馈信息）
                node_status_key = f"{current_node}_{node_status}"
                
                # 检查节点状态是否发生变化
                if node_status_key != last_node_status.get(current_node):
                    if node_status == 'running':
                        equ_logger.info(f"节点 {current_node}：运行中")
                    elif node_status == 'failed':
                        # 记录故障信息
                        equ_logger.error(f"节点 {current_node}：故障 - {node_feedbacks}")
                    elif node_status == 'success':
                        equ_logger.info(f"节点 {current_node}：执行成功")
                    else:
                        equ_logger.info(f"节点 {current_node}：状态 {node_status}")
                    
                    # 更新节点状态缓存
                    last_node_status[current_node] = node_status_key
            
            # 记录流程状态变化
            if last_status != flow_status:
                equ_logger.info(f"流程状态变化: {last_status} -> {flow_status}")
                last_status = flow_status
            
            # 判断流程是否结束
            if is_flow_completed(flow_status):
                end_time = time.time()
                duration = end_time - start_time
                
                equ_logger.info(f"流程执行完成，状态: {flow_status}，耗时: {duration:.2f}秒")
                
                # 构建返回结果
                result = flow_result
                
                # 根据流程状态决定成功或失败
                if flow_status.lower() in ["success", "completed", "finished"]:
                    equ_manager.success(
                        result=result,
                        detail=f"流程 {flow_name} 执行完成，状态: {flow_status}"
                    )
                else:
                    # 流程执行失败，设置为故障状态
                    equ_manager.failed(
                        detail=f"流程 {flow_name} 执行失败，状态: {flow_status}"
                    )
                # 释放管理器
                time.sleep(10)
                release_manager(manage)
                return
            
            # 等待下次检查
            time.sleep(check_interval)
            
    except Exception as e:
        equ_logger.error(f"执行流程启动技能时发生异常: {str(e)}")
        equ_manager.failed(detail=f"执行异常: {str(e)}")
        # 释放管理器
        time.sleep(10)
        release_manager(manage)
        return


def start_flow_local(flow_name: str, flow_params: Dict[str, Any], equ_logger) -> Dict[str, Any]:
    """
    调用本地模块启动流程
    
    Args:
        flow_name: 流程名称
        flow_params: 流程参数
        equ_logger: 日志记录器
        
    Returns:
        启动结果
    """
    try:
        equ_logger.debug(f"调用本地模块启动流程: {flow_name}")
        
        # 使用flow_executor_manager启动流程
        result = flow_executor_manager.start_flow(flow_name, flow_params)
        
        return result
        
    except Exception as e:
        equ_logger.error(f"启动流程本地调用失败: {str(e)}")
        return {
            "success": False,
            "detail": f"本地调用失败: {str(e)}"
        }


def get_flow_status_local(flow_name: str, equ_logger) -> Dict[str, Any]:
    """
    调用本地模块获取流程状态
    
    Args:
        flow_name: 流程名称
        equ_logger: 日志记录器
        
    Returns:
        状态获取结果
    """
    try:
        # 使用flow_executor_manager获取流程状态
        result = flow_executor_manager.get_flow_status(flow_name)
        
        return result
        
    except Exception as e:
        equ_logger.error(f"获取流程状态本地调用失败: {str(e)}")
        return {
            "success": False,
            "detail": f"本地调用失败: {str(e)}"
        }


def is_flow_completed(flow_status: str) -> bool:
    """
    判断流程是否已完成
    
    Args:
        flow_status: 流程状态
        
    Returns:
        是否完成
    """
    # 根据流程状态判断是否完成
    completed_statuses = ["success", "failed", "completed", "finished"]
    return flow_status.lower() in completed_statuses