#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import threading
import json
import os
from typing import Dict, Any, Optional
from utils.flow import FlowExecutor, load_flow_from_name
from utils.logger import logger
from utils.node_types import NodeStatus


class FlowExecutorManager:
    """流程执行管理器，用于管理流程的执行状态"""
    
    def __init__(self):
        """初始化流程执行管理器"""
        self._executors: Dict[str, FlowExecutor] = {}
        self._lock = threading.Lock()
    
    def start_flow(self, flow_name: str, initial_params: Dict = None) -> Dict:
        """
        启动流程执行
        
        Args:
            flow_name: 流程名称
            initial_params: 初始参数，传递给开始节点
            
        Returns:
            Dict: 执行结果
        """
        try:
            with self._lock:
                # 如果流程已在运行（包括暂停状态），先停止它
                if flow_name in self._executors:
                    executor = self._executors[flow_name]
                    if executor._running:
                        # 停止当前运行的流程
                        executor.stop()
                        # 等待执行线程结束
                        if hasattr(executor, '_execution_thread') and executor._execution_thread:
                            executor._execution_thread.join(timeout=2.0)
                        # 重置流程状态
                        executor.reset()
                        logger.info(f"流程 '{flow_name}' 已停止并重置，准备重新启动")
                
                # 加载流程
                executor = load_flow_from_name(flow_name)
                
                # 设置初始参数
                if initial_params:
                    executor.set_initial_params(initial_params)
                
                # 启动流程
                if executor.start():
                    self._executors[flow_name] = executor
                    logger.info(f"流程 '{flow_name}' 启动成功")
                    return {
                        "success": True,
                        "detail": f"流程 '{flow_name}' 启动成功"
                    }
                else:
                    return {
                        "success": False,
                        "detail": f"流程 '{flow_name}' 启动失败"
                    }
                    
        except FileNotFoundError:
            return {
                "success": False,
                "detail": f"流程文件 '{flow_name}' 不存在"
            }
        except Exception as e:
            logger.error(f"启动流程 '{flow_name}' 失败: {str(e)}")
            return {
                "success": False,
                "detail": f"启动流程失败: {str(e)}"
            }
    
    def stop_flow(self, flow_name: str) -> Dict:
        """
        停止流程执行
        
        Args:
            flow_name: 流程名称
            
        Returns:
            Dict: 执行结果
        """
        try:
            with self._lock:
                if flow_name not in self._executors:
                    return {
                        "success": False,
                        "detail": f"流程 '{flow_name}' 未在运行"
                    }
                
                executor = self._executors[flow_name]
                if executor.stop():
                    logger.info(f"流程 '{flow_name}' 停止成功")
                    return {
                        "success": True,
                        "detail": f"流程 '{flow_name}' 停止成功"
                    }
                else:
                    return {
                        "success": False,
                        "detail": f"流程 '{flow_name}' 停止失败"
                    }
                    
        except Exception as e:
            logger.error(f"停止流程 '{flow_name}' 失败: {str(e)}")
            return {
                "success": False,
                "detail": f"停止流程失败: {str(e)}"
            }
    
    def pause_flow(self, flow_name: str) -> Dict:
        """
        暂停流程执行
        
        Args:
            flow_name: 流程名称
            
        Returns:
            Dict: 执行结果
        """
        try:
            with self._lock:
                if flow_name not in self._executors:
                    return {
                        "success": False,
                        "detail": f"流程 '{flow_name}' 未在运行"
                    }
                
                executor = self._executors[flow_name]
                if executor.pause():
                    logger.info(f"流程 '{flow_name}' 暂停成功")
                    return {
                        "success": True,
                        "detail": f"流程 '{flow_name}' 暂停成功"
                    }
                else:
                    return {
                        "success": False,
                        "detail": f"流程 '{flow_name}' 暂停失败"
                    }
                    
        except Exception as e:
            logger.error(f"暂停流程 '{flow_name}' 失败: {str(e)}")
            return {
                "success": False,
                "detail": f"暂停流程失败: {str(e)}"
            }
    
    def resume_flow(self, flow_name: str) -> Dict:
        """
        继续流程执行
        支持从恢复状态后继续执行（如果流程未运行但处于暂停状态，会先启动流程）
        
        Args:
            flow_name: 流程名称
            
        Returns:
            Dict: 执行结果
        """
        try:
            with self._lock:
                if flow_name not in self._executors:
                    return {
                        "success": False,
                        "detail": f"流程 '{flow_name}' 未在运行"
                    }
                
                executor = self._executors[flow_name]
                
                # 如果流程未运行但处于暂停状态，先启动流程（用于恢复状态后继续执行）
                if not executor._running:
                    # 检查流程状态，如果是暂停或失败状态，可以继续执行
                    if executor.status not in ["pause", "failed"]:
                        # 如果状态不是暂停或失败，设置为暂停状态
                        executor.status = "pause"
                    
                    # 启动流程但不重置状态，保持已恢复的状态
                    executor._running = True
                    executor._stop_requested = False
                    executor._pause_requested = True  # 保持暂停状态，等待 resume
                    
                    # 初始化执行状态集合（如果还没有）
                    if not hasattr(executor, '_completed_nodes'):
                        executor._completed_nodes = set()
                    if not hasattr(executor, '_failed_nodes'):
                        executor._failed_nodes = set()
                    if not hasattr(executor, '_manually_completed_nodes'):
                        executor._manually_completed_nodes = set()
                    
                    # 初始化执行锁和队列（如果还没有）
                    if not hasattr(executor, '_executing_lock'):
                        executor._executing_lock = threading.Lock()
                    if not hasattr(executor, '_executing_nodes'):
                        executor._executing_nodes = {}
                    
                    # 在新线程中执行流程（从恢复的状态继续）
                    executor._execution_thread = threading.Thread(target=executor._execute_flow)
                    executor._execution_thread.daemon = True
                    executor._execution_thread.start()
                    
                    # 等待一小段时间，确保线程真正启动
                    import time
                    time.sleep(0.1)
                    
                    logger.info(f"流程 '{flow_name}' 已启动（从恢复状态），等待继续执行")
                
                if executor.resume():
                    logger.info(f"流程 '{flow_name}' 继续执行成功")
                    return {
                        "success": True,
                        "detail": f"流程 '{flow_name}' 继续执行成功"
                    }
                else:
                    return {
                        "success": False,
                        "detail": f"流程 '{flow_name}' 继续执行失败，请先修复发生错误的节点！"
                    }
                    
        except Exception as e:
            logger.error(f"继续流程 '{flow_name}' 失败: {str(e)}")
            return {
                "success": False,
                "detail": f"继续流程失败: {str(e)}"
            }
    
    def reset_flow(self, flow_name: str) -> Dict:
        """
        重置流程状态，并释放执行器实例
        
        Args:
            flow_name: 流程名称
            
        Returns:
            Dict: 执行结果
        """
        try:
            with self._lock:
                if flow_name not in self._executors:
                    return {
                        "success": False,
                        "detail": f"流程 '{flow_name}' 未在运行"
                    }
                
                executor = self._executors[flow_name]
                
                # 先停止流程执行
                if executor._running:
                    executor.stop()
                    # 等待执行线程结束
                    if hasattr(executor, '_execution_thread') and executor._execution_thread:
                        executor._execution_thread.join(timeout=2.0)
                
                # 重置流程状态
                executor.reset()
                
                # 从执行器字典中移除，释放实例
                del self._executors[flow_name]
                
                logger.info(f"流程 '{flow_name}' 已重置并释放实例")
                return {
                    "success": True,
                    "detail": f"流程 '{flow_name}' 已重置并释放实例"
                }
                    
        except Exception as e:
            logger.error(f"重置流程 '{flow_name}' 失败: {str(e)}")
            return {
                "success": False,
                "detail": f"重置流程失败: {str(e)}"
            }
    
    def get_flow_status(self, flow_name: str) -> Dict:
        """
        获取流程状态
        
        Args:
            flow_name: 流程名称
            
        Returns:
            Dict: 流程状态信息
        """
        try:
            with self._lock:
                if flow_name not in self._executors:
                    return {
                        "success": False,
                        "detail": f"流程 '{flow_name}' 未在运行"
                    }
                
                executor = self._executors[flow_name]
                status = executor.get_status()
                
                return {
                    "success": True,
                    "detail": "获取流程状态成功",
                    "data": status
                }
                
        except Exception as e:
            logger.error(f"获取流程 '{flow_name}' 状态失败: {str(e)}")
            return {
                "success": False,
                "detail": f"获取流程状态失败: {str(e)}"
            }
    
    def get_all_flow_status(self) -> Dict:
        """
        获取所有流程状态
        
        Returns:
            Dict: 所有流程状态信息
        """
        try:
            with self._lock:
                all_status = {}
                for flow_name, executor in self._executors.items():
                    all_status[flow_name] = executor.get_status()
                
                return {
                    "success": True,
                    "detail": "获取所有流程状态成功",
                    "data": all_status
                }
                
        except Exception as e:
            logger.error(f"获取所有流程状态失败: {str(e)}")
            return {
                "success": False,
                "detail": f"获取所有流程状态失败: {str(e)}"
            }
    
    def get_running_flows(self) -> Dict:
        """
        获取所有被实例化的流程状态（包括已停止、已完成等所有状态的流程）
        
        Returns:
            Dict: 所有被实例化的流程状态信息
        """
        try:
            with self._lock:
                flows_status = {}
                for flow_name, executor in self._executors.items():
                    # 获取所有被实例化的流程状态，不管是否正在运行
                    flows_status[flow_name] = executor.get_status()
                
                return {
                    "success": True,
                    "detail": "获取所有流程实例状态成功",
                    "data": flows_status
                }
                
        except Exception as e:
            logger.error(f"获取流程实例状态失败: {str(e)}")
            return {
                "success": False,
                "detail": f"获取流程实例状态失败: {str(e)}"
            }
    
    def reset_node(self, flow_name: str, node_id: str) -> Dict:
        """
        重置指定流程的指定节点
        
        Args:
            flow_name: 流程名称
            node_id: 节点ID
            
        Returns:
            Dict: 执行结果
        """
        try:
            with self._lock:
                if flow_name not in self._executors:
                    return {
                        "success": False,
                        "detail": f"流程 '{flow_name}' 未在运行"
                    }
                
                executor = self._executors[flow_name]
                result = executor.reset_node(node_id)
                
                if result.get("success"):
                    logger.info(f"流程 '{flow_name}' 的节点 '{node_id}' 重置成功")
                
                return result
                
        except Exception as e:
            logger.error(f"重置节点失败: {str(e)}")
            return {
                "success": False,
                "detail": f"重置节点失败: {str(e)}"
            }
    
    def complete_node(self, flow_name: str, node_id: str, output_data: Dict[str, Any] = None) -> Dict:
        """
        手动完成指定流程的指定节点
        
        Args:
            flow_name: 流程名称
            node_id: 节点ID
            output_data: 可选的输出数据
            
        Returns:
            Dict: 执行结果
        """
        try:
            with self._lock:
                if flow_name not in self._executors:
                    return {
                        "success": False,
                        "detail": f"流程 '{flow_name}' 未在运行"
                    }
                
                executor = self._executors[flow_name]
                result = executor.complete_node(node_id, output_data)
                
                if result.get("success"):
                    logger.info(f"流程 '{flow_name}' 的节点 '{node_id}' 手动完成成功")
                    # 如果流程正在运行，需要触发后续节点的检查
                    if executor._running:
                        # 这里可以触发一个事件来继续执行后续节点
                        # 由于是异步执行，节点完成后会自动检查后续节点
                        pass
                
                return result
                
        except Exception as e:
            logger.error(f"手动完成节点失败: {str(e)}")
            return {
                "success": False,
                "detail": f"手动完成节点失败: {str(e)}"
            }
    
    
    def cleanup_finished_flows(self):
        """清理已完成的流程执行器"""
        with self._lock:
            flows_to_remove = []
            for flow_name, executor in self._executors.items():
                if not executor._running and executor.status in ["success", "failed"]:
                    flows_to_remove.append(flow_name)
            
            for flow_name in flows_to_remove:
                del self._executors[flow_name]
                logger.info(f"清理已完成的流程执行器: {flow_name}")
    
    def export_state(self) -> Dict[str, Any]:
        """
        载出流程状态到 history.json
        忽略运行中的节点，只保存已完成和失败的节点状态
        
        Returns:
            Dict: 执行结果
        """
        try:
            history_path = "public/params/history.json"
            
            # 确保目录存在
            os.makedirs(os.path.dirname(history_path), exist_ok=True)
            
            # 读取现有的 history.json
            if os.path.exists(history_path):
                with open(history_path, 'r', encoding='utf-8') as f:
                    history_data = json.load(f)
            else:
                history_data = {"flow_manager": {}}
            
            # 保存所有流程的状态
            exported_flows = {}
            
            with self._lock:
                for flow_name, executor in self._executors.items():
                    # 获取流程状态
                    status_info = executor.get_status()
                    
                    # 获取运行中的节点ID集合
                    running_nodes = set()
                    if hasattr(executor, '_executing_nodes'):
                        running_nodes = set(executor._executing_nodes.keys())
                    
                    # 获取所有节点的状态，过滤掉运行中的节点
                    nodes_state = {}
                    completed_nodes = []
                    failed_nodes = []
                    
                    for node_id, node in executor.nodes.items():
                        # 跳过运行中的节点
                        if node_id in running_nodes or node.status == NodeStatus.RUNNING:
                            logger.info(f"流程 '{flow_name}' 的节点 '{node_id}' 正在运行，跳过载出")
                            continue
                        
                        # 保存节点状态
                        node_status = status_info.get("nodes", {}).get(node_id, {})
                        nodes_state[node_id] = {
                            "status": node.status.value,
                            "execution_info": node_status.get("execution_info", {})
                        }
                        
                        # 记录已完成和失败的节点
                        if node.status == NodeStatus.SUCCESS:
                            completed_nodes.append(node_id)
                        elif node.status == NodeStatus.FAILED:
                            failed_nodes.append(node_id)
                    
                    # 保存流程上下文（只保存已完成和失败的节点）
                    flow_context = {}
                    for node_id in completed_nodes + failed_nodes:
                        if node_id in executor.flow_context:
                            flow_context[node_id] = executor.flow_context[node_id]
                    
                    # 保存分支属性（只保存已完成和失败的节点）
                    node_branch_attr = {}
                    for node_id in completed_nodes + failed_nodes:
                        if node_id in executor.node_branch_attr:
                            branch_attr = executor.node_branch_attr[node_id]
                            if branch_attr is not None:
                                node_branch_attr[node_id] = branch_attr
                    
                    # 保存来源者信息（只保存已完成和失败的节点）
                    node_trigger_sources = {}
                    for node_id in completed_nodes + failed_nodes:
                        if node_id in executor.node_trigger_sources:
                            trigger_sources = executor.node_trigger_sources[node_id]
                            if trigger_sources:
                                node_trigger_sources[node_id] = list(trigger_sources)
                    
                    # 构建流程状态数据
                    flow_state = {
                        "flow_name": flow_name,
                        "status": executor.status,
                        "completed_nodes": completed_nodes,
                        "failed_nodes": failed_nodes,
                        "flow_context": flow_context,
                        "node_branch_attr": node_branch_attr,
                        "node_trigger_sources": node_trigger_sources,
                        "initial_params": executor.initial_params,
                        "nodes_state": nodes_state
                    }
                    
                    exported_flows[flow_name] = flow_state
                    logger.info(f"流程 '{flow_name}' 状态已载出，已完成节点: {len(completed_nodes)}, 失败节点: {len(failed_nodes)}")
            
            # 更新 history.json
            history_data["flow_manager"] = exported_flows
            
            # 保存到文件
            with open(history_path, 'w', encoding='utf-8') as f:
                json.dump(history_data, f, ensure_ascii=False, indent=2)
            
            logger.info(f"流程状态已成功载出到 {history_path}")
            return {
                "success": True,
                "detail": f"流程状态已成功载出，共 {len(exported_flows)} 个流程",
                "data": {
                    "exported_flows": list(exported_flows.keys()),
                    "total_flows": len(exported_flows)
                }
            }
            
        except Exception as e:
            logger.error(f"载出流程状态失败: {str(e)}")
            return {
                "success": False,
                "detail": f"载出流程状态失败: {str(e)}"
            }
    
    def import_state(self) -> Dict[str, Any]:
        """
        从 history.json 载入流程状态，恢复上一次的流程执行状态
        
        Returns:
            Dict: 执行结果
        """
        try:
            history_path = "public/params/history.json"
            
            # 检查文件是否存在
            if not os.path.exists(history_path):
                return {
                    "success": False,
                    "detail": f"历史状态文件不存在: {history_path}"
                }
            
            # 读取 history.json
            with open(history_path, 'r', encoding='utf-8') as f:
                history_data = json.load(f)
            
            flow_manager_data = history_data.get("flow_manager", {})
            
            if not flow_manager_data:
                return {
                    "success": False,
                    "detail": "历史状态文件中没有流程状态数据"
                }
            
            restored_flows = []
            
            with self._lock:
                for flow_name, flow_state in flow_manager_data.items():
                    try:
                        # 加载流程
                        executor = load_flow_from_name(flow_name)
                        
                        # 恢复初始参数
                        if flow_state.get("initial_params"):
                            executor.set_initial_params(flow_state["initial_params"])
                        
                        # 恢复流程上下文
                        flow_context = flow_state.get("flow_context", {})
                        executor.flow_context.update(flow_context)
                        
                        # 恢复分支属性
                        node_branch_attr = flow_state.get("node_branch_attr", {})
                        for node_id, branch_attr in node_branch_attr.items():
                            if node_id in executor.nodes:
                                executor.node_branch_attr[node_id] = branch_attr
                        
                        # 恢复来源者信息
                        node_trigger_sources = flow_state.get("node_trigger_sources", {})
                        for node_id, trigger_sources in node_trigger_sources.items():
                            if node_id in executor.nodes:
                                executor.node_trigger_sources[node_id] = set(trigger_sources)
                        
                        # 恢复节点状态
                        nodes_state = flow_state.get("nodes_state", {})
                        completed_nodes = set(flow_state.get("completed_nodes", []))
                        failed_nodes = set(flow_state.get("failed_nodes", []))
                        
                        # 恢复每个节点的状态
                        for node_id, node_state in nodes_state.items():
                            if node_id not in executor.nodes:
                                continue
                            
                            node = executor.nodes[node_id]
                            status_str = node_state.get("status", "default")
                            
                            # 设置节点状态
                            if status_str == "success":
                                node.status = NodeStatus.SUCCESS
                                # 恢复执行信息
                                execution_info = node_state.get("execution_info", {})
                                if execution_info:
                                    from datetime import datetime
                                    if execution_info.get("start_time"):
                                        try:
                                            node.execution_info.start_time = datetime.fromisoformat(execution_info["start_time"])
                                        except:
                                            pass
                                    if execution_info.get("end_time"):
                                        try:
                                            node.execution_info.end_time = datetime.fromisoformat(execution_info["end_time"])
                                        except:
                                            pass
                                    node.execution_info.duration = execution_info.get("duration", 0.0)
                                    
                                    # 恢复输入输出数据
                                    if execution_info.get("inputs"):
                                        from utils.node_types import NodeInput
                                        node.execution_info.inputs = []
                                        for input_data in execution_info["inputs"]:
                                            try:
                                                timestamp = datetime.fromisoformat(input_data["timestamp"])
                                                node.execution_info.inputs.append(
                                                    NodeInput(input_data["data"], timestamp)
                                                )
                                            except:
                                                pass
                                    
                                    if execution_info.get("outputs"):
                                        from utils.node_types import NodeOutput
                                        node.execution_info.outputs = []
                                        for output_data in execution_info["outputs"]:
                                            try:
                                                timestamp = datetime.fromisoformat(output_data["timestamp"])
                                                node.execution_info.outputs.append(
                                                    NodeOutput(output_data["data"], timestamp)
                                                )
                                            except:
                                                pass
                                    
                                    node.execution_info.feedbacks = execution_info.get("feedbacks", "")
                                    
                            elif status_str == "failed":
                                node.status = NodeStatus.FAILED
                        
                        # 恢复流程状态
                        saved_status = flow_state.get("status", "default")
                        executor.status = saved_status
                        
                        # 初始化执行状态集合（无论什么状态都需要初始化，以便后续可以继续执行）
                        if not hasattr(executor, '_completed_nodes'):
                            executor._completed_nodes = set()
                        if not hasattr(executor, '_failed_nodes'):
                            executor._failed_nodes = set()
                        if not hasattr(executor, '_manually_completed_nodes'):
                            executor._manually_completed_nodes = set()
                        
                        # 恢复执行状态集合（用于流程继续执行）
                        executor._completed_nodes = completed_nodes.copy()
                        executor._failed_nodes = failed_nodes.copy()
                        # _manually_completed_nodes 不需要恢复，因为手动完成是用户操作
                        
                        # 如果之前是运行状态或暂停状态，恢复后设置为暂停状态，让用户决定是否继续执行
                        # 这样可以避免自动启动流程，让用户有控制权
                        if saved_status in ["running", "pause"]:
                            executor.status = "pause"
                            executor._running = False
                            executor._pause_requested = True
                            
                            logger.info(f"流程 '{flow_name}' 之前是 {saved_status} 状态，恢复后设置为暂停状态，可通过 resume 继续执行")
                        
                        # 将执行器添加到管理器
                        self._executors[flow_name] = executor
                        
                        restored_flows.append(flow_name)
                        logger.info(f"流程 '{flow_name}' 状态已恢复，已完成节点: {len(completed_nodes)}, 失败节点: {len(failed_nodes)}, 当前状态: {executor.status}")
                        
                    except Exception as e:
                        logger.error(f"恢复流程 '{flow_name}' 状态失败: {str(e)}")
                        continue
            
            if not restored_flows:
                return {
                    "success": False,
                    "detail": "没有成功恢复任何流程状态"
                }
            
            logger.info(f"流程状态已成功载入，共恢复 {len(restored_flows)} 个流程")
            return {
                "success": True,
                "detail": f"流程状态已成功载入，共恢复 {len(restored_flows)} 个流程",
                "data": {
                    "restored_flows": restored_flows,
                    "total_flows": len(restored_flows)
                }
            }
            
        except Exception as e:
            logger.error(f"载入流程状态失败: {str(e)}")
            return {
                "success": False,
                "detail": f"载入流程状态失败: {str(e)}"
            }


# 创建全局实例
flow_executor_manager = FlowExecutorManager() 