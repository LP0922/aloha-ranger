#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from enum import Enum
from typing import Dict, Any, Optional, List
from dataclasses import dataclass
from datetime import datetime
from utils.state import get_all_status
import importlib
import json


class NodeStatus(Enum):
    DEFAULT = "default"
    RUNNING = "running"
    SUCCESS = "success"
    FAILED = "failed"
    PASS = "pass"

@dataclass
class NodeInput:
    data: Dict[str, Any]
    timestamp: datetime

@dataclass
class NodeOutput:
    data: Dict[str, Any]
    timestamp: datetime


@dataclass
class NodeExecutionInfo:
    start_time: Optional[datetime] = None
    end_time: Optional[datetime] = None
    duration: float = 0.0
    inputs: List[NodeInput] = None
    outputs: List[NodeOutput] = None
    feedbacks: str = ""
    
    def __post_init__(self):
        if self.inputs is None:
            self.inputs = []
        if self.outputs is None:
            self.outputs = []

class BaseNode:
    def __init__(self, node_id: str, node_data: Dict[str, Any]):
        self.node_id = node_id
        self.node_data = node_data
        self.status = NodeStatus.DEFAULT
        self.execution_info = NodeExecutionInfo()
        
    def execute(self, context: Dict[str, Any]) -> Dict[str, Any]:
        raise NotImplementedError()
    
    def _parse_flow_params(self, data: Dict[str, Any], context: Dict[str, Any]) -> Dict[str, Any]:
        """
        解析参数中的流程参数（$f类型）
        
        Args:
            data: 原始数据
            context: 节点上下文，包含流程上下文
            
        Returns:
            解析后的数据
        """
        from utils.dynamic_params_parser import DynamicParamsParser
        
        # 创建动态参数解析器实例
        parser = DynamicParamsParser()
        
        # 设置流程上下文
        flow_context = context.get("flow_context", {})
        parser.set_flow_params(flow_context)
        
        # 解析参数
        parsed_data = parser.find_and_replace_dynamic_params(data)
        
        return parsed_data
    
    def add_input(self, data: Dict[str, Any]):
        self.execution_info.inputs.append(NodeInput(data, datetime.now()))
    
    def add_output(self, data: Dict[str, Any]):
        self.execution_info.outputs.append(NodeOutput(data, datetime.now()))
    
    def add_feedback(self, message: str, level: str = "info"):
        timestamp = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
        feedback_entry = f"{timestamp} - {level.upper()} - {message}\n"
        self.execution_info.feedbacks += feedback_entry
    
    def set_feedback(self, message: str, level: str = "info"):
        """特殊处理方法：处理从/status接口返回的详细信息"""
        if message:
            # 如果消息包含换行符，说明是多行详细信息
            if "\n" in message:
                # 直接添加，保持原有格式
                self.execution_info.feedbacks = f"{message}\n"
            else:
                # 单行消息，添加换行符
                self.execution_info.feedbacks = f"{message}\n"
    
    def start_execution(self):
        self.status = NodeStatus.RUNNING
        self.execution_info.start_time = datetime.now()
    
    def finish_execution(self, success: bool = True):
        self.execution_info.end_time = datetime.now()
        if self.execution_info.start_time:
            duration = (self.execution_info.end_time - self.execution_info.start_time).total_seconds()
            self.execution_info.duration = duration
        
        if success:
            self.status = NodeStatus.SUCCESS
        else:
            self.status = NodeStatus.FAILED
    
    def reset(self):
        self.status = NodeStatus.DEFAULT
        self.execution_info = NodeExecutionInfo()

class StartNode(BaseNode):
    def execute(self, context: Dict[str, Any]) -> Dict[str, Any]:
        self.start_execution()
        self.add_feedback("开始节点执行")
        
        # 获取初始参数（从流程启动时传入）
        initial_params = context.get("initial_params", {})
        
        # 获取节点参数（从流程定义中获取）
        node_params = self.node_data.get("params", {})
        
        # 合并参数：初始参数优先，节点参数作为默认值
        merged_params = {**node_params, **initial_params}
        
        if merged_params:
            # 解析流程参数
            parsed_params = self._parse_flow_params(merged_params, context)
            if parsed_params != merged_params:
                self.add_feedback(f"流程参数解析完成，参数已更新")
                self.add_input({"original_params": merged_params})
                self.add_input({"parsed_params": parsed_params})
            
            # 将解析后的参数同时设置为输入和输出
            self.add_input(parsed_params)  # 设置为输入
            self.add_output(parsed_params)  # 设置为输出
            
            result = {"status": "success", "message": "开始节点执行完成", "data": parsed_params}
        else:
            result = {"status": "success", "message": "开始节点执行完成"}
        
        self.finish_execution(True)
        return result

class EndNode(BaseNode):
    def execute(self, context: Dict[str, Any]) -> Dict[str, Any]:
        self.start_execution()
        self.add_feedback("结束节点执行")
        
        # 获取节点参数，优先从skillInfo.params获取，其次从params获取
        skill_info_params = self.node_data.get("skillInfo", {}).get("params", {})
        node_params = self.node_data.get("params", {})
        
        # 合并参数：skillInfo.params优先，node_params作为补充
        params = {**node_params, **skill_info_params}
        
        if params:
            # 解析流程参数
            parsed_params = self._parse_flow_params(params, context)
            if parsed_params != params:
                self.add_feedback(f"流程参数解析完成，参数已更新")
                self.add_input({"original_params": params})
                self.add_input({"parsed_params": parsed_params})
            
            # 提取参数的键值对，只存储key和value
            result_data = {}
            for key, value in parsed_params.items():
                if isinstance(value, dict) and "value" in value:
                    # 如果参数是对象格式，提取value字段
                    result_data[key] = value["value"]
                else:
                    # 如果参数是简单值，直接使用
                    result_data[key] = value
            
            # 将简化的键值对作为输出
            result = {"status": "success", "message": "结束节点执行完成", "data": result_data}
            self.add_output(result_data)
        else:
            result = {"status": "success", "message": "结束节点执行完成"}
        
        self.finish_execution(True)
        return result

class OutputNode(BaseNode):
    def execute(self, context: Dict[str, Any]) -> Dict[str, Any]:
        self.start_execution()
        output_path = self.node_data.get("outputPath", "")
        output_type = self.node_data.get("outputType", "file")
        self.add_feedback(f"执行输出节点: {output_path}, 类型: {output_type}")
        
        # 获取节点参数
        params = self.node_data.get("params", {})
        if params:
            # 解析流程参数
            parsed_params = self._parse_flow_params(params, context)
            if parsed_params != params:
                self.add_feedback(f"流程参数解析完成，参数已更新")
                self.add_input({"original_params": params})
                self.add_input({"parsed_params": parsed_params})
            
            # 将解析后的参数作为输出
            result = {"status": "success", "message": "输出节点执行完成", "data": parsed_params}
            self.add_output(parsed_params)
        else:
            result = {"status": "success", "message": "输出节点执行完成"}
        
        self.finish_execution(True)
        return result

class ConditionNode(BaseNode):
    def execute(self, context: Dict[str, Any]) -> Dict[str, Any]:
        self.start_execution()
        self.add_feedback("执行条件节点")
        
        # 获取节点参数
        params = self.node_data.get("params", {})
        if params:
            # 解析流程参数
            parsed_params = self._parse_flow_params(params, context)
            if parsed_params != params:
                self.add_feedback(f"流程参数解析完成，参数已更新")
                self.add_input({"original_params": params})
                self.add_input({"parsed_params": parsed_params})
            
            # 执行条件判断
            condition_result = self._execute_condition(parsed_params)
            
            # 设置输入和输出
            self.add_input(parsed_params)
            self.add_output({"result": condition_result})
            
            # 确定分支
            branch = "true" if condition_result else "false"
            result = {
                "status": "success", 
                "result": condition_result, 
                "branch": branch,
                "data": {
                    "sourceValue": parsed_params.get("sourceValue"),
                    "operator": parsed_params.get("operator"),
                    "targetValue": parsed_params.get("targetValue"),
                    "result": condition_result
                }
            }
            
            self.add_feedback(f"条件判断结果: {condition_result} (分支: {branch})")
        else:
            result = {"status": "success", "result": True, "branch": "true"}
        
        self.finish_execution(True)
        return result
    
    def _execute_condition(self, params: Dict[str, Any]) -> bool:
        """
        执行条件判断
        
        Args:
            params: 包含sourceValue, operator, targetValue的参数字典
            
        Returns:
            bool: 判断结果
        """
        source_value = params.get("sourceValue")
        operator = params.get("operator", "eq")
        target_value = params.get("targetValue")
        
        self.add_feedback(f"执行条件判断: {source_value} {operator} {target_value}")
        
        # 尝试转换为数字进行比较
        try:
            source_num = float(source_value)
            target_num = float(target_value)
            is_source_numeric = True
            is_target_numeric = True
        except (ValueError, TypeError):
            is_source_numeric = False
            is_target_numeric = False
        
        # 如果两个值都是数字，进行数值比较
        if is_source_numeric and is_target_numeric:
            return self._compare_numeric(source_num, operator, target_num)
        
        # 字符串比较
        source_str = str(source_value)
        target_str = str(target_value)
        return self._compare_string(source_str, operator, target_str)
    
    def _compare_numeric(self, source: float, operator: str, target: float) -> bool:
        """数值比较"""
        if operator == "eq":
            return source == target
        elif operator == "ne":
            return source != target
        elif operator == "gt":
            return source > target
        elif operator == "gte":
            return source >= target
        elif operator == "lt":
            return source < target
        elif operator == "lte":
            return source <= target
        else:
            # 对于数值比较不支持的操作符，转换为字符串比较
            return self._compare_string(str(source), operator, str(target))
    
    def _compare_string(self, source: str, operator: str, target: str) -> bool:
        """字符串比较"""
        if operator == "eq":
            return source == target
        elif operator == "ne":
            return source != target
        elif operator in ["gt", "gte", "lt", "lte"]:
            # 对于数值比较操作符，先尝试转换为数字
            try:
                source_num = float(source)
                target_num = float(target)
                return self._compare_numeric(source_num, operator, target_num)
            except (ValueError, TypeError):
                # 如果转换失败，则进行字符串比较
                if operator == "gt":
                    return source > target
                elif operator == "gte":
                    return source >= target
                elif operator == "lt":
                    return source < target
                elif operator == "lte":
                    return source <= target
        elif operator == "contains":
            return target in source
        elif operator == "not_contains":
            return target not in source
        elif operator == "starts_with":
            return source.startswith(target)
        elif operator == "ends_with":
            return source.endswith(target)
        elif operator == "in":
            try:
                target_array = json.loads(target)
                return isinstance(target_array, list) and source in target_array
            except (json.JSONDecodeError, TypeError):
                return False
        elif operator == "not_in":
            try:
                target_array = json.loads(target)
                return isinstance(target_array, list) and source not in target_array
            except (json.JSONDecodeError, TypeError):
                return True
        else:
            return False

class CustomNode(BaseNode):
    def execute(self, context: Dict[str, Any]) -> Dict[str, Any]:
        self.start_execution()
        skill_name = self.node_data.get("skillInfo", {}).get("name", "")
        params = self.node_data.get("params", {})
        self.add_feedback(f"执行自定义节点: {skill_name}")
        self.add_input({"skill_name": skill_name, "params": params})
        
        # 解析流程参数
        parsed_params = self._parse_flow_params(params, context)
        if parsed_params != params:
            self.add_feedback(f"流程参数解析完成，参数已更新")
            self.add_input({"parsed_params": parsed_params})
        
        # 检查延迟执行设置
        delay_time = self.node_data.get("delay_execution_time", 0)
        if delay_time and delay_time > 0:
            self.add_feedback(f"延迟执行 {delay_time} 秒")
            import time
            time.sleep(delay_time)
        
        result = self._execute_custom_skill(skill_name, parsed_params)
        
        if result.get("status") == "success":
            self.finish_execution(True)
        else:
            self.finish_execution(False)
        
        return result
    
    def _execute_custom_skill(self, skill_name: str, params: Dict[str, Any]) -> Dict[str, Any]:
        import requests
        import time
        from utils.params import get_base_url
        
        try:
            task_id = f"flow_{int(time.time())}"         
            request_data = {"key_name": skill_name, "params": params, "task_id": task_id}
            
            # 获取超时设置
            timeout_time = self.node_data.get("timeout_time", 0)
            if timeout_time and timeout_time > 0:
                self.add_feedback(f"设置超时时间: {timeout_time} 秒")
            else:
                timeout_time = 3000  # 默认30秒
            
            # 使用统一的base_url配置
            base_url = get_base_url()
            
            response = requests.post(f"{base_url}/api/order", json=request_data, timeout=timeout_time)
            if response.status_code == 200:
                result = response.json()
                if result.get("success"):
                    manage = result.get("manage")
                    params["manage"] = manage
                    self.add_feedback(f"技能 {skill_name} 下发成功，开始轮询状态")
                    return self._poll_skill_status(skill_name, task_id, timeout_time, params)
                else:
                    self.add_feedback(f"技能 {skill_name} 下发失败: {result.get('detail')}", "error")
                    return {"status": "failed", "message": result.get("detail", "下发失败")}
            else:
                return {"status": "failed", "message": f"接口调用失败，状态码: {response.status_code}"}
                
        except Exception as e:
            self.add_feedback(f"技能 {skill_name} 执行异常: {e}", "error")
            return {"status": "failed", "message": f"执行异常: {str(e)}"}
    
    def _poll_skill_status(self, skill_name: str, task_id: str, timeout_time: int = 300, params: Dict[str, Any] = None) -> Dict[str, Any]:
        import requests
        import time
        from utils.params import get_base_url
        
        max_poll_time = timeout_time
        poll_interval = 0.3
        poll_count = 0
        
        # 使用统一的base_url配置
        base_url = get_base_url()
        
        self.add_feedback(f"开始轮询状态，最大等待时间: {max_poll_time} 秒")
        
        while poll_count * poll_interval < max_poll_time:
            try:
                # response = requests.get(f"{base_url}/api/status", timeout=10)
                
                # if response.status_code == 200:
                #     status_data = response.json()
                status_data = get_all_status()

                # 优先从params中获取manage参数作为device_name
                device_name = params.get("manage") if params else None
                
                # 如果没有传递manage参数，则动态加载模块获取
                if not device_name:
                    module_name = f"service.order.{skill_name}"
                    module = importlib.import_module(module_name)
                    device_name = module.EQUIPMENT_NAME or "system"
                
                task = status_data.get(device_name, {}).get("task", {})
                if task.get("task_id") == task_id: 
                    task_status = task.get("status")
                    task_detail = task.get("detail")
                    task_result = task.get("result")

                    self.set_feedback(task_detail)

                            
                    if task_status == "success":
                        self.add_output(task_result)
                        return {"status": "success", "message": "执行成功"}

                    elif task_status == "failed":
                        self.add_output(task_result)
                        return {"status": "failed", "message": "执行失败"}

                
                # for device_name, device_status in status_data.items():
                #     task = device_status.get("task", {})
                #     if task.get("task_id") == task_id:
                #         task_status = task.get("status")
                #         self.add_feedback(f"技能 {skill_name} 状态: {task_status}")
                        
                #         if task_status == "success":
                #             return {"status": "success", "message": "执行成功"}
                #         elif task_status == "failed":
                #             return {"status": "failed", "message": "执行失败"}
            
                time.sleep(poll_interval)
                poll_count += 1
                
            except Exception as e:
                time.sleep(poll_interval)
                poll_count += 1
        self.add_feedback(f"执行超时 (超过 {max_poll_time} 秒)",'error')
        return {"status": "failed", "message": f"执行超时 (超过 {max_poll_time} 秒)"}

NODE_TYPES = {
    "start": StartNode,
    "end": EndNode,
    "output": OutputNode,
    "condition": ConditionNode,
    "custom": CustomNode,
} 
