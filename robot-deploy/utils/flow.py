#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import json
import time
import threading
import os
from typing import Dict, List, Optional, Any, Set
from datetime import datetime
import logging
from collections import defaultdict, deque
from enum import Enum
from queue import Queue

from utils.node_types import NODE_TYPES, BaseNode, NodeStatus, ConditionNode, StartNode, EndNode

# 配置日志
logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)

class NodeType(Enum):
    """节点类型枚举"""
    START = "开始"           # 开始节点
    SWITCH_BRANCH = "切换分支"  # 判断节点
    PARALLEL_BRANCH = "并行分支"  # 非判断节点下有多个输出线
    MERGE_BRANCH = "合并分支"    # 有多个输入端且没有一条是来源于判断节点
    CONVERGE_BRANCH = "汇合分支"  # 有多个输入端且有一条是来源于判断节点
    END = "结束"            # 结束节点

class FlowExecutor:
    """新的流程图执行器 - 支持节点类型分类和执行策略"""
    
    def __init__(self, flow_data: Dict):
        """
        初始化流程执行器
        
        Args:
            flow_data: 流程数据字典
        """
        self.flow_data = flow_data
        self.flow_name = flow_data.get("name", "unknown")
        self.elements = flow_data.get("flow", {}).get("elements", [])

        # 执行状态
        self.status = "default"
        self.current_node_id = None
        
        # 节点映射
        self.nodes: Dict[str, BaseNode] = {}
        self.edges: Dict[str, Dict] = {}
        self.start_node = None
        self.end_nodes = []  # 支持多个结束节点
        
        # 节点依赖关系
        self.node_dependencies: Dict[str, Set[str]] = defaultdict(set)  # 节点的前置依赖
        self.node_successors: Dict[str, Set[str]] = defaultdict(set)    # 节点的后继节点
        self.node_trigger_sources: Dict[str, Set[str]] = defaultdict(set)  # 节点的来源者（触发执行的节点）
        
        # 流程上下文 - 存储所有节点的输入输出数据
        self.flow_context: Dict[str, Dict[str, Any]] = {}
        
        # 初始参数 - 传递给开始节点的参数
        self.initial_params: Dict[str, Any] = {}
        
        # 控制标志
        self._running = False
        self._stop_requested = False
        self._pause_requested = False
        self._lock = threading.Lock()  # 必须先定义 _lock
        self._pause_lock = threading.Condition(self._lock)  # 用于暂停/继续的锁
        
        # 分支属性 - 记录每个节点所属的分支（用于区分汇合节点）
        # None表示不属于任何分支，字符串表示所属的分支标识（格式：switch_node_id:branch_name）
        self.node_branch_attr: Dict[str, Optional[str]] = {}
        
        # 节点等待的依赖计数 - 用于合并节点判断是否所有输入都到达
        self.node_waiting_deps: Dict[str, Set[str]] = {}  # 节点ID -> 等待的依赖节点集合
        
        # 节点类型缓存
        self._node_types: Dict[str, NodeType] = {}
        
        # 用于手动触发节点执行的队列（在流程运行时使用）
        self._manual_ready_queue: Optional[Queue] = None
        # 用于存储手动完成的节点（用于在执行线程中识别）
        self._manually_completed_nodes: Set[str] = set()
        # 执行状态集合（在流程运行时使用）
        self._completed_nodes: Set[str] = set()  # 已完成的节点
        self._failed_nodes: Set[str] = set()  # 失败的节点
        self._executing_nodes: Dict[str, threading.Thread] = {}  # 正在执行的节点
        self._executing_lock: Optional[threading.Lock] = None  # 执行锁
        
        # 构建流程图
        self._build_flow_graph()
        self._build_dependency_graph()
        self._classify_node_types()
        
        # 初始化所有节点的分支属性为None
        for node_id in self.nodes.keys():
            self.node_branch_attr[node_id] = None
            # 初始化等待的依赖为所有前置依赖
            self.node_waiting_deps[node_id] = self.node_dependencies[node_id].copy()
    
    def set_initial_params(self, params: Dict[str, Any]):
        """
        设置初始参数，这些参数将传递给开始节点
        
        Args:
            params: 初始参数字典
        """
        self.initial_params = params
        logger.info(f"设置流程初始参数: {params}")
    
    def _build_flow_graph(self):
        """构建流程图结构"""
        for element in self.elements:
            if element.get("type") in NODE_TYPES:
                node_id = element["id"]
                node_data = element.get("data", {})
                # 从element的type字段获取节点类型
                element_type = element.get("type")
                
                node_class = NODE_TYPES[element_type]
                self.nodes[node_id] = node_class(node_id, node_data)
                
                # 识别开始和结束节点
                if element_type == "start":
                    self.start_node = node_id
                elif element_type == "end":
                    self.end_nodes.append(node_id)
                    
            elif element.get("type") == "smoothstep":
                edge_id = element["id"]
                self.edges[edge_id] = element

    def _build_dependency_graph(self):
        """构建节点依赖关系图"""
        # 初始化依赖关系
        for edge_id, edge in self.edges.items():
            source = edge.get("source")
            target = edge.get("target")
            
            if source and target:
                # 添加依赖关系：target 依赖于 source
                self.node_dependencies[target].add(source)
                # 添加后继关系：source 的后继是 target
                self.node_successors[source].add(target)
        
        logger.info(f"构建依赖关系完成: {len(self.node_dependencies)} 个节点有依赖")
    
    def _classify_node_types(self):
        """分类所有节点的类型"""
        for node_id in self.nodes.keys():
            node_type = self._get_node_type(node_id)
            self._node_types[node_id] = node_type
            logger.info(f"节点 {node_id} 分类为: {node_type.value}")
    
    def _get_node_type(self, node_id: str) -> NodeType:
        """
        获取节点的类型
        
        Args:
            node_id: 节点ID
            
        Returns:
            NodeType: 节点类型
        """
        node = self.nodes.get(node_id)
        if not node:
            return NodeType.END
        
        # 检查是否是开始节点
        if isinstance(node, StartNode):
            return NodeType.START
        
        # 检查是否是条件节点（切换分支）
        if isinstance(node, ConditionNode):
            return NodeType.SWITCH_BRANCH
        
        # 获取输入和输出连接数
        input_count = len(self.node_dependencies.get(node_id, set()))
        output_count = len(self.node_successors.get(node_id, set()))
        
        # 检查是否有条件节点作为前置依赖
        has_condition_dep = self._has_condition_dependency(node_id)
        
        # 根据连接数判断类型
        if output_count > 1:
            # 有多个输出，是并行分支
            return NodeType.PARALLEL_BRANCH
        elif input_count > 1:
            # 有多个输入，是合并分支（运行时通过检查输入是否有分支属性来判断是否是汇合节点）
            return NodeType.MERGE_BRANCH
        else:
            # 单个输入单个输出，检查是否是结束节点
            if isinstance(node, EndNode):
                return NodeType.END
            else:
                # 普通节点，默认作为并行分支处理
                return NodeType.PARALLEL_BRANCH
    
    def _has_condition_dependency(self, node_id: str) -> bool:
        """
        检查节点是否有条件节点作为前置依赖
        
        Args:
            node_id: 节点ID
            
        Returns:
            bool: 是否有条件节点依赖
        """
        dependencies = self.node_dependencies.get(node_id, set())
        for dep_node_id in dependencies:
            dep_node = self.nodes.get(dep_node_id)
            if isinstance(dep_node, ConditionNode):
                return True
        return False
    
    def _print_node_type(self, node_id: str):
        """
        打印节点类型信息
        
        Args:
            node_id: 节点ID
        """
        node_type = self._node_types.get(node_id, NodeType.END)
        node = self.nodes.get(node_id)
        node_label = node.node_data.get("label", node_id) if node else node_id
        
        print(f"🔍 节点 {node_id} ({node_label}) 类型: {node_type.value}")
        
        # 打印连接信息
        input_count = len(self.node_dependencies.get(node_id, set()))
        output_count = len(self.node_successors.get(node_id, set()))
        print(f"   📊 连接信息: 输入{input_count}个, 输出{output_count}个")
        
        # 打印特殊信息
        if node_type == NodeType.SWITCH_BRANCH:
            print(f"   🔀 这是一个判断节点，将根据条件选择分支")
        elif node_type == NodeType.PARALLEL_BRANCH:
            print(f"   ⚡ 这是一个并行分支节点，将同时执行所有输出分支")
        elif node_type == NodeType.MERGE_BRANCH:
            # 检查是否是汇合节点
            dependencies = self.node_dependencies.get(node_id, set())
            is_converge = self._check_if_converge_node(node_id, dependencies)
            if is_converge:
                print(f"   🎯 这是一个汇合分支节点，可能来自条件分支")
            else:
                print(f"   🔗 这是一个合并分支节点，需要等待所有输入分支完成")
    
    def _execute_node(self, node_id: str, trigger_sources: Set[str] = None) -> Dict[str, Any]:
        """
        执行单个节点
        
        Args:
            node_id: 节点ID
            trigger_sources: 触发当前节点执行的来源节点集合
            
        Returns:
            Dict[str, Any]: 执行结果
        """
        node = self.nodes.get(node_id)
        if not node:
            logger.error(f"节点 {node_id} 不存在")
            return {"status": "failed", "message": "节点不存在"}
        
        try:
            # 记录来源者（如果还没有设置，则设置）
            if trigger_sources:
                # 检查是否是汇合节点（有多个输入且有分支属性输入）
                dependencies = self.node_dependencies.get(node_id, set())
                if len(dependencies) > 1:
                    is_converge = self._check_if_converge_node(node_id, dependencies)
                    
                    if is_converge:
                        # 汇合节点的来源者已经在异步执行时设置好了
                        if self.node_trigger_sources[node_id]:
                            print(f"   📍 汇合节点 {node_id} 的来源者: {self.node_trigger_sources[node_id]}")
                        else:
                            # 如果还没有设置，则设置
                            self.node_trigger_sources[node_id].update(trigger_sources)
                            print(f"   📍 汇合节点 {node_id} 设置来源者: {trigger_sources}")
                        # 汇合节点不清除分支属性，继续传递
                else:
                    # 其他节点类型：如果还没有设置，则设置
                    if not self.node_trigger_sources[node_id]:
                        self.node_trigger_sources[node_id].update(trigger_sources)
                        print(f"   📍 节点 {node_id} 设置来源者: {trigger_sources}")
                    else:
                        print(f"   📍 节点 {node_id} 的来源者: {self.node_trigger_sources[node_id]}")
            
            # 在执行前打印节点类型
            self._print_node_type(node_id)
            
            logger.info(f"开始执行节点: {node_id}")
            
            # 获取节点所属的分支属性
            branch_attr = self.node_branch_attr.get(node_id)
            
            # 构建节点上下文，包含流程上下文
            context = {
                "flow_context": self.flow_context,
                "node_id": node_id,
                "flow_name": self.flow_name,
                "initial_params": self.initial_params,
                "trigger_sources": list(self.node_trigger_sources[node_id]),  # 将来源者信息传递给节点
                "branch_attr": branch_attr  # 将分支属性传递给节点
            }
            
            if branch_attr:
                print(f"   🔀 节点 {node_id} 分支属性: {branch_attr}")
            
            result = node.execute(context)
            
            # 更新流程上下文，保存节点的输出
            if result.get("status") == "success":
                # 保存节点的输入输出到流程上下文
                self.flow_context[node_id] = {
                    "inputs": [input_data.data for input_data in node.execution_info.inputs],
                    "outputs": [output_data.data for output_data in node.execution_info.outputs],
                    "result": result,
                    "trigger_sources": list(self.node_trigger_sources[node_id]),  # 保存来源者信息
                    "branch_attr": branch_attr,  # 保存分支属性
                    "timestamp": datetime.now().isoformat()
                }
                logger.info(f"节点 {node_id} 上下文已更新")
            
            logger.info(f"节点 {node_id} 执行完成: {result.get('status')}")
            return result
        except Exception as e:
            logger.error(f"节点 {node_id} 执行异常: {e}")
            return {"status": "failed", "message": f"执行异常: {str(e)}"}
    
    def _get_next_nodes_by_output(self, node_id: str) -> Set[str]:
        """
        根据节点的输出端口查找下一个要执行的节点
        
        Args:
            node_id: 当前节点ID
            
        Returns:
            Set[str]: 下一个要执行的节点集合
        """
        # 获取当前节点的所有输出连接（后继节点）
        next_nodes = self.node_successors.get(node_id, set())
        
        # 如果是判断节点，需要根据分支结果过滤节点
        node_type = self._node_types.get(node_id, NodeType.END)
        if node_type == NodeType.SWITCH_BRANCH:
            # 获取判断节点的执行结果
            if node_id in self.flow_context:
                node_result = self.flow_context[node_id].get("result", {})
                branch = node_result.get("branch", "true")
                
                # 只返回在选中分支上的节点
                filtered_nodes = set()
                for successor_id in next_nodes:
                    if self._is_node_in_branch(successor_id, node_id, branch):
                        filtered_nodes.add(successor_id)
                
                print(f"   🔀 判断节点 {node_id} 选择分支 {branch}，过滤后的节点: {filtered_nodes}")
                return filtered_nodes
        
        return next_nodes
    
    def _handle_switch_branch(self, node_id: str, branch: str):
        """
        处理切换分支（判断节点）
        根据分支结果标记后续节点的分支属性
        
        Args:
            node_id: 条件节点ID
            branch: 分支名称 ("true" 或 "false")
        """
        print(f"🔀 处理切换分支节点: {node_id}，选择分支: {branch}")
        
        # 获取在选中分支上的节点（使用_get_next_nodes_by_output来获取过滤后的节点）
        successors = self._get_next_nodes_by_output(node_id)
        
        # 分支标识：switch_node_id:branch_name
        branch_attr = f"{node_id}:{branch}"
        
        for successor_id in successors:
            # 在选中分支上的节点，标记分支属性
            self.node_branch_attr[successor_id] = branch_attr
            print(f"   ✅ 节点 {successor_id} 在选中分支上，标记分支属性: {branch_attr}")
            
            # 递归标记后续节点（直到遇到汇合节点或下一个切换分支节点）
            self._mark_branch_attr_successors(successor_id, branch_attr)
    
    def _propagate_branch_attr(self, node_id: str):
        """
        传递分支属性给下一个节点
        如果当前节点有分支属性，传递给它的后续节点（直到遇到汇合节点或下一个切换分支节点）
        
        Args:
            node_id: 当前节点ID
        """
        # 检查当前节点是否有分支属性
        branch_attr = self.node_branch_attr.get(node_id)
        if not branch_attr:
            return
        
        # 获取当前节点的类型
        node_type = self._node_types.get(node_id, NodeType.END)
        
        # 如果当前节点是切换分支节点，停止传递并清除分支属性（因为它是新的分支起点）
        if node_type == NodeType.SWITCH_BRANCH:
            print(f"   🛑 节点 {node_id} 是切换分支节点，停止传递分支属性")
            # 切换分支节点清除分支属性（因为它本身是新的切换分支节点）
            self.node_branch_attr[node_id] = None
            return
        
        # 获取所有后续节点
        successors = self.node_successors.get(node_id, set())
        
        for successor_id in successors:
            # 如果后续节点已经有不同的分支属性，跳过（避免覆盖）
            if successor_id in self.node_branch_attr:
                existing_attr = self.node_branch_attr[successor_id]
                if existing_attr and existing_attr != branch_attr:
                    print(f"   ⚠️ 节点 {successor_id} 已有不同的分支属性 {existing_attr}，跳过传递")
                    continue
            
            # 传递分支属性
            self.node_branch_attr[successor_id] = branch_attr
            print(f"   📌 传递分支属性 {branch_attr} 给节点 {successor_id}")
            
            # 递归传递（但这里不递归，因为会在节点执行时再次调用）
    
    def _mark_branch_attr_successors(self, node_id: str, branch_attr: str):
        """
        递归标记后续节点的分支属性
        直到遇到汇合节点或下一个切换分支节点时停止
        
        Args:
            node_id: 当前节点ID
            branch_attr: 分支属性标识（格式：switch_node_id:branch_name）
        """
        # 获取当前节点的类型
        node_type = self._node_types.get(node_id, NodeType.END)
        
        # 如果当前节点是切换分支节点，停止传递并清除分支属性（因为它是新的分支起点）
        if node_type == NodeType.SWITCH_BRANCH:
            print(f"   🛑 节点 {node_id} 是切换分支节点，停止传递分支属性")
            # 清除当前节点的分支属性（因为它本身是新的切换分支节点）
            self.node_branch_attr[node_id] = None
            return
        
        # 获取所有后续节点
        successors = self.node_successors.get(node_id, set())
        
        for successor_id in successors:
            # 如果后续节点已经有不同的分支属性，跳过（避免覆盖）
            if successor_id in self.node_branch_attr:
                existing_attr = self.node_branch_attr[successor_id]
                if existing_attr and existing_attr != branch_attr:
                    print(f"   ⚠️ 节点 {successor_id} 已有不同的分支属性 {existing_attr}，跳过标记")
                    continue
            
            # 标记后续节点
            self.node_branch_attr[successor_id] = branch_attr
            print(f"   📌 标记节点 {successor_id} 分支属性: {branch_attr}")
            
            # 递归标记后续节点的后续节点
            self._mark_branch_attr_successors(successor_id, branch_attr)
    
    def _is_node_in_branch(self, node_id: str, condition_node_id: str, branch: str) -> bool:
        """
        检查节点是否在指定条件分支上
        
        Args:
            node_id: 节点ID
            condition_node_id: 条件节点ID
            branch: 分支名称 ("true" 或 "false")
            
        Returns:
            bool: 是否在指定分支上
        """
        # 查找从条件节点到目标节点的边
        for edge_id, edge in self.edges.items():
            if edge.get("source") == condition_node_id and edge.get("target") == node_id:
                # 检查边的sourceHandle，这表示分支类型
                source_handle = edge.get("sourceHandle", "")
                edge_label = edge.get("label", "")
                
                # 根据sourceHandle判断分支
                if branch == "true":
                    # True分支：sourceHandle包含"true"
                    if "true" in source_handle.lower():
                        return True
                elif branch == "false":
                    # False分支：sourceHandle包含"false"
                    if "false" in source_handle.lower():
                        return True
                
                # 如果没有明确的sourceHandle，检查边的标签
                if branch == "true" and ("true" in edge_label.lower() or "yes" in edge_label.lower()):
                    return True
                elif branch == "false" and ("false" in edge_label.lower() or "no" in edge_label.lower()):
                    return True
                
                # 如果都没有明确标识，默认不执行（避免误执行）
                return False
        
        # 如果没有找到对应的边，不执行
        return False
    
    def _get_next_nodes_from_completed(self, completed_nodes: Set[str]) -> Set[str]:
        """
        从已完成的节点中查找下一个要执行的节点
        执行步骤：
        1. 当前应该执行 - 根据输出端口查找下一个节点
        2. 输入端判断连接点是否具备执行条件 - 检查输入连接线类型（and/or）
        3. 是否携带分支参数传递给下一个节点 - 传递分支属性
        
        Args:
            completed_nodes: 已完成的节点集合
            
        Returns:
            Set[str]: 下一个要执行的节点集合
        """
        # 步骤1: 当前应该执行 - 根据输出端口查找下一个节点
        candidate_nodes = set()
        
        # 遍历所有已完成的节点，查找它们的输出端口连接的节点
        for completed_node_id in completed_nodes:
            # 获取该节点的所有输出连接（后继节点）
            successors = self._get_next_nodes_by_output(completed_node_id)
            
            for successor_id in successors:
                # 检查该节点是否已经完成
                if successor_id in completed_nodes:
                    continue
                
                # 添加到候选节点
                candidate_nodes.add(successor_id)
        
        # 步骤2: 输入端判断连接点是否具备执行条件
        ready_nodes = set()
        
        for candidate_node_id in candidate_nodes:
            # 获取该节点的所有依赖
            dependencies = self.node_dependencies.get(candidate_node_id, set())
            
            # 判断节点是否可以执行（检查输入连接线类型）
            if self._can_node_execute(candidate_node_id, dependencies, completed_nodes):
                ready_nodes.add(candidate_node_id)
                
                # 步骤3: 是否携带分支参数传递给下一个节点
                # 如果当前节点有分支属性，传递给下一个节点
                self._propagate_branch_attr(candidate_node_id)
        
        return ready_nodes
    
    def _is_dependency_in_unselected_branch(self, dep_node_id: str) -> bool:
        """
        检查依赖节点是否在未选中分支上
        
        Args:
            dep_node_id: 依赖节点ID
            
        Returns:
            bool: 如果依赖节点在未选中分支上，返回True；否则返回False
        """
        # 遍历所有已执行的判断节点
        for switch_node_id in self.flow_context:
            node_type = self._node_types.get(switch_node_id)
            if node_type == NodeType.SWITCH_BRANCH:
                # 获取判断节点的执行结果
                node_result = self.flow_context[switch_node_id].get("result", {})
                branch = node_result.get("branch", "true")
                
                # 首先检查是否存在从判断节点到依赖节点的边
                # 只有存在边，才说明依赖节点来自这个判断节点
                has_edge = False
                for edge_id, edge in self.edges.items():
                    if edge.get("source") == switch_node_id and edge.get("target") == dep_node_id:
                        has_edge = True
                        break
                
                # 如果存在边，且依赖节点不在选中分支上，说明它在未选中分支上
                if has_edge and not self._is_node_in_branch(dep_node_id, switch_node_id, branch):
                    print(f"   ⚠️ 依赖节点 {dep_node_id} 在判断节点 {switch_node_id} 的未选中分支上（选中分支: {branch}）")
                    return True
        
        return False
    
    def _get_edge_type(self, source_node_id: str, target_node_id: str) -> bool:
        """
        获取连接线类型（and 或 or）
        
        Args:
            source_node_id: 源节点ID
            target_node_id: 目标节点ID
            
        Returns:
            bool: True表示or类型（有分支属性），False表示and类型（普通连接线）
        """
        # 检查源节点是否有分支属性
        # 如果有分支属性，说明是从判断节点的选中分支来的，是 or 类型
        if source_node_id in self.node_branch_attr and self.node_branch_attr[source_node_id]:
            return True
        
        # 检查源节点是否是判断节点
        # 从判断节点出来的连接线，如果目标节点在选中分支上，是 or 类型
        source_node_type = self._node_types.get(source_node_id, NodeType.END)
        if source_node_type == NodeType.SWITCH_BRANCH:
            # 检查判断节点的执行结果，看目标节点是否在选中分支上
            if source_node_id in self.flow_context:
                node_result = self.flow_context[source_node_id].get("result", {})
                branch = node_result.get("branch", "true")
                # 检查目标节点是否在选中分支上
                if self._is_node_in_branch(target_node_id, source_node_id, branch):
                    return True
        
        # 其他连接线是 and 类型
        return False
    
    def _can_node_execute(self, node_id: str, dependencies: Set[str], completed_nodes: Set[str]) -> bool:
        """
        判断节点是否可以执行（缓冲方法）
        根据输入连接线类型判断：
        - and类型：需要等待所有and连接都完成
        - or类型：只要有一个or连接完成就可以立即执行
        
        对于汇合节点：只等待有分支属性的依赖（or类型），忽略没有分支属性的依赖
        
        Args:
            node_id: 节点ID
            dependencies: 节点的依赖集合
            completed_nodes: 已完成的节点集合
            
        Returns:
            bool: 是否可以执行
        """
        if not dependencies:
            # 没有依赖，可以立即执行（如开始节点）
            return True
        
        # 检查是否是汇合节点（有多个输入且至少有一个输入有分支属性）
        # 注意：只有单个输入的节点不可能是合并分支或汇合节点，应该立即执行（只要依赖完成）
        if len(dependencies) <= 1:
            # 单个输入的节点，只需要等待这个依赖完成即可
            if dependencies:
                dep_node_id = next(iter(dependencies))
                # 检查依赖是否在未选中分支上（但如果依赖已经完成，说明它从其他路径执行了，不应该忽略）
                if self._is_dependency_in_unselected_branch(dep_node_id) and dep_node_id not in completed_nodes:
                    print(f"   ⚠️ 节点 {node_id} (单输入): 依赖{dep_node_id} 在未选中分支上且未完成，不可执行")
                    return False
                can_execute = dep_node_id in completed_nodes
                print(f"   🔍 节点 {node_id} (单输入): 依赖{dep_node_id} 完成:{can_execute}, 可执行:{can_execute}")
                return can_execute
            else:
                # 没有依赖，可以立即执行
                return True
        
        # 首先过滤掉未选中分支上的依赖（这些依赖永远不会执行）
        # 但如果依赖已经完成，说明它从其他路径执行了，不应该忽略
        active_dependencies = set()
        for dep_node_id in dependencies:
            if self._is_dependency_in_unselected_branch(dep_node_id) and dep_node_id not in completed_nodes:
                # 忽略未选中分支上且未完成的依赖
                print(f"   ⚠️ 节点 {node_id} 忽略未选中分支上且未完成的依赖: {dep_node_id}")
                continue
            active_dependencies.add(dep_node_id)
        
        # 如果没有活跃的依赖，说明所有依赖都在未选中分支上
        if not active_dependencies:
            print(f"   🔍 节点 {node_id}: 所有依赖都在未选中分支上，不可执行")
            return False
        
        # 使用过滤后的依赖进行后续判断
        dependencies = active_dependencies
        
        node_type = self._node_types.get(node_id, NodeType.END)
        is_converge = False
        is_merge_branch = False
        if node_type == NodeType.MERGE_BRANCH:
            is_converge = self._check_if_converge_node(node_id, dependencies)
            # 如果不是汇合节点，且所有输入都有分支属性，说明这是合并分支节点（来自并行分支的合并）
            if not is_converge:
                # 检查是否所有输入都有分支属性
                all_have_branch_attr = True
                for dep_node_id in dependencies:
                    is_or_type = self._get_edge_type(dep_node_id, node_id)
                    if not is_or_type:
                        all_have_branch_attr = False
                        break
                if all_have_branch_attr and len(dependencies) > 1:
                    is_merge_branch = True
        
        # 分类输入连接线
        and_dependencies = set()  # and类型的依赖
        or_dependencies = set()   # or类型的依赖
        
        for dep_node_id in dependencies:
            is_or_type = self._get_edge_type(dep_node_id, node_id)
            
            # 对于汇合节点，只考虑有分支属性的依赖（or类型）
            # 忽略没有分支属性的依赖（因为它们可能在未选中分支上）
            if is_converge:
                if is_or_type:
                    or_dependencies.add(dep_node_id)
                # 完全忽略 and 类型的依赖（可能在未选中分支上）
            else:
                # 非汇合节点，正常分类
                if is_or_type:
                    or_dependencies.add(dep_node_id)
                else:
                    and_dependencies.add(dep_node_id)
        
        # 对于汇合节点，如果没有 or 类型的依赖，说明所有依赖都在未选中分支上，不应该执行
        if is_converge:
            if not or_dependencies:
                print(f"   🔍 汇合节点 {node_id}: 没有or类型的依赖，所有依赖都在未选中分支上，不可执行")
                return False
            
            # 汇合节点：需要按分支分组 or 依赖，等待同一分支上的所有 or 依赖都完成
            # 按分支属性分组 or 依赖
            branch_groups: Dict[Optional[str], Set[str]] = defaultdict(set)
            for dep_node_id in or_dependencies:
                branch_attr = self.node_branch_attr.get(dep_node_id)
                branch_groups[branch_attr].add(dep_node_id)
            
            print(f"   🔍 汇合节点 {node_id}: or依赖按分支分组: {dict(branch_groups)}")
            
            # 检查每个分支组，看是否有分支组的所有依赖都已完成
            for branch_attr, branch_deps in branch_groups.items():
                # 检查该分支组的所有依赖是否都已完成
                branch_completed = branch_deps.issubset(completed_nodes)
                if branch_completed:
                    print(f"   🔍 汇合节点 {node_id}: 分支 {branch_attr} 的所有依赖 {branch_deps} 都已完成，可执行")
                    return True
            
            # 没有任何分支组的所有依赖都完成
            completed_by_branch = {}
            for branch_attr, branch_deps in branch_groups.items():
                completed = branch_deps.intersection(completed_nodes)
                completed_by_branch[branch_attr] = (completed, branch_deps)
            
            print(f"   🔍 汇合节点 {node_id}: 各分支完成情况 {completed_by_branch}，不可执行（需要等待同一分支的所有依赖完成）")
            return False
        
        # 对于合并分支节点（所有输入都有分支属性），需要等待所有or依赖完成
        if is_merge_branch:
            # 合并分支节点：必须等待所有or依赖完成
            or_completed = or_dependencies.issubset(completed_nodes)
            print(f"   🔍 合并分支节点 {node_id}: or依赖{or_dependencies} 完成:{or_completed}, 需要等待所有or依赖完成, 可执行:{or_completed}")
            return or_completed
        
        # 非汇合节点的判断逻辑
        # 检查and类型的依赖是否都已完成
        and_completed = and_dependencies.issubset(completed_nodes)
        
        # 检查or类型的依赖是否至少有一个完成
        or_completed = len(or_dependencies.intersection(completed_nodes)) > 0
        
        # 判断是否可以执行
        if and_dependencies and or_dependencies:
            # 既有and又有or：and必须全部完成，or至少一个完成
            can_execute = and_completed and or_completed
            print(f"   🔍 节点 {node_id}: and依赖{and_dependencies} 完成:{and_completed}, or依赖{or_dependencies} 完成:{or_completed}, 可执行:{can_execute}")
        elif and_dependencies:
            # 只有and类型：必须全部完成
            can_execute = and_completed
            print(f"   🔍 节点 {node_id}: and依赖{and_dependencies} 完成:{and_completed}, 可执行:{can_execute}")
        elif or_dependencies:
            # 只有or类型：至少一个完成即可
            can_execute = or_completed
            print(f"   🔍 节点 {node_id}: or依赖{or_dependencies} 完成:{or_completed}, 可执行:{can_execute}")
        else:
            # 没有依赖（不应该到这里）
            can_execute = True
        
        return can_execute
    
    def _check_if_converge_node(self, node_id: str, dependencies: Set[str]) -> bool:
        """
        检查节点是否是汇合节点（通过检查输入是否有分支属性）
        汇合节点必须满足：有多个输入，且至少有一个输入来自判断节点的选中分支，但不是所有输入都有分支属性
        
        如果所有输入都有分支属性，说明这是合并分支节点（来自并行分支的合并），需要等待所有输入完成
        
        Args:
            node_id: 节点ID
            dependencies: 节点的依赖集合
            
        Returns:
            bool: 是否是汇合节点
        """
        # 汇合节点必须有多于一个输入
        if len(dependencies) <= 1:
            return False
        
        # 统计有分支属性的依赖数量
        branch_attr_count = 0
        has_branch_attr = False
        
        for dep_node_id in dependencies:
            # 检查依赖节点本身是否有分支属性
            if dep_node_id in self.node_branch_attr and self.node_branch_attr[dep_node_id]:
                branch_attr_count += 1
                has_branch_attr = True
            
            # 检查依赖节点是否是判断节点，且目标节点在该判断节点的选中分支上
            dep_node_type = self._node_types.get(dep_node_id, NodeType.END)
            if dep_node_type == NodeType.SWITCH_BRANCH:
                # 检查判断节点的执行结果
                if dep_node_id in self.flow_context:
                    node_result = self.flow_context[dep_node_id].get("result", {})
                    branch = node_result.get("branch", "true")
                    # 检查目标节点是否在选中分支上
                    if self._is_node_in_branch(node_id, dep_node_id, branch):
                        branch_attr_count += 1
                        has_branch_attr = True
        
        # 如果至少有一个输入有分支属性，但不是所有输入都有分支属性，说明这是汇合节点
        # 如果所有输入都有分支属性，说明这是合并分支节点（来自并行分支的合并），不是汇合节点
        if has_branch_attr and branch_attr_count < len(dependencies):
            return True
        
        return False
    
    
    def _execute_nodes_parallel(self, node_ids: Set[str], completed_nodes: Set[str] = None, ready_queue: Queue = None) -> Dict[str, Dict[str, Any]]:
        """
        并行执行多个节点，节点完成后立即检查后续节点
        
        Args:
            node_ids: 要执行的节点ID集合
            completed_nodes: 已完成的节点集合，用于确定来源者
            ready_queue: 就绪节点队列，用于在节点完成后立即添加后续节点
            
        Returns:
            Dict[str, Dict[str, Any]]: 每个节点的执行结果
        """
        results = {}
        threads = []
        completed_lock = threading.Lock()
        active_threads = set(node_ids)  # 跟踪还在执行的节点
        
        def execute_single_node(node_id):
            try:
                # 确定来源者：根据节点类型确定触发源
                trigger_sources = set()
                if completed_nodes:
                    node_type = self._node_types.get(node_id, NodeType.END)
                    dependencies = self.node_dependencies.get(node_id, set())
                    
                    # 检查是否是汇合节点（有多个输入且有分支属性输入）
                    is_converge = False
                    if len(dependencies) > 1:
                        is_converge = self._check_if_converge_node(node_id, dependencies)
                    if is_converge:
                        # 汇合节点：如果已经有来源者信息，不再重新设置
                        if self.node_trigger_sources[node_id]:
                            print(f"   📍 汇合节点 {node_id} 已有来源者，不重新设置: {self.node_trigger_sources[node_id]}")
                            trigger_sources = set()  # 不传递新的来源者
                        else:
                            # 只记录已完成的有分支属性的依赖
                            completed_deps = dependencies.intersection(completed_nodes)
                            branch_deps = [dep for dep in completed_deps 
                                         if dep in self.node_branch_attr and self.node_branch_attr[dep]]
                            trigger_sources = set(branch_deps) if branch_deps else completed_deps
                            print(f"   📍 汇合节点 {node_id} 首次设置来源者: {trigger_sources}")
                    else:
                        # 其他节点类型：记录所有已完成的前置依赖
                        trigger_sources = dependencies.intersection(completed_nodes)
                
                result = self._execute_node(node_id, trigger_sources)
                
                # 节点完成后立即处理结果并检查后续节点
                with completed_lock:
                    results[node_id] = result
                    completed_nodes.add(node_id)
                    active_threads.discard(node_id)
                    
                    # 如果节点执行成功，立即检查后续节点
                    if result.get("status") == "success" and ready_queue is not None:
                        # 检查是否是切换分支节点
                        node_type = self._node_types.get(node_id, NodeType.END)
                        if node_type == NodeType.SWITCH_BRANCH:
                            # 获取分支结果
                            branch = result.get("branch", "true")
                            # 处理切换分支，标记后续节点的分支属性
                            self._handle_switch_branch(node_id, branch)
                        
                        # 立即检查后续节点是否可以执行
                        next_nodes = self._get_next_nodes_from_completed({node_id})
                        for next_node_id in next_nodes:
                            if next_node_id not in completed_nodes:
                                ready_queue.put(next_node_id)
            except Exception as e:
                logger.error(f"节点 {node_id} 执行异常: {e}")
                with completed_lock:
                    results[node_id] = {"status": "failed", "message": str(e)}
                    completed_nodes.add(node_id)
                    active_threads.discard(node_id)
        
        # 为每个节点创建执行线程
        for node_id in node_ids:
            thread = threading.Thread(target=execute_single_node, args=(node_id,))
            thread.daemon = True
            threads.append(thread)
            thread.start()
        
        # 等待所有线程完成
        for thread in threads:
            thread.join()
        
        return results
    
    def start(self) -> bool:
        """
        开始执行流程
        
        Returns:
            bool: 是否成功启动
        """
        with self._lock:
            if self._running:
                logger.warning("流程已在运行中")
                return False
            
            if not self.start_node:
                logger.error("未找到开始节点")
                return False
            
            self._running = True
            self._stop_requested = False
            self._pause_requested = False
            self.status = "running"
            self.current_node_id = self.start_node
            
            # 重新初始化分支属性和等待依赖
            for node_id in self.nodes.keys():
                self.node_branch_attr[node_id] = None
                self.node_waiting_deps[node_id] = self.node_dependencies[node_id].copy()
            
            # 在新线程中执行流程
            self._execution_thread = threading.Thread(target=self._execute_flow)
            self._execution_thread.daemon = True
            self._execution_thread.start()
            
            logger.info(f"流程 {self.flow_name} 开始执行")
            return True
    
    def stop(self) -> bool:
        """
        停止执行流程
        
        Returns:
            bool: 是否成功停止
        """
        with self._lock:
            if not self._running:
                logger.warning("流程未在运行")
                return False
            
            self._stop_requested = True
            self._pause_requested = False  # 停止时清除暂停标志
            self.status = "stop"
            self._pause_lock.notify_all()  # 唤醒可能正在等待的线程
            
            logger.info(f"流程 {self.flow_name} 停止执行")
            return True
    
    def pause(self) -> bool:
        """
        暂停执行流程
        
        Returns:
            bool: 是否成功暂停
        """
        with self._lock:
            if not self._running:
                logger.warning("流程未在运行")
                return False
            
            if self._pause_requested:
                logger.warning("流程已处于暂停状态")
                return False
            
            self._pause_requested = True
            self.status = "pause"
            
            logger.info(f"流程 {self.flow_name} 已暂停")
            return True
    
    def resume(self) -> bool:
        """
        继续执行流程（可以从暂停状态或错误暂停状态恢复）
        
        Returns:
            bool: 是否成功继续
        """
        with self._lock:
            if not self._running:
                logger.warning("流程未在运行")
                return False
            
            # 允许从暂停状态或失败状态恢复
            if self.status not in ["pause", "failed"]:
                logger.warning(f"流程当前状态为 '{self.status}'，无法继续执行")
                return False
            
            # 确保执行状态集合存在
            if not hasattr(self, '_manually_completed_nodes'):
                self._manually_completed_nodes = set()
            if not hasattr(self, '_failed_nodes'):
                self._failed_nodes = set()
            if not hasattr(self, '_completed_nodes'):
                self._completed_nodes = set()
            
            # 检查是否有节点处于错误状态
            failed_node_ids = []
            for node_id, node in self.nodes.items():
                if node.status == NodeStatus.FAILED:
                    # 如果节点在手动完成集合中，说明已经被处理，允许继续
                    if node_id not in self._manually_completed_nodes:
                        failed_node_ids.append(node_id)
            
            if failed_node_ids:
                logger.warning(f"流程无法继续执行，存在错误状态的节点: {failed_node_ids}")
                logger.warning("请先手动完成或重置这些节点后再继续执行")
                return False
            
            self._pause_requested = False
            self.status = "running"
            self._pause_lock.notify_all()  # 唤醒等待的线程
            
            logger.info(f"流程 {self.flow_name} 继续执行")
            return True
    
    def reset(self) -> bool:
        """
        重置流程状态
        
        Returns:
            bool: 是否成功重置
        """
        with self._lock:
            # 先停止流程执行
            self._stop_requested = True
            self._running = False
            self._pause_requested = False
            self.status = "default"
            self.current_node_id = None
            
            # 清空执行状态集合
            self._completed_nodes.clear()
            self._failed_nodes.clear()
            self._manually_completed_nodes.clear()
            if self._executing_nodes:
                self._executing_nodes.clear()
            
            # 重置所有节点
            for node in self.nodes.values():
                node.reset()
            
            # 清空流程上下文
            self.flow_context.clear()
            
            # 清空初始参数
            self.initial_params.clear()
            
            # 清空来源者信息
            self.node_trigger_sources.clear()
            
            # 清空分支属性
            self.node_branch_attr.clear()
            
            # 清空手动触发队列的引用
            self._manual_ready_queue = None
            
            # 重新初始化等待的依赖
            for node_id in self.nodes.keys():
                self.node_branch_attr[node_id] = None
                self.node_waiting_deps[node_id] = self.node_dependencies[node_id].copy()
            
            logger.info(f"流程 {self.flow_name} 已重置")
            return True
    
    def reset_node(self, node_id: str) -> Dict[str, Any]:
        """
        重置指定节点的状态，并将其从执行状态集合中移除
        
        Args:
            node_id: 节点ID
            
        Returns:
            Dict: 执行结果
        """
        with self._lock:
            if node_id not in self.nodes:
                return {
                    "success": False,
                    "detail": f"节点 '{node_id}' 不存在"
                }
            
            # 重置节点
            node = self.nodes[node_id]
            node.reset()
            
            # 清空该节点的流程上下文
            if node_id in self.flow_context:
                del self.flow_context[node_id]
            
            # 清空该节点的来源者信息
            if node_id in self.node_trigger_sources:
                self.node_trigger_sources[node_id].clear()
            
            # 从执行状态集合中移除该节点，以便可以重新执行
            # 无论流程是否运行，都需要从这些集合中移除，以便后续可以继续执行
            # 从已完成节点集合中移除
            if hasattr(self, '_completed_nodes') and node_id in self._completed_nodes:
                self._completed_nodes.discard(node_id)
                logger.info(f"节点 '{node_id}' 已从已完成节点集合中移除")
            
            # 从失败节点集合中移除
            if hasattr(self, '_failed_nodes') and node_id in self._failed_nodes:
                self._failed_nodes.discard(node_id)
                logger.info(f"节点 '{node_id}' 已从失败节点集合中移除")
            
            # 从手动完成节点集合中移除
            if hasattr(self, '_manually_completed_nodes') and node_id in self._manually_completed_nodes:
                self._manually_completed_nodes.discard(node_id)
                logger.info(f"节点 '{node_id}' 已从手动完成节点集合中移除")
            
            if self._running:
                
                # 如果节点正在执行，等待其完成（或中断）
                if self._executing_lock and node_id in self._executing_nodes:
                    # 注意：这里不能直接中断线程，只能等待其自然完成
                    # 但节点已经被重置，下次执行时会使用新的状态
                    logger.info(f"节点 '{node_id}' 正在执行中，重置后将在下次执行时生效")
                
                # 检查所有后续节点，如果它们依赖于被重置的节点，并且已经在 _completed_nodes 中，应该移除
                # 这样当流程继续执行时，这些后续节点会重新检查依赖
                successors = self.node_successors.get(node_id, set())
                for successor_id in successors:
                    if successor_id in self._completed_nodes:
                        # 检查该后续节点是否依赖于被重置的节点
                        successor_deps = self.node_dependencies.get(successor_id, set())
                        if node_id in successor_deps:
                            # 对于汇合节点，即使其他 or 依赖已完成，如果其中一个 or 依赖被重置，
                            # 也应该从已完成集合中移除，等待被重置的节点重新完成
                            is_converge = self._check_if_converge_node(successor_id, successor_deps)
                            if is_converge:
                                # 汇合节点：获取 or 类型的依赖（有分支属性的依赖）
                                or_dependencies = set()
                                for dep_node_id in successor_deps:
                                    if self._get_edge_type(dep_node_id, successor_id):
                                        or_dependencies.add(dep_node_id)
                                
                                # 如果被重置的节点是 or 依赖之一，应该从已完成集合中移除
                                # 这样汇合节点会等待被重置的节点重新完成
                                if node_id in or_dependencies:
                                    self._completed_nodes.discard(successor_id)
                                    logger.info(f"汇合节点 '{successor_id}' 的 or 依赖 '{node_id}' 被重置，已从已完成节点集合中移除，等待该节点重新完成")
                                    
                                    # 如果该后续节点是结束节点，需要重置流程状态
                                    if successor_id in self.end_nodes and self.status == "success":
                                        self.status = "running"
                                        logger.info(f"结束节点 '{successor_id}' 被重置，流程状态从 success 恢复为 running")
                            else:
                                # 非汇合节点：如果依赖于被重置的节点，应该从已完成集合中移除
                                self._completed_nodes.discard(successor_id)
                                logger.info(f"节点 '{successor_id}' 依赖于被重置的节点 '{node_id}'，已从已完成节点集合中移除")
                                
                                # 如果该后续节点是结束节点，需要重置流程状态
                                if successor_id in self.end_nodes and self.status == "success":
                                    self.status = "running"
                                    logger.info(f"结束节点 '{successor_id}' 被重置，流程状态从 success 恢复为 running")
                
                # 检查重置的节点是否可以执行，如果可以，将其加入到执行队列
                if self._manual_ready_queue is not None:
                    dependencies = self.node_dependencies.get(node_id, set())
                    # 检查节点是否可以执行（检查依赖是否满足）
                    if self._can_node_execute(node_id, dependencies, self._completed_nodes):
                        self._manual_ready_queue.put(node_id)
                        logger.info(f"节点 '{node_id}' 重置后，依赖已满足，已加入到执行队列")
                    else:
                        logger.info(f"节点 '{node_id}' 重置后，依赖尚未满足，等待依赖完成")
            
            logger.info(f"节点 '{node_id}' 已重置，可以从执行状态中移除")
            return {
                "success": True,
                "detail": f"节点 '{node_id}' 已重置，已从执行状态中移除"
            }
    
    def complete_node(self, node_id: str, output_data: Dict[str, Any] = None) -> Dict[str, Any]:
        """
        手动完成指定节点
        
        Args:
            node_id: 节点ID
            output_data: 可选的输出数据
            
        Returns:
            Dict: 执行结果
        """
        with self._lock:
            if node_id not in self.nodes:
                return {
                    "success": False,
                    "detail": f"节点 '{node_id}' 不存在"
                }
            
            node = self.nodes[node_id]
            
            # 如果节点还没有开始执行，先启动
            if node.status == NodeStatus.DEFAULT:
                node.start_execution()
            
            # 设置输出数据
            if output_data:
                node.add_output(output_data)
            else:
                # 如果没有提供输出数据，使用空字典
                node.add_output({})
            
            # 标记节点为成功完成
            node.finish_execution(success=True)
            
            # 更新流程上下文
            if node.execution_info.outputs:
                last_output = node.execution_info.outputs[-1]
                self.flow_context[node_id] = {
                    "data": last_output.data,
                    "timestamp": last_output.timestamp.isoformat()
                }
            
            # 确保执行状态集合存在
            if not hasattr(self, '_manually_completed_nodes'):
                self._manually_completed_nodes = set()
            if not hasattr(self, '_failed_nodes'):
                self._failed_nodes = set()
            if not hasattr(self, '_completed_nodes'):
                self._completed_nodes = set()
            
            # 标记为手动完成的节点
            self._manually_completed_nodes.add(node_id)
            
            # 从失败节点集合中移除（如果存在）
            if node_id in self._failed_nodes:
                self._failed_nodes.discard(node_id)
                logger.info(f"节点 '{node_id}' 已从失败节点集合中移除")
            
            # 将节点加入到已完成节点集合中（无论流程是否运行，都需要记录）
            if node_id not in self._completed_nodes:
                self._completed_nodes.add(node_id)
                logger.info(f"节点 '{node_id}' 已加入到已完成节点集合中")
            
            # 如果流程正在运行，触发后续节点的检查
            if self._running and self._manual_ready_queue is not None:
                # 获取后续节点
                next_nodes = self._get_next_nodes_from_completed({node_id})
                for next_node_id in next_nodes:
                    self._manual_ready_queue.put(next_node_id)
                    logger.info(f"手动完成节点 '{node_id}' 后，触发后续节点 '{next_node_id}' 的执行")
            
            logger.info(f"节点 '{node_id}' 已手动完成")
            return {
                "success": True,
                "detail": f"节点 '{node_id}' 已手动完成"
            }
    
    
    def _execute_flow(self):
        """执行流程的核心逻辑 - 基于输出端口的执行策略"""
        try:
            # 初始化执行状态集合（使用类成员变量，以便外部可以访问）
            # 如果集合已经存在且有内容（说明是从恢复状态启动的），保留现有状态
            # 否则，初始化为空集合（全新启动）
            if not hasattr(self, '_completed_nodes') or self._completed_nodes is None:
                self._completed_nodes = set()
            elif len(self._completed_nodes) > 0:
                # 从恢复状态继续执行，保留现有状态
                logger.info(f"从恢复状态继续执行流程，已有 {len(self._completed_nodes)} 个已完成节点")
            
            if not hasattr(self, '_failed_nodes') or self._failed_nodes is None:
                self._failed_nodes = set()
            
            if not hasattr(self, '_manually_completed_nodes'):
                self._manually_completed_nodes = set()
            
            # 从开始节点开始
            if not self.start_node:
                logger.error("未找到开始节点")
                self.status = "failed"
                return
            
            if not self.end_nodes:
                logger.error("未找到结束节点")
                self.status = "failed"
                return
            
            print(f"🚀 开始执行流程: {self.flow_name}")
            print(f"📍 开始节点: {self.start_node}")
            print(f"🏁 结束节点: {self.end_nodes}")
            print("=" * 60)
            
            # 从开始节点开始执行（如果流程是从恢复状态继续的，开始节点可能已经完成）
            # 检查开始节点是否已完成
            if self.start_node in self._completed_nodes:
                logger.info(f"开始节点 '{self.start_node}' 已完成，从已完成节点继续执行")
                # 从已完成的节点中查找下一个要执行的节点
                ready_nodes = self._get_next_nodes_from_completed(self._completed_nodes)
                logger.info(f"从已完成节点找到 {len(ready_nodes)} 个就绪节点: {ready_nodes}")
            else:
                ready_nodes = {self.start_node}
            # 使用队列来管理新就绪的节点，实现节点完成后立即检查后续节点
            ready_queue = Queue()
            # 保存队列引用，以便手动完成节点时可以使用
            self._manual_ready_queue = ready_queue
            for node_id in ready_nodes:
                # 如果节点在 failed_nodes 中但已被手动完成，允许执行
                if node_id in self._failed_nodes and node_id not in self._manually_completed_nodes:
                    continue
                if node_id not in self._completed_nodes:
                    ready_queue.put(node_id)
            
            # 使用字典跟踪正在执行的节点和它们的线程
            self._executing_nodes = {}  # node_id -> thread
            self._executing_lock = threading.Lock()
            executing_lock = self._executing_lock  # 用于内部函数访问
            executing_nodes = self._executing_nodes  # 用于内部函数访问
            completed_nodes = self._completed_nodes  # 用于内部函数访问
            failed_nodes = self._failed_nodes  # 用于内部函数访问
            
            def execute_node_async(node_id):
                """异步执行单个节点，完成后立即检查后续节点"""
                try:
                    # 确定来源者：根据节点类型确定触发源
                    trigger_sources = set()
                    with executing_lock:
                        current_completed = completed_nodes.copy()
                    
                    node_type = self._node_types.get(node_id, NodeType.END)
                    dependencies = self.node_dependencies.get(node_id, set())
                    
                    # 检查是否是汇合节点（有多个输入且有分支属性输入）
                    is_converge = False
                    is_merge_branch = False
                    if len(dependencies) > 1:
                        is_converge = self._check_if_converge_node(node_id, dependencies)
                        # 如果不是汇合节点，检查是否是合并分支节点（所有输入都有分支属性）
                        if not is_converge:
                            all_have_branch_attr = True
                            for dep_node_id in dependencies:
                                if dep_node_id not in self.node_branch_attr or not self.node_branch_attr[dep_node_id]:
                                    # 检查是否是判断节点
                                    dep_node_type = self._node_types.get(dep_node_id, NodeType.END)
                                    if dep_node_type != NodeType.SWITCH_BRANCH:
                                        all_have_branch_attr = False
                                        break
                                    # 如果是判断节点，检查目标节点是否在选中分支上
                                    if dep_node_id in self.flow_context:
                                        node_result = self.flow_context[dep_node_id].get("result", {})
                                        branch = node_result.get("branch", "true")
                                        if not self._is_node_in_branch(node_id, dep_node_id, branch):
                                            all_have_branch_attr = False
                                            break
                            if all_have_branch_attr:
                                is_merge_branch = True
                    
                    if is_converge:
                        # 汇合节点：如果已经有来源者信息，不再重新设置
                        with executing_lock:
                            if self.node_trigger_sources[node_id]:
                                print(f"   📍 汇合节点 {node_id} 已有来源者，不重新设置: {self.node_trigger_sources[node_id]}")
                                trigger_sources = set()  # 不传递新的来源者
                            else:
                                # 只记录已完成的有分支属性的依赖
                                completed_deps = dependencies.intersection(current_completed)
                                branch_deps = [dep for dep in completed_deps 
                                             if dep in self.node_branch_attr and self.node_branch_attr[dep]]
                                trigger_sources = set(branch_deps) if branch_deps else completed_deps
                                # 立即更新 trigger_sources
                                self.node_trigger_sources[node_id].update(trigger_sources)
                                print(f"   📍 汇合节点 {node_id} 首次设置来源者: {trigger_sources}")
                    elif is_merge_branch:
                        # 合并分支节点：记录所有已完成的前置依赖
                        completed_deps = dependencies.intersection(current_completed)
                        trigger_sources = completed_deps
                        with executing_lock:
                            self.node_trigger_sources[node_id].update(trigger_sources)
                            print(f"   📍 合并分支节点 {node_id} 的来源者: {trigger_sources}")
                    else:
                        # 其他节点类型：记录所有已完成的前置依赖
                        trigger_sources = dependencies.intersection(current_completed)
                        with executing_lock:
                            self.node_trigger_sources[node_id].update(trigger_sources)
                            if trigger_sources:
                                print(f"   📍 节点 {node_id} 的来源者: {trigger_sources}")
                    
                    # 检查节点是否已经被手动完成
                    node = self.nodes[node_id]
                    if node.status == NodeStatus.SUCCESS or node_id in self._manually_completed_nodes:
                        # 节点已经被手动完成，跳过执行，但标记为已完成
                        print(f"✅ 节点 {node_id} 已被手动完成，跳过执行")
                        result = {"status": "success", "message": "节点已被手动完成"}
                        # 从手动完成集合中移除（如果存在）
                        with executing_lock:
                            if node_id in self._manually_completed_nodes:
                                self._manually_completed_nodes.discard(node_id)
                    else:
                        result = self._execute_node(node_id, trigger_sources)
                    
                    # 节点完成后立即处理结果并检查后续节点
                    with executing_lock:
                        self._completed_nodes.add(node_id)
                        if node_id in self._executing_nodes:
                            del self._executing_nodes[node_id]
                        
                        # 如果节点执行成功，立即检查后续节点
                        if result.get("status") == "success":
                            print(f"✅ 节点 {node_id} 执行成功")
                            
                            # 检查是否是切换分支节点
                            if node_type == NodeType.SWITCH_BRANCH:
                                # 获取分支结果
                                branch = result.get("branch", "true")
                                # 处理切换分支，标记后续节点的分支属性
                                self._handle_switch_branch(node_id, branch)
                            
                            # 检查是否是结束节点
                            if node_id in self.end_nodes:
                                print(f"🏁 结束节点 {node_id} 执行成功，流程完成")
                                self.status = "success"
                            
                            # 立即检查后续节点是否可以执行
                            next_nodes = self._get_next_nodes_from_completed({node_id})
                            for next_node_id in next_nodes:
                                # 如果节点在 failed_nodes 中但已被手动完成，允许执行
                                if next_node_id in self._failed_nodes and next_node_id not in self._manually_completed_nodes:
                                    continue
                                if next_node_id not in self._completed_nodes:
                                    ready_queue.put(next_node_id)
                        else:
                            self._failed_nodes.add(node_id)
                            print(f"❌ 节点 {node_id} 执行失败: {result.get('message')}")
                except Exception as e:
                    logger.error(f"节点 {node_id} 执行异常: {e}")
                    with executing_lock:
                        self._completed_nodes.add(node_id)
                        self._failed_nodes.add(node_id)
                        if node_id in self._executing_nodes:
                            del self._executing_nodes[node_id]
            
            while not self._stop_requested:
                # 检查是否暂停
                with self._pause_lock:
                    while self._pause_requested and not self._stop_requested:
                        # print(f"⏸️ 流程 {self.flow_name} 已暂停，等待继续...")
                        self._pause_lock.wait(timeout=1.0)  # 等待1秒后重新检查
                
                # 如果停止请求，退出循环
                if self._stop_requested:
                    break
                
                # 收集当前批次要执行的节点
                current_batch = set()
                while not ready_queue.empty() and len(current_batch) < 10:  # 限制批次大小
                    try:
                        node_id = ready_queue.get_nowait()
                        # 如果节点在 failed_nodes 中但已被手动完成，允许执行
                        if node_id in self._failed_nodes and node_id not in self._manually_completed_nodes:
                            continue
                        if node_id not in self._completed_nodes:
                            current_batch.add(node_id)
                    except:
                        break
                
                # 启动新批次的节点执行
                if current_batch:
                    print(f"📋 准备执行节点: {current_batch}")
                    with executing_lock:
                        for node_id in current_batch:
                            thread = threading.Thread(target=execute_node_async, args=(node_id,))
                            thread.daemon = True
                            self._executing_nodes[node_id] = thread
                            thread.start()
                
                # 检查是否有节点失败（排除已被手动完成的节点）
                actual_failed_nodes = self._failed_nodes - self._manually_completed_nodes
                if actual_failed_nodes:
                    print(f"❌ 有节点执行失败: {actual_failed_nodes}")
                    # 节点失败时，设置状态为 failed，同时暂停流程，等待用户处理
                    with self._lock:
                        self._pause_requested = True
                        self.status = "failed"
                        print(f"❌ 流程因节点失败而停止，失败的节点: {actual_failed_nodes}")
                        print(f"💡 提示：可以手动完成失败的节点或重置节点后，调用继续执行接口恢复流程")
                    # 等待用户处理（通过 resume 恢复）
                    with self._pause_lock:
                        while self._pause_requested and not self._stop_requested:
                            self._pause_lock.wait(timeout=1.0)
                    # 如果被停止，退出循环
                    if self._stop_requested:
                        break
                    # 如果恢复执行，继续处理（不清除 failed_nodes，但允许后续节点执行）
                    print(f"▶️ 流程已恢复执行，继续处理后续节点")
                
                # 如果流程已完成，跳出循环
                if self.status == "success":
                    break
                
                # 如果没有正在执行的节点且队列为空，检查是否有遗漏的节点
                with executing_lock:
                    has_executing = len(self._executing_nodes) > 0
                
                if not has_executing and ready_queue.empty():
                    # 根据已完成的节点，查找下一个要执行的节点（基于输出端口）
                    # 包含手动完成的节点
                    all_completed = self._completed_nodes.copy()
                    all_completed.update(self._manually_completed_nodes)
                    remaining_ready = self._get_next_nodes_from_completed(all_completed)
                    for node_id in remaining_ready:
                        # 如果节点在 failed_nodes 中但已被手动完成，允许执行
                        if node_id in self._failed_nodes and node_id not in self._manually_completed_nodes:
                            continue
                        if node_id not in self._completed_nodes:
                            ready_queue.put(node_id)
                    
                    # 如果还是没有节点，可能已完成或死锁
                    if ready_queue.empty():
                        # 如果结束节点已经完成，流程执行成功
                        for end_node in self.end_nodes:
                            if end_node in self._completed_nodes:
                                print(f"🏁 流程执行完成，结束节点 {end_node} 已执行")
                                self.status = "success"
                                break
                        
                        if self.status != "success" and len(self._completed_nodes) < len(self.nodes):
                            remaining_nodes = set(self.nodes.keys()) - self._completed_nodes - self._failed_nodes
                            print(f"⚠️ 可能存在死锁，剩余节点: {remaining_nodes}")
                            # 死锁时也设置状态为 failed，暂停流程，等待用户处理
                            with self._lock:
                                self._pause_requested = True
                                self.status = "failed"
                                print(f"❌ 流程因可能死锁而停止")
                        break
                
                # 检查是否请求停止
                if self._stop_requested:
                    with executing_lock:
                        if self.status != "stop":
                            self.status = "stop"
                            print(f"🛑 流程 {self.flow_name} 已停止")
                    break
                
                # 短暂休眠，避免CPU占用过高
                time.sleep(0.01)
                
        except Exception as e:
            logger.error(f"流程执行异常: {e}")
            if not self._stop_requested:
                self.status = "failed"
        
        finally:
            with self._lock:
                # 如果是因为停止请求而退出，确保状态是 stop
                if self._stop_requested and self.status != "stop":
                    self.status = "stop"
                self._running = False
                # 清空手动触发队列的引用
                self._manual_ready_queue = None
                print(f"🏁 流程执行结束，最终状态: {self.status}")
    
    def get_status(self) -> Dict:
        """
        获取当前状态信息
        
        Returns:
            Dict: 状态信息字典
        """
        with self._lock:
            # 构建节点状态信息
            nodes_status = {}
            for node_id, node in self.nodes.items():
                node_type = self._node_types.get(node_id, NodeType.END)
                nodes_status[node_id] = {
                    "status": node.status.value,
                    "type": node_type.value,
                    "dependencies": list(self.node_dependencies.get(node_id, set())),
                    "successors": list(self.node_successors.get(node_id, set())),
                    "trigger_sources": list(self.node_trigger_sources.get(node_id, set())),  # 添加来源者信息
                    "branch_attr": self.node_branch_attr.get(node_id),  # 添加分支属性
                    "execution_info": {
                        "start_time": node.execution_info.start_time.isoformat() if node.execution_info.start_time else None,
                        "end_time": node.execution_info.end_time.isoformat() if node.execution_info.end_time else None,
                        "duration": node.execution_info.duration,
                        "inputs": [
                            {
                                "data": input_data.data,
                                "timestamp": input_data.timestamp.isoformat()
                            }
                            for input_data in node.execution_info.inputs
                        ],
                        "outputs": [
                            {
                                "data": output_data.data,
                                "timestamp": output_data.timestamp.isoformat()
                            }
                            for output_data in node.execution_info.outputs
                        ],
                        "feedbacks": node.execution_info.feedbacks
                    }
                }
            
            # 获取结束节点的输出结果作为流程结果
            result = {}
            for node_id in self.end_nodes:
                if node_id in self.nodes:
                    end_node = self.nodes[node_id]
                    if end_node.status.value == "success" and end_node.execution_info.outputs:
                        # 获取结束节点的最后一个输出作为结果
                        last_output = end_node.execution_info.outputs[-1]
                        if isinstance(last_output.data, dict):
                            result.update(last_output.data)
            
            return {
                "flow_name": self.flow_name,
                "status": self.status,
                "current_node": self.current_node_id,
                "running": self._running,
                "nodes": nodes_status,
                "result": result,  # 新增流程执行结果
                "dependency_info": {
                    "total_nodes": len(self.nodes),
                    "total_edges": len(self.edges),
                    "start_node": self.start_node,
                    "end_nodes": self.end_nodes
                }
            }

def load_flow_from_name(flow_name: str) -> FlowExecutor:
    """
    根据流程名称加载流程（新版本）
    
    Args:
        flow_name: 流程名称（如 "a_test"）
        
    Returns:
        FlowExecutorNew: 新的流程执行器实例
    """
    # 构建文件路径
    file_path = f"public/flow/{flow_name}.json"
    
    if not os.path.exists(file_path):
        raise FileNotFoundError(f"流程文件不存在: {file_path}")
    
    with open(file_path, 'r', encoding='utf-8') as f:
        flow_data = json.load(f)
    return FlowExecutor(flow_data)

def load_flow_from_file(file_path: str) -> FlowExecutor:
    """
    从文件路径加载流程（新版本）
    
    Args:
        file_path: 流程文件路径
        
    Returns:
        FlowExecutorNew: 新的流程执行器实例
    """
    with open(file_path, 'r', encoding='utf-8') as f:
        flow_data = json.load(f)
    return FlowExecutor(flow_data)

# 使用示例
if __name__ == "__main__":
    # 加载流程
    executor = load_flow_from_name("a_test")
    
    # 开始执行
    executor.start()
    
    # 等待一段时间
    time.sleep(10)
    
    # 获取状态
    status = executor.get_status()
    print(f"流程状态: {status}")
    
    # 停止执行
    executor.stop()
    
    # 重置
    executor.reset()
