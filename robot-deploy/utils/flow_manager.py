import os
import json
import re
from typing import Dict, Any, Optional
from utils.logger import logger


class FlowManager:
    """流程管理器，用于处理流程文件的创建和更新"""
    
    def __init__(self, flow_dir: str = "public/flow"):
        """
        初始化流程管理器
        
        Args:
            flow_dir: 流程文件存储目录
        """
        self.flow_dir = flow_dir
        self._ensure_flow_dir()
    
    def _ensure_flow_dir(self):
        """确保流程目录存在"""
        if not os.path.exists(self.flow_dir):
            os.makedirs(self.flow_dir)
            logger.info(f"创建流程目录: {self.flow_dir}")
    
    def _validate_name(self, name: str) -> bool:
        """
        验证名称是否符合变量命名规范
        
        Args:
            name: 要验证的名称
            
        Returns:
            bool: 是否符合规范
        """
        # 变量命名规范：字母、数字、下划线，不能以数字开头
        pattern = r'^[a-zA-Z_][a-zA-Z0-9_]*$'
        return bool(re.match(pattern, name))
    
    def add_flow(self, name: str, description: str, pid: Optional[str] = None) -> Dict[str, Any]:
        """
        添加新流程
        
        Args:
            name: 流程名称（符合变量命名规范）
            description: 流程描述
            pid: 流程ID（可选）
            
        Returns:
            Dict: 包含操作结果的字典
        """
        try:
            # 验证名称
            # if not self._validate_name(name):
            #     return {
            #         "success": False,
            #         "detail": "名称不符合变量命名规范，只能包含字母、数字、下划线，且不能以数字开头"
            #     }
            
            # 检查文件是否已存在
            file_path = os.path.join(self.flow_dir, f"{name}.json")
            if os.path.exists(file_path):
                return {
                    "success": False,
                    "detail": f"流程 '{name}' 已存在"
                }
            
            # 创建流程数据结构
            flow_data = {
                "name": name,
                "description": description,
                "pid": pid,  # 添加pid字段
                "created_at": self._get_current_timestamp(),
                "updated_at": self._get_current_timestamp(),
                "flow": {},
                "remark": ""
            }
            
            # 保存到文件
            with open(file_path, 'w', encoding='utf-8') as f:
                json.dump(flow_data, f, ensure_ascii=False, indent=2)
            
            logger.info(f"创建流程文件: {file_path}")
            return {
                "success": True,
                "detail": "流程创建成功",
                "data": flow_data
            }
            
        except Exception as e:
            logger.error(f"创建流程失败: {str(e)}")
            return {
                "success": False,
                "detail": f"创建流程失败: {str(e)}"
            }
    
    def update_flow(self, name: str, flow_data: Optional[Dict] = None, description: Optional[str] = None, pid: Optional[str] = None) -> Dict[str, Any]:
        """
        更新流程
        
        Args:
            name: 流程名称
            flow_data: 流程数据（可选）
            description: 描述（可选）
            pid: 流程ID（可选）
            
        Returns:
            Dict: 包含操作结果的字典
        """
        try:
            file_path = os.path.join(self.flow_dir, f"{name}.json")
            
            # 检查文件是否存在
            if not os.path.exists(file_path):
                return {
                    "success": False,
                    "detail": f"流程 '{name}' 不存在"
                }
            
            # 读取现有数据
            with open(file_path, 'r', encoding='utf-8') as f:
                existing_data = json.load(f)
            
            # 更新数据
            if flow_data is not None:
                existing_data["flow"] = flow_data
            
            if description is not None:
                existing_data["description"] = description
            
            if pid is not None:
                existing_data["pid"] = pid
            
            existing_data["updated_at"] = self._get_current_timestamp()
            
            # 保存更新后的数据
            with open(file_path, 'w', encoding='utf-8') as f:
                json.dump(existing_data, f, ensure_ascii=False, indent=2)
            
            logger.info(f"更新流程文件: {file_path}")
            return {
                "success": True,
                "detail": "流程更新成功",
                "data": existing_data
            }
            
        except Exception as e:
            logger.error(f"更新流程失败: {str(e)}")
            return {
                "success": False,
                "detail": f"更新流程失败: {str(e)}"
            }
    
    def get_flow(self, name: str) -> Dict[str, Any]:
        """
        获取流程数据
        
        Args:
            name: 流程名称
            
        Returns:
            Dict: 包含操作结果的字典
        """
        try:
            file_path = os.path.join(self.flow_dir, f"{name}.json")
            
            if not os.path.exists(file_path):
                return {
                    "success": False,
                    "detail": f"流程 '{name}' 不存在"
                }
            
            with open(file_path, 'r', encoding='utf-8') as f:
                flow_data = json.load(f)
            
            return {
                "success": True,
                "detail": "获取流程成功",
                "data": flow_data
            }
            
        except Exception as e:
            logger.error(f"获取流程失败: {str(e)}")
            return {
                "success": False,
                "detail": f"获取流程失败: {str(e)}"
            }
    
    def list_flows(self) -> Dict[str, Any]:
        """
        列出所有流程
        
        Returns:
            Dict: 包含所有流程列表的字典
        """
        try:
            flows = []
            if os.path.exists(self.flow_dir):
                for file in os.listdir(self.flow_dir):
                    if file.endswith('.json'):
                        name = file[:-5]  # 去掉 .json 后缀
                        flow_info = self.get_flow(name)
                        if flow_info["success"]:
                            item = flow_info["data"]
                            item.pop("flow", None)      # 关键：去掉图详情
                            flows.append(item)
            
            return {
                "success": True,
                "detail": "获取流程列表成功",
                "data": flows
            }
            
        except Exception as e:
            logger.error(f"获取流程列表失败: {str(e)}")
            return {
                "success": False,
                "detail": f"获取流程列表失败: {str(e)}"
            }
    
    def delete_flow(self, name: str) -> Dict[str, Any]:
        """
        删除流程
        
        Args:
            name: 流程名称
            
        Returns:
            Dict: 包含操作结果的字典
        """
        try:
            file_path = os.path.join(self.flow_dir, f"{name}.json")
            
            # 检查文件是否存在
            if not os.path.exists(file_path):
                return {
                    "success": False,
                    "detail": f"流程 '{name}' 不存在"
                }
            
            # 删除文件
            os.remove(file_path)
            
            logger.info(f"删除流程文件: {file_path}")
            return {
                "success": True,
                "detail": "流程删除成功"
            }
            
        except Exception as e:
            logger.error(f"删除流程失败: {str(e)}")
            return {
                "success": False,
                "detail": f"删除流程失败: {str(e)}"
            }
    
    def copy_flow(self, source_name: str, target_name: str, description: Optional[str] = None, pid: Optional[str] = None) -> Dict[str, Any]:
        """
        复制流程
        
        Args:
            source_name: 源流程名称
            target_name: 目标流程名称
            description: 新流程描述（可选，默认使用源流程描述加上"(复制)"后缀）
            pid: 新流程ID（可选，默认使用源流程的pid）
            
        Returns:
            Dict: 包含操作结果的字典
        """
        try:
            # 检查源流程是否存在
            source_file_path = os.path.join(self.flow_dir, f"{source_name}.json")
            if not os.path.exists(source_file_path):
                return {
                    "success": False,
                    "detail": f"源流程 '{source_name}' 不存在"
                }
            
            # 检查目标流程是否已存在
            target_file_path = os.path.join(self.flow_dir, f"{target_name}.json")
            if os.path.exists(target_file_path):
                return {
                    "success": False,
                    "detail": f"目标流程 '{target_name}' 已存在"
                }
            
            # 读取源流程数据
            with open(source_file_path, 'r', encoding='utf-8') as f:
                source_data = json.load(f)
            
            # 创建新的流程数据
            new_flow_data = {
                "name": target_name,
                "description": description or f"{source_data.get('description', '')}(复制)",
                "pid": pid or source_data.get("pid"),  # 使用传入的pid或源流程的pid
                "created_at": self._get_current_timestamp(),
                "updated_at": self._get_current_timestamp(),
                "flow": source_data.get("flow", {}),
                "remark": source_data.get("remark", "")
            }
            
            # 保存新流程文件
            with open(target_file_path, 'w', encoding='utf-8') as f:
                json.dump(new_flow_data, f, ensure_ascii=False, indent=2)
            
            logger.info(f"复制流程成功: {source_name} -> {target_name}")
            return {
                "success": True,
                "detail": "流程复制成功",
                "data": new_flow_data
            }
            
        except Exception as e:
            logger.error(f"复制流程失败: {str(e)}")
            return {
                "success": False,
                "detail": f"复制流程失败: {str(e)}"
            }

    def get_flow_detail(self, name: str) -> Dict[str, Any]:
        """
        获取流程详细信息
        
        Args:
            name: 流程名称
            
        Returns:
            Dict: 包含流程详细信息的字典
        """
        try:
            file_path = os.path.join(self.flow_dir, f"{name}.json")
            
            if not os.path.exists(file_path):
                return {
                    "success": False,
                    "detail": f"流程 '{name}' 不存在"
                }
            
            with open(file_path, 'r', encoding='utf-8') as f:
                flow_data = json.load(f)
            
            # 获取文件统计信息
            file_stat = os.stat(file_path)
            detail_info = {
                "name": flow_data.get("name"),
                "description": flow_data.get("description"),
                "remark": flow_data.get("remark"),
                "flow": flow_data.get("flow", {}),
                "created_at": flow_data.get("created_at"),
                "updated_at": flow_data.get("updated_at"),
                "file_size": file_stat.st_size,
                "file_size_human": self._format_file_size(file_stat.st_size),
                "last_modified": self._get_timestamp_from_stat(file_stat.st_mtime)
            }
            
            return {
                "success": True,
                "detail": "获取流程详情成功",
                "data": detail_info
            }
            
        except Exception as e:
            logger.error(f"获取流程详情失败: {str(e)}")
            return {
                "success": False,
                "detail": f"获取流程详情失败: {str(e)}"
            }
    
    def _format_file_size(self, size_bytes: int) -> str:
        """格式化文件大小"""
        if size_bytes == 0:
            return "0B"
        
        size_names = ["B", "KB", "MB", "GB"]
        i = 0
        while size_bytes >= 1024 and i < len(size_names) - 1:
            size_bytes /= 1024.0
            i += 1
        
        return f"{size_bytes:.1f}{size_names[i]}"
    
    def _get_timestamp_from_stat(self, timestamp: float) -> str:
        """从时间戳获取格式化的时间字符串"""
        import datetime
        return datetime.datetime.fromtimestamp(timestamp).isoformat()
    
    def _get_current_timestamp(self) -> str:
        """获取当前时间戳字符串"""
        import datetime
        return datetime.datetime.now().isoformat()


# 创建全局实例
flow_manager = FlowManager() 