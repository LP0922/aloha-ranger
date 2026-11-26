'''
Author: Mr_Yao 2316718372@qq.com
Date: 2025-04-15 17:05:40
LastEditors: Mr_Yao 2316718372@qq.com
LastEditTime: 2025-04-18 15:46:07
FilePath: /py_mock/utils/params.py
Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
'''
import time
import json
import os
from typing import Any, Callable, Dict, Union
from datetime import datetime, timezone, timedelta

# 获取当前时间戳
current_timestamp = time.time()

# 参数持久化文件路径
params_file = "public/params"

# 转换为北京时间（UTC+8）
beijing_time = datetime.fromtimestamp(current_timestamp, timezone(timedelta(hours=8)))

def get_base_url() -> str:
    """
    获取基础URL，根据环境变量PORT动态配置
    
    Returns:
        str: 格式为 http://localhost:{PORT} 的URL
    """
    port = os.getenv('PORT', '5059')
    return f"http://localhost:{port}"

class Params:
    def __init__(self):
        self.params = {
            "sensor":{},
            "env_params":{},
            "volt": 10,
            # "dict1":{"name":"张三"},
            # "list":[100,200],
            "start_time":beijing_time.strftime("%Y-%m-%d %H:%M:%S"),
        }
        self.params['lock_key'] = None
        # 持久化路径列表，用于跟踪哪些路径已经被持久化
        self.persisted_paths = set()
        # 防止死循环的锁
        self._updating_persisted_path = False
        # 初始化时加载持久化参数
        self.load_persisted_params()

    def load_persisted_params(self) -> None:
        """从持久化文件路径中读取参数并更新到实例参数中"""
        if not os.path.exists(params_file):
            return
        
        try:
            # 遍历持久化目录中的所有JSON文件
            for filename in os.listdir(params_file):
                if filename.endswith('.json'):
                    # 获取文件名（去掉.json后缀）
                    file_key = filename[:-5]
                    json_file_path = os.path.join(params_file, filename)
                    
                    try:
                        with open(json_file_path, 'r', encoding='utf-8') as f:
                            data = json.load(f)
                        
                        # 将根路径添加到持久化路径列表中（无论文件内容如何）
                        self.persisted_paths.add(file_key)
                        
                        # 如果数据是字典，则递归更新参数
                        self.update_path(file_key, data)
                        # if isinstance(data, dict):
                        #     self._update_params_recursive(data, file_key)
                        # else:
                        #     # 如果数据不是字典，直接设置到根路径
                        #     self.update_path(file_key, data)
                            
                    except (json.JSONDecodeError, FileNotFoundError) as e:
                        print(f"读取文件 {json_file_path} 时出错: {e}")
                        continue
                        
        except Exception as e:
            print(f"加载持久化参数时出错: {e}")

    def _update_params_recursive(self, data: Dict[str, Any], base_path: str) -> None:
        """递归更新参数
        
        Args:
            data: 要更新的数据字典
            base_path: 基础路径
        """
        for key, value in data.items():
            current_path = f"{base_path}/{key}"
            
            if isinstance(value, dict):
                # 如果是字典，递归处理
                self._update_params_recursive(value, current_path)
            else:
                # 如果是基本类型，直接更新
                self.update_path(current_path, value)

    def get(self) -> Dict[str, Any]:
        """获取当前参数"""
        return self.params

    def set(self, fn: Callable[[Dict[str, Any]], Dict[str, Any]]) -> None:
        """修改参数"""
        if not callable(fn):
            raise ValueError("fn must be a callable function")
        self.params = fn(self.params)

    def lock(self, lock_key: Any) -> None:
        """上锁"""
        self.params['lock_key'] = lock_key

    def unlock(self, key: str) -> bool:
        """开锁"""
        # 如果 lock_key 是 None 或空字符串，直接返回 True
        if self.params['lock_key'] is None or self.params['lock_key'] == "":
            return True

        return self.params['lock_key'] == key
    
    def clear_lock(self) -> None:
        """开锁"""
        self.params['lock_key'] = None
        
    def get_path(self, path: str) -> Any:
        """根据路径获取参数值
        
        Args:
            path: 参数路径，例如 "gps/test1/latitude"
            
        Returns:
            对应路径的参数值
            
        Raises:
            KeyError: 当路径不存在时抛出
        """
        parts = [part for part in path.split("/") if part]  # 分割路径并去除空字符串
        current = self.params  # 从顶层对象开始

        for part in parts[:-1]:
            if part.isdigit():
                index = int(part)
                if not isinstance(current, list) or index >= len(current):
                    raise KeyError(f"Index {index} out of range")
                current = current[index]
            else:
                if part not in current:
                    raise KeyError(f"Path '{part}' not found")
                current = current[part]

        last_part = parts[-1]
        if last_part.isdigit():
            index = int(last_part)
            if index >= len(current):
                raise KeyError(f"Index {index} out of range")
            return current[index]
        else:
            if last_part not in current:
                raise KeyError(f"Path '{last_part}' not found")
            return current[last_part]

    def update_path(self, path: str, value: Any, persist: bool = True) -> None:
        """更新路径
        
        Args:
            path: 参数路径，例如 "gps/test1/latitude"
            value: 要设置的值
            persist: 是否持久存储，默认为True。如果为False，即使是持久化路径也不会持久存储
        """
        parts = [part for part in path.split("/") if part]  # 分割路径并去除空字符串
        current = self.params  # 从顶层对象开始

        for i, part in enumerate(parts[:-1]):
            if part.isdigit():
                index = int(part)
                # 如果当前对象不是列表，或者索引超出范围，需要扩展或创建列表
                if not isinstance(current, list):
                    current = []
                while len(current) <= index:
                    current.append({})
                current = current[index]
            else:
                if part not in current:
                    # 检查下一个部分是否为数字，如果是，则创建数组而不是字典
                    next_part = parts[i + 1] if i + 1 < len(parts) else None
                    if next_part and next_part.isdigit():
                        current[part] = []
                    else:
                        current[part] = {}
                current = current[part]

        last_part = parts[-1]
        if last_part.isdigit():
            index = int(last_part)
            # 如果当前对象不是列表，或者索引超出范围，需要扩展或创建列表
            if not isinstance(current, list):
                current = []
            while len(current) <= index:
                current.append(None)
            current[index] = value
        else:
            current[last_part] = value
        
        # 检查是否为持久化路径，如果是则自动保存（需要检查锁防止死循环）
        if persist and parts and parts[0] in self.persisted_paths and not self._updating_persisted_path:
            self.save_params(path, value)
        
    def save_params(self, path: str, value: Any) -> None:
        """将参数保存到本地JSON文件中
        
        Args:
            path: 参数路径，例如 "a/a1/b" 会保存到 a.json 文件中的 a1.b 路径
            value: 要保存的值
        """
        # 分割路径
        parts = [part for part in path.split("/") if part]
        if not parts:
            raise ValueError("路径不能为空")
        
        # 获取第一个路径部分作为文件名
        filename = parts[0]
        json_file_path = os.path.join(params_file, f"{filename}.json")

        # print(f"json_file_path: {json_file_path}")
        
        # 确保目录存在
        os.makedirs(params_file, exist_ok=True)
        
        # 读取现有的JSON文件，如果不存在则创建空字典
        if os.path.exists(json_file_path):
            try:
                with open(json_file_path, 'r', encoding='utf-8') as f:
                    data = json.load(f)
            except (json.JSONDecodeError, FileNotFoundError):
                data = {}
        else:
            data = {}
        
        # 构建嵌套路径（去掉第一个部分）
        remaining_parts = parts[1:]
        current = data
        
        # 创建嵌套结构
        for i, part in enumerate(remaining_parts[:-1]):
            if part.isdigit():
                index = int(part)
                # 如果当前对象不是列表，或者索引超出范围，需要扩展或创建列表
                if not isinstance(current, list):
                    current = []
                while len(current) <= index:
                    current.append({})
                current = current[index]
            else:
                if part not in current:
                    # 检查下一个部分是否为数字，如果是，则创建数组而不是字典
                    next_part = remaining_parts[i + 1] if i + 1 < len(remaining_parts) else None
                    if next_part and next_part.isdigit():
                        current[part] = []
                    else:
                        current[part] = {}
                current = current[part]
        
        # 设置最终值
        if remaining_parts:
            last_part = remaining_parts[-1]
            if last_part.isdigit():
                index = int(last_part)
                # 如果当前对象不是列表，或者索引超出范围，需要扩展或创建列表
                if not isinstance(current, list):
                    current = []
                while len(current) <= index:
                    current.append(None)
                current[index] = value
            else:
                current[last_part] = value
        else:
            # 如果只有文件名没有子路径，直接设置值
            data = value
        
        # 写入JSON文件
        with open(json_file_path, 'w', encoding='utf-8') as f:
            json.dump(data, f, ensure_ascii=False, indent=2)
        
        # 将根路径添加到持久化路径列表中（如果还没有的话）
        self.persisted_paths.add(filename)
        
        # 设置锁防止死循环，然后调用update_path
        self._updating_persisted_path = True
        try:
            self.update_path(path, value)
        finally:
            self._updating_persisted_path = False

    def is_persisted_path(self, path: str) -> bool:
        """检查路径是否为持久化路径
        
        Args:
            path: 参数路径，例如 "gps/test1/latitude"
            
        Returns:
            如果路径是持久化路径则返回True，否则返回False
        """
        parts = [part for part in path.split("/") if part]
        if not parts:
            return False
        return parts[0] in self.persisted_paths

    def get_persisted_paths(self) -> set:
        """获取所有持久化路径的根路径列表
        
        Returns:
            持久化路径的根路径集合
        """
        return self.persisted_paths.copy()

# 创建一个全局实例
equ_params = Params()