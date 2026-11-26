'''
Author: Mr_Yao 2316718372@qq.com
Date: 2025-01-27 10:00:00
LastEditors: Mr_Yao 2316718372@qq.com
LastEditTime: 2025-01-27 10:00:00
FilePath: /py_workstation_app/utils/dynamic_params_parser.py
Description: 动态参数解析器，用于解析类似{{$p:/volt}}格式的参数
'''
import re
import json
from typing import Any, Dict, Union, List, Tuple, Optional
from .params import equ_params


class DynamicParamsParser:
    """动态参数解析器"""
    
    def __init__(self):
        # 支持的动态参数类型映射
        self.param_types = {
            '$p': self._get_device_param,  # 设备参数
            '$f': self._get_flow_param,    # 流程节点参数
        }
        
        # 参数类型信息映射
        self.param_type_info = {
            '$p': {
                'name': '设备参数',
                'description': '从设备参数系统中获取的值',
                'return_type': 'Any',
                'example': '{{$p:/volt}}'
            },
            '$f': {
                'name': '流程节点参数',
                'description': '从流程节点参数中获取的值',
                'return_type': 'Any',
                'example': '{{$f:/node1/result}}'
            }
        }
        
        # 参数解析正则表达式
        self.param_pattern = r'\{\{(\$[a-z]):([^}]+)\}\}'
        
        # 流程节点参数存储
        self.flow_params = {}
    
    def set_flow_params(self, flow_params: Dict[str, Any]):
        """设置流程节点参数
        
        Args:
            flow_params: 流程节点参数字典
        """
        self.flow_params = flow_params
    
    def get_value_by_path(self, data: Any, path: str) -> Any:
        """根据路径获取值，支持数组索引和冒号分隔
        
        Args:
            data: 数据对象
            path: 路径字符串，支持 "/a/0/c" 或 "a:0:c" 格式
            
        Returns:
            路径对应的值
        """
        if not path or path == '/':
            return data
        
        # 移除开头的斜杠
        clean_path = path.lstrip('/')
        
        # 支持斜杠和冒号分隔
        if ':' in clean_path:
            keys = clean_path.split(':')
        else:
            keys = clean_path.split('/')
        
        current = data
        for key in keys:
            if isinstance(current, dict) and key in current:
                current = current[key]
            elif isinstance(current, list) and key.isdigit():
                index = int(key)
                if 0 <= index < len(current):
                    current = current[index]
                else:
                    raise IndexError(f"数组索引超出范围: {index}")
            else:
                raise KeyError(f"路径不存在: {path}")
        
        return current
    
    def _get_device_param(self, path: str) -> Any:
        """获取设备参数
        
        Args:
            path: 参数路径，例如 "/volt" 或 "volt"
            
        Returns:
            参数值
        """
        try:
            return equ_params.get_path(path.lstrip('/'))
        except Exception as e:
            print(f"获取设备参数失败: {path}, 错误: {e}")
            raise e
    
    def _get_flow_param(self, path: str) -> Any:
        """获取流程节点参数
        
        Args:
            path: 参数路径，例如 "node-1754978942227:inputs:param_1" 或 "node1:outputs:0:result"
            
        Returns:
            参数值
        """
        try:
            # 解析路径格式：node_id:category:index:field
            # 例如：node-1754978942227:inputs:param_1 或 node1:outputs:0:result
            parts = path.split(':')
            if len(parts) < 2:
                raise ValueError(f"流程参数路径格式错误: {path}")
            
            node_id = parts[0]
            category = parts[1]  # inputs 或 outputs
            
            if node_id not in self.flow_params:
                raise KeyError(f"节点 {node_id} 不存在于流程上下文中")
            
            node_data = self.flow_params[node_id]
            
            if category == "inputs":
                # 处理输入参数
                if len(parts) == 2:
                    # 返回所有输入
                    return node_data.get("inputs", [])
                elif len(parts) == 3:
                    # 返回特定输入字段
                    field_name = parts[2]
                    inputs = node_data.get("inputs", [])
                    if isinstance(inputs, list) and len(inputs) > 0:
                        # 查找包含该字段的输入
                        for input_data in inputs:
                            if isinstance(input_data, dict) and field_name in input_data:
                                return input_data[field_name]
                    raise KeyError(f"输入字段 {field_name} 不存在")
                    
            elif category == "outputs":
                # 处理输出参数
                if len(parts) == 2:
                    # 返回所有输出
                    return node_data.get("outputs", [])
                elif len(parts) == 3:
                    # 返回特定输出索引
                    try:
                        index = int(parts[2])
                        outputs = node_data.get("outputs", [])
                        if 0 <= index < len(outputs):
                            return outputs[index]
                        else:
                            raise IndexError(f"输出索引 {index} 超出范围")
                    except ValueError:
                        # 如果不是数字，尝试作为字段名
                        field_name = parts[2]
                        outputs = node_data.get("outputs", [])
                        if isinstance(outputs, list) and len(outputs) > 0:
                            for output_data in outputs:
                                if isinstance(output_data, dict) and field_name in output_data:
                                    return output_data[field_name]
                        raise KeyError(f"输出字段 {field_name} 不存在")
                elif len(parts) == 4:
                    # 返回特定输出的特定字段
                    try:
                        index = int(parts[2])
                        field_name = parts[3]
                        outputs = node_data.get("outputs", [])
                        if 0 <= index < len(outputs):
                            output_data = outputs[index]
                            if isinstance(output_data, dict) and field_name in output_data:
                                return output_data[field_name]
                            else:
                                raise KeyError(f"输出字段 {field_name} 不存在")
                        else:
                            raise IndexError(f"输出索引 {index} 超出范围")
                    except ValueError:
                        raise ValueError(f"输出索引必须是数字: {parts[2]}")
                elif len(parts) >= 5:
                    # 处理更深层的嵌套结构，如 outputs:0:data:param_1
                    try:
                        index = int(parts[2])
                        outputs = node_data.get("outputs", [])
                        if 0 <= index < len(outputs):
                            output_data = outputs[index]
                            # 从第4个部分开始构建剩余路径
                            remaining_path = ':'.join(parts[3:])
                            return self.get_value_by_path(output_data, remaining_path)
                        else:
                            raise IndexError(f"输出索引 {index} 超出范围")
                    except ValueError:
                        raise ValueError(f"输出索引必须是数字: {parts[2]}")
            else:
                raise ValueError(f"不支持的类别: {category}")
                
        except Exception as e:
            print(f"获取流程参数失败: {path}, 错误: {e}")
            raise e
    
    def find_and_replace_dynamic_params(self, data: Any, params_definition: Dict[str, Any] = None) -> Any:
        """查找并替换所有动态参数，直接赋值而不是字符串替换
        
        Args:
            data: 要处理的数据
            params_definition: 参数定义字典，用于确定哪些字段需要float类型转换
            
        Returns:
            处理后的数据
        """
        # 先进行动态参数解析
        if isinstance(data, str):
            result = self._process_string_param(data)
        elif isinstance(data, dict):
            result = self._process_dict_param(data)
        elif isinstance(data, list):
            result = self._process_list_param(data)
        else:
            # 对于非动态参数，保留原始类型
            result = data
        
        # 完成动态参数解析后，检查并转换float字段的int值为float
        result = self._convert_int_to_float_for_float_fields(result)
        
        # 如果提供了参数定义，根据定义进行float类型强制转换
        if params_definition and isinstance(result, dict):
            result = self._convert_float_fields_by_definition(result, params_definition)
        
        return result
    
    def _process_string_param(self, text: str) -> Any:
        """处理字符串参数"""
        if not isinstance(text, str):
            return text
        
        # 检查是否整个字符串就是一个动态参数
        match = re.fullmatch(self.param_pattern, text.strip())
        if match:
            param_type = match.group(1)
            param_path = match.group(2).strip()
            
            if param_type in self.param_types:
                try:
                    value = self.param_types[param_type](param_path)
                    # 直接返回原始值，保持原始类型（如果是数字字符串，尝试转换为数字）
                    return self._convert_to_float_if_possible(value)
                except Exception as e:
                    print(f"解析参数失败: {param_type}:{param_path}, 错误: {e}")
                    return text
            else:
                print(f"不支持的参数类型: {param_type}")
                return text
        
        # 检查字符串是否是JSON格式，且包含动态参数
        stripped_text = text.strip()
        if stripped_text.startswith(('{', '[')):
            # 检查是否包含动态参数
            if re.search(self.param_pattern, text):
                try:
                    # 先进行JSON解析
                    parsed = json.loads(stripped_text)
                    # 递归处理解析后的对象，直接替换整个字段的值
                    return self.find_and_replace_dynamic_params(parsed)
                except (json.JSONDecodeError, ValueError):
                    # 如果JSON解析失败，继续下面的字符串替换逻辑
                    pass
        
        # 如果不是JSON格式或JSON解析失败，进行字符串替换
        def replace_param(match):
            param_type = match.group(1)
            param_path = match.group(2).strip()
            
            if param_type in self.param_types:
                try:
                    value = self.param_types[param_type](param_path)
                    # 尝试转换为float类型，然后转为字符串
                    converted_value = self._convert_to_float_if_possible(value)
                    return str(converted_value)
                except Exception as e:
                    print(f"解析参数失败: {param_type}:{param_path}, 错误: {e}")
                    return match.group(0)
            else:
                print(f"不支持的参数类型: {param_type}")
                return match.group(0)
        
        # 进行字符串替换
        return re.sub(self.param_pattern, replace_param, text)
    
    def _convert_to_float_if_possible(self, value: Any) -> Any:
        """尝试将字符串值转换为数字类型
        
        Args:
            value: 要转换的值
            
        Returns:
            转换后的值或原始值
        """
        if value is None or value == "":
            return value
        
        # 如果已经是数字类型，直接返回，保持原始类型
        if isinstance(value, (int, float)):
            return value
        
        # 如果值不是字符串，直接返回（保持dict、list等类型）
        if not isinstance(value, str):
            return value
        
        # 只对字符串类型进行数字转换尝试
        try:
            # 尝试转换为float
            float_value = float(value)
            # 检查是否原本是整数（如"5" -> 5，但"5.0" -> 5.0）
            if '.' not in value and float_value.is_integer():
                # 如果字符串中没有小数点且转换后的float是整数，保持为int
                return int(float_value)
            return float_value
        except (ValueError, TypeError):
            # 如果转换失败，返回原始值（字符串或其他类型）
            return value
    
    def _convert_int_to_float_for_float_fields(self, data: Any, float_fields: List[str] = None) -> Any:
        """将指定字段的int和float值强制转换为float
        
        Args:
            data: 要处理的数据
            float_fields: 需要转换为float的字段名列表，如果为None则自动检测
            
        Returns:
            处理后的数据
            
        Note:
            当字段名包含"float"关键字时，如果值是int或float类型，都会强制转换为float，
            确保类型一致性（例如numpy.float64 -> float）
        """
        if float_fields is None:
            # 如果没有指定字段，则自动检测包含"float"关键字的字段
            float_fields = []
        
        if isinstance(data, dict):
            result = {}
            for key, value in data.items():
                # 检查字段名是否包含"float"关键字
                if "float" in str(key).lower():
                    # 如果所需类型为float，对int和float都进行强制转换
                    if isinstance(value, int):
                        result[key] = float(value)
                    elif isinstance(value, float):
                        # 强制转换为float，确保类型一致性（例如numpy.float64 -> float）
                        result[key] = float(value)
                    else:
                        # 递归处理嵌套结构
                        result[key] = self._convert_int_to_float_for_float_fields(value, float_fields)
                else:
                    # 递归处理嵌套结构
                    result[key] = self._convert_int_to_float_for_float_fields(value, float_fields)
            return result
        elif isinstance(data, list):
            return [self._convert_int_to_float_for_float_fields(item, float_fields) for item in data]
        else:
            return data
    
    def _convert_float_fields_by_definition(self, data: Dict[str, Any], params_definition: Dict[str, Any]) -> Dict[str, Any]:
        """根据参数定义，将需要float类型的字段强制转换为float类型
        
        Args:
            data: 要处理的参数字典
            params_definition: 参数定义字典，包含字段名称和期望类型
            
        Returns:
            处理后的参数字典（会修改原始字典）
            
        Note:
            仅处理期望类型为float的字段，如果值是int或float，都会强制转换为float
        """
        if not data or not params_definition or not isinstance(data, dict):
            return data
        
        for field, field_info in params_definition.items():
            # 如果字段不在data中，跳过
            if field not in data:
                continue
            
            # 获取期望类型
            expected_type = field_info.get("type")
            
            # 如果期望类型是float，进行强制转换
            if expected_type == float:
                value = data[field]
                # 如果值是int、float或可转换为数字的字符串，都强制转换为float
                if isinstance(value, (int, float)):
                    data[field] = float(value)
                elif isinstance(value, str):
                    # 尝试将字符串转换为float（处理浏览器传递的"1"或"1.0"）
                    try:
                        data[field] = float(value)
                    except (ValueError, TypeError):
                        # 如果转换失败，保持原值
                        pass
        
        return data
    
    def _process_dict_param(self, data: Dict) -> Dict:
        """处理字典参数"""
        result = {}
        for key, value in data.items():
            # 递归处理key和value
            processed_key = self.find_and_replace_dynamic_params(key)
            processed_value = self.find_and_replace_dynamic_params(value)
            result[processed_key] = processed_value
        return result
    
    def _process_list_param(self, data: List) -> List:
        """处理列表参数"""
        return [self.find_and_replace_dynamic_params(item) for item in data]
    
    def extract_all_dynamic_params(self, data: Any) -> List[Dict[str, Any]]:
        """提取所有动态参数信息
        
        Args:
            data: 要分析的数据
            
        Returns:
            动态参数信息列表
        """
        params_info = []
        
        if isinstance(data, str):
            matches = re.findall(self.param_pattern, data)
            for match in matches:
                param_type = match[0]
                param_path = match[1].strip()
                params_info.append({
                    'type': param_type,
                    'path': param_path,
                    'full_ref': f"{{{{{param_type}:{param_path}}}}}",
                    'location': 'string'
                })
        elif isinstance(data, dict):
            for key, value in data.items():
                params_info.extend(self.extract_all_dynamic_params(key))
                params_info.extend(self.extract_all_dynamic_params(value))
        elif isinstance(data, list):
            for item in data:
                params_info.extend(self.extract_all_dynamic_params(item))
        
        return params_info
    
    def validate_dynamic_params(self, data: Any) -> Dict[str, List[str]]:
        """验证动态参数是否有效
        
        Args:
            data: 要验证的数据
            
        Returns:
            验证结果
        """
        params_info = self.extract_all_dynamic_params(data)
        valid_refs = []
        invalid_refs = []
        
        for param_info in params_info:
            param_type = param_info['type']
            param_path = param_info['path']
            full_ref = param_info['full_ref']
            
            if param_type in self.param_types:
                try:
                    # 尝试获取参数值
                    self.param_types[param_type](param_path)
                    valid_refs.append(full_ref)
                except Exception:
                    invalid_refs.append(full_ref)
            else:
                invalid_refs.append(full_ref)
        
        return {
            "valid": valid_refs,
            "invalid": invalid_refs
        }


# 创建全局实例
dynamic_parser = DynamicParamsParser()


def parse_dynamic_params(data: Union[str, Dict, List, Any], params_definition: Dict[str, Any] = None) -> Any:
    """便捷函数：解析动态参数
    
    Args:
        data: 要解析的数据
        params_definition: 参数定义字典，用于确定哪些字段需要float类型转换（可选）
        
    Returns:
        解析后的数据
    """
    return dynamic_parser.find_and_replace_dynamic_params(data, params_definition)


def validate_dynamic_params(data: Union[str, Dict, List, Any]) -> Dict[str, List[str]]:
    """便捷函数：验证动态参数
    
    Args:
        data: 要验证的数据
        
    Returns:
        验证结果
    """
    return dynamic_parser.validate_dynamic_params(data)


def extract_dynamic_params(data: Union[str, Dict, List, Any]) -> List[Dict[str, Any]]:
    """便捷函数：提取所有动态参数信息
    
    Args:
        data: 要分析的数据
        
    Returns:
        动态参数信息列表
    """
    return dynamic_parser.extract_all_dynamic_params(data)


def set_flow_params(flow_params: Dict[str, Any]):
    """便捷函数：设置流程节点参数
    
    Args:
        flow_params: 流程节点参数字典
    """
    dynamic_parser.set_flow_params(flow_params)


def get_param_type_info(param_type: str) -> Optional[Dict[str, Any]]:
    """便捷函数：获取参数类型信息
    
    Args:
        param_type: 参数类型，如 "$p" 或 "$f"
        
    Returns:
        参数类型信息字典
    """
    return dynamic_parser.param_type_info.get(param_type)


def get_param_value_with_type_check(param_ref: str) -> Tuple[Any, str]:
    """便捷函数：获取参数值并进行类型检查
    
    Args:
        param_ref: 参数引用，如 "{{$p:/volt}}"
        
    Returns:
        (参数值, 参数类型) 的元组
    """
    match = re.match(dynamic_parser.param_pattern, param_ref)
    if match:
        param_type = match.group(1)
        param_path = match.group(2).strip()
        
        if param_type in dynamic_parser.param_types:
            try:
                value = dynamic_parser.param_types[param_type](param_path)
                return value, param_type
            except Exception as e:
                print(f"获取参数值失败: {param_ref}, 错误: {e}")
                return None, param_type
        else:
            print(f"不支持的参数类型: {param_type}")
            return None, "unknown"
    else:
        return None, "unknown"


def parse_dynamic_params_with_type_awareness(data: Union[str, Dict, List, Any]) -> Any:
    """便捷函数：解析动态参数，保持原始数据类型
    
    Args:
        data: 要解析的数据
        
    Returns:
        解析后的数据，保持原始数据类型
    """
    return dynamic_parser.find_and_replace_dynamic_params(data) 