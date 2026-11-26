'''
Author: Mr_Yao 2316718372@qq.com
Date: 2025-11-26
Description: 机械臂点位转换工具，用于将动态点位引用转换为实际点位坐标
'''
import re
from typing import Any, Dict, List, Union
from utils.params import equ_params


def _parse_point_reference(ref: str) -> Dict[str, Any]:
    """解析点位引用字符串，如 {{common/P1}}
    
    Args:
        ref: 点位引用字符串，格式为 {{path/to/point}}
        
    Returns:
        解析后的点位数据字典，可能包含 point 或 joint 字段
        
    Raises:
        KeyError: 当路径不存在时抛出
        ValueError: 当引用格式错误时抛出
    """
    # 匹配 {{path}} 格式
    pattern = r'\{\{([^}]+)\}\}'
    match = re.match(pattern, ref.strip())
    
    if not match:
        raise ValueError(f"点位引用格式错误: {ref}")
    
    path = match.group(1).strip()
    
    # 从 equ_params 获取点位数据，路径前加上 /point
    point_data = equ_params.get_path(f'/point/{path}')
    
    if not isinstance(point_data, dict):
        raise ValueError(f"路径 {path} 返回的数据不是字典类型")
    
    return point_data


def _resolve_point_value(value: Any) -> Any:
    """解析点位值，如果是引用则解析为实际值
    
    Args:
        value: 点位值，可能是数组、字符串引用或其他类型
        
    Returns:
        解析后的点位值
    """
    if isinstance(value, str) and value.strip().startswith('{{') and value.strip().endswith('}}'):
        # 是引用字符串，需要解析
        point_data = _parse_point_reference(value)
        
        # 优先返回 point 字段，如果没有则返回 joint 字段
        if 'point' in point_data:
            return point_data['point']
        elif 'joint' in point_data:
            return point_data['joint']
        else:
            raise ValueError(f"点位数据中既没有 point 也没有 joint 字段: {point_data}")
    
    # 不是引用，直接返回
    return value


def _calculate_offset_point(origin_ref: str, offset: List[float]) -> List[float]:
    """计算偏移后的点位坐标
    
    Args:
        origin_ref: 原点引用字符串，如 {{common/P1}}
        offset: 偏移数组 [x, y, z, rx, ry, rz]
        
    Returns:
        计算后的点位坐标数组 [x, y, z, rx, ry, rz]
        
    Raises:
        ValueError: 当偏移数组长度不是6时抛出
    """
    if len(offset) != 6:
        raise ValueError(f"偏移数组长度必须为6，当前为 {len(offset)}")
    
    # 解析原点
    origin_data = _parse_point_reference(origin_ref)
    
    # 获取原点坐标
    origin_point = None
    if 'point' in origin_data:
        origin_point = origin_data['point']
    elif 'joint' in origin_data:
        origin_point = origin_data['joint']
    else:
        raise ValueError(f"原点数据中既没有 point 也没有 joint 字段: {origin_data}")
    
    # 确保原点坐标是数组且长度为6
    if not isinstance(origin_point, list) or len(origin_point) != 6:
        raise ValueError(f"原点坐标必须是长度为6的数组，当前为: {origin_point}")
    
    # 计算偏移后的坐标，并保留两位小数
    result = [
        round(origin_point[0] + offset[0], 2),  # x
        round(origin_point[1] + offset[1], 2),  # y
        round(origin_point[2] + offset[2], 2),  # z
        round(origin_point[3] + offset[3], 2),  # rx
        round(origin_point[4] + offset[4], 2),  # ry
        round(origin_point[5] + offset[5], 2),  # rz
    ]
    
    return result


def transform_single_point(point_info: Dict[str, Any]) -> Dict[str, Any]:
    """转换单个点位信息，将动态引用转换为实际坐标
    
    Args:
        point_info: 点位信息字典，可能包含：
            - point: 点位坐标（数组或引用字符串）
            - joint: 关节坐标（数组或引用字符串）
            - offset: 偏移数组 [x, y, z, rx, ry, rz]
            - origin: 原点引用字符串（与 offset 配合使用）
            - 其他字段如 remark, speed 等
            
    Returns:
        转换后的点位信息字典，所有动态引用都已解析为实际值
        
    Examples:
        >>> point_info = {
        ...     "point": "{{common/P1}}",
        ...     "remark": "坐标原点",
        ...     "speed": 41
        ... }
        >>> result = transform_single_point(point_info)
        >>> # result['point'] 将被解析为实际的坐标数组
        
        >>> offset_info = {
        ...     "offset": [10, 20, 0, 0, 0, 0],
        ...     "origin": "{{common/P1}}",
        ...     "remark": "偏移坐标到托盘上方",
        ...     "speed": 50
        ... }
        >>> result = transform_single_point(offset_info)
        >>> # result 将包含计算后的 'point' 字段
    """
    result = point_info.copy()
    
    # 处理 offset 偏移点位
    if 'offset' in result and 'origin' in result:
        offset = result['offset']
        origin_ref = result['origin']
        
        # 计算偏移后的坐标
        calculated_point = _calculate_offset_point(origin_ref, offset)
        
        # 添加 point 字段
        result['point'] = calculated_point
        
        # 移除 offset 和 origin 字段（可选，根据需求决定是否保留）
        # result.pop('offset', None)
        # result.pop('origin', None)
    
    # 处理 point 字段的引用
    if 'point' in result:
        result['point'] = _resolve_point_value(result['point'])
    
    # 处理 joint 字段的引用
    if 'joint' in result:
        result['joint'] = _resolve_point_value(result['joint'])
    
    return result


def transform_points_group(points: Union[List[Dict[str, Any]], Dict[str, Dict[str, Any]]]) -> Union[List[Dict[str, Any]], Dict[str, Dict[str, Any]]]:
    """转换组点位信息，将多个点位中的动态引用转换为实际坐标
    
    Args:
        points: 点位组，可以是：
            - 点位列表: [point_info1, point_info2, ...]
            - 点位字典: {"P1": point_info1, "P2": point_info2, ...}
            - 嵌套字典: {"group1": {"P1": point_info1, ...}, "group2": {...}}
            
    Returns:
        转换后的点位组，结构与输入相同，但所有点位都已解析
        
    Examples:
        >>> points_list = [
        ...     {"point": "{{common/P1}}", "speed": 41},
        ...     {"offset": [10, 20, 0, 0, 0, 0], "origin": "{{common/P1}}", "speed": 50}
        ... ]
        >>> result = transform_points_group(points_list)
        
        >>> points_dict = {
        ...     "P1": {"point": "{{common/P1}}", "speed": 41},
        ...     "P2": {"offset": [10, 20, 0, 0, 0, 0], "origin": "{{common/P1}}", "speed": 50}
        ... }
        >>> result = transform_points_group(points_dict)
        
        >>> nested_dict = {
        ...     "group1": {
        ...         "P1": {"point": "{{common/P1}}", "speed": 41}
        ...     },
        ...     "group2": {
        ...         "P2": {"offset": [10, 20, 0, 0, 0, 0], "origin": "{{common/P1}}", "speed": 50}
        ...     }
        ... }
        >>> result = transform_points_group(nested_dict)
    """
    if isinstance(points, list):
        # 点位列表
        return [transform_single_point(point_info) for point_info in points]
    
    elif isinstance(points, dict):
        if not points:
            return points
        
        # 检查是否是嵌套字典（第一层值也是字典，且该字典的值也是字典）
        first_value = next(iter(points.values()))
        
        if isinstance(first_value, dict):
            # 检查第一层值的值是否是点位信息（包含 point/joint/offset 等字段）
            if first_value:
                first_nested_value = next(iter(first_value.values()))
                
                # 如果第一层值的值是字典，且包含点位相关字段，则认为是嵌套字典
                if isinstance(first_nested_value, dict) and any(
                    key in first_nested_value for key in ['point', 'joint', 'offset', 'origin']
                ):
                    # 嵌套字典：{"group1": {"P1": point_info, ...}, ...}
                    return {
                        group_name: {
                            point_name: transform_single_point(point_info)
                            for point_name, point_info in group_points.items()
                        }
                        for group_name, group_points in points.items()
                    }
        
        # 点位字典：{"P1": point_info, "P2": point_info, ...}
        return {
            point_name: transform_single_point(point_info)
            for point_name, point_info in points.items()
        }
    
    else:
        raise TypeError(f"不支持的点位组类型: {type(points)}")
