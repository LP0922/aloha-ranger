'''
Author: Mr_Yao 2316718372@qq.com
Date: 2025-04-16 14:24:18
LastEditors: Mr_Yao 2316718372@qq.com
LastEditTime: 2025-04-16 17:36:53
FilePath: /py_mock/utils/validate_params.py
Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
'''
import re

def v_params(params: dict, params_definition: dict) -> None:
    """
    验证参数是否符合指定的定义。

    Args:
        params (dict): 要验证的参数字典。
        params_definition (dict): 参数定义字典，包含字段名称、类型和描述。
            - 键为参数名称。
            - 值为一个字典，包含以下键：
                - 'type': 参数的期望类型。
                - 'description': 参数的描述（可选）。
                - 'required': 是否为必填字段（可选，默认为False）。
                - 'min': 最小值（可选，仅对数值类型有效）。
                - 'max': 最大值（可选，仅对数值类型有效）。
                - 'regex': 正则表达式（可选，仅对字符串类型有效）。

    Raises:
        ValueError: 如果参数缺失、类型不匹配或值超出范围。
    """
    for field, field_info in params_definition.items():
        # 检查是否为必填字段
        is_required = field_info.get("required", False)
        
        # 必填字段检查
        if is_required and field not in params:
            raise ValueError(f"必填字段 '{field}' 缺失")
        
        # 如果字段不存在且不是必填字段，跳过后续校验
        if field not in params:
            continue
            
        value = params[field]
        expected_type = field_info["type"]

        # 类型检查
        if not isinstance(value, expected_type):
            raise ValueError(f"字段 '{field}' 的类型必须是 {expected_type.__name__}, "
                             f"但实际类型是 {type(value).__name__},{field}:{value}")

        # 数值类型范围检查
        if isinstance(value, (int, float)):
            if "min" in field_info and value < field_info["min"]:
                raise ValueError(f"字段 '{field}' 的值必须 >= {field_info['min']}")
            if "max" in field_info and value > field_info["max"]:
                raise ValueError(f"字段 '{field}' 的值必须 <= {field_info['max']}")

        # 字符串正则校验
        if isinstance(value, str) and "regex" in field_info:
            if not re.match(field_info["regex"], value):
                raise ValueError(f"字段 '{field}' 的值不符合正则表达式模式 {field_info['regex']}")

def v_result(result: dict, skill_name: str) -> None:
    """
    验证技能返回值的类型是否符合预先设计好的返回类型。
    
    Args:
        result (dict): 要验证的返回结果字典
        skill_name (str): 技能名称，用于动态加载对应的 RESULT_RETURN 定义
        
    Raises:
        ImportError: 如果无法导入技能模块
        AttributeError: 如果技能模块中没有 RESULT_RETURN 定义
        ValueError: 如果返回结果不符合定义要求
    """
    import importlib
    import os
    
    try:
        # 动态导入技能模块
        module_name = f"service.order.{skill_name}"
        module = importlib.import_module(module_name)
        
        # 获取 RESULT_RETURN 定义
        result_return_definition = getattr(module, 'RESULT_RETURN', {})
        
        # 如果没有定义 RESULT_RETURN，则默认验证通过
        if not result_return_definition:
            return
            
        # 验证返回结果
        for field, field_info in result_return_definition.items():
            # 检查字段是否存在
            if field not in result:
                raise ValueError(f"返回结果中缺少字段 '{field}'")
                
            value = result[field]
            expected_type = field_info["type"]
            
            # 类型检查
            if not isinstance(value, expected_type):
                raise ValueError(f"字段 '{field}' 的类型必须是 {expected_type.__name__}, "
                               f"但实际类型是 {type(value).__name__}")
                
            # 数值类型范围检查
            if isinstance(value, (int, float)):
                if "min" in field_info and value < field_info["min"]:
                    raise ValueError(f"字段 '{field}' 的值必须 >= {field_info['min']}")
                if "max" in field_info and value > field_info["max"]:
                    raise ValueError(f"字段 '{field}' 的值必须 <= {field_info['max']}")
                    
            # 字符串正则校验
            if isinstance(value, str) and "regex" in field_info:
                if not re.match(field_info["regex"], value):
                    raise ValueError(f"字段 '{field}' 的值不符合正则表达式模式 {field_info['regex']}")
                    
    except ImportError as e:
        raise ImportError(f"无法导入技能模块 '{skill_name}': {e}")
    except AttributeError as e:
        raise AttributeError(f"技能模块 '{skill_name}' 中没有 RESULT_RETURN 定义: {e}")
    except Exception as e:
        if isinstance(e, (ImportError, AttributeError, ValueError)):
            raise e
        else:
            raise Exception(f"验证返回值时发生异常: {e}")