from flask import Blueprint, request, jsonify
from utils.state import equ_factory, get_all_status, get_status
from utils.params import equ_params
from utils.equ_logger import EquLogger
from utils.validate import v_params
from utils.logger import logger
from utils.dynamic_params_parser import parse_dynamic_params
import importlib
import threading
import inspect
import os
import time
import random
import json

# 创建蓝图
device_bp = Blueprint('device', __name__)

# 参数校验
def check_params(params, PARAMS_DEFINITION, equ_manager):
    try:    
         # 验证参数
        v_params(params, PARAMS_DEFINITION)
        return True
    except ValueError as e:
        # 如果参数校验失败，打印错误信息并停止执行
        equ_manager.failed(detail=f"Parameter validation failed: {e}", code='1101')
        print(f"Parameter validation failed: {e}")
        return  # 或者使用 sys.exit(1) 来直接退出程序

# 状态查询接口
@device_bp.route('/api/status', methods=['GET'])
def get_status_route():
    data = request.args
    manage = data.get('manage') or None

    if manage is not None:
        status = get_status(manage)
    else:
        status = get_all_status()
    return jsonify(status)

# 参数查询接口
@device_bp.route('/api/params', methods=['GET'])
def get_params():
    data = request.args
    key_name = data.get('key_name')
    
    if key_name:
        try:
            params = equ_params.get_path(key_name)
            return jsonify(params)
        except Exception as e:
            return jsonify({"success": False, "detail": str(e)})
    else:
        params = equ_params.get()
        return jsonify(params)

# 参数修改接口
@device_bp.route('/api/params', methods=['PUT'])
def modify_params():
    data = request.json
    key_name = data.get('key_name')
    value = data.get('value')
    if key_name:
        try:
            equ_params.update_path(key_name, value)
            return jsonify({"success": True, "detail": "修改成功"})
        except Exception as e:
            return jsonify({"success": False, "detail": str(e)})
    else:
        return jsonify({"success": False, "detail": "缺少必要的参数"})

# 操作按钮接口
@device_bp.route('/api/operate', methods=['POST'])
def operate():
    data = request.json
    key_name = data.get('key_name')
    params = data.get('params')
    
    if not key_name:
        return jsonify({"success": False, "detail": "缺少必要的参数","code":-1})
    
    # 动态加载模块
    module_name = f"service.operate.{key_name}"
    module = importlib.import_module(module_name)
    
    # 判断传递过来的params中是否存在manage，如果存在使用存在的，不存在再去文件中加载
    manage = None
    if params and isinstance(params, dict) and 'manage' in params:
        manage = params.get('manage')
    
    if not manage:
        manage = module.EQUIPMENT_NAME or "system"

    try:
        # 实例子化设备类
        equ_manager = equ_factory(manage)
        equ_manager.set_equ_status(status="busy")
        # 实例子化日志类
        equ_logger = EquLogger(manage)
        
        # 动态参数解析
        if params:
            params = parse_dynamic_params(params, module.PARAMS_DEFINITION)
            logger.info(f"动态参数解析完成: {params}")
        
        # 参数校验
        check_status =  check_params(params,module.PARAMS_DEFINITION,equ_manager)
        if check_status == True:
            # 检查main函数的参数数量，兼容不同参数数量的main函数
            sig = inspect.signature(module.main)
            param_count = len(sig.parameters)
            
            if param_count == 1:
                # 只接受params参数
                thread = threading.Thread(target=module.main, args=(params,))
            elif param_count == 2:
                # 接受params, equ_manager两个参数
                thread = threading.Thread(target=module.main, args=(params, equ_manager))
            elif param_count == 3:
                # 接受params, equ_manager, equ_logger三个参数
                thread = threading.Thread(target=module.main, args=(params, equ_manager, equ_logger))
            elif param_count == 4:
                # 接受params, equ_manager, equ_logger, equ_params四个参数
                thread = threading.Thread(target=module.main, args=(params, equ_manager, equ_logger, equ_params))
            else:
                # 其他情况，尝试只传递params参数
                thread = threading.Thread(target=module.main, args=(params,))
            
            thread.start()
        return jsonify({"success": True, "detail": "下发成功"})
    except ModuleNotFoundError:
        return jsonify({"success": False, "detail": f"未找到操作 {key_name}","code":-1})
    except AttributeError:
        return jsonify({"success": False, "detail": f"操作 {key_name} 中没有 main 方法","code":-1})
    except Exception as e:
        return jsonify({"success": False, "detail": str(e),"code":-1})

# 技能执行接口
@device_bp.route('/api/order', methods=['POST'])
def order():
    data = request.json
    key_name = data.get('key_name')
    params = data.get('params')
    task_id = data.get('task_id')
    
    if not key_name or not task_id:
        return jsonify({"success": False, "detail": "缺少必要的参数","code":-1})
    
    # 动态加载模块
    module_name = f"service.order.{key_name}"
    module = importlib.import_module(module_name)
    
    # 判断传递过来的params中是否存在manage，如果存在使用存在的，不存在再去文件中加载
    manage = None
    if params and isinstance(params, dict) and 'manage' in params:
        manage = params.get('manage')

    # 如果技能是flow_start，则使用flow_start_time作为manage(特殊处理)
    if key_name == "flow_start":
        uid = time.strftime('%H%M%S') + f'{random.randint(1000, 9999):04d}'
        manage = "flow_"+uid
        params['manage'] = manage
    
    if not manage:
        manage = module.EQUIPMENT_NAME or "system"
    
    # 实例子化设备类
    equ_manager = equ_factory(manage)
    # 实例子化日志类
    equ_logger = EquLogger(manage)
    if equ_manager.equ['status'] == "busy":
        logger.warning(f"技能{key_name}未执行,设备繁忙！")
        return jsonify({"success": False, "detail": "设备繁忙！","code":0})

    if equ_manager.equ['task']['status'] == "running":
        logger.warning(f"技能{key_name}未执行,设备正在执行{equ_manager.equ['task']['order']}任务！")
        return jsonify({"success": False, "detail": "设备正在执行其他任务！","code":0})
    
    # 处理锁的逻辑
    lock_key = params.get('lock_key', None)  # 安全地获取 lock_key
    lock = params.get('lock', None)  # 安全地获取 lock_key
    # print(lock,lock_key)
    if equ_params.unlock(lock_key) == False:
        return jsonify({"success": False, "detail": "设备已锁定！","code":1})
    try:
        # 上锁
        equ_params.lock(lock)
        
        equ_manager.running({"task_id": task_id, "order": key_name})

        # 动态参数解析
        if params:
            params = parse_dynamic_params(params, module.PARAMS_DEFINITION)
            logger.info(f"动态参数解析完成: {params}")

        # 参数校验
        check_status =  check_params(params,module.PARAMS_DEFINITION,equ_manager)
        if check_status == True:
            # 检查main函数的参数数量，兼容不同参数数量的main函数
            sig = inspect.signature(module.main)
            param_count = len(sig.parameters)
            
            if param_count == 1:
                # 只接受params参数
                thread = threading.Thread(target=module.main, args=(params,))
            elif param_count == 2:
                # 接受params, equ_manager两个参数
                thread = threading.Thread(target=module.main, args=(params, equ_manager))
            elif param_count == 3:
                # 接受params, equ_manager, equ_logger三个参数
                thread = threading.Thread(target=module.main, args=(params, equ_manager, equ_logger))
            elif param_count == 4:
                # 接受params, equ_manager, equ_logger, equ_params四个参数
                thread = threading.Thread(target=module.main, args=(params, equ_manager, equ_logger, equ_params))
            else:
                # 其他情况，尝试只传递params参数
                thread = threading.Thread(target=module.main, args=(params,))
            
            thread.start()
        return jsonify({"success": True, "detail": "下发成功","task_id":task_id,"manage":manage})
    except ModuleNotFoundError:
        return jsonify({"success": False, "detail": f"未找到技能 {key_name}","code":-1})
    except AttributeError:
        return jsonify({"success": False, "detail": f"技能 {key_name} 中没有 main 方法","code":-1})
    except Exception as e:
        return jsonify({"success": False, "detail": str(e),"code":-1})

# 配置详情接口
@device_bp.route('/api/config-detail', methods=['GET'])
def get_py_files():
    # 获取环境变量 APP_NAME 的值
    app_name = os.getenv('APP_NAME', 'DefaultAppName')  # 如果环境变量不存在，使用默认值
    # 定义要查找的目录
    order_dir = './service/order'
    operate_dir = './service/operate'

    # 初始化返回体
    # 构建完整的应用图标URL地址
    request_url = request.url_root.rstrip('/')  # 获取当前服务的根URL
    app_img = f"{request_url}/public/assets/logo.png"  # 设置应用图标完整路径
    response = {
        "app_name": app_name,
        "app_img": app_img,
        "orders": [],
        "operates": []
    }

    # 序列化函数（只用于 jsonify）
    def serialize_params_definition(params_def, file_name=""):
        result = {}
        for key, value in params_def.items():
            try:
                result[key] = value.copy()
                # 处理类型对象
                if isinstance(result[key].get("type"), type):
                    result[key]["type"] = result[key]["type"].__name__
                # 处理其他不可序列化的对象
                elif not isinstance(result[key].get("type"), (str, int, float, bool, list, dict, type(None))):
                    result[key]["type"] = str(result[key].get("type"))
                
                # 验证序列化结果
                try:
                    json.dumps(result[key])
                except TypeError as e:
                    file_info = f" ({file_name})" if file_name else ""
                    print(f"❌ 参数序列化错误 - 参数 '{key}' 序列化失败{file_info}，原因: {e}")
                    print(f"   问题参数值: {result[key]}")
                    # 如果序列化失败，使用字符串表示
                    result[key] = str(value)
                    
            except Exception as e:
                file_info = f" ({file_name})" if file_name else ""
                print(f"❌ 参数序列化错误 - 参数 '{key}' 序列化失败{file_info}，原因: {e}")
                # 如果序列化失败，使用字符串表示
                result[key] = str(value)
        return result

    # 辅助函数：从文件中提取 PARAMS_DEFINITION
    def extract_params_definition(file_path):
        try:
            spec = importlib.util.spec_from_file_location("module.name", file_path)
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
            return getattr(module, 'PARAMS_DEFINITION', {})
        except ImportError as e:
            skill_name = os.path.basename(file_path).replace('.py', '')
            print(f"❌ 技能声明错误 - {skill_name} 技能导入失败，原因: {e}")
            return {}
        except Exception as e:
            skill_name = os.path.basename(file_path).replace('.py', '')
            print(f"❌ 技能声明错误 - {skill_name} 技能加载失败，原因: {e}")
            return {}
    
    # 辅助函数：从文件中提取 REMARK
    def extract_remark_definition(file_path):
        try:
            spec = importlib.util.spec_from_file_location("module.name", file_path)
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
            return getattr(module, 'REMARK', '')
        except ImportError as e:
            skill_name = os.path.basename(file_path).replace('.py', '')
            print(f"❌ 技能声明错误 - {skill_name} 技能导入失败，原因: {e}")
            return ''
        except Exception as e:
            skill_name = os.path.basename(file_path).replace('.py', '')
            print(f"❌ 技能声明错误 - {skill_name} 技能加载失败，原因: {e}")
            return ''

    # 辅助函数：从文件中提取 EQUIPMENT_NAME
    def extract_equipment_name(file_path):
        try:
            spec = importlib.util.spec_from_file_location("module.name", file_path)
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
            return getattr(module, 'EQUIPMENT_NAME', '')
        except ImportError as e:
            skill_name = os.path.basename(file_path).replace('.py', '')
            print(f"❌ 技能声明错误 - {skill_name} 技能导入失败，原因: {e}")
            return ''
        except Exception as e:
            skill_name = os.path.basename(file_path).replace('.py', '')
            print(f"❌ 技能声明错误 - {skill_name} 技能加载失败，原因: {e}")
            return ''

    # 辅助函数：从文件中提取 RESULT_RETURN
    def extract_result_return(file_path):
        try:
            spec = importlib.util.spec_from_file_location("module.name", file_path)
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
            return getattr(module, 'RESULT_RETURN', {})
        except ImportError as e:
            skill_name = os.path.basename(file_path).replace('.py', '')
            print(f"❌ 技能声明错误 - {skill_name} 技能导入失败，原因: {e}")
            return {}
        except Exception as e:
            skill_name = os.path.basename(file_path).replace('.py', '')
            print(f"❌ 技能声明错误 - {skill_name} 技能加载失败，原因: {e}")
            return {}

    # 遍历 /service/order 目录下的 .py 文件
    if os.path.exists(order_dir):
        for file in os.listdir(order_dir):
            if file.endswith('.py'):
                try:
                    file_name = file[:-3]  # 去掉 .py 后缀
                    file_path = os.path.join(order_dir, file)
                    
                    # 提取各个定义
                    params_definition = extract_params_definition(file_path)
                    remark = extract_remark_definition(file_path)
                    equipment_name = extract_equipment_name(file_path)
                    result_return = extract_result_return(file_path)
                    
                    # 序列化参数定义
                    try:
                        params_definition = serialize_params_definition(params_definition, file_name)
                    except Exception as e:
                        print(f"❌ 参数序列化错误 - {file_name} 技能参数定义序列化失败，原因: {e}")
                        params_definition = {}
                    
                    # 序列化结果返回定义
                    try:
                        result_return = serialize_params_definition(result_return, file_name)
                    except Exception as e:
                        print(f"❌ 结果序列化错误 - {file_name} 技能结果定义序列化失败，原因: {e}")
                        result_return = {}
                    
                    response["orders"].append({
                        "equipment_name": equipment_name,
                        "name": file_name,
                        "params": params_definition,
                        "remark": remark,
                        "result_return": result_return
                    })
                except Exception as e:
                    skill_name = file.replace('.py', '')
                    print(f"❌ 技能声明错误 - {skill_name} 技能处理失败，原因: {e}")
                    continue

    # 遍历 /service/operate 目录下的 .py 文件
    if os.path.exists(operate_dir):
        for file in os.listdir(operate_dir):
            if file.endswith('.py'):
                try:
                    file_name = file[:-3]  # 去掉 .py 后缀
                    file_path = os.path.join(operate_dir, file)
                    
                    # 提取各个定义
                    params_definition = extract_params_definition(file_path)
                    remark = extract_remark_definition(file_path)
                    equipment_name = extract_equipment_name(file_path)
                    result_return = extract_result_return(file_path)
                    
                    # 序列化参数定义
                    try:
                        params_definition = serialize_params_definition(params_definition, file_name)
                    except Exception as e:
                        print(f"❌ 参数序列化错误 - {file_name} 操作参数定义序列化失败，原因: {e}")
                        params_definition = {}
                    
                    # 序列化结果返回定义
                    try:
                        result_return = serialize_params_definition(result_return, file_name)
                    except Exception as e:
                        print(f"❌ 结果序列化错误 - {file_name} 操作结果定义序列化失败，原因: {e}")
                        result_return = {}
                    
                    response["operates"].append({
                        "equipment_name": equipment_name,
                        "name": file_name,
                        "params": params_definition,
                        "remark": remark,
                        "result_return": result_return
                    })
                except Exception as e:
                    skill_name = file.replace('.py', '')
                    print(f"❌ 技能声明错误 - {skill_name} 技能处理失败，原因: {e}")
                    continue

    try:
        return jsonify(response)
    except TypeError as e:
        print(f"❌ JSON序列化错误 - 配置详情接口返回数据序列化失败，原因: {e}")
        print(f"   请检查技能或操作文件中的数据类型定义，确保所有值都是JSON可序列化的")
        
        # 尝试定位问题文件
        problematic_files = []
        try:
            # 检查orders中的每个文件
            for order in response.get("orders", []):
                try:
                    json.dumps(order)
                except TypeError:
                    problematic_files.append(f"技能: {order.get('name', 'unknown')}")
            
            # 检查operates中的每个文件
            for operate in response.get("operates", []):
                try:
                    json.dumps(operate)
                except TypeError:
                    problematic_files.append(f"操作: {operate.get('name', 'unknown')}")
            
            if problematic_files:
                print(f"   可能的问题文件: {', '.join(problematic_files)}")
        except:
            pass
        
        # 返回一个简化的错误响应
        return jsonify({
            "success": False,
            "detail": "配置详情加载失败，请检查技能声明",
            "error": "JSON序列化错误，请检查数据类型定义",
            "problematic_files": problematic_files
        }), 500
    except Exception as e:
        print(f"❌ 配置详情接口错误 - 未知错误，原因: {e}")
        return jsonify({
            "success": False,
            "detail": "配置详情加载失败",
            "error": str(e)
        }), 500

# 登录接口
@device_bp.route('/api/login', methods=['POST'])
def login():
    # 获取请求中的用户名和密码
    data = request.json
    username = data.get('username')
    password = data.get('password')

    # 检查是否缺少必要的参数
    if not username or not password:
        return jsonify({"success": False, "detail": "缺少必要的参数"}), 400

    # 从环境变量中获取用户名和密码
    APP_USER = os.getenv('APP_USER', 'admin')  # 默认值为 admin
    APP_PASSWORD = os.getenv('APP_PASSWORD', 'iqr123456')  # 默认值为 iqr123456

    # 验证用户名和密码
    if username == APP_USER and password == APP_PASSWORD:
        return jsonify({"success": True, "detail": "登录成功"}), 200
    else:
        return jsonify({"success": False, "detail": "用户名或密码错误"}), 401

# 日志查看接口
@device_bp.route('/api/logs', methods=['GET'])
def get_logs():
    """获取指定日期的日志内容"""
    from datetime import datetime, date
    
    # 获取日期参数，默认为今日
    date_str = request.args.get('date')
    
    if date_str:
        try:
            # 验证日期格式
            datetime.strptime(date_str, '%Y-%m-%d')
            target_date = date_str
        except ValueError:
            return jsonify({"success": False, "detail": "日期格式错误，请使用 YYYY-MM-DD 格式"}), 400
    else:
        # 默认使用今日日期
        target_date = date.today().strftime('%Y-%m-%d')
    
    # 构建日志文件路径
    log_file_path = os.path.join('logs', f'{target_date}.log')
    
    try:
        if os.path.exists(log_file_path):
            with open(log_file_path, 'r', encoding='utf-8') as f:
                log_content = f.read()
            
            # 按行分割日志内容
            log_lines = log_content.strip().split('\n') if log_content.strip() else []
            
            return jsonify({
                "success": True,
                "date": target_date,
                "total_lines": len(log_lines),
                "content": log_lines
            })
        else:
            return jsonify({
                "success": True,
                "date": target_date,
                "total_lines": 0,
                "content": [],
                "message": f"该日期({target_date})的日志文件不存在"
            })
    except Exception as e:
        return jsonify({
            "success": False,
            "detail": f"读取日志文件失败: {str(e)}"
        }), 500
