from flask import Blueprint, request, jsonify
from utils.task_manager import task_manager
from datetime import datetime, timedelta
import os
import json

# 创建蓝图
task_bp = Blueprint('task', __name__)

# 任务创建接口
@task_bp.route('/api/task/create', methods=['POST'])
def create_task():
    """创建新任务"""
    data = request.json
    
    # 获取必须字段
    manage = data.get('manage')
    task_id = data.get('task_id')
    
    # 验证必须字段
    if not manage or not task_id:
        return jsonify({"success": False, "detail": "缺少必要的参数: manage 和 task_id"}), 400
    
    # 获取可选字段
    title = data.get('title')
    
    # 创建任务
    result = task_manager.create_task(manage, task_id, title)
    return jsonify(result)

# 获取任务信息接口
@task_bp.route('/api/task/get', methods=['GET'])
def get_task():
    """获取任务信息，支持可选的日期参数"""
    task_id = request.args.get('task_id')
    date = request.args.get('date')  # 可选的日期参数
    
    if not task_id:
        return jsonify({"success": False, "detail": "缺少必要的参数: task_id"}), 400
    
    # 验证日期格式（如果提供了日期参数）
    if date:
        try:
            datetime.strptime(date, '%Y-%m-%d')
        except ValueError:
            return jsonify({"success": False, "detail": "日期格式错误，请使用 YYYY-MM-DD 格式"}), 400
    
    result = task_manager.get_task(task_id, date=date)
    return jsonify(result)

# 获取任务列表接口
@task_bp.route('/api/task/list', methods=['GET'])
def list_tasks():
    """获取所有任务列表，支持按日期查询，默认最近一天"""
    date_str = request.args.get('date')
    result = task_manager.list_tasks(date=date_str)
    return jsonify(result)

# 查询任务日志接口
@task_bp.route('/api/task/logs', methods=['GET'])
def get_task_logs():
    """查询任务日志，支持按日期查询，默认最近一天"""
    date_str = request.args.get('date')
    
    # 如果没有指定日期，默认使用最近一天
    if not date_str:
        target_date = datetime.now().strftime('%Y-%m-%d')
    else:
        try:
            # 验证日期格式
            datetime.strptime(date_str, '%Y-%m-%d')
            target_date = date_str
        except ValueError:
            return jsonify({"success": False, "detail": "日期格式错误，请使用 YYYY-MM-DD 格式"}), 400
    
    # 构建日志文件路径
    log_file = os.path.join('logs', 'task_log', f'{target_date}.json')
    
    try:
        if os.path.exists(log_file):
            with open(log_file, 'r', encoding='utf-8') as f:
                log_data = json.load(f)
            
            return jsonify({
                "success": True,
                "date": target_date,
                "total": len(log_data),
                "data": log_data
            })
        else:
            return jsonify({
                "success": True,
                "date": target_date,
                "total": 0,
                "data": [],
                "message": f"该日期({target_date})的日志文件不存在"
            })
    except json.JSONDecodeError as e:
        return jsonify({
            "success": False,
            "detail": f"日志文件格式错误: {str(e)}"
        }), 500
    except Exception as e:
        return jsonify({
            "success": False,
            "detail": f"读取日志文件失败: {str(e)}"
        }), 500
