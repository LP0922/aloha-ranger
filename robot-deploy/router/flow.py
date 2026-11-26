from flask import Blueprint, request, jsonify
from utils.flow_manager import flow_manager
from utils.flow_executor_manager import flow_executor_manager

# 创建蓝图
flow_bp = Blueprint('flow', __name__)

# 添加流程接口
@flow_bp.route('/api/flow/add', methods=['POST'])
def add_flow():
    """添加新流程"""
    data = request.json
    name = data.get('name')
    description = data.get('description')
    pid = data.get('pid')  # 添加pid参数
    
    if not name or not description:
        return jsonify({"success": False, "detail": "缺少必要的参数"}), 400
    
    result = flow_manager.add_flow(name, description, pid)
    return jsonify(result)

# 更新流程接口
@flow_bp.route('/api/flow/update', methods=['PUT'])
def update_flow():
    """更新流程"""
    data = request.json
    name = data.get('name')
    flow_data = data.get('flow')
    description = data.get('description')
    pid = data.get('pid')  # 添加pid参数
    
    if not name:
        return jsonify({"success": False, "detail": "缺少必要的参数"}), 400
    
    result = flow_manager.update_flow(name, flow_data, description, pid)
    return jsonify(result)

# 获取流程接口
@flow_bp.route('/api/flow/get', methods=['GET'])
def get_flow():
    """获取流程数据"""
    name = request.args.get('name')
    
    if not name:
        return jsonify({"success": False, "detail": "缺少必要的参数"}), 400
    
    result = flow_manager.get_flow(name)
    return jsonify(result)

# 获取流程列表接口
@flow_bp.route('/api/flow/list', methods=['GET'])
def list_flows():
    """获取所有流程列表"""
    result = flow_manager.list_flows()
    return jsonify(result)

# 删除流程接口
@flow_bp.route('/api/flow/delete', methods=['DELETE'])
def delete_flow():
    """删除流程"""
    data = request.json
    name = data.get('name')
    
    if not name:
        return jsonify({"success": False, "detail": "缺少必要的参数"}), 400
    
    result = flow_manager.delete_flow(name)
    return jsonify(result)

# 复制流程接口
@flow_bp.route('/api/flow/copy', methods=['POST'])
def copy_flow():
    """复制流程"""
    data = request.json
    source_name = data.get('source_name')
    target_name = data.get('target_name')
    description = data.get('description')
    pid = data.get('pid')  # 添加pid参数
    
    if not source_name or not target_name:
        return jsonify({"success": False, "detail": "缺少必要的参数"}), 400
    
    result = flow_manager.copy_flow(source_name, target_name, description, pid)
    return jsonify(result)

# 获取流程详情接口
@flow_bp.route('/api/flow/detail', methods=['GET'])
def get_flow_detail():
    """获取流程详细信息"""
    name = request.args.get('name')
    
    if not name:
        return jsonify({"success": False, "detail": "缺少必要的参数"}), 400
    
    result = flow_manager.get_flow_detail(name)
    return jsonify(result)

# 启动流程接口
@flow_bp.route('/api/flow/start', methods=['POST'])
def start_flow():
    """启动流程执行"""
    data = request.json
    name = data.get('name')
    params = data.get('params', {})  # 获取初始参数
    
    if not name:
        return jsonify({"success": False, "detail": "缺少必要的参数"}), 400
    
    result = flow_executor_manager.start_flow(name, params)
    return jsonify(result)

# 停止流程接口
@flow_bp.route('/api/flow/stop', methods=['POST'])
def stop_flow():
    """停止流程执行"""
    data = request.json
    name = data.get('name')
    
    if not name:
        return jsonify({"success": False, "detail": "缺少必要的参数"}), 400
    
    result = flow_executor_manager.stop_flow(name)
    return jsonify(result)

# 暂停流程接口
@flow_bp.route('/api/flow/pause', methods=['POST'])
def pause_flow():
    """暂停流程执行"""
    data = request.json
    name = data.get('name')
    
    if not name:
        return jsonify({"success": False, "detail": "缺少必要的参数"}), 400
    
    result = flow_executor_manager.pause_flow(name)
    return jsonify(result)

# 继续流程接口
@flow_bp.route('/api/flow/resume', methods=['POST'])
def resume_flow():
    """继续流程执行"""
    data = request.json
    name = data.get('name')
    
    if not name:
        return jsonify({"success": False, "detail": "缺少必要的参数"}), 400
    
    result = flow_executor_manager.resume_flow(name)
    return jsonify(result)

# 重置流程接口
@flow_bp.route('/api/flow/reset', methods=['POST'])
def reset_flow():
    """重置流程状态"""
    data = request.json
    name = data.get('name')
    
    if not name:
        return jsonify({"success": False, "detail": "缺少必要的参数"}), 400
    
    result = flow_executor_manager.reset_flow(name)
    return jsonify(result)

# 获取流程状态接口
@flow_bp.route('/api/flow/status', methods=['GET'])
def get_flow_status():
    """获取流程状态"""
    name = request.args.get('name')
    
    if name:
        # 获取指定流程状态
        result = flow_executor_manager.get_flow_status(name)
    else:
        # 获取所有流程状态
        result = flow_executor_manager.get_all_flow_status()
    
    return jsonify(result)

# 获取正在运行的流程实例列表接口
@flow_bp.route('/api/flow/running', methods=['GET'])
def get_running_flows():
    """获取所有正在运行的流程实例列表"""
    result = flow_executor_manager.get_running_flows()
    return jsonify(result)

# 重置节点接口
@flow_bp.route('/api/flow/node/reset', methods=['POST'])
def reset_node():
    """重置指定流程的指定节点"""
    data = request.json
    name = data.get('name')
    node_id = data.get('node_id')
    
    if not name or not node_id:
        return jsonify({"success": False, "detail": "缺少必要的参数"}), 400
    
    result = flow_executor_manager.reset_node(name, node_id)
    return jsonify(result)

# 手动完成节点接口
@flow_bp.route('/api/flow/node/complete', methods=['POST'])
def complete_node():
    """手动完成指定流程的指定节点"""
    data = request.json
    name = data.get('name')
    node_id = data.get('node_id')
    output_data = data.get('output_data')  # 可选的输出数据
    
    if not name or not node_id:
        return jsonify({"success": False, "detail": "缺少必要的参数"}), 400
    
    result = flow_executor_manager.complete_node(name, node_id, output_data)
    return jsonify(result)

# 载出流程状态接口
@flow_bp.route('/api/flow/export', methods=['POST'])
def export_flow_state():
    """载出流程状态到 history.json"""
    result = flow_executor_manager.export_state()
    return jsonify(result)

# 载入流程状态接口
@flow_bp.route('/api/flow/import', methods=['POST'])
def import_flow_state():
    """从 history.json 载入流程状态"""
    result = flow_executor_manager.import_state()
    return jsonify(result)

