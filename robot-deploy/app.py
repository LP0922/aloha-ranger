from flask import Flask, redirect, url_for, jsonify, Response, request
from flask_cors import CORS  # type: ignore
from apscheduler.schedulers.background import BackgroundScheduler # type: ignore
from utils.logger import logger
from utils.flow_executor_manager import flow_executor_manager
import importlib
import threading
import logging
import os
import time
import atexit
import signal
import json
from urllib.error import HTTPError, URLError
from urllib.request import urlopen, Request

from dotenv import load_dotenv

# 加载 .env 文件
load_dotenv()

# 导入路由模块
from router.device import device_bp
from router.flow import flow_bp
from router.ros_map import ros_map_bp
from router.task import task_bp


app = Flask(__name__, static_folder="public")  # 设置静态资源目录为 public
CORS(app)  # 允许跨域请求

# 初始化 APScheduler
scheduler = BackgroundScheduler()

# 加载任务模块
def load_tasks():
    tasks_dir = "scheduled"
    for file in os.listdir(tasks_dir):
        if file.endswith(".py") and file not in ("__init__.py", "task1.py"):
            module_name = file[:-3]  # 去掉 .py 后缀
            module_path = f"{tasks_dir}.{module_name}"
            try: 
                module = importlib.import_module(module_path)
                if hasattr(module, "run") and hasattr(module, "SCHEDULE_CONFIG"):
                    schedule_config = module.SCHEDULE_CONFIG
                    trigger = schedule_config.pop("trigger")
                    scheduler.add_job(module.run, trigger, **schedule_config)
                    # print(f"Loaded task: {module_name}")
            except Exception as e:
                print(f"Failed to load task {module_name}: {e}")

# 启动调度器 （如不需要定时任务关闭此项）
logger.info(f"启动定时任务...")
# # 设置调度器的日志级别为ERROR，只显示错误信息
scheduler._logger.setLevel(logging.ERROR)
scheduler.start()
load_tasks()
# 添加机械臂状态推送任务
# scheduler.add_job(status_job, 'interval', seconds=1, id='arm_status_push')

# 程序启动时执行init
def run_init():
    """程序启动时自动执行init技能"""
    try:
        logger.info("程序启动，开始执行init函数...")
        
        # 动态加载init模块
        module_name = "init"
        module = importlib.import_module(module_name)
        
        # 在后台线程中调用模块的 run 方法
        thread = threading.Thread(target=module.run)
        thread.daemon = True  # 设置为守护线程，主程序退出时自动结束
        thread.start()
        logger.info("init技能已启动执行")
            
    except Exception as e:
        logger.error(f"执行init技能失败: {e}")

# 程序启动时载入流程状态
def load_flow_state():
    """程序启动时自动载入流程状态"""
    # 检查环境变量，控制是否自动载入
    auto_import = os.getenv('AUTO_IMPORT_STATE', 'true').lower() in ('true', '1', 'yes', 'on')
    if not auto_import:
        logger.info("自动载入流程状态已禁用（AUTO_IMPORT_STATE=false）")
        return
    
    try:
        logger.info("程序启动，开始载入流程状态...")
        result = flow_executor_manager.import_state()
        if result.get("success"):
            logger.info(f"流程状态载入成功: {result.get('detail')}")
            restored_flows = result.get("data", {}).get("restored_flows", [])
            if restored_flows:
                logger.info(f"已恢复 {len(restored_flows)} 个流程: {', '.join(restored_flows)}")
        else:
            logger.warning(f"流程状态载入失败或无历史状态: {result.get('detail')}")
    except Exception as e:
        logger.error(f"载入流程状态失败: {e}")

# 程序退出时载出流程状态
def export_flow_state():
    """程序退出时自动载出流程状态"""
    # 检查环境变量，控制是否自动载出
    auto_export = os.getenv('AUTO_EXPORT_STATE', 'true').lower() in ('true', '1', 'yes', 'on')
    if not auto_export:
        logger.info("自动载出流程状态已禁用（AUTO_EXPORT_STATE=false）")
        return
    
    try:
        logger.info("程序退出，开始载出流程状态...")
        result = flow_executor_manager.export_state()
        if result.get("success"):
            logger.info(f"流程状态载出成功: {result.get('detail')}")
            exported_flows = result.get("data", {}).get("exported_flows", [])
            if exported_flows:
                logger.info(f"已保存 {len(exported_flows)} 个流程状态: {', '.join(exported_flows)}")
        else:
            logger.warning(f"流程状态载出失败: {result.get('detail')}")
    except Exception as e:
        logger.error(f"载出流程状态失败: {e}")

# 注册退出处理函数
def setup_exit_handlers():
    """设置程序退出时的处理函数"""
    # 检查环境变量，控制是否自动载出
    auto_export = os.getenv('AUTO_EXPORT_STATE', 'true').lower() in ('true', '1', 'yes', 'on')
    if not auto_export:
        logger.info("自动载出流程状态已禁用，跳过退出处理函数注册（AUTO_EXPORT_STATE=false）")
        return
    
    # 使用 atexit 注册正常退出时的处理
    atexit.register(export_flow_state)
    
    # 注册信号处理函数（捕获 Ctrl+C 和 SIGTERM）
    def signal_handler(signum, frame):
        logger.info(f"收到退出信号 {signum}，开始载出流程状态...")
        export_flow_state()
        # 给一点时间让载出完成
        time.sleep(0.5)
        os._exit(0)
    
    # 注册 SIGINT (Ctrl+C) 和 SIGTERM 信号处理
    # 注意：Windows 可能不支持某些信号，使用 try-except 处理
    try:
        signal.signal(signal.SIGINT, signal_handler)
    except (AttributeError, ValueError):
        # Windows 或其他不支持的系统
        pass
    
    try:
        signal.signal(signal.SIGTERM, signal_handler)
    except (AttributeError, ValueError):
        # Windows 或其他不支持的系统
        pass


# 禁用 Flask 的默认日志记录器
# 配置日志记录器
logging.basicConfig(level=logging.WARNING)
log = logging.getLogger('werkzeug')
log.setLevel(logging.WARNING)

# 禁用 Flask 的默认日志记录器
app.logger.disabled = True
log.disabled = True

# 禁用 APScheduler 的日志输出
apscheduler_logger = logging.getLogger('apscheduler')
apscheduler_logger.setLevel(logging.ERROR)
apscheduler_logger.disabled = True

# 注册蓝图
app.register_blueprint(device_bp)
app.register_blueprint(flow_bp)
app.register_blueprint(ros_map_bp)
app.register_blueprint(task_bp)


@app.route('/config.json')
def topic_config():
    config_path = os.path.join(app.static_folder, 'params', 'robot_communication.json')
    with open(config_path, encoding='utf-8') as config_file:
        return jsonify({'topics': json.load(config_file).get('topic', [])})


@app.route('/api/iqr/<resource>', methods=['GET', 'POST'])
def iqr_proxy(resource):
    allowed = {'GET': {'map', 'state'}, 'POST': {'point', 'axis', 'undo',
               'clear', 'stop', 'goto', 'run', 'runall'}}
    if resource not in allowed[request.method]:
        return jsonify({'ok': False, 'why': 'unknown resource'}), 404
    try:
        data = request.get_data() if request.method == 'POST' else None
        req = Request('http://127.0.0.1:8080/api/' + resource, data=data,
                      headers={'Content-Type': 'application/json'}, method=request.method)
        with urlopen(req, timeout=5) as upstream:
            return Response(upstream.read(), status=upstream.status,
                            content_type=upstream.headers.get('Content-Type', 'application/json'))
    except HTTPError as error:
        return Response(error.read(), status=error.code,
                        content_type=error.headers.get('Content-Type', 'application/json'))
    except (URLError, TimeoutError, OSError):
        return jsonify({'ok': False, 'why': 'robot web service unavailable'}), 503


@app.route('/iqr/console')
def iqr_console():
    try:
        with urlopen('http://127.0.0.1:8080/', timeout=5) as upstream:
            html = upstream.read().decode('utf-8').replace('/api/', '/api/iqr/')
            return Response(html, content_type='text/html; charset=utf-8',
                            headers={'Cache-Control': 'no-store'})
    except (URLError, TimeoutError, OSError):
        return Response('Robot console unavailable', status=503, content_type='text/plain')


# 重定向根路径到 /public/web/index.html
@app.route('/')
def index():
    # 当访问根路径时，重定向到 /web/index.html
    return redirect(url_for('static', filename='rcnweb/index.html'))

if __name__ == '__main__':
    # 获取环境变量 PORT 的值
    PORT = os.getenv('PORT', 5059)  # 如果环境变量不存在，使用默认值
    
    # 设置退出处理函数（在启动前设置，确保退出时能执行）
    setup_exit_handlers()
    
    # 程序启动时载入流程状态
    load_flow_state()
    
    # 程序启动时执行init技能
    run_init()
    
    # 使用彩色打印
    if os.environ.get('WERKZEUG_RUN_MAIN') != 'true':
        logger.info(f"服务已启动,监听地址:0.0.0.0:{PORT}")
        logger.info(f"浏览器访问:http://localhost:{PORT}")
        logger.warning("退出程序:Control+C")
        

    # app.run(debug=True, host='0.0.0.0', port=PORT)
    app.run(debug=False, host='0.0.0.0', port=PORT, use_reloader=False)
