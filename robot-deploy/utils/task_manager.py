import threading
import time
import json
import os
from datetime import datetime, timedelta
from utils.logger import logger
from utils.state import get_status
from logging.handlers import TimedRotatingFileHandler
import logging


class TaskManager:
    """任务管理器，负责管理任务状态和后台轮询"""
    
    def __init__(self):
        self.tasks = {}  # 存储任务信息 {task_id: task_info}
        self.lock = threading.Lock()  # 线程锁
        
    def create_task(self, manage, task_id, title=None):
        """创建新任务"""
        with self.lock:
            if task_id in self.tasks:
                return {"success": False, "detail": f"任务 {task_id} 已存在"}
            
            task_info = {
                "task_id": task_id,
                "manage": manage,
                "title": title or f"任务-{task_id}",
                "status": "created",
                "task_detail": None,  # 单个对象，每次更新覆盖
                "create_time": datetime.now().isoformat(),
                "start_time": None,
                "end_time": None,
                "polling_thread": None,
                "stop_polling": False
            }
            
            self.tasks[task_id] = task_info
            
            # 启动后台轮询线程
            polling_thread = threading.Thread(
                target=self._poll_task_status,
                args=(task_id, manage),
                daemon=True
            )
            polling_thread.start()
            task_info["polling_thread"] = polling_thread
            
            logger.info(f"任务创建成功: task_id={task_id}, manage={manage}, title={title}")
            return {"success": True, "detail": "任务创建成功", "task_id": task_id}
    
    def _poll_task_status(self, task_id, manage):
        """后台轮询任务状态"""
        task_info = self.tasks.get(task_id)
        if not task_info:
            return
        
        start_wait_time = time.time()  # 记录开始等待时间
        first_status_time = None  # 记录首次获取到状态的时间
        poll_interval = 1.0  # 轮询间隔1秒
        max_wait_time = 3.0  # 最大等待时间3秒
        
        logger.info(f"开始轮询任务状态: task_id={task_id}, manage={manage}")
        
        while not task_info.get("stop_polling", False):
            try:
                # 查询状态
                status_data = get_status(manage)
                
                # 获取任务信息
                task_status = status_data.get("task", {})
                current_task_id = task_status.get("task_id")
                task_status_value = task_status.get("status")
                
                # 记录首次获取到状态的时间
                if first_status_time is None and current_task_id == task_id:
                    first_status_time = time.time()
                    task_info["start_time"] = datetime.now().isoformat()
                    task_info["status"] = "running"
                    logger.info(f"任务开始执行: task_id={task_id}")
                
                # 更新状态详情（覆盖，而不是追加）
                task_info["task_detail"] = {
                    "timestamp": datetime.now().isoformat(),
                    "status": status_data.get("status"),
                    "task": task_status.copy(),
                    "message": status_data.get("message", ""),
                    "fault_code": status_data.get("fault_code", "")
                }
                
                # 检查任务是否完成
                if current_task_id == task_id:
                    if task_status_value in ["success", "failed", "pass"]:
                        # 任务完成
                        task_info["status"] = "completed"
                        task_info["end_time"] = datetime.now().isoformat()
                        task_info["stop_polling"] = True
                        logger.info(f"任务执行完成: task_id={task_id}, status={task_status_value}")
                        break
                
                # 检查是否超过3秒还未开始
                elapsed_time = time.time() - start_wait_time
                if elapsed_time >= max_wait_time and first_status_time is None:
                    task_info["status"] = "timeout"
                    task_info["end_time"] = datetime.now().isoformat()
                    task_info["stop_polling"] = True
                    logger.warning(f"任务超时未开始: task_id={task_id}, 等待时间={elapsed_time:.2f}秒")
                    break
                
                # 等待1秒后继续轮询
                time.sleep(poll_interval)
                
            except Exception as e:
                logger.error(f"轮询任务状态异常: task_id={task_id}, error={str(e)}")
                # 即使出错也继续轮询
                time.sleep(poll_interval)
        
        # 轮询结束后，保存日志
        self._save_task_log(task_id)
        logger.info(f"任务轮询结束: task_id={task_id}")
    
    def _save_task_log(self, task_id):
        """保存任务日志到文件"""
        task_info = self.tasks.get(task_id)
        if not task_info:
            return
        
        try:
            # 确保日志目录存在
            log_dir = "logs/task_log"
            os.makedirs(log_dir, exist_ok=True)
            
            # 使用日期作为文件名
            date_str = datetime.now().strftime("%Y-%m-%d")
            log_file = os.path.join(log_dir, f"{date_str}.json")
            
            # 读取现有日志（如果存在）
            log_entries = []
            if os.path.exists(log_file):
                try:
                    with open(log_file, 'r', encoding='utf-8') as f:
                        log_entries = json.load(f)
                except:
                    log_entries = []
            
            # 构建日志条目
            log_entry = {
                "task_id": task_info["task_id"],
                "manage": task_info["manage"],
                "title": task_info["title"],
                "task_detail": task_info["task_detail"] if task_info["task_detail"] else None
            }
            
            # 检查是否已存在相同的 task_id，如果存在则更新，否则追加
            existing_index = None
            for i, entry in enumerate(log_entries):
                if entry.get("task_id") == task_id:
                    existing_index = i
                    break
            
            if existing_index is not None:
                # 更新已存在的条目
                log_entries[existing_index] = log_entry
            else:
                # 追加新条目
                log_entries.append(log_entry)
            
            # 保存日志
            with open(log_file, 'w', encoding='utf-8') as f:
                json.dump(log_entries, f, ensure_ascii=False, indent=2)
            
            logger.info(f"任务日志已保存: task_id={task_id}, file={log_file}")
            
            # 清理30天前的日志文件
            self._cleanup_old_logs(log_dir)
            
        except Exception as e:
            logger.error(f"保存任务日志失败: task_id={task_id}, error={str(e)}")
    
    def _cleanup_old_logs(self, log_dir):
        """清理30天前的日志文件"""
        try:
            cutoff_date = datetime.now() - timedelta(days=30)
            
            for filename in os.listdir(log_dir):
                if filename.endswith('.json'):
                    try:
                        # 从文件名提取日期
                        date_str = filename.replace('.json', '')
                        file_date = datetime.strptime(date_str, '%Y-%m-%d')
                        
                        if file_date < cutoff_date:
                            file_path = os.path.join(log_dir, filename)
                            os.remove(file_path)
                            logger.info(f"已删除过期日志文件: {filename}")
                    except ValueError:
                        # 文件名格式不正确，跳过
                        continue
        except Exception as e:
            logger.error(f"清理旧日志失败: {str(e)}")
    
    def get_task(self, task_id, date=None):
        """获取任务信息，先从内存查找，如果不存在则从日志文件查找"""
        # 首先从内存中查找
        with self.lock:
            task_info = self.tasks.get(task_id)
            if task_info:
                # 返回任务信息的副本（不包含线程对象）
                result = {
                    "task_id": task_info["task_id"],
                    "manage": task_info["manage"],
                    "title": task_info["title"],
                    "status": task_info["status"],
                    "create_time": task_info["create_time"],
                    "start_time": task_info["start_time"],
                    "end_time": task_info["end_time"],
                    "task_detail": task_info["task_detail"]
                }
                return {"success": True, "data": result}
        
        # 如果内存中没有，从日志文件中查找
        try:
            log_dir = "logs/task_log"
            
            # 如果指定了日期，只查找该日期的日志文件
            if date:
                date_str = date
                log_file = os.path.join(log_dir, f"{date_str}.json")
                if os.path.exists(log_file):
                    with open(log_file, 'r', encoding='utf-8') as f:
                        log_entries = json.load(f)
                        for entry in log_entries:
                            if entry.get("task_id") == task_id:
                                return {"success": True, "data": entry}
            else:
                # 如果没有指定日期，从今天开始往前查找最近30天
                for days_ago in range(30):
                    check_date = datetime.now() - timedelta(days=days_ago)
                    date_str = check_date.strftime("%Y-%m-%d")
                    log_file = os.path.join(log_dir, f"{date_str}.json")
                    
                    if os.path.exists(log_file):
                        try:
                            with open(log_file, 'r', encoding='utf-8') as f:
                                log_entries = json.load(f)
                                for entry in log_entries:
                                    if entry.get("task_id") == task_id:
                                        return {"success": True, "data": entry}
                        except Exception as e:
                            logger.error(f"读取日志文件失败: {log_file}, error={str(e)}")
                            continue
            
            return {"success": False, "detail": f"任务 {task_id} 不存在"}
            
        except Exception as e:
            logger.error(f"查找任务失败: task_id={task_id}, error={str(e)}")
            return {"success": False, "detail": f"查找任务失败: {str(e)}"}
    
    def list_tasks(self, date=None):
        """获取所有任务列表，从日志文件中读取"""
        try:
            # 如果没有指定日期，使用今天
            if date is None:
                date_str = datetime.now().strftime("%Y-%m-%d")
            else:
                date_str = date
            
            # 构建日志文件路径
            log_file = os.path.join("logs", "task_log", f"{date_str}.json")
            
            tasks_list = []
            
            # 从日志文件读取任务
            if os.path.exists(log_file):
                try:
                    with open(log_file, 'r', encoding='utf-8') as f:
                        log_entries = json.load(f)
                        tasks_list.extend(log_entries)
                except Exception as e:
                    logger.error(f"读取日志文件失败: {str(e)}")
            
            # 合并内存中的任务（如果存在且不在日志中）
            with self.lock:
                memory_task_ids = {task["task_id"] for task in tasks_list}
                for task_id, task_info in self.tasks.items():
                    # 如果内存中的任务不在日志列表中，则添加
                    if task_id not in memory_task_ids:
                        tasks_list.append({
                            "task_id": task_info["task_id"],
                            "manage": task_info["manage"],
                            "title": task_info["title"],
                            "task_detail": task_info["task_detail"]
                        })
                    else:
                        # 如果内存中的任务在日志中，但内存中的任务有更新的 task_detail，则更新
                        for i, log_task in enumerate(tasks_list):
                            if log_task.get("task_id") == task_id:
                                # 如果内存中的任务有更新的 task_detail，则更新日志中的任务
                                if task_info.get("task_detail") and (
                                    not log_task.get("task_detail") or 
                                    task_info["task_detail"].get("timestamp", "") > log_task.get("task_detail", {}).get("timestamp", "")
                                ):
                                    tasks_list[i]["task_detail"] = task_info["task_detail"]
                                break
            
            return {"success": True, "data": tasks_list, "date": date_str}
            
        except Exception as e:
            logger.error(f"获取任务列表失败: {str(e)}")
            return {"success": False, "detail": f"获取任务列表失败: {str(e)}", "data": []}


# 全局任务管理器实例
task_manager = TaskManager()
