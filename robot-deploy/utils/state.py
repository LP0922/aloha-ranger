import time
from utils.logger import logger

class EquManager:
    def __init__(self, manager_name="system", is_virtual=True):
        self.manager_name = manager_name
        self.is_virtual = is_virtual
        self.equ = {
            "status": "idle",
            "message": "",  # 新增 message 字段
            "fault_code": "",  # 新增 fault_code 字段
            "task": {
                "task_id": None,
                "order": None,
                "status": None,
                "detail": "",
                "result": None,
                "start_time": None,
                "over_time": None,
                "run_time": 0
            },
        }

    def get(self):
        self.calculate_run_time()
        return self.equ

    def set(self, modify_function):
        if not callable(modify_function):
            raise ValueError("modify_function must be a callable function")
        try:
            modified_data = modify_function(self.equ)
            self.validate_state(modified_data)
            self.equ = modified_data
            logger.info(f"State updated: {self.equ}")
            return modified_data
        except Exception as e:
            logger.error(f"Error updating state: {e}")
            raise e
    

    def validate_state(self, state):
        valid_status = ["idle", "busy", "failed"]
        valid_task_status = ["success", "running", "pass", "failed", "default"]

        if state["status"] not in valid_status:
            raise ValueError(f"Invalid status: {state['status']}")
        if state["task"]["status"] not in valid_task_status:
            raise ValueError(f"Invalid task status: {state['task']['status']}")

    def calculate_run_time(self):
        if self.equ["task"]["start_time"] is not None:
            if self.equ["task"]["over_time"] is not None:
                self.equ["task"]["run_time"] = self.equ["task"]["over_time"] - self.equ["task"]["start_time"]
            else:
                self.equ["task"]["run_time"] = time.time() - self.equ["task"]["start_time"]
        else:
            self.equ["task"]["run_time"] = 0

    def add_detail(self, detail=None, level="info"):
        """添加 detail，并记录对应等级日志"""
        if not detail:
            detail = "运行中..."
        timestamp = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime())
        log_line = f"{timestamp} - {level.upper()} - {detail}\n"
        self.equ["task"]["detail"] += log_line
        log_func = getattr(logger, level, logger.info)
        log_func(f"{self.equ['task']['task_id']}-{self.equ['task']['order']}: {detail}")
        # 同步任务状态到system
        self.sync_task_status_to_system()

    def sync_system_status(self, status, message="", fault_code=""):
        """同步system状态，同时同步任务信息"""
        if self.manager_name != "system":
            system_manager = equ_factory("system")
            
            if status == "busy":
                # busy状态同步但不传message，同时同步任务信息
                system_manager.set_equ_status("busy", "", "", sync_system=False)
                # 同步任务信息到system
                self.sync_task_info_to_system(system_manager)
                logger.info(f"System status synced: busy (no message), task info synced")
            elif status == "failed":
                # 构建同步的message和fault_code
                sync_message = f"{self.manager_name}：{message}" if message else f"{self.manager_name}：运行错误"
                sync_fault_code = fault_code if fault_code else ""
                system_manager.set_equ_status("failed", sync_message, sync_fault_code, sync_system=False)
                # 同步任务信息到system
                self.sync_task_info_to_system(system_manager)
                logger.info(f"System status synced: failed, message: {sync_message}, fault_code: {sync_fault_code}, task info synced")
            elif status == "idle":
                # idle状态时也要同步任务信息，然后检查是否所有设备都是idle
                self.sync_task_info_to_system(system_manager)
                logger.info(f"System task info synced for idle status")
                # 当设备状态变为idle时，检查是否所有设备都是idle
                self.check_and_reset_system_status()

    def sync_task_info_to_system(self, system_manager):
        """同步任务信息到system管理器"""
        # 同步任务ID和任务状态
        system_manager.equ["task"]["task_id"] = self.equ["task"]["task_id"]
        system_manager.equ["task"]["order"] = self.equ["task"]["order"]
        system_manager.equ["task"]["status"] = self.equ["task"]["status"]
        system_manager.equ["task"]["result"] = self.equ["task"]["result"]
        system_manager.equ["task"]["start_time"] = self.equ["task"]["start_time"]
        system_manager.equ["task"]["over_time"] = self.equ["task"]["over_time"]
        system_manager.equ["task"]["run_time"] = self.equ["task"]["run_time"]
        # 同步任务详情，添加设备标识
        if self.equ["task"]["detail"]:
            device_detail = f"[{self.manager_name}] {self.equ['task']['detail']}"
            system_manager.equ["task"]["detail"] = device_detail
        logger.info(f"Task info synced to system: task_id={self.equ['task']['task_id']}, order={self.equ['task']['order']}, status={self.equ['task']['status']}")

    def sync_task_status_to_system(self):
        """专门同步任务状态到system，用于任务状态变化时立即同步"""
        if self.manager_name != "system":
            system_manager = equ_factory("system")
            self.sync_task_info_to_system(system_manager)
            logger.info(f"Task status immediately synced to system: status={self.equ['task']['status']}")

    def check_and_reset_system_status(self):
        """检查所有设备状态，如果都是idle则重置system状态和任务信息"""
        all_idle = True
        for manage_name, manager in managers.items():
            if manage_name != "system" and manager.equ["status"] != "idle":
                all_idle = False
                break
        
        if all_idle:
            system_manager = equ_factory("system")
            system_manager.set_equ_status("idle", "", "", sync_system=False)
            # 保留task中的所有信息，只重置设备状态
            logger.info("All devices are idle, system status reset but all task info preserved")

    def should_set_system_idle(self):
        """检查system是否应该设置为idle状态"""
        if self.manager_name != "system":
            return True  # 非system设备可以正常设置为idle
        
        # 对于system设备，需要检查其他设备状态
        for manage_name, manager in managers.items():
            if manage_name != "system" and manager.equ["status"] not in ["idle"]:
                return False  # 还有其他设备在运行或失败，system不应该变为idle
        return True  # 所有设备都是idle，system可以变为idle

    def set_equ_status(self, status, message="", fault_code="", sync_system=True, edit=False, result=None):
        """设置 equ 的状态，并更新 message 和 fault_code"""
        # 检查是否为虚拟设备或允许编辑，只有虚拟设备或允许编辑才允许修改状态
        if not self.is_virtual and not edit:
            logger.warning(f"Non-virtual device '{self.manager_name}' cannot modify status. Current status: {self.equ['status']}")
            return
        
        # 对于system设备，如果要设置为idle，需要检查其他设备状态
        if self.manager_name == "system" and status == "idle" and not self.should_set_system_idle():
            logger.info("System cannot be set to idle because other devices are still running")
            return
        
        self.equ["status"] = status or self.equ["status"]
        self.equ["message"] = message or self.equ["message"]
        self.equ["fault_code"] = fault_code or self.equ["fault_code"]
        self.equ["task"]["result"] = result or self.equ["task"]["result"]
        logger.info(f"Status updated: {status}, Message: {message}, Fault Code: {fault_code}")
        
        # 同步system状态（避免递归调用）
        if sync_system:
            self.sync_system_status(status, message, fault_code)

    def running(self, data):
        if data:
            self.equ["task"]["task_id"] = data.get("task_id")
            self.equ["task"]["order"] = data.get("order")
            self.equ["task"]["status"] = "running"
            self.equ["task"]["result"] = None
            self.equ["task"]["detail"] = ""
            self.equ["task"]["start_time"] = time.time()
            self.equ["task"]["over_time"] = None
            self.add_detail("任务开始运行", level="info")
        self.set_equ_status("busy")

    def success(self, detail=None, result=True):
        # 验证 result 字段
        if result is not True and result is not False:
            # 如果 result 不是默认的 True 或 False，进行返回体判断
            # 使用 v_result 进行验证
            if isinstance(result, dict):
                from utils.validate import v_result
                skill_name = self.equ["task"]["order"]
                if skill_name:
                    try:
                        v_result(result, skill_name)
                    except (ValueError, ImportError, AttributeError) as e:
                        # 返回内容不符合约定，进行 failed 处理
                        self.failed(detail=f"返回内容不符合约定格式: {str(e)}", result=result, code="1102")
                        return
        
        # 先更新任务状态，再同步到system
        self.equ["task"]["status"] = "success"
        self.equ["task"]["result"] = result
        self.equ["task"]["over_time"] = time.time()
        self.calculate_run_time()
        self.add_detail(detail or "运行成功", level="info")
        # 最后设置设备状态，这会触发同步到system
        self.set_equ_status("idle")

    def _validate_result_content(self, result):
        """
        验证返回内容是否符合约定格式
        可以根据具体业务需求自定义验证规则
        """
        # 这里可以根据实际业务需求定义验证规则
        # 例如：检查是否为字典格式，是否包含必要字段等
        
        # 示例验证规则（请根据实际需求调整）：
        if isinstance(result, dict):
            # 检查是否包含必要的字段
            required_fields = ["status", "data"]  # 根据实际需求调整
            return all(field in result for field in required_fields)
        elif isinstance(result, (str, int, float, bool)):
            # 基本类型直接通过
            return True
        else:
            # 其他类型需要根据业务需求判断
            return False

    def default(self, detail=None, result=True):
        # 先更新任务状态，再同步到system
        self.equ["task"]["status"] = "default"
        self.equ["task"]["result"] = result
        self.equ["task"]["over_time"] = time.time()
        self.calculate_run_time()
        self.add_detail(detail or "默认处理完成", level="info")
        # 最后设置设备状态，这会触发同步到system
        self.set_equ_status("idle")

    def pass_(self, detail=None, result=True):
        # 先更新任务状态，再同步到system
        self.equ["task"]["status"] = "pass"
        self.equ["task"]["result"] = result
        self.equ["task"]["over_time"] = time.time()
        self.calculate_run_time()
        self.add_detail(detail or "跳过本次执行", level="warning")
        # 最后设置设备状态，这会触发同步到system
        self.set_equ_status("idle")

    def failed(self, detail=None, result=False,code="1101"):
        # 先更新任务状态，再同步到system
        self.equ["task"]["status"] = "failed"
        self.equ["task"]["result"] = result
        self.equ["task"]["over_time"] = time.time()
        self.calculate_run_time()
        self.add_detail(detail or "运行错误", level="error")
        # 最后设置设备状态，这会触发同步到system
        self.set_equ_status("failed", message=detail or "运行错误", fault_code=code)

    def reset(self):
        self.equ = {
            "status": "idle",
            "message": "",
            "fault_code": "",
            "task": {
                "task_id": None,
                "order": None,
                "status": None,
                "detail": "",
                "result": None,
                "start_time": None,
                "over_time": None,
                "run_time": 0
            },
        }
        logger.info("State reset to initial value")

# 创建状态管理池
managers = {
    "system": EquManager("system"),
}

# def init_equipments(num_equipments=40):
#     """初始化指定数量的设备状态管理器"""
#     for i in range(1, num_equipments + 1):
#         equipment_name = f"equipment_{i:02d}"
#         managers[equipment_name] = EquManager(equipment_name)
#         logger.info(f"Created new EquManager instance for {equipment_name}")
#     # 添加系统管理器
#     managers["system"] = EquManager("system")
#     logger.info("Created system EquManager instance")

# # 初始化40个设备
# init_equipments()

# 工厂函数
def equ_factory(manage="system", is_virtual=True):
    if manage not in managers:
        managers[manage] = EquManager(manage, is_virtual)
        logger.info(f"Created new EquManager instance for {manage} (virtual: {is_virtual})")
    return managers[manage]

# 获取状态
def get_status(manage="system"):
    return equ_factory(manage).get()

# 获取所有状态
def get_all_status():
    return {manage: equ_factory(manage).get() for manage in managers}

def clear_fault_info(manager_name=None):
    """
    清除故障信息和故障代码，如果设备状态为failed则重置为idle
    
    Args:
        manager_name (str, optional): 指定要清除故障信息的设备名称。
                                    如果为None，则清除所有设备的故障信息。
    
    Returns:
        dict: 清除结果信息
    """
    result = {
        "success": True,
        "cleared_devices": [],
        "errors": []
    }
    
    try:
        if manager_name is None:
            # 清除所有设备的故障信息
            for name, manager in managers.items():
                try:
                    # 记录清除前的故障信息
                    old_message = manager.equ.get("message", "")
                    old_fault_code = manager.equ.get("fault_code", "")
                    if old_message or old_fault_code:
                        logger.info(f"Clearing fault info for device: {name}, old message: '{old_message}', old fault_code: '{old_fault_code}'")
                    
                    manager.equ["message"] = ""
                    manager.equ["fault_code"] = ""
                    # 如果设备状态是failed，重置为idle
                    if manager.equ["status"] == "failed":
                        manager.equ["status"] = "idle"
                        logger.info(f"Reset device {name} status from failed to idle")
                    else:
                        logger.info(f"Cleared fault info for device: {name}")
                    
                    result["cleared_devices"].append(name)
                    logger.info(f"Successfully cleared fault info for device: {name}")
                except Exception as e:
                    error_msg = f"Failed to clear fault info for {name}: {str(e)}"
                    result["errors"].append(error_msg)
                    logger.error(error_msg)
        else:
            # 清除指定设备的故障信息
            # 检查manager_name是否为空或无效
            if not manager_name or manager_name.strip() == "":
                error_msg = f"Invalid manager_name: '{manager_name}'. Manager name cannot be empty."
                result["errors"].append(error_msg)
                result["success"] = False
                logger.error(error_msg)
            elif manager_name in managers:
                manager = managers[manager_name]
                # 记录清除前的故障信息
                old_message = manager.equ.get("message", "")
                old_fault_code = manager.equ.get("fault_code", "")
                if old_message or old_fault_code:
                    logger.info(f"Clearing fault info for device: {manager_name}, old message: '{old_message}', old fault_code: '{old_fault_code}'")
                
                manager.equ["message"] = ""
                manager.equ["fault_code"] = ""
                # 如果设备状态是failed，重置为idle
                if manager.equ["status"] == "failed":
                    manager.equ["status"] = "idle"
                    logger.info(f"Reset device {manager_name} status from failed to idle")
                else:
                    logger.info(f"Cleared fault info for device: {manager_name}")
                
                result["cleared_devices"].append(manager_name)
                logger.info(f"Successfully cleared fault info for device: {manager_name}")
            else:
                error_msg = f"Device '{manager_name}' not found"
                result["errors"].append(error_msg)
                result["success"] = False
                logger.error(error_msg)
        
        if result["errors"]:
            result["success"] = False
            
        return result
        
    except Exception as e:
        error_msg = f"Unexpected error while clearing fault info: {str(e)}"
        result["errors"].append(error_msg)
        result["success"] = False
        logger.error(error_msg)
        return result


def release_manager(manager_name=None, force=False):
    """
    释放指定的EquManager实例或所有实例
    
    Args:
        manager_name (str, optional): 指定要释放的设备名称。
                                    如果为None，则释放所有设备实例（除了system）。
                                    如果为"all"，则释放所有设备实例（包括system）。
        force (bool): 是否强制释放，即使设备正在运行中
    
    Returns:
        dict: 释放结果信息
    """
    result = {
        "success": True,
        "released_devices": [],
        "errors": [],
        "skipped_devices": []
    }
    
    try:
        if manager_name is None:
            # 释放所有非system设备
            devices_to_release = [name for name in managers.keys() if name != "system"]
        elif manager_name == "all":
            # 释放所有设备（包括system）
            devices_to_release = list(managers.keys())
        else:
            # 释放指定设备
            devices_to_release = [manager_name] if manager_name in managers else []
        
        for device_name in devices_to_release:
            try:
                manager = managers[device_name]
                
                # 检查设备状态，如果不强制释放且设备正在运行，则跳过
                if not force and manager.equ["status"] in ["busy", "failed"]:
                    result["skipped_devices"].append({
                        "device": device_name,
                        "reason": f"设备状态为 {manager.equ['status']}，无法释放"
                    })
                    logger.warning(f"跳过释放设备 {device_name}，状态为 {manager.equ['status']}")
                    continue
                
                # 记录释放前的状态信息
                status_info = {
                    "status": manager.equ["status"],
                    "task_id": manager.equ["task"]["task_id"],
                    "order": manager.equ["task"]["order"]
                }
                logger.info(f"释放设备实例: {device_name}, 状态信息: {status_info}")
                
                # 从managers字典中删除实例
                del managers[device_name]
                
                result["released_devices"].append(device_name)
                logger.info(f"成功释放设备实例: {device_name}")
                
            except Exception as e:
                error_msg = f"释放设备 {device_name} 时出错: {str(e)}"
                result["errors"].append(error_msg)
                logger.error(error_msg)
        
        # 如果释放了所有设备，重新创建system实例
        if manager_name == "all" or (manager_name is None and len(managers) == 0):
            managers["system"] = EquManager("system")
            logger.info("重新创建system实例")
        
        if result["errors"]:
            result["success"] = False
            
        return result
        
    except Exception as e:
        error_msg = f"释放实例时发生意外错误: {str(e)}"
        result["errors"].append(error_msg)
        result["success"] = False
        logger.error(error_msg)
        return result


def get_manager_count():
    """
    获取当前管理的实例数量
    
    Returns:
        dict: 包含实例统计信息
    """
    return {
        "total_count": len(managers),
        "device_names": list(managers.keys()),
        "system_exists": "system" in managers
    }


def cleanup_idle_managers():
    """
    清理所有处于idle状态的设备实例（保留system）
    
    Returns:
        dict: 清理结果信息
    """
    result = {
        "success": True,
        "cleaned_devices": [],
        "errors": []
    }
    
    try:
        # 获取所有非system且状态为idle的设备
        idle_devices = [
            name for name, manager in managers.items() 
            if name != "system" and manager.equ["status"] == "idle"
        ]
        
        for device_name in idle_devices:
            try:
                del managers[device_name]
                result["cleaned_devices"].append(device_name)
                logger.info(f"清理空闲设备实例: {device_name}")
            except Exception as e:
                error_msg = f"清理设备 {device_name} 时出错: {str(e)}"
                result["errors"].append(error_msg)
                logger.error(error_msg)
        
        if result["errors"]:
            result["success"] = False
            
        return result
        
    except Exception as e:
        error_msg = f"清理空闲实例时发生意外错误: {str(e)}"
        result["errors"].append(error_msg)
        result["success"] = False
        logger.error(error_msg)
        return result


def release_non_running_managers():
    """
    释放所有不在运行中的设备实例，system除外
    
    运行中的设备状态包括：busy、failed
    非运行中的设备状态包括：idle
    
    Returns:
        dict: 释放结果信息
    """
    result = {
        "success": True,
        "released_devices": [],
        "errors": [],
        "skipped_devices": []
    }
    
    try:
        # 获取所有非system且不在运行中的设备（状态为idle）
        non_running_devices = [
            name for name, manager in managers.items() 
            if name != "system" and manager.equ["status"] == "idle"
        ]
        
        logger.info(f"找到 {len(non_running_devices)} 个非运行中的设备实例: {non_running_devices}")
        
        for device_name in non_running_devices:
            try:
                manager = managers[device_name]
                
                # 记录释放前的状态信息
                status_info = {
                    "status": manager.equ["status"],
                    "task_id": manager.equ["task"]["task_id"],
                    "order": manager.equ["task"]["order"]
                }
                logger.info(f"释放非运行中设备实例: {device_name}, 状态信息: {status_info}")
                
                # 从managers字典中删除实例
                del managers[device_name]
                
                result["released_devices"].append(device_name)
                logger.info(f"成功释放非运行中设备实例: {device_name}")
                
            except Exception as e:
                error_msg = f"释放设备 {device_name} 时出错: {str(e)}"
                result["errors"].append(error_msg)
                logger.error(error_msg)
        
        # 统计跳过的设备（运行中的设备）
        running_devices = [
            name for name, manager in managers.items() 
            if name != "system" and manager.equ["status"] in ["busy", "failed"]
        ]
        
        for device_name in running_devices:
            manager = managers[device_name]
            result["skipped_devices"].append({
                "device": device_name,
                "reason": f"设备状态为 {manager.equ['status']}，正在运行中"
            })
        
        if result["errors"]:
            result["success"] = False
            
        logger.info(f"释放非运行中设备实例完成: 成功释放 {len(result['released_devices'])} 个，跳过 {len(result['skipped_devices'])} 个运行中的设备")
        return result
        
    except Exception as e:
        error_msg = f"释放非运行中实例时发生意外错误: {str(e)}"
        result["errors"].append(error_msg)
        result["success"] = False
        logger.error(error_msg)
        return result




