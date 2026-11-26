from utils.params import equ_params

# 根据类型获取设备列表
def get_device_list(type:str):
    device_list = equ_params.get_path(f"device_config/{type}")
    if device_list:
        return device_list
    return None

# 获取设备配置
def get_device_config(name:str,type:str):
    device_list = equ_params.get_path(f"device_config/{type}")
    for device in device_list:
        if device["name"] == name:
            return device
    return None

# 设置设备状态
def set_device_status(name:str,type:str, status:str):
    device_list = equ_params.get_path(f"device_config/{type}")
    for device in device_list:
        if device["name"] == name:
            index = device_list.index(device)
            equ_params.update_path(f"device_config/{type}/{index}/status", status,persist=False)

# 获取设备状态
def get_device_status(name:str,type:str):
    device_list = equ_params.get_path(f"device_config/{type}")
    for device in device_list:
        if device["name"] == name:
            index = device_list.index(device)
            return equ_params.get_path(f"device_config/{type}/{index}/status")
    return None

