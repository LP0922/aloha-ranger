'''
Author: Mr_Yao 2316718372@qq.com
Date: 2025-04-16 19:25:53
LastEditors: Mr_Yao 2316718372@qq.com
LastEditTime: 2025-04-18 19:28:59
FilePath: /py_mock/scheduled/task1.py
Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
'''
from utils.logger import logger
from utils.params import equ_params
import random
from datetime import datetime, timezone, timedelta
'''
# CronTrigger 的参数说明：
#   second: 秒（取值范围 0-59)。
#   minute: 分钟（取值范围 0-59)。
#   hour: 小时（取值范围 0-23)。
#   day: 日期（取值范围 1-31)。
#   month: 月份（取值范围 1-12)。
#   day_of_week: 星期几(0-6 或 mon,tue,wed,thu,fri,sat,sun)。
#   start_date: 触发器的最早触发日期/时间。
#   end_date: 触发器的最晚触发日期/时间。
#   timezone: 时区。
'''

# 必须定义此参数
SCHEDULE_CONFIG = {
    "trigger": "cron",
    "second": "*/3"  # 每3秒执行一次
}

# 执行次数
sum = 0

# 地址列表，用于随机生成GPS地址
ADDRESSES = [
    "北京市朝阳区建国门外大街",
    "北京市海淀区中关村大街",
    "北京市西城区西单北大街",
    "上海市浦东新区陆家嘴环路",
    "上海市黄浦区南京东路",
    "广州市天河区天河路",
    "深圳市南山区科技园",
    "杭州市西湖区文三路",
    "成都市锦江区春熙路",
    "西安市雁塔区小寨东路"
]

# 警告类型列表
ALERT_TYPES = [
    {
        "level": "warning",
        "type": "high_temperature",
        "message_template": "Current temperature {temp}°C, approaching safety threshold 30°C"
    },
    {
        "level": "info",
        "type": "battery_reminder",
        "message_template": "Battery below 70%, remaining runtime approximately {hours} hours"
    },
    {
        "level": "error",
        "type": "low_battery",
        "message_template": "Battery critically low at {battery}%, please charge immediately"
    },
    {
        "level": "warning",
        "type": "network_weak",
        "message_template": "Network signal weak, current strength: {signal}"
    }
]

def generate_random_status():
    """生成随机状态参数"""
    # 获取当前北京时间
    beijing_tz = timezone(timedelta(hours=8))
    current_time = datetime.now(beijing_tz)
    timestamp = current_time.strftime("%Y-%m-%dT%H:%M:%S+08:00")
    
    # 随机生成设备ID（可以固定或随机）
    device_id = f"DEV-2025-{random.randint(1, 999):03d}"
    
    # 随机生成电池电量 (0-100)
    battery = random.randint(0, 100)
    
    # 随机生成温度 (20-35)
    temperature = round(random.uniform(20.0, 35.0), 1)
    
    # 随机生成GPS数据
    # 北京大致范围：纬度 39.4-40.2, 经度 116.0-116.8
    latitude = round(random.uniform(39.4, 40.2), 4)
    longitude = round(random.uniform(116.0, 116.8), 4)
    address = random.choice(ADDRESSES)
    accuracy = round(random.uniform(5.0, 20.0), 1)
    heading = round(random.uniform(0.0, 360.0), 1)
    gps_status = random.choice(["locked", "searching", "unlocked"])
    
    # 随机生成速度 (0-10)
    speed = round(random.uniform(0.0, 10.0), 1)
    
    # 随机生成警告信息（0-3个警告）
    alerts = []
    num_alerts = random.randint(0, 3)
    alert_types_used = []
    
    for _ in range(num_alerts):
        alert_type = random.choice(ALERT_TYPES)
        # 避免重复的警告类型
        while alert_type in alert_types_used:
            alert_type = random.choice(ALERT_TYPES)
        alert_types_used.append(alert_type)
        
        # 生成警告时间（当前时间往前随机0-10分钟）
        alert_time_offset = random.randint(0, 600)  # 0-600秒
        alert_time = current_time - timedelta(seconds=alert_time_offset)
        alert_time_str = alert_time.strftime("%Y-%m-%dT%H:%M:%S+08:00")
        
        # 根据警告类型填充消息
        if alert_type["type"] == "high_temperature":
            message = alert_type["message_template"].format(temp=temperature)
        elif alert_type["type"] == "battery_reminder":
            hours = round(battery / 16.67, 1)  # 假设每小时消耗约16.67%电量
            message = alert_type["message_template"].format(hours=hours)
        elif alert_type["type"] == "low_battery":
            message = alert_type["message_template"].format(battery=battery)
        else:  # network_weak
            network_signal = random.randint(0, 5)
            message = alert_type["message_template"].format(signal=network_signal)
        
        alerts.append({
            "level": alert_type["level"],
            "type": alert_type["type"],
            "message": message,
            "time": alert_time_str
        })
    
    # 随机生成网络信号强度 (0-5)
    network_signal = random.randint(0, 5)
    
    # 随机生成状态
    status = random.choice(["normal", "warning", "error", "maintenance"])
    
    # 构建完整的状态对象
    status_data = {
        "device_id": device_id,
        "timestamp": timestamp,
        "battery": battery,
        "temperature": temperature,
        "gps": {
            "latitude": latitude,
            "longitude": longitude,
            "address": address,
            "accuracy": accuracy,
            "heading": heading,
            "status": gps_status
        },
        "speed": speed,
        "alerts": alerts,
        "network_signal": network_signal,
        "status": status
    }
    
    return status_data

# 必须定义run方法
def run():
    global sum  # 声明使用全局变量sum
    sum += 1  # 修改全局变量sum的值

    # 生成随机状态参数
    status_data = generate_random_status()
    
    # 推送到equ_params下的sensor路径
    equ_params.update_path("sensor", value=status_data, persist=False)
    
    # logger.info(f"Task 1 is running...,已累计执行:{sum}次, 状态数据已推送")
