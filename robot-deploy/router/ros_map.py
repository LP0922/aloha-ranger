from flask import Blueprint, request, jsonify
from utils.params import equ_params
from utils.logger import logger
import os
import pathlib
from datetime import datetime
from PIL import Image

# 创建蓝图
ros_map_bp = Blueprint('ros_map', __name__)

# 定义存储 .png 文件的目录
PNG_DIR = os.path.join(os.path.dirname(os.path.dirname(__file__)), "public", "ros_map")

# 确保 PNG 目录存在
os.makedirs(PNG_DIR, exist_ok=True)


def format_timestamp(timestamp):
    """格式化时间戳为字符串"""
    dt = datetime.fromtimestamp(timestamp)
    return dt.strftime("%Y-%m-%d %H:%M:%S")


def read_pgm(pgm_path):
    """读取 PGM 文件并返回 PIL Image 对象"""
    try:
        # PIL/Pillow 可以直接打开 PGM 文件
        img = Image.open(pgm_path)
        return img
    except Exception as e:
        logger.error(f"读取 PGM 文件失败 {pgm_path}: {e}")
        raise


def write_png_from_pgm(pgm_data, png_path):
    """将 PGM 数据写入 PNG 文件"""
    try:
        gray = pgm_data.convert('L')
        bounds = gray.point(lambda value: 255 if value < 65 else 0).getbbox()
        if bounds:
            margin = 60
            left, top, right, bottom = bounds
            gray = gray.crop((max(0, left - margin), max(0, top - margin),
                              min(gray.width, right + margin),
                              min(gray.height, bottom + margin)))
        gray.save(png_path, 'PNG')
    except Exception as e:
        logger.error(f"写入 PNG 文件失败 {png_path}: {e}")
        raise


# 定义 /api/ros_map 接口路由
@ros_map_bp.route('/api/ros_map', methods=['GET'])
def get_map_list():
    """获取地图列表并同步 .pgm 到 .png"""
    try:
        # 从参数中获取地图目录
        pgm_dir = equ_params.get_path("robot_config/map_dir/value")
        
        if not os.path.exists(pgm_dir):
            return jsonify({
                "success": False,
                "detail": "请配置正确的地图路径！"
            }), 500
        
        # 读取目录中的所有文件
        files = os.listdir(pgm_dir)
        
        # 存储响应数据的数组
        response_data = {
            "total": 0,
            "list": []
        }
        
        # 遍历每个文件
        for file in files:
            # 检查文件扩展名是否为 .pgm
            if file.endswith(".pgm"):
                pgm_path = os.path.join(pgm_dir, file)
                
                # 使用 pathlib 解析文件路径
                name = pathlib.Path(file).stem
                
                # 构建相应的 .png 文件路径
                png_path = os.path.join(PNG_DIR, f"{name}.png")
                
                # 获取 .pgm 文件的修改时间，如果不存在修改时间，则使用创建时间
                try:
                    pgm_stats = os.stat(pgm_path)
                    pgm_time = pgm_stats.st_mtime if hasattr(pgm_stats, 'st_mtime') else pgm_stats.st_ctime
                except Exception as e:
                    logger.error(f"无法获取文件状态: {pgm_path}, 错误: {e}")
                    continue
                
                # 检查是否已存在相应的 PNG 文件以及其修改时间
                png_status = None
                png_time = None
                try:
                    png_status = os.stat(png_path)
                    png_time = png_status.st_mtime if hasattr(png_status, 'st_mtime') else png_status.st_ctime
                except Exception as e:
                    logger.error(f"无法获取文件状态: {png_path}, 错误: {e}")
                    # continue  # 如果 PNG 不存在，继续处理
                
                # 读取 PGM 文件
                try:
                    pgm_data = read_pgm(pgm_path)
                except Exception as e:
                    logger.error(f"读取 PGM 文件失败: {pgm_path}, 错误: {e}")
                    continue
                
                # 如果 PNG 文件不存在或修改时间早于 .pgm 文件的修改时间，重新生成 PNG 数据
                if not png_status:
                    try:
                        write_png_from_pgm(pgm_data, png_path)
                        logger.info(f"{name} 创建")
                    except Exception as e:
                        logger.error(f"创建 PNG 文件失败: {png_path}, 错误: {e}")
                        continue
                elif png_time < pgm_time:
                    try:
                        write_png_from_pgm(pgm_data, png_path)
                        logger.info(f"{name} 更新")
                    except Exception as e:
                        logger.error(f"更新 PNG 文件失败: {png_path}, 错误: {e}")
                        continue
                else:
                    logger.info(f"{name} 未更新")
                
                # 存储响应数据到数组
                response_data["list"].append({
                    "url": f"/public/ros_map/{name}.png",  # URL
                    "title": name,
                    "createTime": format_timestamp(pgm_time),  # 创建时间
                })
        
        response_data["total"] = len(response_data["list"])
        
        # 返回响应数据给客户端
        return jsonify(response_data)
    except KeyError as e:
        logger.error(f"参数路径不存在: {e}")
        return jsonify({
            "success": False,
            "detail": "请配置正确的地图路径！"
        }), 500
    except Exception as e:
        logger.error(f"发生错误: {e}")
        # 发送适当的错误响应
        return jsonify({
            "success": False,
            "detail": "请配置正确的地图路径！"
        }), 500


# 删除地图
@ros_map_bp.route('/api/ros_map/<name>', methods=['DELETE'])
def delete_map(name):
    """删除指定的地图文件"""
    try:
        # 从参数中获取地图目录
        pgm_dir = equ_params.get_path("robot_config/map_dir/value")
        
        # 构建完整的文件路径
        pgm_file_path = os.path.join(pgm_dir, f"{name}.pgm")
        yaml_file_path = os.path.join(pgm_dir, f"{name}.yaml")
        
        # 检查 .pgm 文件是否存在
        if not os.path.exists(pgm_file_path):
            return jsonify({
                "success": False,
                "detail": "删除失败：文件不存在"
            }), 500
        
        # 如果 .pgm 文件存在，删除它
        os.unlink(pgm_file_path)  # 删除 .pgm 文件
        
        # 检查 .yaml 文件是否存在，如果存在则删除
        if os.path.exists(yaml_file_path):
            os.unlink(yaml_file_path)  # 删除 .yaml 文件
        
        # 同时删除对应的 PNG 文件（如果存在）
        png_file_path = os.path.join(PNG_DIR, f"{name}.png")
        if os.path.exists(png_file_path):
            os.unlink(png_file_path)
        
        # 成功删除文件
        return jsonify({
            "success": True,
            "detail": "成功删除"
        }), 200
    except KeyError as e:
        logger.error(f"参数路径不存在: {e}")
        return jsonify({
            "success": False,
            "detail": f"删除失败：{str(e)}"
        }), 500
    except Exception as e:
        logger.error(f"删除失败: {e}")
        return jsonify({
            "success": False,
            "detail": f"删除失败：{str(e)}"
        }), 500


# 检查是否存在指定的 .pgm 文件
@ros_map_bp.route('/api/ros_map/check', methods=['GET'])
def check_map():
    """检查指定的 .pgm 文件是否存在"""
    try:
        # 从参数中获取地图目录
        pgm_dir = equ_params.get_path("robot_config/map_dir/value")
        
        # 从请求参数中获取文件名
        name = request.args.get('name')
        
        if not name:
            return jsonify({
                "success": False,
                "detail": "缺少必要的参数：name"
            }), 400
        
        # 构建完整的文件路径
        pgm_file_path = os.path.join(pgm_dir, f"{name}.pgm")
        
        # 检查文件是否存在
        if os.path.exists(pgm_file_path):
            # 如果 .pgm 文件存在，返回成功状态码 200
            return jsonify({
                "success": True,
                "detail": "保存成功"
            }), 200
        else:
            # 如果 .pgm 文件不存在，返回失败状态码 500
            return jsonify({
                "success": False,
                "detail": "保存失败"
            }), 500
    except KeyError as e:
        logger.error(f"参数路径不存在: {e}")
        return jsonify({
            "success": False,
            "detail": "保存失败：配置路径不存在"
        }), 500
    except Exception as e:
        logger.error(f"检查文件失败: {e}")
        # 如果发生错误，返回失败状态码 500
        return jsonify({
            "success": False,
            "detail": "保存失败"
        }), 500
