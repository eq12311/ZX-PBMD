# PyQt5导入必须在其他库之前，避免COM组件冲突
# 这是Windows平台上PyQt5和pywin32共存的已知问题
import sys
try:
    from PyQt5.QtCore import QObject, pyqtSignal, QTimer
    PYQT5_AVAILABLE = True
except ImportError:
    PYQT5_AVAILABLE = False
    # 创建占位符类，以便在非GUI模式下不会报错
    class QObject:
        pass
    class pyqtSignal:
        def __init__(self, *args):
            pass
    class QTimer:
        pass

from sys import byteorder
import numpy as np
import cv2
import math
from _socket import *
import configparser
from struct import pack , unpack
import threading
from threading import Thread ,Timer
import queue
import datetime
import time
import yaml
import inspect
import config
import traceback
import Management
from Management import ManagementConnect
from frame_get_d435 import D435CameraHandler
from YoloOnnx import YOLOv8Seg

import os
import shutil
import json
from pathlib import Path

# 识别测试模式
TEST_SW_BOOL = False   # True    False
TEST_SW_STRING = "BOX" # "BOX"   "QR"  "PLACEMENT"
TEST_SW_DEV = "DC1" #DC1 DC2 DC3

# GUI模式开关 - 从配置文件读取（需要在 config.reparam() 后调用）
def get_enable_gui():
    return config.params.get('ENABLE_GUI', False)
"""
函数名:ReadSendId()  
判断是否有数据需要发送
"""
def ReadSendId():
    now = time.time()
    try:
        result = manageConn.result_queue.get_nowait()
    except queue.Empty:
        result = None
    if result is not None:
        if result['type'] == "QRCodeFeedback":
            manageConn.SendMsgQR(result)
        else:
            manageConn.SendMsg(result)
        
    elif abs(now - config.HeartTime) >= config.HeartbeatCycle:
        config.log.logger.debug('hbtime: %s', time.time() - config.HeartTime)
        manageConn.HeartBeat()
        #manageConn.StatusReport()
        config.HeartTime = time.time()
        return 0
    return 0
def test_msg():
    if TEST_SW_STRING == "QR":
    #     msg = {"eid": "VISUAL","dev":TEST_SW_DEV, "type": "box", "taskNum": "box20240305000001","task":{"time": "30"},"sendTime": "2024-03-05 16:46:55"}
    # elif TEST_SW_STRING == "PLACEMENT":
    #     msg = {"eid": "VISUAL","dev":TEST_SW_DEV, "type": "placementLocation", "taskNum": "placementLocation20240305000001","task":{"length": 580,"width": 360,"height": 280},"sendTime": "2024-03-05 16:46:55"}
    # else:
        msg = {'eid': 'VISUAL', 'dev':TEST_SW_DEV, 'type': 'QRCode', 'taskNum': 'QRCode20240305000001', 'task': {'Number': '235'}, 'sendTime': '2024-03-05 16:46:55'}
    elif TEST_SW_STRING == "BOX":
        msg = {"eid": "VISUAL","dev":TEST_SW_DEV, "type": "box", "taskNum": "box20240305000001","task":{'Number': '22','length': 333,'width': 220,'height': 130},"sendTime": "2024-03-05 16:46:55"}
    elif TEST_SW_STRING == "BUNDLING_PVC":
        msg = {
            "eid": "VISUAL",
            "dev": TEST_SW_DEV,
            "type": "bundlingPVC",
            "taskNum": "bundlingPVC20240305000001",
            "task": {"diameter": 250},
            "sendTime": "2024-03-05 16:46:55"
        }
    while cameras[TEST_SW_DEV].isbusy:
        time.sleep(0.1)
    cameras[TEST_SW_DEV].run_task(msg)

class FolderCleanupManager:
    def __init__(self, data_dir="./data", keep_days=3, state_file="./cleanup_state.json"):
        self.data_dir = Path(data_dir)
        self.keep_days = keep_days
        self.state_file = Path(state_file)
        self.state = self._load_state()
    
    def _load_state(self):
        """加载执行状态"""
        if self.state_file.exists():
            try:
                with open(self.state_file, 'r', encoding='utf-8') as f:
                    return json.load(f)
            except:
                pass
        return {"last_run_date": None, "executed": False}
    
    def _save_state(self):
        """保存执行状态"""
        try:
            with open(self.state_file, 'w', encoding='utf-8') as f:
                json.dump(self.state, f, ensure_ascii=False, indent=2)
        except Exception as e:
            if hasattr(config, 'log'):
                config.log.logger.error(f"保存状态文件失败: {e}")
            else:
                print(f"保存状态文件失败: {e}")
    
    def should_execute_cleanup(self):
        """判断是否应该执行清理（只在每天第一次运行时执行）"""
        today = datetime.datetime.now().strftime("%Y%m%d")
        return self.state.get("last_run_date") != today
    
    def cleanup_old_folders(self, force=False):
        """
        清理旧文件夹，只在每天第一次运行时执行，无需确认直接删除

        Args:
            force (bool): 强制执行，忽略状态检查
        """
        # 检查日志系统是否可用
        logger = config.log.logger if hasattr(config, 'log') else None

        if not force and not self.should_execute_cleanup():
            if logger:
                logger.info("今天已经执行过清理操作，跳过本次执行")
            else:
                print("今天已经执行过清理操作，跳过本次执行")
            return False

        try:
            # 确保数据目录存在
            if not self.data_dir.exists():
                if logger:
                    logger.warning(f"数据目录 {self.data_dir} 不存在")
                else:
                    print(f"数据目录 {self.data_dir} 不存在")
                return False

            # 获取当前日期
            today = datetime.datetime.now()
            if logger:
                logger.info(f"执行日期: {today.strftime('%Y-%m-%d %H:%M:%S')}")
                logger.info(f"保留最近 {self.keep_days} 天的文件夹")
            else:
                print(f"执行日期: {today.strftime('%Y-%m-%d %H:%M:%S')}")
                print(f"保留最近 {self.keep_days} 天的文件夹")

            # 计算保留的日期范围
            keep_since = today - datetime.timedelta(days=self.keep_days)
            if logger:
                logger.info(f"保留从 {keep_since.strftime('%Y%m%d')} 开始的文件夹")

            # 获取需要删除的文件夹
            folders_to_delete = []
            total_size = 0

            for item in self.data_dir.iterdir():
                if item.is_dir() and item.name != "error":
                    if item.name.isdigit() and len(item.name) == 8:
                        try:
                            folder_date = datetime.datetime.strptime(item.name, "%Y%m%d")
                            if folder_date < keep_since:
                                folder_size = self.get_folder_size(item)
                                folders_to_delete.append({
                                    'name': item.name,
                                    'date': folder_date,
                                    'path': item,
                                    'size': folder_size
                                })
                                total_size += folder_size
                        except ValueError:
                            continue

            if folders_to_delete:
                if logger:
                    logger.info(f"找到 {len(folders_to_delete)} 个需要删除的文件夹")
                    for folder in folders_to_delete:
                        logger.info(f"  待删除: {folder['name']} ({folder['date'].strftime('%Y-%m-%d')}) - "
                                   f"{self.format_size(folder['size'])}")

                    logger.info(f"总共可释放空间: {self.format_size(total_size)}")
                    logger.info("开始自动删除...")
                else:
                    print(f"\n找到 {len(folders_to_delete)} 个需要删除的文件夹:")
                    for folder in folders_to_delete:
                        print(f"  ✗ {folder['name']} ({folder['date'].strftime('%Y-%m-%d')}) - "
                              f"{self.format_size(folder['size'])}")

                    print(f"\n总共可释放空间: {self.format_size(total_size)}")
                    print("开始自动删除...")

                deleted_count = 0
                deleted_size = 0

                for folder in folders_to_delete:
                    try:
                        shutil.rmtree(folder['path'])
                        deleted_count += 1
                        deleted_size += folder['size']
                        if logger:
                            logger.info(f"已删除: {folder['name']} ({self.format_size(folder['size'])})")
                        else:
                            print(f"✅ 已删除: {folder['name']} ({self.format_size(folder['size'])})")
                    except Exception as e:
                        if logger:
                            logger.error(f"删除失败 {folder['name']}: {e}")
                        else:
                            print(f"❌ 删除失败 {folder['name']}: {e}")

                if logger:
                    logger.info(f"清理完成: 共删除 {deleted_count} 个文件夹，释放 {self.format_size(deleted_size)} 空间")
                else:
                    print(f"\n清理完成: 共删除 {deleted_count} 个文件夹，释放 {self.format_size(deleted_size)} 空间")

                # 更新执行状态
                if not force:
                    self.state["last_run_date"] = today.strftime("%Y%m%d")
                    self.state["executed"] = True
                    self._save_state()

                return True
            else:
                if logger:
                    logger.info("没有找到需要删除的文件夹")
                else:
                    print("\n没有找到需要删除的文件夹")

                # 更新执行状态（即使没有删除也要记录）
                if not force:
                    self.state["last_run_date"] = today.strftime("%Y%m%d")
                    self.state["executed"] = True
                    self._save_state()

                return True

        except Exception as e:
            if logger:
                logger.error(f"清理过程中发生错误: {e}")
            else:
                print(f"清理过程中发生错误: {e}")
            return False
    
    def get_folder_size(self, folder_path):
        """计算文件夹大小（字节）"""
        total_size = 0
        try:
            for dirpath, dirnames, filenames in os.walk(folder_path):
                for filename in filenames:
                    filepath = os.path.join(dirpath, filename)
                    if os.path.isfile(filepath):
                        total_size += os.path.getsize(filepath)
        except Exception:
            pass
        return total_size
    
    def format_size(self, size_bytes):
        """格式化文件大小"""
        if size_bytes == 0:
            return "0 B"
        
        size_names = ["B", "KB", "MB", "GB"]
        i = 0
        while size_bytes >= 1024 and i < len(size_names) - 1:
            size_bytes /= 1024.0
            i += 1
        
        return f"{size_bytes:.2f} {size_names[i]}"
    
    def list_current_folders(self):
        """列出当前数据目录下的所有文件夹"""
        # 检查日志系统是否可用
        logger = config.log.logger if hasattr(config, 'log') else None

        if not self.data_dir.exists():
            if logger:
                logger.warning(f"数据目录 {self.data_dir} 不存在")
            else:
                print(f"数据目录 {self.data_dir} 不存在")
            return

        if logger:
            logger.info(f"当前 {self.data_dir} 目录下的文件夹:")
        else:
            print(f"\n当前 {self.data_dir} 目录下的文件夹:")
            print("-" * 40)

        folders = []
        for item in self.data_dir.iterdir():
            if item.is_dir():
                folder_size = self.get_folder_size(item)
                folders.append((item.name, folder_size, item.stat().st_mtime))

        if not folders:
            if logger:
                logger.info("没有找到任何文件夹")
            else:
                print("没有找到任何文件夹")
            return

        # 按修改时间排序
        folders.sort(key=lambda x: x[2], reverse=True)

        for folder_name, folder_size, mtime in folders:
            mtime_str = datetime.datetime.fromtimestamp(mtime).strftime("%Y-%m-%d %H:%M:%S")
            size_str = self.format_size(folder_size)
            if logger:
                logger.info(f"{folder_name:12} | {size_str:>10} | {mtime_str}")
            else:
                print(f"{folder_name:12} | {size_str:>10} | {mtime_str}")
    
    def get_execution_status(self):
        """获取执行状态"""
        if self.state.get("last_run_date"):
            return f"上次执行时间: {self.state['last_run_date']}"
        else:
            return "尚未执行过清理操作"
    
    def force_cleanup(self):
        """强制执行清理（忽略状态检查）"""
        logger = config.log.logger if hasattr(config, 'log') else None
        if logger:
            logger.info("强制执行清理操作...")
        else:
            print("强制执行清理操作...")
        return self.cleanup_old_folders(force=True)

    def reset_state(self):
        """重置执行状态"""
        self.state = {"last_run_date": None, "executed": False}
        self._save_state()
        logger = config.log.logger if hasattr(config, 'log') else None
        if logger:
            logger.info("执行状态已重置")
        else:
            print("执行状态已重置")
        

# 简化版本，适合定时任务
def auto_cleanup_silent():
    """自动清理函数，使用日志系统记录"""
    DATA_DIR = "./data"
    KEEP_DAYS = 5
    STATE_FILE = "./cleanup_state.json"

    # 检查日志系统是否可用
    logger = config.log.logger if hasattr(config, 'log') else None

    # 创建清理管理器
    cleanup_manager = FolderCleanupManager(DATA_DIR, KEEP_DAYS, STATE_FILE)

    if logger:
        logger.info("=" * 50)
        logger.info("智能文件夹清理工具（自动执行，无需确认）")
        logger.info("=" * 50)
        logger.info(cleanup_manager.get_execution_status())
    else:
        print("智能文件夹清理工具（自动执行，无需确认）")
        print("=" * 50)
        print(cleanup_manager.get_execution_status())
        print()

    # 列出当前文件夹状态
    cleanup_manager.list_current_folders()

    if logger:
        logger.info("=" * 50)
    else:
        print("\n" + "=" * 50)

    # 执行清理操作（自动执行，无需确认）
    cleanup_manager.cleanup_old_folders()

    if logger:
        logger.info("=" * 50)
    else:
        print("\n" + "=" * 50)

    # 清理后再次列出文件夹状态
    cleanup_manager.list_current_folders()
    

"""
函数名:MainRunmanageConn()  
连接上位机
"""
def MainRunManageConn(cameras,result_queue):
    global manageConn
    manageConn = ManagementConnect(config.ServerHost, config.ServerPort, cameras, result_queue)
    manageConn.start()
    manageConn.Parametersinit()
    
    # 获取相机状态回调函数并设置到所有相机
    callback = manageConn.get_camera_status_callback()
    for cam_id, camera in cameras.items():
        camera.set_status_callback(callback)
        config.log.logger.info(f"相机 {cam_id} 状态回调已设置")
        if camera.status_callback is not None:
                camera.status_callback(camera.id, not camera.offline, first_time = True)
    while True:
        time.sleep(0.01)
        if TEST_SW_BOOL:
            test_msg()
        try:
            PackageId = ReadSendId()
            #SendPackage(PackageId);
            time.sleep(0.1)
        except Exception as e:
            config.log.logger.error("MainRun Error:" + str(e.args))
            config.log.logger.debug(traceback.format_exc())
"""
函数名:RealsenseRun()
Realsense主函数
"""
def RealsenseRun():
    
    while True:
        try:
            time.sleep(0.01)
        except Exception as e:
            config.log.logger.error("RealsenseRun Error:" + str(e.args))
            config.log.logger.debug(traceback.format_exc())
            cv2.destroyAllWindows()


class GUISystemManager(QObject):
    """GUI系统管理器 - 处理GUI与主程序之间的通信"""

    update_camera_signal = pyqtSignal(str, object, object, object, str, object)  # (camera_id, color_img, depth_img, result_img, info, intrinsics)
    update_result_signal = pyqtSignal(str, dict, object)  # (task_type, result_data, result_image)
    update_stats_signal = pyqtSignal(int, int)  # (fps, task_count)

    def __init__(self, cameras, result_queue):
        super().__init__()
        self.cameras = cameras
        self.result_queue = result_queue
        self.task_count = 0
        self.fps = 0
        self.last_time = time.time()
        self.frame_count = 0

        # 测试模式状态
        self.test_mode_active = False
        self.test_camera_id = None
        self.test_task_type = None

        # TCP连接管理器（用于发送结果到上位机）
        self.manageConn = None

    def start(self):
        """启动GUI系统管理器"""
        # 启动定时器用于更新相机图像
        self.timer = QTimer()
        self.timer.timeout.connect(self.update_cameras)
        self.timer.start(50)  # 20fps

        # 启动定时器用于处理结果队列
        self.result_timer = QTimer()
        self.result_timer.timeout.connect(self.process_results)
        self.result_timer.start(100)  # 10fps

        # 启动定时器用于更新统计信息
        self.stats_timer = QTimer()
        self.stats_timer.timeout.connect(self.update_stats)
        self.stats_timer.start(1000)  # 每秒更新一次

    def update_cameras(self):
        """更新所有相机的图像显示"""
        try:
            current_time = time.time()
            self.frame_count += 1

            # 计算FPS
            if current_time - self.last_time >= 1.0:
                self.fps = self.frame_count
                self.frame_count = 0
                self.last_time = current_time

            for cam_id, camera in self.cameras.items():
                if camera.offline:
                    self.update_camera_signal.emit(cam_id, None, None, None, "相机离线", None)
                    continue

                try:
                    # 获取最新的彩色图和深度图（实时图像）
                    color_img = None
                    depth_img = None
                    intrinsics = None

                    if hasattr(camera, 'mat_color') and camera.mat_color is not None:
                        color_img = camera.mat_color.copy()

                    if hasattr(camera, 'mat_depth') and camera.mat_depth is not None:
                        depth_img = camera.mat_depth.copy()

                    # 获取相机内参
                    if hasattr(camera, 'depth_calib_intr') and camera.depth_calib_intr is not None:
                        intrinsics = camera.depth_calib_intr

                    if color_img is not None:
                        info_text = f"在线 | FPS: {self.fps}"
                        if camera.isbusy:
                            info_text += " | 忙碌"
                        # 相机图像区域只显示实时图像，不显示识别结果图（result_img=None）
                        self.update_camera_signal.emit(cam_id, color_img, depth_img, None, info_text, intrinsics)
                    else:
                        self.update_camera_signal.emit(cam_id, None, None, None, "等待图像...", None)

                except Exception as e:
                    config.log.logger.error(f"[GUI] 更新相机{cam_id}图像失败: {e}")
                    self.update_camera_signal.emit(cam_id, None, None, None, f"错误: {str(e)}", None)

        except Exception as e:
            config.log.logger.error(f"[GUI] update_cameras错误: {e}")

    def process_results(self):
        """处理识别结果队列

        功能:
        1. 发送结果到GUI结果标签页显示
        2. 发送结果到上位机软件（通过TCP）
        """
        try:
            # 非空获取结果
            while not self.result_queue.empty():
                result = self.result_queue.get_nowait()

                if result is None:
                    continue

                try:
                    # 解析结果
                    task_type = result.get('type', '')
                    camera_id = result.get('dev', '')

                    # 获取data字段
                    data = result.get('data', {})
                    if not data:
                        continue

                    # 检查任务是否成功 (result字段为"pass"表示成功)
                    is_success = data.get('result', '') == 'pass'

                    if is_success:
                        result_data = data  # 整个data字典作为结果数据
                        result_image = None

                        # 从相机处理器获取识别结果可视化图
                        if camera_id in self.cameras:
                            camera = self.cameras[camera_id]
                            if hasattr(camera, 'mat_result') and camera.mat_result is not None:
                                result_image = camera.mat_result.copy()
                                config.log.logger.debug(f"[GUI] 获取相机{camera_id}的识别结果图")
                        #识别功能添加
                        # 映射任务类型 (从 "boxFeedback" -> "BOX")
                        task_type_map = {
                            'boxFeedback': 'BOX',
                            'QRCodeFeedback': 'QR',
                            'qrCodeFeedback': 'QR',
                            'placementFeedback': 'PLACEMENT',
                            'placementLocationFeedback': 'PLACEMENT',
                            'steelPalletFeedback': 'STEEL_PALLET',
                            'woodenPalletFeedback': 'WOODEN_PALLET',
                            'selfCheckFeedback': 'SELF_CHECK',
                            'stackingDistanceFeedback': 'STACKING_DISTANCE',
                            'grabPVCFeedback': 'GRAB_PVC',
                            'locateCoreFeedback': 'LOCATE_CORE',
                            'rollDiameterFeedback': 'ROLL_DIAMETER',
                            'pvcPalletFeedback': 'PVC_PALLET',
                            'bundlingPVCFeedback': 'BUNDLING_PVC',
                            # 胚布码垛任务
                            'finishedPalletFeedback': 'FINISHED_PALLET',
                            'bufferPalletFeedback': 'BUFFER_PALLET',
                            'finishedPlacementFeedback': 'FINISHED_PLACEMENT',
                            'bufferPlacementFeedback': 'BUFFER_PLACEMENT',
                            'bufferGrabFeedback': 'BUFFER_GRAB',
                            'conveyorGrabFeedback': 'CONVEYOR_GRAB',
                            'partitionGapFeedback': 'PARTITION_GAP'
                        }

                        mapped_type = task_type_map.get(task_type, task_type.replace('Feedback', '').upper())

                        # === 发送到GUI结果标签页 ===
                        self.update_result_signal.emit(mapped_type, result_data, result_image)

                        # === 发送到上位机软件（通过TCP）===
                    try:
                        # 检查manageConn是否可用
                        if self.manageConn is not None:
                            if task_type == "QRCodeFeedback":
                                self.manageConn.SendMsgQR(result)
                            else:
                                self.manageConn.SendMsg(result)
                            #config.log.logger.debug(f"[TCP] 发送{mapped_type}结果到上位机")
                    except Exception as e:
                        config.log.logger.warning(f"[TCP] 发送结果到上位机失败: {e}")

                    self.task_count += 1
                    #config.log.logger.info(f"[GUI] 处理{mapped_type}识别结果 (有图像: {result_image is not None})")

                except Exception as e:
                    config.log.logger.error(f"[GUI] 处理结果错误: {e}")
                    import traceback
                    config.log.logger.debug(traceback.format_exc())

        except Exception as e:
            config.log.logger.error(f"[GUI] process_results错误: {e}")

    def update_stats(self):
        """更新系统统计信息"""
        self.update_stats_signal.emit(self.fps, self.task_count)

    def start_test_mode(self, task_type, camera_id):
        """启动循环测试模式"""
        self.test_mode_active = True
        self.test_camera_id = camera_id
        self.test_task_type = task_type

        # 启动循环测试定时器（每3秒发送一次任务）
        self.test_timer = QTimer()
        self.test_timer.timeout.connect(self.send_test_task)
        self.test_timer.start(3000)  # 3秒间隔

        config.log.logger.info(f"[GUI] 启动循环测试模式: {task_type}, 相机: {camera_id}, 间隔: 3秒")

    def send_test_task(self):
        """发送单次测试任务"""
        if not self.test_mode_active:
            return

        camera_id = self.test_camera_id
        task_type = self.test_task_type
        #识别功能添加
        # 构造测试消息
        task_num_map = {
            'BOX': f"box{int(time.time())}",
            'QR': f"QRCode{int(time.time())}",
            'PLACEMENT': f"placement{int(time.time())}",
            'STEEL_PALLET': f"steel{int(time.time())}",
            'WOODEN_PALLET': f"wooden{int(time.time())}",
            'STACKING_DISTANCE': f"stackingDistance{int(time.time())}",
            'GRAB_PVC': f"grabPVC{int(time.time())}",
            'LOCATE_CORE': f"locateCore{int(time.time())}",
            'ROLL_DIAMETER': f"rollDiameter{int(time.time())}",
            'PVC_PALLET': f"pvcPallet{int(time.time())}",
            'BUNDLING_PVC': f"bundlingPVC{int(time.time())}",
            # 胚布码垛任务
            'FINISHED_PALLET': f"finishedPallet{int(time.time())}",
            'BUFFER_PALLET': f"bufferPallet{int(time.time())}",
            'FINISHED_PLACEMENT': f"finishedPlacement{int(time.time())}",
            'BUFFER_PLACEMENT': f"bufferPlacement{int(time.time())}",
            'BUFFER_GRAB': f"bufferGrab{int(time.time())}",
            'CONVEYOR_GRAB': f"conveyorGrab{int(time.time())}",
            'PARTITION_GAP': f"partitionGap{int(time.time())}"
        }

        msg_type_map = {
            'BOX': 'box',
            'QR': 'QRCode',
            'PLACEMENT': 'placementLocation',
            'STEEL_PALLET': 'steelPallet',
            'WOODEN_PALLET': 'woodenPallet',
            'STACKING_DISTANCE': 'stackingDistance',
            'GRAB_PVC': 'grabPVC',
            'LOCATE_CORE': 'locateCore',
            'ROLL_DIAMETER': 'rollDiameter',
            'PVC_PALLET': 'pvcPallet',
            'BUNDLING_PVC': 'bundlingPVC',
            # 胚布码垛任务
            'FINISHED_PALLET': 'finishedPallet',
            'BUFFER_PALLET': 'bufferPallet',
            'FINISHED_PLACEMENT': 'finishedPlacement',
            'BUFFER_PLACEMENT': 'bufferPlacement',
            'BUFFER_GRAB': 'bufferGrab',
            'CONVEYOR_GRAB': 'conveyorGrab',
            'PARTITION_GAP': 'partitionGap'
        }

        task_num = task_num_map.get(task_type, f"task{int(time.time())}")
        msg_type = msg_type_map.get(task_type, task_type.lower())

        # 从配置文件获取task参数
        task_params = config.TaskParams.get(task_type, {})

        # 构造任务消息
        msg = {
            'eid': 'VISUAL',
            'dev': camera_id,
            'type': msg_type,
            'taskNum': task_num,
            'task': task_params,
            'sendTime': datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')
        }

        # 发送任务
        if camera_id in self.cameras:
            camera = self.cameras[camera_id]
            if not camera.offline:
                # 等待相机空闲后再发送
                if camera.isbusy:
                    config.log.logger.debug(f"[GUI] 相机{camera_id}忙碌，跳过本次任务")
                    return

                camera.run_task(msg)
                self.task_count += 1
                config.log.logger.info(f"[GUI] 发送测试任务 #{self.task_count}: {task_type}, 相机: {camera_id}")
            else:
                config.log.logger.warning(f"[GUI] 相机{camera_id}离线，无法发送任务")

    def stop_test_mode(self):
        """停止测试模式"""
        self.test_mode_active = False
        self.test_camera_id = None
        self.test_task_type = None

        # 停止循环测试定时器
        if hasattr(self, 'test_timer') and self.test_timer is not None:
            self.test_timer.stop()
            self.test_timer = None

        config.log.logger.info(f"[GUI] 停止循环测试模式 - 总共发送了 {self.task_count} 个任务")
        self.task_count = 0  # 重置任务计数器


def run_with_gui():
    """运行GUI模式 + TCP服务器模式"""
    try:
        import sys
        import os
        import warnings
        import threading

        # 忽略COM警告（PyQt5和pywin32共存的已知问题）
        # 这个警告不会影响GUI的实际功能
        warnings.filterwarnings("ignore", category=RuntimeWarning)

        # 设置环境变量
        os.environ['QT_QPA_PLATFORM'] = 'windows'

        from PyQt5.QtWidgets import QApplication
        from PyQt5.QtCore import Qt
        from gui_main import D435VisionGUI

        config.log.logger.info("=" * 60)
        config.log.logger.info("D435Vision 启动模式: GUI + TCP服务器")
        config.log.logger.info("=" * 60)

        # ========== 第一步: 创建GUI应用和日志处理器 ==========
        # 创建GUI应用（使用Fusion样式）
        app = QApplication(sys.argv)
        app.setStyle('Fusion')  # 使用跨平台Fusion样式

        # 尝试禁用原生对话框（如果Qt版本支持）
        try:
            if hasattr(Qt, 'AA_DisableNativeDialogs'):
                app.setAttribute(Qt.AA_DisableNativeDialogs, True)
            elif hasattr(Qt, 'AA_DontUseNativeDialogs'):
                app.setAttribute(Qt.AA_DontUseNativeDialogs, True)
        except Exception:
            # 如果不支持，忽略即可，Fusion样式已经足够减少COM调用
            pass

        # 创建主窗口（此时会自动设置GUI日志处理器）
        window = D435VisionGUI()

        config.log.logger.info("[GUI] GUI窗口已创建，日志处理器已设置")

        # ========== 第二步: 创建相机和结果队列 ==========
        result_queue = queue.Queue()
        global cameras
        cameras = {
            "DC1": D435CameraHandler("D435", "DC1", result_queue)
        }

        config.log.logger.info(f"Camera offline status: {cameras['DC1'].offline}")

        # 设置相机列表
        camera_ids = list(cameras.keys())
        window.set_camera_list(camera_ids)

        # ========== 第三步: 启动TCP服务器（后台线程）==========
        try:
            manageConn = ManagementConnect(config.ServerHost, config.ServerPort, cameras, result_queue)
            manageConn.Parametersinit()

            # 在后台线程中运行TCP服务器
            tcp_thread = threading.Thread(target=manageConn.start, daemon=True)
            tcp_thread.start()
            config.log.logger.info(f"[TCP] 服务器已启动 - {config.ServerHost}:{config.ServerPort}")
            config.log.logger.info("[TCP] 支持上位机软件下发指令执行识别任务")
            
            # 获取相机状态回调函数并设置到所有相机
            callback = manageConn.get_camera_status_callback()
            for cam_id, camera in cameras.items():
                camera.set_status_callback(callback)
                config.log.logger.info(f"相机 {cam_id} 状态回调已设置")
                if camera.status_callback is not None:
                        camera.status_callback(camera.id, not camera.offline, first_time = True)
        except Exception as e:
            config.log.logger.error(f"[TCP] 启动TCP服务器失败: {e}")
            config.log.logger.warning("[TCP] TCP功能不可用，仅GUI模式运行")
            manageConn = None  # 设置为None，后续检查会跳过TCP发送

        # ========== 第四步: 启动相机线程 ==========
        camera_threads = []
        for camera in cameras.values():
            if camera.offline:
                config.log.logger.warning(f"Camera {camera.id} is offline, skipping thread start")
                
                continue
            try:
                camera_thread = Thread(target=camera.run_camera_in_main_thread)
                camera_thread.daemon = True  # 设置为守护线程，主程序退出时自动退出
                camera_thread.start()
                camera_threads.append(camera_thread)
                config.log.logger.info(f"Started thread for camera {camera.id}")
            except Exception as e:
                config.log.logger.error(f"Error starting camera thread: {e}")
                config.log.logger.debug(traceback.format_exc())

        # 创建GUI系统管理器
        gui_manager = GUISystemManager(cameras, result_queue)

        # 保存TCP连接管理器引用（用于发送结果到上位机）
        gui_manager.manageConn = manageConn

        # 连接信号
        gui_manager.update_camera_signal.connect(window.update_camera_image)
        gui_manager.update_result_signal.connect(window.update_task_result)
        gui_manager.update_stats_signal.connect(window.update_system_stats)

        window.request_test_start.connect(lambda task_type, cam_id: gui_manager.start_test_mode(task_type, cam_id))
        window.request_test_stop.connect(lambda: gui_manager.stop_test_mode())

        # 启动GUI管理器
        gui_manager.start()

        # 显示窗口
        window.show()

        config.log.logger.info("[GUI] GUI界面已启动")
        config.log.logger.info("[GUI] 功能说明:")
        config.log.logger.info("[GUI]  1. 实时显示相机图像（彩色图 + 深度图）")
        config.log.logger.info("[GUI]  2. 显示识别结果和可视化标注")
        config.log.logger.info("[GUI]  3. 支持测试模式（循环发送任务）")
        config.log.logger.info("[GUI]  4. 支持导出识别结果（图片 + CSV）")
        config.log.logger.info("=" * 60)
        config.log.logger.info("系统就绪，等待指令...")
        config.log.logger.info("- 可以使用GUI测试模式")
        config.log.logger.info("- 可以使用上位机软件通过TCP发送指令")
        config.log.logger.info("=" * 60)

        # ========== 第五步: 在GUI事件循环中处理TCP心跳 ==========
        # 创建定时器用于处理TCP心跳
        tcp_timer = QTimer()
        def process_tcp_heartbeat():
            """处理TCP心跳（在GUI主线程中执行）

            注意: 结果队列由 result_timer 处理，发送到GUI标签页
                  TCP结果发送在 process_results() 中处理
            """
            try:
                if manageConn is not None:
                    now = time.time()
                    # 发送心跳（不处理结果队列，由result_timer统一处理）
                    if abs(now - config.HeartTime) >= config.HeartbeatCycle:
                        manageConn.HeartBeat()
                        config.HeartTime = now
                        config.log.logger.debug("[TCP] 发送心跳")
            except Exception as e:
                config.log.logger.error(f"[TCP] 处理心跳失败: {e}")

        tcp_timer.timeout.connect(process_tcp_heartbeat)
        tcp_timer.start(1000)  # 每1秒检查一次心跳（降低频率）

        # ========== 第六步: 运行GUI事件循环 ==========
        exit_code = app.exec_()

        # 清理资源
        config.log.logger.info("[系统] 正在关闭...")
        tcp_timer.stop()
        gui_manager.timer.stop()
        gui_manager.result_timer.stop()
        gui_manager.stats_timer.stop()

        # 停止TCP服务器
        config.log.logger.info("[系统] 停止TCP服务器...")
        if manageConn is not None:
            try:
                manageConn.stop()
                config.log.logger.info("[TCP] TCP服务器已停止")
            except Exception as e:
                config.log.logger.error(f"[TCP] 停止TCP服务器失败: {e}")

        # 先停止所有相机线程
        config.log.logger.info("[系统] 停止相机线程...")
        for camera in cameras.values():
            if not camera.offline:
                camera.running = False  # 设置停止标志
                camera._pipeline_stopped_externally = True  # 标志：由外部停止 pipeline
                config.log.logger.info(f"[相机] {camera.id} 停止标志已设置")

                # 在后台线程中提前停止pipeline，与线程退出并行执行
                if hasattr(camera, 'pipeline') and camera.pipeline is not None:
                    def stop_pipeline_async(cam, pipeline):
                        try:
                            pipeline.stop()
                            config.log.logger.info(f"[相机] {cam.id} pipeline已停止（后台）")
                        except Exception as e:
                            config.log.logger.debug(f"[相机] {cam.id} pipeline停止异常: {e}")

                    stop_thread = threading.Thread(target=stop_pipeline_async, args=(camera, camera.pipeline), daemon=True)
                    stop_thread.start()

        # 等待所有线程退出（最多等待2秒）
        config.log.logger.info("[系统] 等待所有线程退出...")
        import threading
        all_threads = []
        for thread in threading.enumerate():
            if thread.is_alive() and hasattr(thread, '_target'):
                target_name = thread._target.__name__ if hasattr(thread._target, '__name__') else str(thread._target)
                if 'run_camera_in_main_thread' in target_name or 'ManagementConnect' in target_name or 'ManagementSender' in target_name:
                    all_threads.append(thread)
                    config.log.logger.info(f"[系统] 找到线程: {thread.name}")

        for thread in all_threads:
            thread.join(timeout=2.0)
            if thread.is_alive():
                config.log.logger.warning(f"[系统] 线程 {thread.name} 未在2秒内退出")
            else:
                config.log.logger.info(f"[系统] 线程 {thread.name} 已退出")

        # pipeline 已由后台线程停止，这里等待一下确保完成
        config.log.logger.info("[系统] 等待 pipeline 停止完成...")
        time.sleep(0.5)  # 短暂等待，让后台线程完成

        cv2.destroyAllWindows()
        config.log.logger.info("[系统] 已安全关闭")

        sys.exit(exit_code)

    except ImportError as e:
        config.log.logger.error(f"[GUI] 导入PyQt5失败: {e}")
        config.log.logger.info("请安装PyQt5: pip install PyQt5")
        # 降级到命令行模式
        config.log.logger.info("降级到纯命令行模式...")
        MainRunManageConn(cameras, result_queue)
    except Exception as e:
        config.log.logger.error(f"[GUI] 运行GUI模式错误: {e}")
        import traceback
        config.log.logger.debug(traceback.format_exc())
        # 降级到命令行模式
        config.log.logger.info("降级到纯命令行模式...")
        MainRunManageConn(cameras, result_queue)


def main():
    try:
        # 初始化LOG
        config.loginit()
        config.log.logger.info("Starting D435Vision system...")
        # 读取配置
        config.reparam()
        auto_cleanup_silent()
    except Exception as e:
        # If log isn't initialized, use print for error message
        if hasattr(config, 'log'):
            config.log.logger.error("Main Error reparam:" + str(e.args))
            config.log.logger.debug(traceback.format_exc())
        else:
            import logging
            logging.basicConfig(level=logging.ERROR)
            logger = logging.getLogger(__name__)
            logger.error("Main Error reparam:" + str(e.args))
            logger.debug(traceback.format_exc())
        return

    # 根据配置选择运行模式
    if get_enable_gui():
        # GUI模式：先创建GUI应用和日志处理器，再创建相机
        config.log.logger.info("Starting GUI mode...")
        run_with_gui()
    else:
        # 命令行模式
        result_queue = queue.Queue()
        global cameras
        cameras = {
            "DC1": D435CameraHandler("D435", "DC1", result_queue)
            }

        config.log.logger.info(f"Camera offline status: {cameras['DC1'].offline}")

        camera_threads = []
        for camera in cameras.values():
            if camera.offline:
                config.log.logger.warning(f"Camera {camera.id} is offline, skipping thread start")
                continue
            try:
                camera_thread = Thread(target=camera.run_camera_in_main_thread)
                camera_thread.daemon = True  # 设置为守护线程，主程序退出时自动退出
                camera_thread.start()
                camera_threads.append(camera_thread)
                config.log.logger.info(f"Started thread for camera {camera.id}")
            except Exception as e:
                config.log.logger.error(f"Error starting camera thread: {e}")
                config.log.logger.debug(traceback.format_exc())

        config.log.logger.info("Starting main management connection...")
        try:
            MainRunManageConn(cameras, result_queue)
        except Exception as e:
            config.log.logger.error(f"MainRunManageConn error: {e}")
            config.log.logger.debug(traceback.format_exc())
        finally:
            # 清理资源
            for camera in cameras.values():
                if not camera.offline:
                    try:
                        # 这里可以添加相机资源清理的代码
                        pass
                    except Exception as e:
                        config.log.logger.error(f"Error cleaning up camera: {e}")
            cv2.destroyAllWindows()


if __name__ == "__main__":
    try:
        main()
    except Exception as e:
        # If log isn't initialized, use print for error message
        if hasattr(config, 'log'):
            config.log.logger.error("Main Error:" + str(e.args))
            config.log.logger.debug(traceback.format_exc())
        else:
            import logging
            logging.basicConfig(level=logging.ERROR)
            logger = logging.getLogger(__name__)
            logger.error("Main Error:" + str(e.args))
            logger.debug(traceback.format_exc())
        cv2.destroyAllWindows()
