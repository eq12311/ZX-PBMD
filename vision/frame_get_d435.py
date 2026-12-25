import cv2
import numpy
import sys
import os
import datetime
import time
import csv
import threading
from threading import Thread ,Timer
import logging
import config
import json
#import pupil_apriltags as apriltag
import random
import math
import numpy as np
import queue
import YoloOnnx
import copy
from typing import Any, Dict, List, Optional, Sequence, Tuple
import pyrealsense2 as rs
from pyzbar import pyzbar
import open3d as o3d
from scipy.spatial import ConvexHull
from bundling_pvc_utils import (
    build_stable_point_payload,
    compute_rect_edge_centers,
    compute_target_z,
    is_rect_short_edge_diameter_valid,
    points_are_consistent,
    project_pixel_with_fixed_z,
)
from roll_endpoint_utils import (
    clamp_endpoint_span,
    make_grab_line,
    project_xyz_to_pixel,
    select_roll_endpoints,
)
SW_SAVE_IMG = False
SW_SAVE_IMG_MAX = 15
QRCODE = "CV2" #CV2

logging.basicConfig(level=logging.INFO, format='%(asctime)s - %(levelname)s - %(message)s')

D455_DEVICE_NAME = "Intel RealSense D455"
D455_PRESET_FILE_NAME = "D455.json"


def _normalize_angle_to_signed_90(angle):
    """Normalize a degree angle into the inclusive [-90, 90] range."""
    while angle < -90:
        angle += 180
    while angle > 90:
        angle -= 180
    return float(angle)


def apply_depth_post_processing_filters(
    depth_frame: Any,
    filters: Sequence[Tuple[str, bool, Any]],
) -> Any:
    """按声明顺序应用深度后处理滤波器。"""
    processed_frame = depth_frame
    for _, enabled, depth_filter in filters:
        if not enabled or depth_filter is None:
            continue
        processed_frame = depth_filter.process(processed_frame)
    return processed_frame

'''
托盘尺寸： 外 200*140 内 192*136
'''
    
class D435CameraHandler:
    def __init__(self, sn, id, result_queue):
        self.sn = sn
        self.id = id
        self.getImg = False
        self.offline = False
        self.result_queue = result_queue
        self.isbusy = False
        self.task = None
        self.start = False
        self.msg = None
        self.depth_calib_intr = [0,0,0,0,0,0]
        self.img_w = 1280
        self.img_h = 960
        self.start_time = time.time()
        self.result_list = []
        self.frame_count = 0
        self.MAX_FRAME_COUNT = 10
        self.image_id = 0
        self.err_id = 0
        self.pallet_center = {"x":0, "y":0, "z":1700, "angle":0, "l":1600, "w":1100, "h":1700}
        
        # 重连参数
        self.reconnect_interval = 5  # 重连间隔（秒）
        self.last_connection_time = time.time()  # 最后成功连接时间
        self.consecutive_failures = 0  # 连续失败次数
        self.max_consecutive_failures = 3  # 最大连续失败次数阈值
        self.status_callback = None  # 状态回调函数，用于通知相机状态变化
        self.is_online = not self.offline  # 当前在线状态
        
        # 图像缓冲区（供GUI访问）
        self.mat_color = None  # 最新彩色图
        self.mat_depth = None  # 最新深度图
        self.mat_result = None  # 最新识别结果可视化图

        # 线程停止标志
        self.running = True
        # 外部已停止 pipeline 标志（用于协调 finally 块和后台线程）
        self._pipeline_stopped_externally = False
        self.depth_post_process_filters: List[Tuple[str, bool, Any]] = []
        self._last_depth_post_process_error_time = 0.0

        if self.id =="DC1":
            self.pallet_center = {"x":0, "y":0, "z":1700, "angle":0, "l":1600, "w":1100, "h":1700}
            #self.pallet_center = {"x":100, "y":25, "z":1700, "angle": -2, "l":1600, "w":1100, "h":1700}#{"x":0, "y":0, "z":2250, "angle":0, "l":1820, "w":1160, "h":3990}
        elif self.id =="DC2":
            self.pallet_center = {"x":80, "y":0, "z":2230, "angle":0, "l":1800, "w":1180, "h":3990}
        elif self.id =="DC3":
            self.pallet_center = {"x":-10, "y":-80, "z":2230, "angle":0, "l":1800, "w":1180, "h":3990}
        self.xyz_range = (self.pallet_center['x'] - 1000, self.pallet_center['x'] + 1000,
                          self.pallet_center['y'] - 1000, self.pallet_center['y'] + 1000,
                          self.pallet_center['z'] - 700, self.pallet_center['h'] + 700)

    def _requires_position_consistency(self, task_type: str) -> bool:
        """判断任务是否需要两帧位置一致性过滤。"""
        return task_type in {
            "finishedPallet",
            "bufferPallet",
            "bufferPlacement",
            "bufferGrab",
            "conveyorGrab",
        }

    def _get_position_consistency_thresholds(self) -> Tuple[float, float]:
        """读取位置一致性阈值，默认 `xy=15mm`、`z=20mm`。"""
        consistency_cfg = (
            config.params.get("camera", {}).get("position_consistency", {})
            if hasattr(config, "params")
            else {}
        )
        xy_tolerance_mm = float(consistency_cfg.get("xy_tolerance_mm", 15))
        z_tolerance_mm = float(consistency_cfg.get("z_tolerance_mm", 20))
        return xy_tolerance_mm, z_tolerance_mm

    def _extract_result_xyz(
        self,
        result: Dict[str, Any],
    ) -> Optional[Tuple[float, float, float]]:
        """从任务结果中提取 `x/y/z`，缺失时返回 `None`。"""
        try:
            return (
                float(result["x"]),
                float(result["y"]),
                float(result["z"]),
            )
        except (KeyError, TypeError, ValueError):
            return None

    def _is_position_result_consistent(
        self,
        previous_result: Dict[str, Any],
        current_result: Dict[str, Any],
        xy_tolerance_mm: float,
        z_tolerance_mm: float,
    ) -> bool:
        """判断两帧任务结果的 `x/y/z` 是否在允许偏差内。"""
        previous_xyz = self._extract_result_xyz(previous_result)
        current_xyz = self._extract_result_xyz(current_result)
        if previous_xyz is None or current_xyz is None:
            return False

        dx = abs(previous_xyz[0] - current_xyz[0])
        dy = abs(previous_xyz[1] - current_xyz[1])
        dz = abs(previous_xyz[2] - current_xyz[2])
        return dx <= xy_tolerance_mm and dy <= xy_tolerance_mm and dz <= z_tolerance_mm

    def _update_position_consistent_results(self, current_result: Dict[str, Any]) -> None:
        """按两帧 `x/y/z` 一致性规则更新结果缓存。"""
        task_type = str(self.task.get("type", "")) if isinstance(self.task, dict) else ""
        if not self._requires_position_consistency(task_type):
            self.result_list.append(current_result)
            return

        if len(self.result_list) == 0:
            self.result_list = [current_result]
            return

        previous_result = self.result_list[-1]
        xy_tolerance_mm, z_tolerance_mm = self._get_position_consistency_thresholds()
        previous_xyz = self._extract_result_xyz(previous_result)
        current_xyz = self._extract_result_xyz(current_result)

        if previous_xyz is None or current_xyz is None:
            config.log.logger.warning(
                f"⚠️ 任务 {task_type} 结果缺少 x/y/z，丢弃前一帧并保留当前帧, camera:{self.id}"
            )
            self.result_list = [current_result]
            return

        dx = abs(previous_xyz[0] - current_xyz[0])
        dy = abs(previous_xyz[1] - current_xyz[1])
        dz = abs(previous_xyz[2] - current_xyz[2])
        if self._is_position_result_consistent(
            previous_result,
            current_result,
            xy_tolerance_mm,
            z_tolerance_mm,
        ):
            config.log.logger.info(
                f"✅ 任务 {task_type} 两帧位置一致, camera:{self.id}, "
                f"dx:{dx:.1f}, dy:{dy:.1f}, dz:{dz:.1f}"
            )
            self.result_list = [previous_result, current_result]
            return

        config.log.logger.warning(
            f"⚠️ 任务 {task_type} 两帧位置不一致，丢弃前一帧保留当前帧, "
            f"camera:{self.id}, prev:{previous_xyz}, curr:{current_xyz}, "
            f"dx:{dx:.1f}, dy:{dy:.1f}, dz:{dz:.1f}, "
            f"thresholds:xy={xy_tolerance_mm:.1f}, z={z_tolerance_mm:.1f}"
        )
        self.result_list = [current_result]
        self.context = rs.context()

        # 获取设备列表
        self.devices = self.context.query_devices()

        connectFlag=False
        # 遍历设备列表并打印设备信息
        for i, device in enumerate(self.devices):
            connectFlag=True
            config.log.logger.info(f"Device {i}:")
            config.log.logger.info(f"Name: {device.get_info(rs.camera_info.name)}")
            config.log.logger.info(f"Serial Number: {device.get_info(rs.camera_info.serial_number)}")
            config.log.logger.info(f"Firmware Version: {device.get_info(rs.camera_info.firmware_version)}")
            
        if connectFlag == True:
            try:
                # 创建一个管道
                self.pipeline = rs.pipeline()# 用于获取流数据
                # 创建设备配置对象
                self.config = rs.config()
                
                if device.get_info(rs.camera_info.name) == "Intel RealSense D455":
                    self.config.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 5)  # RGB流
                    self.config.enable_stream(rs.stream.depth, 1280, 720, rs.format.z16, 5)   # 深度流
                else:
                    self.config.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 6)  # RGB流
                    self.config.enable_stream(rs.stream.depth, 1280, 720, rs.format.z16, 6)   # 深度流
                # 启动管道
                self.profile = self.pipeline.start(self.config)
                self._apply_runtime_camera_settings(self.profile.get_device())
                self.align_to = rs.stream.color
                self.align = rs.align(self.align_to)
            except Exception as e:
                config.log.logger.error(f"Error initializing camera: {e}")
                self.offline = True
        else:
            config.log.logger.error("连接相机失败，请检查线路和相机,再重启程序")
            self.offline = True

        if QRCODE == "CV2":
            try:
                self.detector = cv2.aruco.Dictionary_get(cv2.aruco.DICT_APRILTAG_36H11)
            except Exception as e:
                config.log.logger.error(f"Error initializing QR code detector: {e}")
                self.offline = True
        else:
            try:
                import pupil_apriltags as apriltag
                self.detector = apriltag.Detector(families='tag36h11')
            except Exception as e:
                config.log.logger.error(f"Error initializing AprilTag detector: {e}")
                self.offline = True

    def _set_laser_power(self) -> None:
        """设置深度传感器激光功率，失败时保留设备默认值。"""
        laser_power = float(getattr(config, "CameraLaserPower", 360))

        try:
            depth_sensor = self.profile.get_device().first_depth_sensor()
            if not depth_sensor.supports(rs.option.laser_power):
                config.log.logger.warning(f"⚠️ 相机 {self.id} 不支持激光功率设置，跳过功率配置")
                return

            depth_sensor.set_option(rs.option.laser_power, laser_power)
            config.log.logger.info(f"🔧 相机 {self.id} 激光功率已设置为 {laser_power}")
        except Exception as e:
            # 设备固件或 SDK 选项差异不应阻断主流程，保留相机默认功率继续运行。
            config.log.logger.warning(f"⚠️ 相机 {self.id} 激光功率设置失败，保留默认值: {e}")

    def _set_auto_exposure(self) -> None:
        """设置彩色和深度传感器自动曝光，失败时保留设备默认值。"""
        device = self.profile.get_device()
        sensor_configs = (
            (
                "彩色",
                device.first_color_sensor,
                bool(getattr(config, "CameraColorAutoExposure", True)),
            ),
            (
                "深度",
                device.first_depth_sensor,
                bool(getattr(config, "CameraDepthAutoExposure", True)),
            ),
        )

        for sensor_name, sensor_getter, enabled in sensor_configs:
            try:
                sensor = sensor_getter()
                if not sensor.supports(rs.option.enable_auto_exposure):
                    config.log.logger.warning(
                        f"⚠️ 相机 {self.id} 的{sensor_name}传感器不支持自动曝光设置，跳过配置"
                    )
                    continue

                sensor.set_option(rs.option.enable_auto_exposure, 1.0 if enabled else 0.0)
                status_text = "开启" if enabled else "关闭"
                config.log.logger.info(
                    f"🔧 相机 {self.id} {sensor_name}传感器自动曝光已{status_text}"
                )
            except Exception as e:
                # 设备型号或固件能力存在差异时，保留当前曝光策略继续运行。
                config.log.logger.warning(
                    f"⚠️ 相机 {self.id} {sensor_name}传感器自动曝光设置失败，保留默认值: {e}"
                )

    def _load_d455_json_preset(self, device: Any) -> bool:
        """为 D455 加载固定 JSON 预设，失败时返回 False 以便回退旧逻辑。"""
        preset_path = os.path.join(
            os.path.abspath(os.path.dirname(__file__)),
            D455_PRESET_FILE_NAME,
        )
        if not os.path.exists(preset_path):
            config.log.logger.warning(
                f"⚠️ 相机 {self.id} 未找到 D455 preset 文件，回退默认参数: {D455_PRESET_FILE_NAME}"
            )
            return False

        try:
            advanced_mode = rs.rs400_advanced_mode(device)
            if hasattr(advanced_mode, "is_enabled") and not advanced_mode.is_enabled():
                config.log.logger.warning(
                    f"⚠️ 相机 {self.id} 的 advanced mode 未开启，回退默认参数"
                )
                return False

            with open(preset_path, "r", encoding="utf-8") as preset_file:
                preset_content = preset_file.read()
            advanced_mode.load_json(preset_content)
            config.log.logger.info(
                f"📥 相机 {self.id} 已加载 D455 preset: {D455_PRESET_FILE_NAME}"
            )
            return True
        except Exception as e:
            config.log.logger.warning(
                f"⚠️ 相机 {self.id} 加载 D455 preset 失败，回退默认参数: {e}"
            )
            return False

    def _apply_runtime_camera_settings(self, device: Any) -> None:
        """按设备类型应用运行时参数，D455 优先加载现场 JSON 预设。"""
        preset_loaded = False
        try:
            device_name = str(device.get_info(rs.camera_info.name))
        except Exception as e:
            config.log.logger.warning(
                f"⚠️ 相机 {self.id} 读取设备名称失败，回退默认参数: {e}"
            )
            device_name = ""

        if device_name == D455_DEVICE_NAME:
            preset_loaded = self._load_d455_json_preset(device)

        if not preset_loaded:
            self._set_laser_power()
            self._set_auto_exposure()

        self._setup_depth_post_processing()

    def _safe_set_filter_option(
        self,
        filter_obj: Any,
        option: Any,
        value: float,
        filter_name: str,
    ) -> None:
        """安全写入滤波器参数，不支持或只读时保留 SDK 默认值。"""
        try:
            supported_options_getter = getattr(filter_obj, "get_supported_options", None)
            if callable(supported_options_getter):
                supported_options = list(supported_options_getter())
                if option not in supported_options:
                    config.log.logger.warning(
                        f"⚠️ 相机 {self.id} 的{filter_name}滤波器不支持选项 {option}，保留默认值"
                    )
                    return

            read_only_checker = getattr(filter_obj, "is_option_read_only", None)
            if callable(read_only_checker) and read_only_checker(option):
                config.log.logger.warning(
                    f"⚠️ 相机 {self.id} 的{filter_name}滤波器选项 {option} 为只读，保留默认值"
                )
                return

            filter_obj.set_option(option, value)
        except Exception as e:
            config.log.logger.warning(
                f"⚠️ 相机 {self.id} 的{filter_name}滤波器参数设置失败，保留默认值: {e}"
            )

    def _setup_depth_post_processing(self) -> None:
        """根据配置创建深度后处理滤波链。"""
        depth_post_cfg = dict(getattr(config, "CameraDepthPostProcess", {}))
        self.depth_post_process_filters = []

        if not bool(depth_post_cfg.get("enabled", False)):
            config.log.logger.info(f"ℹ️ 相机 {self.id} 深度后处理未启用")
            return

        enabled_filter_names: List[str] = []

        try:
            if bool(depth_post_cfg.get("spatial", True)):
                spatial_filter = rs.spatial_filter()
                self._safe_set_filter_option(
                    spatial_filter,
                    rs.option.filter_magnitude,
                    float(depth_post_cfg.get("spatial_magnitude", 2)),
                    "spatial",
                )
                self._safe_set_filter_option(
                    spatial_filter,
                    rs.option.filter_smooth_alpha,
                    float(depth_post_cfg.get("spatial_smooth_alpha", 0.5)),
                    "spatial",
                )
                self._safe_set_filter_option(
                    spatial_filter,
                    rs.option.filter_smooth_delta,
                    float(depth_post_cfg.get("spatial_smooth_delta", 20)),
                    "spatial",
                )
                self.depth_post_process_filters.append(("spatial", True, spatial_filter))
                enabled_filter_names.append("spatial")

            if bool(depth_post_cfg.get("temporal", True)):
                temporal_filter = rs.temporal_filter()
                self._safe_set_filter_option(
                    temporal_filter,
                    rs.option.filter_smooth_alpha,
                    float(depth_post_cfg.get("temporal_smooth_alpha", 0.4)),
                    "temporal",
                )
                self._safe_set_filter_option(
                    temporal_filter,
                    rs.option.filter_smooth_delta,
                    float(depth_post_cfg.get("temporal_smooth_delta", 20)),
                    "temporal",
                )
                self.depth_post_process_filters.append(("temporal", True, temporal_filter))
                enabled_filter_names.append("temporal")

            if bool(depth_post_cfg.get("hole_filling", True)):
                hole_filling_filter = rs.hole_filling_filter()
                self._safe_set_filter_option(
                    hole_filling_filter,
                    rs.option.holes_fill,
                    float(depth_post_cfg.get("hole_filling_mode", 1)),
                    "hole_filling",
                )
                self.depth_post_process_filters.append(
                    ("hole_filling", True, hole_filling_filter)
                )
                enabled_filter_names.append("hole_filling")
        except Exception as e:
            self.depth_post_process_filters = []
            config.log.logger.warning(
                f"⚠️ 相机 {self.id} 深度后处理初始化失败，已回退为原始深度帧: {e}"
            )
            return

        if enabled_filter_names:
            config.log.logger.info(
                f"🔧 相机 {self.id} 深度后处理已启用, filters:{','.join(enabled_filter_names)}"
            )
        else:
            config.log.logger.warning(
                f"⚠️ 相机 {self.id} 深度后处理总开关已开启，但没有有效滤波器"
            )

    def _apply_depth_post_processing(self, depth_frame: Any) -> Any:
        """对单帧深度图应用后处理滤波链。"""
        if not self.depth_post_process_filters:
            return depth_frame

        try:
            return apply_depth_post_processing_filters(
                depth_frame,
                self.depth_post_process_filters,
            )
        except Exception as e:
            current_time = time.time()
            # 深度帧是高频链路，这里限频记录，避免异常时刷屏影响定位。
            if current_time - self._last_depth_post_process_error_time >= 5:
                config.log.logger.warning(
                    f"⚠️ 相机 {self.id} 深度后处理执行失败，已回退原始深度帧: {e}"
                )
                self._last_depth_post_process_error_time = current_time
            return depth_frame



    def depth2xyz(self, px, py, depth):
        cx = self.depth_calib_intr[2]#663.191772
        cy = self.depth_calib_intr[5]#494.933533
        fx = self.depth_calib_intr[0]#1044.018799
        fy = self.depth_calib_intr[4]#1044.018799
        z = int(depth)
        x = int((px - cx) * z / fx)
        y = int((py - cy) * z / fy)
        result = [x, y, z]
        return result

    def xyz2depth(self, x, y, z):
        cx = self.depth_calib_intr[2]
        cy = self.depth_calib_intr[5]
        fx = self.depth_calib_intr[0]
        fy = self.depth_calib_intr[4]
        px = int(x * fx / z + cx)
        py = int(y * fy / z + cy)
        result = [px, py]
        return result
    
    def process_images(self, depth_image,color_image):
        try:
            sw_process = "" #grabPVC locateCore
            if sw_process == "grabPVC":
                color_image = cv2.imread("./img/grabPVC/1/cameraDC1_rgb_20260122_170514.png")
                depth_image = cv2.imread('./img/grabPVC/1/cameraDC1_depth_20260122_170514.png', cv2.IMREAD_UNCHANGED)
            elif sw_process == "locateCore":
                color_image = cv2.imread("./img/locateCore/rgb.png")
                depth_image = cv2.imread('./img/locateCore/depth.png', cv2.IMREAD_UNCHANGED)
            elif sw_process == "locateCore_R":
                color_image = cv2.imread("./img/locateCore/rgb_r.png")
                depth_image = cv2.imread('./img/locateCore/depth_r.png', cv2.IMREAD_UNCHANGED)
            elif sw_process == "rollDiameter":
                color_image = cv2.imread("./img/rollDiameter/rgb.png")
                depth_image = cv2.imread('./img/rollDiameter/depth.png', cv2.IMREAD_UNCHANGED)
            elif sw_process == "pvcPallet":
                color_image = cv2.imread("./img/pvcPallet/rgb.png")
                depth_image = cv2.imread('./img/pvcPallet/depth.png', cv2.IMREAD_UNCHANGED)
            elif sw_process == "finishedPallet":
                color_image = cv2.imread("./img/cameraDC1_rgb_20260203_172949.png")
                depth_image = cv2.imread('./img/cameraDC1_depth_20260203_172949.png', cv2.IMREAD_UNCHANGED)
            elif sw_process == "bufferPallet":
                color_image = cv2.imread("./img/cameraDC1_rgb_20260203_173833.png")
                depth_image = cv2.imread('./img/cameraDC1_depth_20260203_173833.png', cv2.IMREAD_UNCHANGED)
            elif sw_process == "finishedPlacement":
                color_image = cv2.imread("./img/cameraDC1_rgb_20260203_172809.png")
                depth_image = cv2.imread('./img/cameraDC1_depth_20260203_172809.png', cv2.IMREAD_UNCHANGED)
            elif sw_process == "bufferPlacement":
                color_image = cv2.imread("./img/cameraDC1_rgb_20260203_174252.png")
                depth_image = cv2.imread('./img/cameraDC1_depth_20260203_174252.png', cv2.IMREAD_UNCHANGED)
            elif sw_process == "bufferGrab":  #cameraDC1_rgb_20260203_174406   cameraDC1_rgb_20260203_174437 cameraDC1_rgb_20260203_174503
                color_image = cv2.imread("./img/cameraDC1_rgb_20260203_174503.png")
                depth_image = cv2.imread('./img/cameraDC1_depth_20260203_174503.png', cv2.IMREAD_UNCHANGED)
            elif sw_process == "conveyorGrab":
                color_image = cv2.imread("./img/DC1-conveyorGrabFeedback_2026_04_06_16_45_18-11_ori.jpg")
                depth_image = cv2.imread('./img/DC1-conveyorGrabFeedback_2026_04_06_17_13_43-23_depth.png', cv2.IMREAD_UNCHANGED)
            elif sw_process == "bundlingPVC":
                color_image = cv2.imread("./img/error_img__2026_04_13_19_56_59-0.jpg")
                depth_image = cv2.imread('./img/error_img__2026_04_13_19_56_59-0_depth.png', cv2.IMREAD_UNCHANGED)
            # 保存最新的图像到类属性，供GUI访问
            self.mat_color = color_image.copy()
            self.mat_depth = depth_image.copy()

            #mat_undistortion_color  np_img_registration_depth
            draw_img = copy.deepcopy(color_image)
            #tl_pt, br_pt = self.get_box_draw_rect(self.pallet_center["x"], self.pallet_center["y"], self.pallet_center["z"], self.pallet_center["l"], self.pallet_center["w"])
            #cv2.rectangle(draw_img,(tl_pt[0], tl_pt[1]),(br_pt[0], br_pt[1]), (0, 0, 125), 2)
            scale_factor = 0.5

            # 计算新的尺寸
            new_width = int(draw_img.shape[1] * scale_factor)
            new_height = int(draw_img.shape[0] * scale_factor)
            # 缩放图片
            resized_img = cv2.resize(draw_img, (new_width, new_height), interpolation=cv2.INTER_AREA)
            # 显示图片
            #cv2.imshow("Resized Image", resized_img)
            if config.params.get('DEBUG_SHOW_IMG', False):
                cv2.imshow('color_image-' + self.id, resized_img)
                cv2.waitKey(1)
            if SW_SAVE_IMG == True:
                self.image_id += 1
                if SW_SAVE_IMG_MAX+20 > self.image_id >= 20:
                    self.save_img(color_image, self.image_id,img_depth = depth_image)
                    config.log.logger.info(f"save_img-{self.image_id-19}")
                elif self.image_id >= SW_SAVE_IMG_MAX+20:
                    self.image_id = 19
                    config.log.logger.info(f"已经采集{SW_SAVE_IMG_MAX}张图片，回车后继续")
                    cv2.waitKey(0)
            if self.start:
                now = time.time()
                if abs(now - self.start_time) > 7:
                    save_img = copy.deepcopy(color_image)
                    self.msg["data"]["result"] = "fail"
                    self.msg["data"]["code"] = 1001
                    self.msg["sendTime"] = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime())
                    if self.err_id != 0:
                        self.msg["data"]["code"] = self.err_id
                    config.log.logger.info("上报消息: %s", json.dumps(self.msg, ensure_ascii=False, indent=2))
                    self.save_img(color_image, self.image_id,img_ori = save_img,img_depth = depth_image)
                    self.result_queue.put(self.msg)
                    self.start = False
                    self.isbusy = False
                elif depth_image is not None and color_image is not None:
                    self.frame_count += 1
                    if self.frame_count >= self.MAX_FRAME_COUNT:
                        save_img = copy.deepcopy(color_image)
                        self.msg["data"]["result"] = "fail"
                        self.msg["data"]["code"] = 1001
                        self.msg["sendTime"] = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime())
                        if self.err_id != 0:
                            self.msg["data"]["code"] = self.err_id
                        config.log.logger.info("上报消息: %s", json.dumps(self.msg, ensure_ascii=False, indent=2))
                        self.save_img(color_image, self.image_id,img_ori = save_img,img_depth = depth_image)
                        self.result_queue.put(self.msg)
                        self.start = False
                        self.isbusy = False
                    else:

                        save_img = copy.deepcopy(color_image)
                        #纸箱识别 img__2026_01_08_17_53_53-28.jpg   img__2026_01_08_17_53_53-28_depth.png
                        #放置识别 img__2026_01_08_17_50_51-31.jpg   img__2026_01_08_17_50_51-31_depth.png
                        # img__2026_01_08_17_41_55-24.jpg   img__2026_01_08_17_41_55-24_depth.png
                        # img__2026_01_08_17_41_55-25 img__2026_01_08_17_41_55-25_depth
                        #
                        #mat_color = cv2.imread('4_color.png')
                        #
                        # cv2.imshow("color_image", color_image)
                        # cv2.waitKey(1)
                        ret,result = self.get_img_result(depth_image,color_image)
                        if ret:
                            self._update_position_consistent_results(result)
                            if len(self.result_list) >= 2:#识别次数戴
                                ret, result_msg = self.result_processing(self.result_list,color_image)
                                if ret:
                                    # 保存识别结果可视化图到类属性，供GUI访问
                                    self.mat_result = color_image.copy()

                                    self.image_id += 1
                                    self.save_csv(color_image, result_msg, self.image_id, self.start_time,img_ori = save_img,img_depth = depth_image)
                                    result_msg["sendTime"] = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime())
                                    config.log.logger.info("上报消息: %s", json.dumps(result_msg, ensure_ascii=False, indent=2))
                                    self.result_queue.put(result_msg)
                                    self.start = False
                                    self.isbusy = False
                                    config.log.logger.info(f"第{self.image_id}次测试")
                                    if self.image_id >= 50:
                                        self.image_id = 0
                                else:
                                    if self.task["type"] == "bundlingPVC" and result_msg is None:
                                        config.log.logger.info(
                                            f"🔍 bundlingPVC 等待更多帧, camera:{self.id}, "
                                            f"current_results:{len(self.result_list)}"
                                        )
                                    else:
                                        self.msg["data"]["result"] = "fail"
                                        self.msg["data"]["codelist"] = [1]
                                        self.msg["sendTime"] = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime())
                                        self.save_img(color_image, self.image_id,img_ori = save_img,img_depth = depth_image)
                                        config.log.logger.info("上报消息: %s", json.dumps(self.msg, ensure_ascii=False, indent=2))
                                        self.result_queue.put(self.msg)
                                        self.start = False
                                        self.isbusy = False
        except Exception as e:
            config.log.logger.error("Error processing images: %s", e)
            return None, None, None


    def run_task(self, msg):
        if self.isbusy:
            config.log.logger.warning("Camera is busy, cannot run task")
            return False
        else:
            ret, self.msg = self.get_msg(msg)
            if ret:
                self.start_time = time.time()
                self.result_list = []
                self.frame_count = 0
                self.err_id = 0
                self.isbusy = True
                self.start = True
                self.task = msg
                return ret
            else:
                return False
    #识别功能添加
    def get_msg(self, msg):
        try:
            result_msg = {} 
            result_msg["eid"] = msg["eid"]
            result_msg["dev"] = msg["dev"]
            result_msg["type"] = msg["type"] + "Feedback"
            result_msg["taskNum"] = msg["taskNum"]
            result_msg["sendTime"] = msg["sendTime"]
            result_msg["data"] = {}
            if msg["type"] == "selfCheck":
                result_msg["data"]["result"] = "fail"
                result_msg["data"]["codelist"] = [0]
            elif msg["type"] == "box":
                result_msg["data"]["result"] = "fail"
                result_msg["data"]["code"] = 0
                result_msg["data"]["points"] = []
            elif msg["type"] == "placement":
                result_msg["data"]["result"] = "fail"
                result_msg["data"]["code"] = 0
                result_msg["data"]["num"] = 0
                result_msg["data"]["points"] = []
            elif msg["type"] == "stackingDistance":
                result_msg["data"]["result"] = "fail"
                result_msg["data"]["code"] = 0
                result_msg["data"]["distance"] = 0
                
            elif msg["type"] == "steelPallet":
                result_msg["data"]["result"] = "fail"
                result_msg["data"]["code"] = 0
                result_msg["data"]["point"] = []
                
            elif msg["type"] == "palletCenter":
                result_msg["data"]["result"] = "fail"
                result_msg["data"]["code"] = [0]
                result_msg["data"]["center"] = [0,0,0]
                result_msg["data"]["angle"] = 0
            elif msg["type"] == "placementLocation":
                result_msg["data"]["result"] = "fail"
                result_msg["data"]["code"] = [0]
                result_msg["data"]["points"] = [] #xyzw
                
            elif msg["type"] == "beltBox":
                result_msg["data"]["result"] = "fail"
                result_msg["data"]["code"] = [0]
                result_msg["data"]["box"] = "existence"
                result_msg["data"]["point"] = [] #xyzw
            elif msg["type"] == "QRCode":
                result_msg["data"]["result"] = "fail"
                result_msg["data"]["code"] = [0]
                result_msg["data"]["coordinates"] = [] #id x y z px py
            elif msg["type"] == "qrCode":
                result_msg["data"]["result"] = "fail"
                result_msg["data"]["code"] = 0
                result_msg["data"]["point"] = [] #id x y z px py
            elif msg["type"] == "woodenPallet":
                result_msg["data"]["result"] = "fail"
                result_msg["data"]["code"] = 0
                result_msg["data"]["midPoint"] = [] #id x y z px py
                result_msg["data"]["grabPoint"] = []
                #result_msg["data"]["width"] = 100
            elif msg["type"] == "grabPVC":
                result_msg["data"]["result"] = "pass"
                result_msg["data"]["code"] = 0
                result_msg["data"]["x"] = 0
                result_msg["data"]["y"] = 0
                result_msg["data"]["z"] = 0
                result_msg["data"]["w"] = 0.0
            elif msg["type"] == "locateCore":
                result_msg["data"]["result"] = "pass"
                result_msg["data"]["code"] = 0
                result_msg["data"]["x"] = 0
                result_msg["data"]["y"] = 0
                result_msg["data"]["z"] = 0
                result_msg["data"]["w"] = 0.0
            elif msg["type"] == "rollDiameter":
                result_msg["data"]["result"] = "pass"
                result_msg["data"]["code"] = 0
                result_msg["data"]["x"] = 0
                result_msg["data"]["y"] = 0
                result_msg["data"]["z"] = 0
                result_msg["data"]["diameter"] = 0.0
            elif msg["type"] == "pvcPallet":
                result_msg["data"]["result"] = "pass"
                result_msg["data"]["code"] = 0
                result_msg["data"]["pillar1"] = {"x": 0, "y": 0, "z": 0}
                result_msg["data"]["pillar2"] = {"x": 0, "y": 0, "z": 0}
                result_msg["data"]["angle"] = 0.0
            elif msg["type"] == "finishedPallet":
                result_msg["data"]["result"] = "fail"
                result_msg["data"]["code"] = 0
                result_msg["data"]["point"] = []  # [x,y,z,w]
            elif msg["type"] == "bufferPallet":
                result_msg["data"]["result"] = "fail"
                result_msg["data"]["code"] = 0
                result_msg["data"]["point"] = []  # [x,y,z,w]
            elif msg["type"] == "finishedPlacement":
                result_msg["data"]["result"] = "fail"
                result_msg["data"]["code"] = 0
                result_msg["data"]["point"] = []  # [x,y,z,w]
                result_msg["data"]["status"] = 1  # 0=空托盘, 1=半满, 2=满托盘
            elif msg["type"] == "bufferPlacement":
                result_msg["data"]["result"] = "fail"
                result_msg["data"]["code"] = 0
                result_msg["data"]["point"] = []  # [x,y,z,w]
                result_msg["data"]["status"] = 1  # 0=空, 1=半满, 2=满
            elif msg["type"] == "bufferGrab":
                result_msg["data"]["result"] = "fail"
                result_msg["data"]["code"] = 0
                result_msg["data"]["point"] = []  # [x,y,z,w,d]
                result_msg["data"]["diameter"] = 0
            elif msg["type"] == "conveyorGrab":
                result_msg["data"]["result"] = "fail"
                result_msg["data"]["code"] = 0
                result_msg["data"]["point"] = []  # [x,y,z,w]
                result_msg["data"]["diameter"] = 0
                result_msg["data"]["StrapPointL"] = []
                result_msg["data"]["StrapPointR"] = []
            elif msg["type"] == "partitionGap":
                result_msg["data"]["result"] = "fail"
                result_msg["data"]["code"] = 0
                result_msg["data"]["gap_distance"] = 0
                result_msg["data"]["gap_center"] = []
                result_msg["data"]["upper_center"] = []
                result_msg["data"]["lower_center"] = []
            elif msg["type"] == "bundlingPVC":
                result_msg["data"]["result"] = "fail"
                result_msg["data"]["code"] = 0
                result_msg["data"]["endPoint"] = {"x": 0, "y": 0, "z": 0, "u": 0, "v": 0}
                result_msg["data"]["contactPoint"] = {"x": 0, "y": 0, "z": 0, "u": 0, "v": 0}

            else:
                return False,None
            return True,result_msg
        except Exception as e:
            config.log.logger.error("Error getting message: %s", e)
            return False,None

    def process_data(self, data):
    
        # 按ID分组
        grouped = {}
        for frame in data:
            if len(frame) > 0:
                for obj in frame:
                    obj_id = obj['id']
                    if obj_id not in grouped:
                        grouped[obj_id] = []
                    grouped[obj_id].append(obj)
        averages = []
        for obj_id, entries in grouped.items():
            avg_entry = {'id': obj_id}
            for key in entries[0].keys():
                if key == 'id':
                    continue
                if key == 'loc':
                    continue
                if isinstance(entries[0][key], (int, float)):
                    # 数值类型字段求平均
                    values = [e[key] for e in entries]
                    if (max(values)-min(values)) > 30:
                        config.log.logger.warning("误差过大: %s, %s", max(values), min(values))
                        return False, None
                    avg_entry[key] = int(sum(values)/len(values))
                elif isinstance(entries[0][key], list):
                    # 列表类型字段逐元素求平均
                    list_avg = []
                    for i in range(len(entries[0][key])):
                        values = [e[key][i] for e in entries]
                        list_avg.append(int(sum(values)/len(values)))
                    avg_entry[key] = list_avg
                else:
                    # 其他类型字段直接保留
                    avg_entry[key] = entries[0][key]
            averages.append(avg_entry)
        return True, averages
    def calculate_integer_means(self,data):
        # 转置矩阵并计算统计值
        transposed = zip(*data)
        return [round(sum(group)/len(group)) for group in transposed]
    #识别功能添加
    def result_processing(self, result_list, img):
        try:
            if self.task["type"] == "selfCheck":
                self.msg["data"]["result"] = "pass"
                return True, self.msg
            if self.task["type"] == "box":
                max_result = max(result_list, key=lambda x: x[0])
                self.msg["data"]["points"] = max_result
                self.msg["data"]["result"] = "pass"
                self.msg["data"]["num"] = len(max_result)
                self.msg["data"]["code"] = 0
                z_values = [pt[2] for pt in max_result] 
                min_z = min(z_values)
                max_z = max(z_values)
                if max_z >= 1600:
                    self.msg["data"]["result"] = "fail"
                    self.msg["data"]["code"] = 3003
                    config.log.logger.warning(f"box: {self.msg['data']['points']}")
                config.log.logger.info(f"box: {self.msg['data']['points']}")
                
            elif self.task["type"] == "placement":
                if self.task["task"]["emptyPallet"] == 1:
                    max_result = max(result_list, key=lambda x: x[0])
                    self.msg["data"]["points"] = max_result
                    self.msg["data"]["result"] = "pass"
                    self.msg["data"]["num"] = len(max_result)
                    self.msg["data"]["code"] = 0
                else:
                    self.msg["data"]["result"] = "pass"
                    self.msg["data"]["code"] = 0
                    self.msg["data"]["points"] = [] #xyzw
                    #self.msg["data"]["minH"] = self.pallet_center['h'] - self.task["task"]["height"]

                    font = cv2.FONT_HERSHEY_SIMPLEX
                    font_scale = 0.5
                    color = (125, 125, 0)
                    thickness = 2
                    # 定义文本行距
                    line_spacing = 20

                    first_grid = result_list[0]
                    for grid in range(1, len(result_list)):
                        for i, element in enumerate(result_list[grid]):
                            first_grid[i]["ptcnt"] += element["ptcnt"]
                    pts = []
                    for grid in first_grid:
                        grid["ptcnt"] /= len(result_list)
                        if grid['ptcnt'] <= (150 * len(result_list)):
                            self.draw_rotated_rectangle(img, grid, self.pallet_center["angle"], (0, 0, 255), 2)
                        else:
                            self.draw_rotated_rectangle(img, grid, self.pallet_center["angle"], (125, 125, 0), 2)
                            # cv2.rectangle(img,(grid['tl_pt'][0], grid['tl_pt'][1]),
                            #     (grid['br_pt'][0], grid['br_pt'][1]), (125, 125, 0), 2)
                            cv2.putText(img, f"x:{grid['x']}", (int(grid['tl_pt'][0])+20, int(grid['tl_pt'][1])+20), font, font_scale, color, thickness)
                            cv2.putText(img, f"y:{grid['y']}", (int(grid['tl_pt'][0])+20, int(grid['tl_pt'][1])+40), font, font_scale, color, thickness)
                            cv2.putText(img, f"z:{grid['z']}", (int(grid['tl_pt'][0])+20, int(grid['tl_pt'][1])+60), font, font_scale, color, thickness)
                            pt = [grid["x"], grid["y"], grid["z"], 90+self.pallet_center["angle"], self.task["task"]["length"],self.task["task"]["width"]]
                            pts.append(pt)
                    z_values = [pt[2] for pt in pts] 
                    z_max = max(z_values)
                    z_min = min(z_values)
                    # if abs(z_min - z_max) >=  self.task["task"]["height"] * 2:
                    #     self.msg["data"]["result"] = "fail"
                    #     self.msg["data"]["code"] = [1]#高度异常
                    
                    z_max = int(z_max - self.task["task"]["height"] * 0.9)
                    points = []
                    for pt in pts:
                        if pt[2] >= z_max:
                            points.append(pt)
                    for grid in first_grid:
                        if grid['z'] >= z_max:
                            #cv2.rectangle(img,(grid['tl_pt'][0], grid['tl_pt'][1]),
                                    #(grid['br_pt'][0], grid['br_pt'][1]), (255, 255, 0), 2)
                            cv2.putText(img, f"x:{grid['x']}", (int(grid['tl_pt'][0])+20, int(grid['tl_pt'][1])+20), font, font_scale, color, thickness)
                            cv2.putText(img, f"y:{grid['y']}", (int(grid['tl_pt'][0])+20, int(grid['tl_pt'][1])+40), font, font_scale, color, thickness)
                            cv2.putText(img, f"z:{grid['z']}", (int(grid['tl_pt'][0])+20, int(grid['tl_pt'][1])+60), font, font_scale, color, thickness)

                    self.msg["data"]["points"] = points
                    self.msg["data"]["num"] = len(points)
                    #self.msg["data"]["minH"] = z_min
                    if config.params.get('DEBUG_SHOW_IMG', False):
                        cv2.imshow('placementLocation-' + self.id, img)
                        cv2.waitKey(1)
            elif self.task["type"] == "stackingDistance":
                #max_result = max(result_list, key=lambda x: x[0])
                font = cv2.FONT_HERSHEY_SIMPLEX
                font_scale = 0.5
                color = (125, 125, 0)
                thickness = 2
                self.msg["data"]["distance"] = result_list[0]
                if self.msg["data"]["distance"] != 0:
                    self.msg["data"]["result"] = "pass"
                    self.msg["data"]["code"] = 0
                    cv2.putText(img, f"distance:{result_list[0]}", (50, 50), font, font_scale, color, thickness)
                else:
                    self.msg["data"]["result"] = "fail"
                    self.msg["data"]["code"] = 1001
                if config.params.get('DEBUG_SHOW_IMG', False):
                    cv2.imshow('stackingDistance-' + self.id, img)
                    cv2.waitKey(1)
            elif self.task["type"] == "palletCenter":
                self.msg["data"]["result"] = "pass"
                self.msg["data"]["code"] = [0]
                pallet_l = 2000
                pallet_w = 1400
                lt = [self.pallet_center["x"] - pallet_l/2, self.pallet_center["y"] - pallet_w / 2, self.pallet_center["z"]]
                rt = [self.pallet_center["x"] + pallet_l/2, self.pallet_center["y"] - pallet_w / 2, self.pallet_center["z"]]
                lb = [self.pallet_center["x"] - pallet_l/2, self.pallet_center["y"] + pallet_w / 2, self.pallet_center["z"]]
                rb = [self.pallet_center["x"] + pallet_l/2, self.pallet_center["y"] + pallet_w / 2, self.pallet_center["z"]]
                center = [self.pallet_center["x"], self.pallet_center["y"], self.pallet_center["z"]]
                self.msg["data"]["center"] = [lt,rt,lb,rb,center]
                self.msg["data"]["angle"] = 0
            elif self.task["type"] == "steelPallet":
                self.msg["data"]["result"] = "pass"
                self.msg["data"]["point"] = result_list[0]
                midX,midY,code_z,angle = result_list[0]
                font = cv2.FONT_HERSHEY_SIMPLEX
                font_scale = 0.5
                color = (125, 125, 0)
                thickness = 2
                # 定义文本行距
                line_spacing = 20
                px,py = self.xyz2depth(midX,midY,code_z)
                cv2.circle(img, (px, py), 3, (125, 255, 0), -1)
                cv2.putText(img, f"x:{midX}", (px+20, py+20), font, font_scale, color, thickness)
                cv2.putText(img, f"y:{midY}", (px+20, py+40), font, font_scale, color, thickness)
                cv2.putText(img, f"z:{code_z}", (px+20, py+60), font, font_scale, color, thickness)
                cv2.putText(img, f"angle:{angle}", (px+20, py+80), font, font_scale, color, thickness)
                if config.params.get('DEBUG_SHOW_IMG', False):
                    cv2.imshow('steelPallet-' + self.id, img)
                    cv2.waitKey(1)
                
            elif self.task["type"] == "woodenPallet":
                self.msg["data"]["result"] = "pass"
                self.msg["data"]["code"] = 0
                
                self.msg["data"]["midPoint"] = result_list[0][0]
                self.msg["data"]["grabPoint"] = result_list[0][1]
                #self.msg["data"]["width"] = result_list[0][2]
                midX,midY,midZ,angle = result_list[0][1]
                
                font = cv2.FONT_HERSHEY_SIMPLEX
                font_scale = 0.5
                color = (125, 125, 0)
                thickness = 2
                line_spacing = 20
                px,py = self.xyz2depth(midX,midY,midZ)
                cv2.circle(img, (px, py), 3, (125, 255, 0), -1)
                cv2.putText(img, f"x:{midX}", (px+20, py+20), font, font_scale, color, thickness)
                cv2.putText(img, f"y:{midY}", (px+20, py+40), font, font_scale, color, thickness)
                cv2.putText(img, f"z:{midZ}", (px+20, py+60), font, font_scale, color, thickness)
                cv2.putText(img, f"angle:{angle}", (px+20, py+80), font, font_scale, color, thickness)
                
                if config.params.get('DEBUG_SHOW_IMG', False):
                    cv2.imshow('woodenPallet-' + self.id, img)
                    cv2.waitKey(1)
                
            elif self.task["type"] == "placementLocation":
                self.msg["data"]["result"] = "pass"
                self.msg["data"]["code"] = [0]
                self.msg["data"]["points"] = [] #xyzw
                #self.msg["data"]["minH"] = self.pallet_center['h'] - self.task["task"]["height"]

                font = cv2.FONT_HERSHEY_SIMPLEX
                font_scale = 0.5
                color = (125, 125, 0)
                thickness = 2
                # 定义文本行距
                line_spacing = 20

                first_grid = result_list[0]
                for grid in range(1, len(result_list)):
                    for i, element in enumerate(result_list[grid]):
                        first_grid[i]["ptcnt"] += element["ptcnt"]
                pts = []
                for grid in first_grid:
                    grid["ptcnt"] /= len(result_list)
                    if grid['ptcnt'] <= (150 * len(result_list)):
                        cv2.rectangle(img,(grid['tl_pt'][0], grid['tl_pt'][1]),(grid['br_pt'][0], grid['br_pt'][1]), (0, 0, 255), 2)
                    else:
                        cv2.rectangle(img,(grid['tl_pt'][0], grid['tl_pt'][1]),
                            (grid['br_pt'][0], grid['br_pt'][1]), (125, 125, 0), 2)
                        cv2.putText(img, f"x:{grid['x']}", (int(grid['tl_pt'][0])+20, int(grid['tl_pt'][1])+20), font, font_scale, color, thickness)
                        cv2.putText(img, f"y:{grid['y']}", (int(grid['tl_pt'][0])+20, int(grid['tl_pt'][1])+40), font, font_scale, color, thickness)
                        cv2.putText(img, f"z:{grid['z']}", (int(grid['tl_pt'][0])+20, int(grid['tl_pt'][1])+60), font, font_scale, color, thickness)
                        pt = [grid["x"], grid["y"], grid["z"], 0]
                        pts.append(pt)
                z_values = [pt[2] for pt in pts] 
                z_max = max(z_values)
                z_min = min(z_values)
                if abs(z_min - z_max) >=  self.task["task"]["height"] * 2:
                    self.msg["data"]["result"] = "fail"
                    self.msg["data"]["code"] = [1]#高度异常

                z_max = int(z_max - self.task["task"]["height"] * 0.9)
                points = []
                for pt in pts:
                    if pt[2] >= z_max:
                        points.append(pt)
                for grid in first_grid:
                    if grid['z'] >= z_max:
                        cv2.rectangle(img,(grid['tl_pt'][0], grid['tl_pt'][1]),
                                (grid['br_pt'][0], grid['br_pt'][1]), (255, 255, 0), 2)
                        cv2.putText(img, f"x:{grid['x']}", (int(grid['tl_pt'][0])+20, int(grid['tl_pt'][1])+20), font, font_scale, color, thickness)
                        cv2.putText(img, f"y:{grid['y']}", (int(grid['tl_pt'][0])+20, int(grid['tl_pt'][1])+40), font, font_scale, color, thickness)
                        cv2.putText(img, f"z:{grid['z']}", (int(grid['tl_pt'][0])+20, int(grid['tl_pt'][1])+60), font, font_scale, color, thickness)

                self.msg["data"]["points"] = points
                self.msg["data"]["minH"] = z_min
                if config.params.get('DEBUG_SHOW_IMG', False):
                    cv2.imshow('placementLocation-' + self.id, img)
                    cv2.waitKey(1)
                    cv2.waitKey(1)
            elif self.task["type"] == "beltBox":
                self.msg["data"]["result"] = "pass"
                self.msg["data"]["code"] = [0]
                self.msg["data"]["box"] = "existence"
                self.msg["data"]["point"] = [] #xyzw
            elif self.task["type"] == "qrCode":
                self.msg["data"]["result"] = "pass"
                
                
                max_result_t = max(result_list, key=lambda x: len(x))
                max_result = [[int(x) for x in sublist] for sublist in max_result_t]
                if len(max_result) == 0:
                    self.msg["data"]["result"] = "fail"
                    self.msg["data"]["code"] = 1001
                    self.msg["data"]["point"] = []
                else:
                    self.msg["data"]["point"] = max_result[0]
                    for result in max_result:
                        get_id,x,y,z,px,py = result
                #self.msg["data"]["point"] = max_result[0]
                # for result in max_result:
                #     get_id,x,y,z,px,py = result
                        cv2.circle(img, (px, py), 3, (125, 255, 0), -1)
                        cv2.putText(img, f"id:{get_id} x:{x} y:{y} z:{z}", (px - 90, py + 15), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (125, 255, 0), 2)
                if config.params.get('DEBUG_SHOW_IMG', False):
                    cv2.imshow('QRCode-' + self.id, img)
                    cv2.waitKey(1)
            elif self.task["type"] == "QRCode":
                self.msg["data"]["result"] = "pass"
                self.msg["data"]["code"] = [0]
                
                max_result_t = max(result_list, key=lambda x: len(x))
                max_result = [[int(x) for x in sublist] for sublist in max_result_t]
                self.msg["data"]["coordinates"] = max_result
                for result in max_result:
                    get_id,x,y,z,px,py = result
                    cv2.circle(img, (px, py), 3, (125, 255, 0), -1)
                    cv2.putText(img, f"id:{get_id} x:{x} y:{y} z:{z}", (px - 90, py + 15), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (125, 255, 0), 2)
                if config.params.get('DEBUG_SHOW_IMG', False):
                    cv2.imshow('QRCode-' + self.id, img)
                    cv2.waitKey(1)
            elif self.task["type"] == "grabPVC":
                # grabPVC 返回 {x, y, z, w}
                self.msg["data"]["result"] = "pass"
                self.msg["data"]["code"] = 0
                if len(result_list) > 0 and result_list[0] is not None:
                    avg_result = result_list[0]  # 使用第一个结果
                    self.msg["data"]["x"] = avg_result.get("x", 0)
                    self.msg["data"]["y"] = avg_result.get("y", 0)
                    self.msg["data"]["z"] = avg_result.get("z", 0)
                    self.msg["data"]["w"] = avg_result.get("w", 0.0)

                    # 可视化
                    font = cv2.FONT_HERSHEY_SIMPLEX
                    font_scale = 0.5
                    color = (125, 125, 0)
                    thickness = 2
                    x, y, z, w = avg_result.get("x", 0), avg_result.get("y", 0), avg_result.get("z", 0), avg_result.get("w", 0)
                    px, py = self.xyz2depth(x, y, z)
                    cv2.circle(img, (px, py), 5, (0, 255, 0), -1)
                    cv2.putText(img, f"x:{x}", (px + 10, py - 30), font, font_scale, color, thickness)
                    cv2.putText(img, f"y:{y}", (px + 10, py - 15), font, font_scale, color, thickness)
                    cv2.putText(img, f"z:{z}", (px + 10, py), font, font_scale, color, thickness)
                    cv2.putText(img, f"w:{w}", (px + 10, py + 15), font, font_scale, color, thickness)
                    config.log.logger.info(f"grabPVC 结果: {avg_result}")
                else:
                    self.msg["data"]["result"] = "fail"
                    self.msg["data"]["code"] = 1001
                    config.log.logger.warn("grabPVC 未检测到结果")
                if config.params.get('DEBUG_SHOW_IMG', False):
                    cv2.imshow('grabPVC-' + self.id, img)
                    cv2.waitKey(1)
            elif self.task["type"] == "locateCore":
                # locateCore 返回 {x, y, z, w}
                self.msg["data"]["result"] = "pass"
                self.msg["data"]["code"] = 0
                if len(result_list) > 0 and result_list[0] is not None:
                    avg_result = result_list[0]  # 使用第一个结果
                    self.msg["data"]["x"] = avg_result.get("x", 0)
                    self.msg["data"]["y"] = avg_result.get("y", 0)
                    self.msg["data"]["z"] = avg_result.get("z", 0)
                    self.msg["data"]["w"] = avg_result.get("w", 0.0)

                    # 可视化
                    font = cv2.FONT_HERSHEY_SIMPLEX
                    font_scale = 0.5
                    color = (125, 125, 0)
                    thickness = 2
                    x, y, z, w = avg_result.get("x", 0), avg_result.get("y", 0), avg_result.get("z", 0), avg_result.get("w", 0)
                    px, py = self.xyz2depth(x, y, z)
                    cv2.circle(img, (px, py), 5, (255, 0, 255), -1)  # 紫色标记
                    cv2.putText(img, f"x:{x}", (px + 10, py - 30), font, font_scale, color, thickness)
                    cv2.putText(img, f"y:{y}", (px + 10, py - 15), font, font_scale, color, thickness)
                    cv2.putText(img, f"z:{z}", (px + 10, py), font, font_scale, color, thickness)
                    cv2.putText(img, f"w:{w}", (px + 10, py + 15), font, font_scale, color, thickness)
                    config.log.logger.info(f"locateCore 结果: {avg_result}")
                else:
                    self.msg["data"]["result"] = "fail"
                    self.msg["data"]["code"] = 1001
                    config.log.logger.warn("locateCore 未检测到结果")
                if config.params.get('DEBUG_SHOW_IMG', False):
                    cv2.imshow('locateCore-' + self.id, img)
                    cv2.waitKey(1)
            elif self.task["type"] == "rollDiameter":
                # rollDiameter 返回 {x, y, z, diameter}
                self.msg["data"]["result"] = "pass"
                self.msg["data"]["code"] = 0
                if len(result_list) > 0 and result_list[0] is not None:
                    avg_result = result_list[0]  # 使用第一个结果
                    self.msg["data"]["x"] = avg_result.get("x", 0)
                    self.msg["data"]["y"] = avg_result.get("y", 0)
                    self.msg["data"]["z"] = avg_result.get("z", 0)
                    self.msg["data"]["diameter"] = avg_result.get("diameter", 0.0)

                    # 如果已有 mat_result（包含ROI可视化），则使用它；否则在当前图像上绘制
                    display_img = img

                    # 可视化（在已有ROI可视化的图像上添加结果标注）
                    font = cv2.FONT_HERSHEY_SIMPLEX
                    font_scale = 0.5
                    color = (125, 125, 0)
                    thickness = 2
                    x, y, z, diameter = avg_result.get("x", 0), avg_result.get("y", 0), avg_result.get("z", 0), avg_result.get("diameter", 0)
                    px, py = self.xyz2depth(x, y, z)
                    py = 360
                    cv2.circle(display_img, (px, py), 5, (0, 255, 255), -1)  # 黄色标记
                    cv2.putText(display_img, f"x:{x}", (px + 10, py - 30), font, font_scale, color, thickness)
                    cv2.putText(display_img, f"y:{y}", (px + 10, py - 15), font, font_scale, color, thickness)
                    cv2.putText(display_img, f"z:{z}", (px + 10, py), font, font_scale, color, thickness)
                    cv2.putText(display_img, f"diameter:{diameter}mm", (px + 10, py + 15), font, font_scale, color, thickness)

                    # 更新 mat_result 为最终可视化图像
                    self.mat_result = display_img.copy()

                    config.log.logger.info(f"rollDiameter 结果: {avg_result}")
                else:
                    self.msg["data"]["result"] = "fail"
                    self.msg["data"]["code"] = 1001
                    config.log.logger.warn("rollDiameter 未检测到结果")
                if config.params.get('DEBUG_SHOW_IMG', False):
                    display_img = self.mat_result if hasattr(self, 'mat_result') and self.mat_result is not None else img
                    cv2.imshow('rollDiameter-' + self.id, display_img)
                    cv2.waitKey(1)
            elif self.task["type"] == "pvcPallet":
                # pvcPallet 返回 {pillar1: {x,y,z}, pillar2: {x,y,z}, angle}
                self.msg["data"]["result"] = "pass"
                self.msg["data"]["code"] = 0
                if len(result_list) > 0 and result_list[0] is not None:
                    avg_result = result_list[0]  # 使用第一个结果
                    self.msg["data"]["pillar1"] = avg_result.get("pillar1", {"x": 0, "y": 0, "z": 0})
                    self.msg["data"]["pillar2"] = avg_result.get("pillar2", {"x": 0, "y": 0, "z": 0})
                    self.msg["data"]["angle"] = avg_result.get("angle", 0.0)

                    config.log.logger.info(f"pvcPallet 结果: {avg_result}")
                else:
                    self.msg["data"]["result"] = "fail"
                    self.msg["data"]["code"] = 1001
                    config.log.logger.warn("pvcPallet 未检测到结果")
                if config.params.get('DEBUG_SHOW_IMG', False):
                    display_img = self.mat_result if hasattr(self, 'mat_result') and self.mat_result is not None else img
                    cv2.imshow('pvcPallet-' + self.id, display_img)
                    cv2.waitKey(1)
            elif self.task["type"] == "finishedPallet":
                self.msg["data"]["result"] = "pass"
                self.msg["data"]["code"] = 0
                if len(result_list) > 0 and result_list[0] is not None:
                    avg_result = result_list[0]
                    [px, py] = avg_result["draw_pt"]
                    cv2.circle(img, (px, py), 8, (0, 255, 0), -1)
                    font = cv2.FONT_HERSHEY_SIMPLEX
                    font_scale = 0.6
                    color = (0, 255, 0)
                    thickness = 2
                    cv2.putText(img, f"x:{avg_result['x']}", (px + 15, py - 30), font, font_scale, color, thickness)
                    cv2.putText(img, f"y:{avg_result['y']}", (px + 15, py - 15), font, font_scale, color, thickness)
                    cv2.putText(img, f"z:{avg_result['z']}", (px + 15, py), font, font_scale, color, thickness)
                    cv2.putText(img, f"w:{avg_result['w']}", (px + 15, py + 15), font, font_scale, color, thickness)

                    self.msg["data"]["point"] = [avg_result.get("x", 0), avg_result.get("y", 0), avg_result.get("z", 0), avg_result.get("w", 0)]
                    config.log.logger.info(f"finishedPallet 结果: {avg_result}")
                else:
                    self.msg["data"]["result"] = "fail"
                    self.msg["data"]["code"] = 1001
                    config.log.logger.warn("finishedPallet 未检测到结果")

            elif self.task["type"] == "bufferPallet":
                self.msg["data"]["result"] = "pass"
                self.msg["data"]["code"] = 0
                if len(result_list) > 0 and result_list[0] is not None:
                    avg_result = result_list[0]
                    [px, py] = avg_result["draw_pt"]
                    cv2.circle(img, (px, py), 8, (255, 0, 255), -1)
                    font = cv2.FONT_HERSHEY_SIMPLEX
                    font_scale = 0.6
                    color = (255, 0, 255)
                    thickness = 2
                    cv2.putText(img, f"x:{avg_result['x']}", (px + 15, py - 30), font, font_scale, color, thickness)
                    cv2.putText(img, f"y:{avg_result['y']}", (px + 15, py - 15), font, font_scale, color, thickness)
                    cv2.putText(img, f"z:{avg_result['z']}", (px + 15, py), font, font_scale, color, thickness)
                    cv2.putText(img, f"w:{avg_result['w']}", (px + 15, py + 15), font, font_scale, color, thickness)

                    self.msg["data"]["point"] = [avg_result.get("x", 0), avg_result.get("y", 0), avg_result.get("z", 0), avg_result.get("w", 0)]
                    config.log.logger.info(f"bufferPallet 结果: {avg_result}")
                else:
                    self.msg["data"]["result"] = "fail"
                    self.msg["data"]["code"] = 1001
                    config.log.logger.warn("bufferPallet 未检测到结果")

            elif self.task["type"] == "finishedPlacement":
                self.msg["data"]["result"] = "pass"
                self.msg["data"]["code"] = 0
                if len(result_list) > 0 and result_list[0] is not None:
                    avg_result = result_list[0]
                    status = int(avg_result.get("status", 1))
                    self.msg["data"]["status"] = status
                    [px, py] = avg_result["draw_pt"]
                    cv2.circle(img, (px, py), 8, (0, 255, 255), -1)
                    font = cv2.FONT_HERSHEY_SIMPLEX
                    font_scale = 0.6
                    color = (0, 255, 255)
                    thickness = 2
                    cv2.putText(img, f"x:{avg_result['x']}", (px + 15, py - 30), font, font_scale, color, thickness)
                    cv2.putText(img, f"y:{avg_result['y']}", (px + 15, py - 15), font, font_scale, color, thickness)
                    cv2.putText(img, f"z:{avg_result['z']}", (px + 15, py), font, font_scale, color, thickness)
                    cv2.putText(img, f"w:{avg_result['w']}", (px + 15, py + 15), font, font_scale, color, thickness)
                    tl_pt, br_pt = self.get_box_draw_rect(avg_result['x'], avg_result['y'], avg_result['z'], 2000, self.task["task"]["diameter"]+20)
                    cv2.rectangle(img, tl_pt, br_pt, (0, 255, 255), 1)
                    tl_pt, br_pt = self.get_box_draw_rect(0, 0, avg_result['z'], 2100, 1300)
                    cv2.rectangle(img, tl_pt, br_pt, (0, 125, 255), 1)
                    self.msg["data"]["point"] = [avg_result.get("x", 0), avg_result.get("y", 0), avg_result.get("z", 0), avg_result.get("w", 0)]
                    if status == 2:
                        self.msg["data"]["result"] = "fail"
                        self.msg["data"]["code"] = 3002
                    else:
                        self.msg["data"]["result"] = "pass"
                        self.msg["data"]["code"] = 0
                    config.log.logger.info(f"finishedPlacement 结果: {avg_result}")
                else:
                    self.msg["data"]["result"] = "fail"
                    self.msg["data"]["code"] = 1001
                    config.log.logger.warn("finishedPlacement 未检测到结果")

            elif self.task["type"] == "bufferPlacement":
                self.msg["data"]["result"] = "pass"
                self.msg["data"]["code"] = 0
                if len(result_list) > 0 and result_list[0] is not None:
                    avg_result = result_list[0]
                    status = int(avg_result.get("status", 1))
                    self.msg["data"]["status"] = status
                    tl_pt, br_pt = self.get_box_draw_rect(avg_result['x'], avg_result['y'], avg_result['z'], 500, 280)
                    cv2.rectangle(img, tl_pt, br_pt, (0, 0, 255), 1)
                    [px, py] = avg_result["draw_pt"]
                    cv2.circle(img, (px, py), 8, (255, 255, 0), -1)
                    if status == 2:
                        self.err_id = 4002
                        self.msg["data"]["result"] = "fail"
                        self.msg["data"]["code"] = 4002
                    else:
                        self.msg["data"]["result"] = "pass"
                        self.msg["data"]["code"] = 0
                    
                    font = cv2.FONT_HERSHEY_SIMPLEX
                    font_scale = 0.6
                    color = (255, 255, 0)
                    thickness = 2
                    cv2.putText(img, f"x:{avg_result['x']}", (px + 15, py - 30), font, font_scale, color, thickness)
                    cv2.putText(img, f"y:{avg_result['y']}", (px + 15, py - 15), font, font_scale, color, thickness)
                    cv2.putText(img, f"z:{avg_result['z']}", (px + 15, py), font, font_scale, color, thickness)
                    cv2.putText(img, f"w:{avg_result['w']}", (px + 15, py + 15), font, font_scale, color, thickness)

                    self.msg["data"]["point"] = [avg_result.get("x", 0), avg_result.get("y", 0), avg_result.get("z", 0), avg_result.get("w", 0)]
                    config.log.logger.info(f"bufferPlacement 结果: {avg_result}")
                else:
                    self.msg["data"]["result"] = "fail"
                    self.msg["data"]["code"] = 1001
                    config.log.logger.warn("bufferPlacement 未检测到结果")

            elif self.task["type"] == "bufferGrab":
                self.msg["data"]["result"] = "pass"
                self.msg["data"]["code"] = 0
                if len(result_list) > 0 and result_list[0] is not None:
                    avg_result = result_list[0]
                    [px, py] = avg_result["draw_pt"]
                    cv2.circle(img, (px, py), 8, (0, 255, 0), -1)
                    font = cv2.FONT_HERSHEY_SIMPLEX
                    font_scale = 0.6
                    color = (0, 255, 0)
                    thickness = 2
                    cv2.putText(img, f"x:{avg_result['x']}", (px + 15, py - 30), font, font_scale, color, thickness)
                    cv2.putText(img, f"y:{avg_result['y']}", (px + 15, py - 15), font, font_scale, color, thickness)
                    cv2.putText(img, f"z:{avg_result['z']}", (px + 15, py), font, font_scale, color, thickness)
                    cv2.putText(img, f"w:{avg_result['w']}", (px + 15, py + 15), font, font_scale, color, thickness)
                    cv2.putText(img, f"dif:{avg_result['dif']}", (px + 15, py + 30), font, font_scale, color, thickness)
                    cv2.putText(img, f"diameter:{avg_result['d']}", (px + 15, py + 45), font, font_scale, color, thickness)
                    self.msg["data"]["point"] = [avg_result.get("x", 0), avg_result.get("y", 0), avg_result.get("z", 0), avg_result.get("w", 0), avg_result.get("dif", 0)]
                    self.msg["data"]["diameter"] = avg_result.get("d", 0)
                    config.log.logger.info(f"bufferGrab 结果: {avg_result}")
                else:
                    self.msg["data"]["result"] = "fail"
                    self.msg["data"]["code"] = 1001
                    config.log.logger.warn("bufferGrab 未检测到结果")

            elif self.task["type"] == "conveyorGrab":
                self.msg["data"]["result"] = "pass"
                self.msg["data"]["code"] = 0
                if len(result_list) > 0 and result_list[0] is not None:
                    avg_result = result_list[0]
                    [px, py] = avg_result["draw_pt"]
                    # 绘制中心点（抓取点）
                    cv2.circle(img, (px, py), 8, (255, 0, 0), -1)
                    font = cv2.FONT_HERSHEY_SIMPLEX
                    font_scale = 0.6
                    color = (255, 0, 0)
                    thickness = 2
                    cv2.putText(img, f"x:{avg_result['x']}", (px + 15, py - 45), font, font_scale, color, thickness)
                    cv2.putText(img, f"y:{avg_result['y']}", (px + 15, py - 30), font, font_scale, color, thickness)
                    cv2.putText(img, f"z:{avg_result['z']}", (px + 15, py - 15), font, font_scale, color, thickness)
                    cv2.putText(img, f"d:{avg_result['d']}", (px + 15, py), font, font_scale, color, thickness)
                    cv2.putText(img, f"w:{avg_result['w']}", (px + 15, py + 15), font, font_scale, color, thickness)

                    # 绘制布捆左右端点（兼容复用 strapL/strapR 字段）
                    strapL = avg_result.get("strapL", [0, 0, 0])
                    strapR = avg_result.get("strapR", [0, 0, 0])
                    diameter= avg_result.get("d", 0)
                    # 绘制左侧端点
                    if strapL != [0, 0, 0]:
                        strapL[2] = 1560 - diameter//2
                        px_l, py_l = project_xyz_to_pixel(strapL, self.depth_calib_intr)
                        cv2.circle(img, (px_l, py_l), 5, (0, 255, 255), -1)
                        cv2.putText(img, "L", (px_l - 15, py_l - 10), font, 0.5, (0, 255, 255), 2)
                        # 标注左侧端点 xyz 坐标
                        cv2.putText(img, f"x:{strapL[0]}", (px_l + 10, py_l - 15), font, 0.4, (0, 255, 255), 1)
                        cv2.putText(img, f"y:{strapL[1]}", (px_l + 10, py_l), font, 0.4, (0, 255, 255), 1)
                        cv2.putText(img, f"z:{strapL[2]}", (px_l + 10, py_l + 15), font, 0.4, (0, 255, 255), 1)

                    # 绘制右侧端点
                    if strapR != [0, 0, 0]:
                        strapR[2] = 1560 - diameter//2
                        px_r, py_r = project_xyz_to_pixel(strapR, self.depth_calib_intr)
                        cv2.circle(img, (px_r, py_r), 5, (255, 255, 0), -1)
                        cv2.putText(img, "R", (px_r - 15, py_r - 10), font, 0.5, (255, 255, 0), 2)
                        # 标注右侧端点 xyz 坐标
                        cv2.putText(img, f"x:{strapR[0]}", (px_r + 10, py_r - 15), font, 0.4, (255, 255, 0), 1)
                        cv2.putText(img, f"y:{strapR[1]}", (px_r + 10, py_r), font, 0.4, (255, 255, 0), 1)
                        cv2.putText(img, f"z:{strapR[2]}", (px_r + 10, py_r + 15), font, 0.4, (255, 255, 0), 1)

                    self.msg["data"]["point"] = [avg_result.get("x", 0), avg_result.get("y", 0), avg_result.get("z", 0), avg_result.get("w", 0)]
                    self.msg["data"]["diameter"] = avg_result.get("d", 0)
                    self.msg["data"]["StrapPointL"] = avg_result.get("strapL", [0, 0, 0])
                    self.msg["data"]["StrapPointR"] = avg_result.get("strapR", [0, 0, 0])
                    config.log.logger.info(f"conveyorGrab 结果: {avg_result}")
                else:
                    self.msg["data"]["result"] = "fail"
                    self.msg["data"]["code"] = 1001
                    config.log.logger.warn("conveyorGrab 未检测到结果")

            elif self.task["type"] == "partitionGap":
                self.msg["data"]["result"] = "pass"
                self.msg["data"]["code"] = 0
                if len(result_list) > 0 and result_list[0] is not None:
                    avg_result = result_list[0]
                    [px, py] = avg_result["draw_pt"]

                    # 绘制可视化标注
                    cv2.circle(img, (px, py), 8, (255, 255, 0), -1)
                    font = cv2.FONT_HERSHEY_SIMPLEX
                    font_scale = 0.6
                    color = (255, 255, 0)
                    thickness = 2
                    cv2.putText(img, f"gap_distance:{avg_result['gap_distance']}", (px + 15, py - 50), font, font_scale, color, thickness)
                    cv2.putText(img, f"gap_center:{avg_result['gap_center']}", (px + 15, py - 25), font, font_scale, color, thickness)
                    cv2.putText(img, f"upper_center:{avg_result['upper_center']}", (px + 15, py), font, font_scale, color, thickness)
                    cv2.putText(img, f"lower_center:{avg_result['lower_center']}", (px + 15, py + 25), font, font_scale, color, thickness)
                    cv2.putText(img, f"counts:U{avg_result['upper_count']} L{avg_result['lower_count']}", (px + 15, py + 50), font, font_scale, color, thickness)

                    self.msg["data"]["gap_distance"] = avg_result.get("gap_distance", 0)
                    self.msg["data"]["gap_center"] = avg_result.get("gap_center", [0, 0, 0])
                    self.msg["data"]["upper_center"] = avg_result.get("upper_center", [0, 0, 0])
                    self.msg["data"]["lower_center"] = avg_result.get("lower_center", [0, 0, 0])
                    # self.msg["data"]["upper_count"] = avg_result.get("upper_count", 0)
                    # self.msg["data"]["lower_count"] = avg_result.get("lower_count", 0)
                    config.log.logger.info(f"partitionGap 结果: {avg_result}")
                else:
                    self.msg["data"]["result"] = "fail"
                    self.msg["data"]["code"] = 1001
                    config.log.logger.warn("partitionGap 未检测到结果")
            elif self.task["type"] == "bundlingPVC":
                bundling_cfg = config.params.get('camera', {}).get('pallet_center', {}).get('BUNDLING_PVC', {})
                tolerance_px = int(bundling_cfg.get('edge_consistency_tolerance_px', 12))
                self.msg["data"]["result"] = "fail"
                self.msg["data"]["code"] = 1002

                if len(result_list) < 2:
                    config.log.logger.info(
                        f"🔍 bundlingPVC 有效帧不足，继续等待, camera:{self.id}, count:{len(result_list)}"
                    )
                    return False, None

                recent_results = result_list[-2:]
                if not points_are_consistent(recent_results[0], recent_results[1], tolerance_px):
                    self.err_id = 1002
                    config.log.logger.warning(
                        f"🟡 bundlingPVC 两帧结果不一致, camera:{self.id}, tolerance:{tolerance_px}px"
                    )
                    return False, None

                final_payload = build_stable_point_payload(
                    recent_results,
                    int(recent_results[-1]["target_z"]),
                    self.depth_calib_intr,
                )
                self.msg["data"]["result"] = "pass"
                self.msg["data"]["code"] = 0
                self.msg["data"]["endPoint"] = final_payload["endPoint"]
                self.msg["data"]["contactPoint"] = final_payload["contactPoint"]

                rect_points = np.asarray(recent_results[-1]["rect_points"], dtype=np.int32)
                segment_points = np.asarray(recent_results[-1]["segment_points"], dtype=np.int32)
                if segment_points.size > 0:
                    cv2.polylines(img, [segment_points], True, (255, 255, 255), 2)
                if rect_points.size > 0:
                    cv2.polylines(img, [rect_points], True, (0, 255, 255), 2)

                end_point = final_payload["endPoint"]
                contact_point = final_payload["contactPoint"]
                cv2.circle(img, (end_point["u"], end_point["v"]), 6, (0, 255, 0), -1)
                cv2.circle(img, (contact_point["u"], contact_point["v"]), 6, (0, 0, 255), -1)
                cv2.putText(
                    img,
                    f"end:{end_point['x']},{end_point['y']},{end_point['z']}",
                    (end_point["u"] + 10, max(20, end_point["v"] - 10)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    (0, 255, 0),
                    2,
                )
                cv2.putText(
                    img,
                    f"contact:{contact_point['x']},{contact_point['y']},{contact_point['z']}",
                    (contact_point["u"] + 10, min(img.shape[0] - 10, contact_point["v"] + 20)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    (0, 0, 255),
                    2,
                )
                config.log.logger.info(
                    f"🟢 bundlingPVC 检测成功, camera:{self.id}, "
                    f"endPoint:{end_point}, contactPoint:{contact_point}"
                )
                if config.params.get('DEBUG_SHOW_IMG', False):
                    cv2.imshow('bundlingPVC-' + self.id, img)
                    cv2.waitKey(1)

            else:
                return False,None
            return True,self.msg
        except Exception as e:
            config.log.logger.error("Error processing results: %s", e)
            return False, None
    #识别功能添加
    def get_img_result(self, np_depth, mat_color):
        ret = False
        result = None
        try:
            if self.task["type"] == "QRCode":
                ret, result = self.task_qrcode(np_depth,mat_color)
            elif self.task["type"] == "qrCode":
                ret, result = self.task_qrcode(np_depth,mat_color)
            elif self.task["type"] == "box":
                #ret, result = self.task_box(np_depth,mat_color)
                ret, result, output_img = self.task_box_old(np_depth,mat_color)
                if ret and mat_color is not None:
                    self.resize_img(mat_color, 'box-' + self.id,scale_factor = 1)
                config.log.logger.info("Box result: %s", result)
            elif self.task["type"] == "placement":
                if self.task["task"]["emptyPallet"] == 1:
                    ret, result, output_img = self.task_box_old(np_depth,mat_color)
                    if ret and mat_color is not None:
                        self.resize_img(mat_color, 'box-' + self.id,scale_factor = 1)
                else:
                    ret, result = self.task_placementLocation(np_depth,mat_color)
            elif self.task["type"] == "stackingDistance":
                ret, result = self.getMinDepth(mat_color,np_depth)
            elif self.task["type"] == "steelPallet":
                ret, result = self.task_palletCenter(np_depth,mat_color)           
            elif self.task["type"] == "woodenPallet":
                ret, result = self.task_woodenPalletCenter(np_depth,mat_color)    
            elif self.task["type"] == "placementLocation":
                ret, result = self.task_placementLocation(np_depth,mat_color)
            elif self.task["type"] == "grabPVC":
                ret, result = self.task_grabPVC(mat_color, np_depth)
            elif self.task["type"] == "locateCore":
                ret, result = self.task_locateCore(mat_color, np_depth)
            elif self.task["type"] == "rollDiameter":
                ret, result = self.task_rollDiameter(mat_color, np_depth)
            elif self.task["type"] == "pvcPallet":
                ret, result = self.task_pvcPallet(mat_color, np_depth)
            elif self.task["type"] == "finishedPallet":
                ret, result = self.task_finished_pallet(mat_color, np_depth)
            elif self.task["type"] == "bufferPallet":
                ret, result = self.task_buffer_pallet(mat_color, np_depth)
            elif self.task["type"] == "finishedPlacement":
                ret, result = self.task_finished_placement(mat_color, np_depth)
            elif self.task["type"] == "bufferPlacement":
                ret, result = self.task_buffer_placement(mat_color, np_depth)
            elif self.task["type"] == "bufferGrab":
                ret, result = self.task_buffer_grab(mat_color, np_depth)
            elif self.task["type"] == "conveyorGrab":
                ret, result = self.task_conveyor_grab(mat_color, np_depth)
            elif self.task["type"] == "partitionGap":
                ret, result = self.task_partition_gap(mat_color, np_depth)
            elif self.task["type"] == "bundlingPVC":
                ret, result = self.task_bundlingPVC(mat_color, np_depth)

            return ret,result
        except Exception as e:
            config.log.logger.error("Error processing images: %s", e)
            return False, None

    def resize_img(self, img, window_name,scale_factor = 0.25):           # 计算新的尺寸
            new_width = int(img.shape[1] * scale_factor)
            new_height = int(img.shape[0] * scale_factor)
            # 缩放图片
            resized_img = cv2.resize(img, (new_width, new_height), interpolation=cv2.INTER_AREA)
            if config.params.get('DEBUG_SHOW_IMG', False):
                cv2.imshow(window_name, resized_img)
                cv2.waitKey(1)

    def getMinDepth(self, color_image,np_depth):
        depth_points = []
        depth_means = []
        ret = False
        # 获取目标框内的物体距离，并进行均值滤波
        for i in range(13):
            for j in range(25):
                px = (i - 6) * 50 + 640
                py = (j - 12) * 20 + 360
                #print(px,py)
                cv2.circle(color_image, (px,py), 2, (255, 0, 0), 1) 
                depth_point = np_depth[py,px]
                if depth_point >= 500 and depth_point <= 3500:
                    depth_points.append(depth_point)

        #print(depth_points)
        depth_points = np.sort(depth_points)
        #print(depth_points)
        n = 0
        mindepth = 0
        if len(depth_points) > 50:
            for i in range(0,len(depth_points) - 10):
                for j in range(1,10):
                    if (depth_points[i+j] - depth_points[i]) > 50:
                        break
                    n+= 1
                if n > 8:
                    mindepth = depth_points[i]
                    ret = True
                    break
                n = 0
        #print(mindepth)
        if config.params.get('DEBUG_SHOW_IMG', False):
            cv2.imshow('color_image', color_image)
            cv2.waitKey(1)
        return ret,int(mindepth)

    def task_palletCenter(self, np_depth, mat_color): #二维码检测    
        try:
            ret, result = self.getMinDepth(mat_color,np_depth)
            if ret:
                if result <= 1700 - 150:
                    config.log.logger.info("[SteelPallet] 非空托盘")
                    self.err_id = 2004
                    return False,None
            else:
                return False,None
            
            closest_qrcode = None
            min_distance = float('inf')
            ret, result = self.task_qrcode(np_depth,mat_color,no_id = True)
            if ret:
                for qrcode in result:
                    id, x, y, z, px, py = qrcode
                    distance = (px - 640) ** 2 + (py - 360) ** 2
                    if distance < min_distance:
                        min_distance = distance
                        closest_qrcode = qrcode
            #closest_qrcode = None
            if closest_qrcode is not None:
                pos = self.getPalletMid(mat_color,np_depth,(closest_qrcode[4],closest_qrcode[5],closest_qrcode[3]))
                if pos is not None:
                    code_px,code_py,code_z,code_angle = pos
                    code_x,code_y,code_z = self.depth2xyz(code_px, code_py, code_z)
                    angle = code_angle + 90
                    r = 550
                    midX = int(code_x + r * math.cos(angle * math.pi / 180))
                    midY = int(code_y + r * math.sin(angle * math.pi / 180))
                    config.log.logger.info("[SteelPallet] midX: %s, midY: %s, midZ: %s, code_angle: %s", midX, midY, code_z, round(code_angle, 2))
                    midpx,midpy = self.xyz2depth(midX,midY,code_z)
                    cv2.circle(mat_color, (int(midpx),int(midpy)), 2, (0, 0, 255), 1) 
                    if config.params.get('DEBUG_SHOW_IMG', False):
                        cv2.imshow("mat_color", mat_color)
                        cv2.waitKey(1)
                    return True, (midX,midY,code_z,round(code_angle, 2))
            else:
                ret, result = self.getPalletMidNoCode(np_depth, mat_color)
                return ret,result
            return False,None
        except Exception as e:
            config.log.logger.error("Error processing results: %s", e)
            return False, None

    def distanceToP(self, x1,y1,x2,y2):
        line_length = math.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2)
        return int(line_length)

    def _resolve_pallet_edge_midpoint(
        self,
        point_a: Sequence[int],
        point_b: Sequence[int],
        pallet_length: float,
        actual_length: float,
        length_tolerance: float = 30.0,
    ) -> Optional[List[int]]:
        """按托盘标准边长修正边缘线中心点。

        Args:
            point_a: 边缘线左端点 A 的 3D 坐标 `[x, y, z]`。
            point_b: 边缘线右端点 B 的 3D 坐标 `[x, y, z]`。
            pallet_length: 标准托盘边长，单位 mm。
            actual_length: 当前检测到的边缘线长度，单位 mm。
            length_tolerance: 允许的长度偏差阈值，单位 mm。

        Returns:
            修正后的边缘线中心点 `[x, y, z]`；若端点退化无法计算则返回 `None`。
        """
        if abs(actual_length - pallet_length) <= length_tolerance:
            return [
                int(round((point_a[0] + point_b[0]) / 2.0)),
                int(round((point_a[1] + point_b[1]) / 2.0)),
                int(round((point_a[2] + point_b[2]) / 2.0)),
            ]

        vector_ba = np.array(
            [point_a[0] - point_b[0], point_a[1] - point_b[1]],
            dtype=np.float64,
        )
        vector_length = float(np.linalg.norm(vector_ba))
        if vector_length <= 1e-6:
            config.log.logger.warning(
                "[_resolve_pallet_edge_midpoint] 边缘线端点重合，无法修正中心点"
            )
            return None

        # 长度异常时按现场确认规则，从右端点 B 沿 BA 方向回推半个标准托盘长。
        unit_vector = vector_ba / vector_length
        center_x = int(round(point_b[0] + unit_vector[0] * (pallet_length / 2.0)))
        center_y = int(round(point_b[1] + unit_vector[1] * (pallet_length / 2.0)))
        center_z = int(round((point_a[2] + point_b[2]) / 2.0))
        config.log.logger.warning(
            "[_resolve_pallet_edge_midpoint] 检测长度异常，已按标准托盘长度修正边缘线中心"
        )
        return [center_x, center_y, center_z]

    def getFoot(self, start_point, end_point, point_a):
        start_x, start_y = start_point
        end_x, end_y = end_point
        pa_x, pa_y = point_a

        p_foot = [0, 0]
        if start_point[0] == end_point[0]:
            p_foot[0] = start_point[0]
            p_foot[1] = point_a[1]
            return p_foot

        k = (end_y - start_y) * 1.0 / (end_x - start_x)
        a = k
        b = -1.0
        c = start_y - k * start_x
        p_foot[0] = int((b * b * pa_x - a * b * pa_y - a * c) / (a * a + b * b))
        p_foot[1] = int((a * a * pa_y - a * b * pa_x - b * c) / (a * a + b * b))
        return p_foot

    def getPalletMidNoCode(self, np_depth, mat_color,Showimages = True,areaDepth=1700): 
        imgH = np_depth.shape[0]
        imgW = np_depth.shape[1]
        masked_color_image=np.zeros((imgH,imgW),dtype=np.uint8) 
        masked_color_image.fill(255)
        grey_color = 0
        masked_color_image = np.where(np_depth >= (areaDepth + 150), grey_color, masked_color_image)
        masked_color_image = np.where(np_depth <= (areaDepth - 150), grey_color, masked_color_image)

        ret, binary_ori = cv2.threshold(masked_color_image, 25, 255, cv2.THRESH_BINARY)
        # 形态学操作：先腐蚀后膨胀（开运算）去除小噪声
        kernel = np.ones((3, 3), np.uint8)
        binary = cv2.morphologyEx(binary_ori, cv2.MORPH_OPEN, kernel)
        
        # 形态学操作：膨胀连接相邻区域
        kernel = np.ones((5, 5), np.uint8)
        binary = cv2.dilate(binary, kernel, iterations=1)
        
        # 形态学操作：腐蚀平滑边界
        kernel = np.ones((3, 3), np.uint8)
        binary = cv2.erode(binary, kernel, iterations=1)
        
        # 或者使用闭运算填补空洞
        kernel = np.ones((3, 3), np.uint8)
        binary = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, kernel)
        
        # 处理binary图像
        contours, _ = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        if len(contours) == 0:
            if Showimages and config.params.get('DEBUG_SHOW_IMG', False):
                cv2.imshow("Processed Binary", binary)
                cv2.waitKey(1)
            return None, None, None
        
        # 获取最大轮廓
        max_contour = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(max_contour)
        if area < 100000:
            config.log.logger.warning("[PalletCenter] 轮廓面积过小，未识别到托盘")
            return False,None
        # 获取最小外接矩形
        rect = cv2.minAreaRect(max_contour)
        (center_x, center_y), (width, height), angle = rect
        
        # 计算长边角度
        if width < height:
            width, height = height, width
            angle += 90
        
        # 规范化角度
        if angle < -90:
            angle += 180
        elif angle > 90:
            angle -= 180
        ret,result = self.get_rect_depth(np_depth,  int(center_x), int(center_y), int(height/6))
        if ret:
            return True, (result[0], result[1], result[2], round(angle, 2))
        else:
            return False, None
        
        # 可视化
        if Showimages and config.params.get('DEBUG_SHOW_IMG', False):
            # 显示处理后的二值图像
            cv2.imshow("Processed Binary", binary)

            # 在原图上绘制结果
            result_img = mat_color.copy() if len(mat_color.shape) == 3 else cv2.cvtColor(mat_color, cv2.COLOR_GRAY2BGR)
            box = cv2.boxPoints(rect)
            box = np.int0(box)
            cv2.drawContours(result_img, [box], 0, (0, 0, 255), 2)
            cv2.circle(result_img, (int(center_x), int(center_y)), 5, (255, 0, 0), -1)

            # 添加文本
            angle_text = f"Angle: {angle:.1f}°"
            pos_text = f"Center: ({center_x:.1f}, {center_y:.1f})"
            cv2.putText(result_img, angle_text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
            cv2.putText(result_img, pos_text, (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

            cv2.imshow("Pallet Detection", result_img)
            cv2.waitKey(1)

    def getPalletMid(self,img_color,depth_color,arucoPos,Showimages = True):
        targetX, targetY,areaDepth = arucoPos
        imgH = depth_color.shape[0]
        imgW = depth_color.shape[1]
        masked_color_image=np.zeros((imgH,imgW),dtype=np.uint8) 
        masked_color_image.fill(255)
        grey_color = 0
        masked_color_image = np.where(depth_color >= (areaDepth + 150), grey_color, masked_color_image)
        masked_color_image = np.where(depth_color <= (areaDepth - 150), grey_color, masked_color_image)

        ret, binary_ori = cv2.threshold(masked_color_image, 25, 255, cv2.THRESH_BINARY)
        
            
        if Showimages and config.params.get('DEBUG_SHOW_IMG', False):
            cv2.imshow("gra1y", binary_ori)
        edge = cv2.Canny(binary_ori, 50, 70)

        kernel = np.ones((3, 3), dtype=np.uint8)
        edge = cv2.dilate(edge, kernel, 1)
        se3 = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        edge2 = cv2.morphologyEx(edge, cv2.MORPH_CLOSE, se3)
        roiW = 300
        if targetY >= 100:
            roiH = 100
        else:
            roiH = targetY

        roiEdge = edge2[targetY-roiH:targetY+roiH,targetX-roiW:targetX+roiW]
        if Showimages and config.params.get('DEBUG_SHOW_IMG', False):
            cv2.imshow("roiEdge",roiEdge)
            cv2.waitKey(1)
        lines = cv2.HoughLinesP(roiEdge,1,np.pi/180,int(roiW/2),minLineLength=0,maxLineGap=roiW*2)
        if lines is not None:
            maxL = 0
            maxLine = []
            for line in lines:
                x1,y1,x2,y2 = line[0]
                d = self.distanceToP(x1,y1,x2,y2)
                if d > maxL:
                    maxL = d
                    maxLine = [x1,y1,x2,y2]
                #cv2.line(img_color,(x1+targetX-roiW,y1+targetY-50), (x2+targetX-roiW,y2+targetY-50), (b,g,r),2)
            x1,y1,x2,y2 = maxLine
            b = random.randint(122, 255)
            g = random.randint(122, 255)
            r = random.randint(0, 1)
            #cv2.line(img_color,(x1+targetX-roiW,y1+targetY-roiH), (x2+targetX-roiW,y2+targetY-roiH), (b,g,r),2)
            pt = self.getFoot((x1,y1), (x2,y2),(roiW,roiH))

            if Showimages and config.params.get('DEBUG_SHOW_IMG', False):
                cv2.imshow("roiEdge-img_color",img_color)
                cv2.waitKey(1)
                
            dy1 = y1 - y2
            dx1 = x1 - x2
            angle = math.atan2(dy1, dx1)
            angle_degrees = math.degrees(angle)
            angle_rounded = round(angle_degrees, 1)
            if abs(angle_rounded) > 90:
                angle_rounded = angle_rounded - np.sign(angle_rounded)*180
            #angle1 = float(angle1 * 180 / math.pi)
            pos = [pt[0]+targetX-roiW,pt[1]+targetY-roiH,areaDepth,angle_rounded]
            return pos
        return None

    def task_qrcode(self, np_depth, mat_color, no_id = False): #二维码检测
        try:
            for i in range(7):
                alp = 0.2 + 0.3 * i
                imgA = cv2.convertScaleAbs(mat_color, alpha=alp)
                imgA = cv2.GaussianBlur(imgA, (3, 3), 0)
                grayA = cv2.cvtColor(imgA, cv2.COLOR_BGR2GRAY)
                # grayA = cv2.equalizeHist(grayA)
                if QRCODE == "CV2":
                    result_list = []
                    corners, ids, rejectedImgPoints = cv2.aruco.detectMarkers(grayA, self.detector)
                    if ids is not None:
                        for i, (corner, id) in enumerate(zip(corners, ids)):
                            # 计算中心坐标
                            center_x = int(sum(corner[0][:, 0]) / len(corner[0]))
                            center_y = int(sum(corner[0][:, 1]) / len(corner[0]))
                            (px, py) = (int(center_x), int(center_y))
                            x_coords = corner[0][:, 0]  # 提取所有x坐标
                            y_coords = corner[0][:, 1]  # 提取所有y坐标
                            width = int(max(x_coords) - min(x_coords))  # 包围盒宽度
                            height = int(max(y_coords) - min(y_coords))  # 包围盒高度
                            code_d = max(int(min(width,height)/3),25)
                            # 输出ID和中心坐标
                            config.log.logger.info("[QRCode] Tag %s center at: (%s, %s)", id[0], center_x, center_y)
                            tag_id = id[0]
                                
                            if no_id != True:
                                if str(tag_id) != self.task["task"]["qrID"] and tag_id != self.task["task"]["qrID"]:
                                    continue
                            ret, result = self.get_code_depth(np_depth, px, py, code_d, tag_id)
                            config.log.logger.debug("result: %s", result)
                            if ret:
                                result_list.append(result)
                        if len(result_list) > 0:                            
                            return True,result_list
                        else:
                            return False, None
                elif QRCODE == "QR":
                    results = pyzbar.decode(grayA)
                    result_list = []
                    if results is not None:
                        for qr in results:
                            tag_id = qr.data.decode("utf-8")
                            points = qr.polygon
                            if len(points) == 4:
                                pts = np.array([[p.x, p.y] for p in points], dtype=np.int32)
                                px = int(pts[:, 0].mean())
                                py = int(pts[:, 1].mean())
                                ret, result = self.get_code_depth(np_depth, px, py, 25, tag_id)
                                if ret:
                                    result_list.append(result)
                        if len(result_list) > 0:                            
                            return True,result_list
                        else:
                            return False, None
                else:
                    results = self.detector.detect(grayA)
                    if results is not None:
                        result_list = []
                        for r in results:
                            pt = self.get_code_points(r)
                            (px, py) = (int(r.center[0]), int(r.center[1]))
                            tag_id = r.tag_id
                            ret, result = self.get_code_depth(np_depth, px, py, pt[2], tag_id)
                            config.log.logger.debug("result: %s", result)
                            if ret:
                                result_list.append(result)
                        if len(result_list) > 0:                            
                            return True,result_list
                        else:
                            return False, None
            return False, None
        except Exception as e:
            config.log.logger.error("Error task_qrcode: %s", e)
            return False, None

    def rotate_point_around_point(self, point_a, point_b, angle_w):
        """
        计算点A绕点B旋转角度W后的点C的坐标
        
        参数:
        point_a: 元组 (x, y)，表示点A的坐标
        point_b: 元组 (x, y)，表示点B的坐标
        angle_w: 旋转角度（单位：度），逆时针为正方向
        
        返回:
        元组 (x, y)，表示旋转后的点C的坐标
        """
        x_a, y_a = point_a
        x_b, y_b = point_b
        
        # 将角度转换为弧度
        angle_rad = math.radians(angle_w)
        
        # 计算点A相对于点B的坐标
        relative_x = x_a - x_b
        relative_y = y_a - y_b
        
        # 应用旋转公式
        cos_angle = math.cos(angle_rad)
        sin_angle = math.sin(angle_rad)
        
        # 计算旋转后的相对坐标
        rotated_x = relative_x * cos_angle - relative_y * sin_angle
        rotated_y = relative_x * sin_angle + relative_y * cos_angle
        
        # 转换回绝对坐标
        x_c = round(rotated_x + x_b, 2)
        y_c = round(rotated_y + y_b, 2)
        
        return x_c, y_c

    def draw_rotated_rectangle(self,img, grid, angle_deg, color=(125, 125, 0), thickness=2):
        """
        绘制旋转后的矩形
        
        参数:
        img: 要绘制的图像
        grid: 包含矩形信息的字典，有 tl_pt 和 br_pt 键
        angle_deg: 旋转角度（度数）
        color: 矩形颜色
        thickness: 线宽
        """
        # 获取矩形的四个角点
        tl_x, tl_y = grid['tl_pt']
        br_x, br_y = grid['br_pt']
        
        # 矩形的四个顶点（未旋转前）
        points = [
            (tl_x, tl_y),  # 左上
            (br_x, tl_y),  # 右上
            (br_x, br_y),  # 右下
            (tl_x, br_y)   # 左下
        ]
        
        # 计算旋转中心（矩形中心）
        center_x = (tl_x + br_x) // 2
        center_y = (tl_y + br_y) // 2
        center = (center_x, center_y)
        
        # 旋转所有四个点
        rotated_points = []
        for point in points:
            rotated_point = self.rotate_point_around_pivot(point, center, angle_deg)
            rotated_points.append(rotated_point)
        
        # 将点转换为numpy数组并重塑为多边形格式
        pts = np.array(rotated_points, np.int32)
        pts = pts.reshape((-1, 1, 2))
        
        # 绘制旋转后的矩形
        cv2.polylines(img, [pts], isClosed=True, color=color, thickness=thickness)

    def rotate_point_around_pivot(self,point, pivot, angle_deg):
        """
        计算点绕旋转中心旋转指定角度后的新坐标
        """
        angle_rad = math.radians(angle_deg)
        px, py = pivot
        x, y = point
        
        # 计算相对坐标
        relative_x = x - px
        relative_y = y - py
        
        # 应用旋转公式
        new_x = relative_x * math.cos(angle_rad) - relative_y * math.sin(angle_rad) + px
        new_y = relative_x * math.sin(angle_rad) + relative_y * math.cos(angle_rad) + py
        
        return (int(new_x), int(new_y))

    def task_placementLocation(self, np_depth, mat_color): #放置位置检测
        try:
            np_depth = np.asanyarray(np_depth)
            
            self.pinhole_camera_intrinsic = o3d.camera.PinholeCameraIntrinsic(
                        self.img_w, self.img_h, self.depth_calib_intr[0], self.depth_calib_intr[4], self.depth_calib_intr[2], self.depth_calib_intr[5])
            
            pallet_l = self.pallet_center["l"] - 100  #长
            pallet_w = self.pallet_center["w"] - 100  #宽
            pallet_h = self.pallet_center["h"]  #高
            pallet_center_x = self.pallet_center["x"]  #x
            pallet_center_y = self.pallet_center["y"]  #y
            box_l = self.task["task"]["width"]
            box_w = self.task["task"]["length"]
            box_h = self.task["task"]["height"]
            add_x = 0
            add_y = 0
            if self.task["task"]["type"] == 0:
                num_boxes_along_length = 2#pallet_l // (box_l + 50)
                num_boxes_along_width = 1
                box_l_gap = int(pallet_l / num_boxes_along_length)
                box_w_gap = int(pallet_w)
                add_y = int(box_w/2 - (self.pallet_center["w"]/2 - 310))
                
            else:
                num_boxes_along_length = pallet_l // (box_l + 10)
                num_boxes_along_width = min((pallet_w // (box_w + 10)),2)
                box_l_gap = int(box_l)
                box_w_gap = int(box_w)
            box_coordinates = []
            box_add = 10
            for i in range(num_boxes_along_length):
                for j in range(num_boxes_along_width):
                    # 计算纸箱中心的x坐标
                    if self.task["task"]["type"] == 0:
                        box_x = pallet_center_x + (2 * i - 1) * (210 + int(box_l / 2))
                    else:
                        box_x = pallet_center_x + (i - (num_boxes_along_length - 1) / 2) * (box_l_gap + box_add)
                    # 计算纸箱中心的y坐标
                    box_y = pallet_center_y + (j - (num_boxes_along_width - 1) / 2) * (box_w_gap + box_add) + add_y
                    box_x,box_y = self.rotate_point_around_point((box_x,box_y), (self.pallet_center["x"],self.pallet_center["y"]), self.pallet_center["angle"])
                    draw_h = pallet_h - box_h
                    tl_pt, br_pt = self.get_box_draw_rect(box_x, box_y, draw_h, box_l, box_w)
                    element = {'x':box_x, 'y':box_y, 'z':pallet_h, 'w':box_w, 'l':box_l, 'tl_pt':tl_pt, 'br_pt':br_pt, 'ptcnt':0}
                    box_coordinates.append(element)
                    
            if len(box_coordinates) > 0:
                
                img_depth = o3d.geometry.Image(np_depth)
                img_color = o3d.geometry.Image(mat_color)

                rgbd = o3d.geometry.RGBDImage.create_from_color_and_depth(img_color, img_depth,depth_trunc=4.1)
                # 创建pcd
                pcd = o3d.geometry.PointCloud.create_from_rgbd_image(rgbd,self.pinhole_camera_intrinsic)#,depth_trunc=5.0

                points = np.asarray(pcd.points)
                maxpt = 0
                for pt in points:
                    if maxpt < pt[2]:
                        maxpt = pt[2]
                #o3d.visualization.draw_geometries([pcd])
                location_grid = []
                min_bound = [(pallet_center_x - pallet_l / 2) / 1000, (pallet_center_y - pallet_w / 2)/1000, pallet_h/1000 - 2.0]
                max_bound = [(pallet_center_x + pallet_l / 2) / 1000, (pallet_center_y + pallet_w / 2)/1000, pallet_h/1000 + 0.15]
                cropped_indice = np.where(((points >= min_bound) & (points <= max_bound)).all(axis=1))[0]
                pcd = pcd.select_by_index(cropped_indice)
                points = np.asarray(pcd.points)

                min_bounds = np.array([[element['x']/1000 - box_l/2/1000, element['y']/1000 - box_w/2/1000, element['z']/1000 - 1.8] for element in box_coordinates])
                max_bounds = np.array([[element['x']/1000 + box_l/2/1000, element['y']/1000 + box_w/2/1000, element['z']/1000 + 0.15] for element in box_coordinates])

                obbs = []
                for i, element in enumerate(box_coordinates):
                    min_bound = min_bounds[i]
                    max_bound = max_bounds[i]
                    cropped_indices = np.where(((points >= min_bound) & (points <= max_bound)).all(axis=1))[0]
                    cropped_point_cloud = pcd.select_by_index(cropped_indices)
                    nb_neighbors = 15  # 指定邻居点的数量
                    std_ratio = 2.0  # 标准偏差比率
                    voxel_size = 0.03  # 体素大小，单位与点云数据单位一致
                    cleaned_pcd = cropped_point_cloud.voxel_down_sample(voxel_size)
                    cleaned_pcd, ind = cleaned_pcd.remove_statistical_outlier(nb_neighbors, std_ratio)
                    #cleaned_pcd, ind = cleaned_pcd.remove_radius_outlier(nb_points=30, radius=0.05)
                    if len(cleaned_pcd.points)<= 10:
                        continue
                    obb = cleaned_pcd.get_axis_aligned_bounding_box()
                    #o3d.visualization.draw_geometries([cleaned_pcd])
                    if obb is not None:
                        obb.color = (1, 0, 0)
                        obbs.append(obb)

                        num_points_in_cropped_region = len(cropped_point_cloud.points)
                        element['ptcnt'] += num_points_in_cropped_region

                        element['z'] = int(obb.min_bound[2] * 1000)
                        tl_pt, br_pt = self.get_box_draw_rect(element['x'], element['y'], element['z'], self.task["task"]["width"], self.task["task"]["length"])
                        element['tl_pt'] = tl_pt
                        element['br_pt'] = br_pt
                        
                        location_grid.append(element)
                    

                #o3d.visualization.draw_geometries([pcd] + obbs)


                return True, location_grid
            else:
                return False, None
        except Exception as e:
            config.log.logger.error("Error task_placementLocation: %s", e)
            return False, None

    def get_box_draw_rect(self, x, y, z, l, w):
        tl_pt = self.xyz2depth(x - l / 2, y - w / 2, z)
        br_pt = self.xyz2depth(x + l / 2, y + w / 2, z)
        return tl_pt, br_pt

    def _calculate_pixel_per_depth_fallback(self, np_depth, center_x, center_y):
        """
        备用方法：基于深度梯度计算像素比例

        Args:
            np_depth: 深度图像
            center_x, center_y: 中心点坐标

        Returns:
            int: 10cm对应的像素长度
        """
        try:
            # 在中心点周围采样多个点，计算深度梯度
            sample_radius = 10
            x_min = max(0, int(center_x) - sample_radius)
            x_max = min(np_depth.shape[1], int(center_x) + sample_radius)
            y_min = max(0, int(center_y) - sample_radius)
            y_max = min(np_depth.shape[0], int(center_y) + sample_radius)

            region_depths = np_depth[y_min:y_max, x_min:x_max]
            depth_diff = np.max(region_depths) - np.min(region_depths)

            if depth_diff >= 50:  # 至少5cm的深度差
                # 假设深度差主要来自托盘表面的微小起伏
                # 使用经验公式：10cm ≈ (深度差mm / 10) * 20像素
                pixels_per_10cm = int((depth_diff / 10) * 20)
                config.log.logger.debug("[WoodenPallet] 备用方法 - 深度差: %s mm, 计算10cm=%s px",
                                      depth_diff, pixels_per_10cm)
                return max(20, min(200, pixels_per_10cm))  # 限制在合理范围
            else:
                # 使用默认值
                config.log.logger.debug("[WoodenPallet] 备用方法 - 深度差太小，使用默认值 10cm=40px")
                return 40

        except Exception as e:
            config.log.logger.warning("[WoodenPallet] 备用方法失败: %s, 使用默认值", e)
            return 40

    def _calculate_pixel_ratio_at_depth(self, depth_value):
        """
        基于相机内参计算在特定深度下的XY平面像素比例

        Args:
            depth_value: 托盘深度值（mm）

        Returns:
            tuple: (pixels_per_10cm, mm_per_pixel)
                - pixels_per_10cm: XY平面上10cm对应的像素长度
                - mm_per_pixel: 每像素对应的毫米数
        """
        try:
            # 使用深度内参计算
            fx = self.depth_calib_intr[0]  # 焦距x（像素单位）
            fy = self.depth_calib_intr[4]  # 焦距y（像素单位）

            if fx == 0 or fy == 0:
                config.log.logger.warning("[WoodenPallet] 相机内参无效，使用默认值")
                return 40, 2.5

            # 使用平均焦距
            f_avg = (fx + fy) / 2

            # 计算XY平面10cm对应的像素长度
            # 公式推导：
            # - 相机内参焦距单位是像素
            # - 深度单位是mm
            # - 像素大小 = depth / focal_length (mm/像素)
            # - 10cm(100mm)对应的像素 = 100mm / (depth / focal_length) = 100 * focal_length / depth
            pixels_per_10cm = 100 * f_avg / depth_value
            mm_per_pixel = depth_value / f_avg  # 每像素对应的mm数

            config.log.logger.info("[WoodenPallet] 内参法 - 深度: %s mm, 焦距: %.2f px, XY平面10cm=%.2f px, 每像素=%.2f mm",
                                  depth_value, f_avg, pixels_per_10cm, mm_per_pixel)

            # 限制在合理范围并转为整数
            pixels_per_10cm = int(max(20, min(200, pixels_per_10cm)))

            return pixels_per_10cm, round(mm_per_pixel, 2)

        except Exception as e:
            config.log.logger.warning("[WoodenPallet] 内参法失败: %s, 使用默认值", e)
            return 40, 2.5

    def task_woodenPalletCenter(self, np_depth, mat_color, areaDepth=1500):
        """
        木托盘中心检测和抓取点计算

        Args:
            np_depth: 深度图像
            mat_color: 彩色图像（用于可视化）
            areaDepth: 托盘深度距离（mm）

        Returns:
            tuple: (midPoint, grabPoint, width)
                - midPoint: [midX, midY, midZ, angle] 托盘中心点和角度
                - grabPoint: [grabX, grabY, grabZ, angle] 抓取点和角度
                - width: 托盘宽度
        """
        try:
            config.log.logger.info("[WoodenPallet] 开始木托盘检测")
            imgH = np_depth.shape[0]
            imgW = np_depth.shape[1]

            # 步骤1: 深度图预处理
            masked_image = np.zeros((imgH, imgW), dtype=np.uint8)
            masked_image.fill(255)
            grey_color = 0
            masked_image = np.where(np_depth >= (areaDepth + 40), grey_color, masked_image)
            masked_image = np.where(np_depth <= (areaDepth - 150), grey_color, masked_image)
            masked_image[0:imgH, 0:200] = 0
            masked_image[0:imgH, 1080:imgW] = 0

            # 形态学处理
            se = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (10, 10))
            se1 = cv2.getStructuringElement(cv2.MORPH_RECT, (10, 10))
            binary = cv2.morphologyEx(masked_image.astype(np.uint8), cv2.MORPH_CLOSE, se)
            binary = cv2.morphologyEx(binary, cv2.MORPH_OPEN, se1)

            # 边缘检测
            edge = cv2.Canny(binary, 50, 70)
            kernel = np.ones((3, 3), dtype=np.uint8)
            edge = cv2.dilate(edge, kernel, iterations=1)

            # 步骤2: 找到木托盘外轮廓（最大轮廓）
            contours, _ = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

            if len(contours) == 0:
                config.log.logger.warning("[WoodenPallet] 未检测到轮廓")
                return False, None

            # 获取最大轮廓作为托盘轮廓
            pallet_contour = max(contours, key=cv2.contourArea)
            pallet_area = cv2.contourArea(pallet_contour)

            if pallet_area < 100000:
                config.log.logger.warning("[WoodenPallet] 轮廓面积过小: %s", pallet_area)
                return False, None

            # 获取托盘的最小外接矩形
            pallet_rect = cv2.minAreaRect(pallet_contour)
            (pallet_center_x, pallet_center_y), (pallet_width, pallet_height), pallet_angle = pallet_rect

            # 规范化角度到 [-90, 90]
            if pallet_width < pallet_height:
                pallet_width, pallet_height = pallet_height, pallet_width
                pallet_angle += 90

            if pallet_angle < -90:
                pallet_angle += 180
            elif pallet_angle > 90:
                pallet_angle -= 180

            config.log.logger.info("[WoodenPallet] 托盘中心: (%s, %s), 角度: %s°",
                                 int(pallet_center_x), int(pallet_center_y), round(pallet_angle, 2))

            # 步骤2.5: 计算木托盘顶面的深度值和像素比例
            # 创建托盘区域的mask
            pallet_mask = np.zeros((imgH, imgW), dtype=np.uint8)
            cv2.fillPoly(pallet_mask, [pallet_contour], 255)

            # 在托盘区域内提取深度值
            pallet_depths = np_depth[pallet_mask > 0]
            pallet_depths = pallet_depths[(pallet_depths > (areaDepth - 200)) & (pallet_depths < (areaDepth + 50))]

            if len(pallet_depths) == 0:
                config.log.logger.warning("[WoodenPallet] 无法获取托盘顶面深度值")
                return False, None

            # 使用中位数作为托盘顶面深度值（更鲁棒）
            pallet_depth_median = int(np.median(pallet_depths))
            pallet_depth_mean = int(np.mean(pallet_depths))

            config.log.logger.info("[WoodenPallet] 托盘顶面深度 - 中位数: %s mm, 平均值: %s mm, 样本数: %s",
                                 pallet_depth_median, pallet_depth_mean, len(pallet_depths))

            # 计算10cm对应的像素长度
            # 目标：在托盘顶面深度（中位数）下，计算XY平面上10cm对应的像素距离
            # 使用相机内参公式：pixels = (physical_length * focal_length) / depth
            pixels_per_10cm, mm_per_pixel = self._calculate_pixel_ratio_at_depth(pallet_depth_median)

            config.log.logger.info("[WoodenPallet] 最终比例 - 深度%smm时, XY平面10cm = %s px, 每像素 = %.2f mm",
                                 pallet_depth_median, pixels_per_10cm, mm_per_pixel)

            # 步骤3: 寻找托盘内的孔洞轮廓
            # 创建托盘mask
            pallet_mask = np.zeros((imgH, imgW), dtype=np.uint8)
            cv2.fillPoly(pallet_mask, [pallet_contour], 255)

            # 在托盘区域内寻找孔洞（使用RETR_TREE找到内部轮廓）
            contours_pallet, _ = cv2.findContours(binary, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)

            hole_contours = []
            hole_angles = []
            hole_short_edges = []  # 存储所有孔洞的短边长度

            for i, cnt in enumerate(contours_pallet):
                # 过滤掉托盘外轮廓和太小的轮廓
                area = cv2.contourArea(cnt)
                if area < 500 or area > 50000:
                    continue

                # 检查是否在托盘轮廓内
                M = cv2.moments(cnt)
                if M['m00'] == 0:
                    continue
                cx = int(M['m10'] / M['m00'])
                cy = int(M['m01'] / M['m00'])

                if cv2.pointPolygonTest(pallet_contour, (cx, cy), False) < 0:
                    continue

                # 计算孔洞的角度（确保是长边角度）
                hole_rect = cv2.minAreaRect(cnt)
                hole_w, hole_h = hole_rect[1]
                hole_angle_raw = hole_rect[2]

                # 确保hole_w是长边，hole_h是短边
                # minAreaRect返回的angle是指向width边的角度（范围[-90, 90]）
                # 我们需要计算长边的角度
                if hole_w >= hole_h:
                    # width已经是长边，angle就是长边角度
                    hole_angle_long_edge = hole_angle_raw
                    hole_short_edge = hole_h  # 短边是height
                else:
                    # height是长边，长边角度 = angle + 90
                    hole_angle_long_edge = hole_angle_raw + 90
                    hole_short_edge = hole_w  # 短边是width

                # 规范化长边角度到 [-90, 90] 范围
                if hole_angle_long_edge > 90:
                    hole_angle_long_edge -= 180
                elif hole_angle_long_edge < -90:
                    hole_angle_long_edge += 180

                # 再次规范化确保角度一致
                if hole_angle_long_edge > 90:
                    hole_angle_long_edge -= 180
                elif hole_angle_long_edge < -90:
                    hole_angle_long_edge += 180

                hole_contours.append({
                    'contour': cnt,
                    'center': (cx, cy),
                    'angle': hole_angle_long_edge,
                    'rect': hole_rect,
                    'width': hole_w,  # 保存原始尺寸
                    'height': hole_h,
                    'short_edge': hole_short_edge  # 保存短边长度
                })
                hole_angles.append(hole_angle_long_edge)
                hole_short_edges.append(hole_short_edge)  # 收集短边长度

                config.log.logger.debug("[WoodenPallet] 孔洞 %s - 中心:(%s,%s), 尺寸:%.1fx%.1f, 长边角度:%.1f°, 短边:%.1fpx",
                                     len(hole_contours), cx, cy, hole_w, hole_h, hole_angle_long_edge, hole_short_edge)

            config.log.logger.info("[WoodenPallet] 检测到 %s 个孔洞", len(hole_contours))

            if len(hole_contours) < 2:
                config.log.logger.warning("[WoodenPallet] 孔洞数量不足")
                return False, None

            # 步骤4: 通过角度对比确定托盘角度（2选1）
            # 托盘有两个可能的角度：angle 和 angle+90（或 angle-90）
            pallet_angle_option1 = pallet_angle
            pallet_angle_option2 = pallet_angle + 90 if pallet_angle >= 0 else pallet_angle - 90
            if pallet_angle_option2 > 90:
                pallet_angle_option2 -= 180
            elif pallet_angle_option2 < -90:
                pallet_angle_option2 += 180

            config.log.logger.info("[WoodenPallet] 托盘角度选项 - 选项1: %.2f°, 选项2: %.2f°",
                                 pallet_angle_option1, pallet_angle_option2)

            # 计算孔洞角度与两个托盘角度选项的匹配度
            # 关键：考虑角度的周期性，90°和-90°是同一方向
            diff1 = 0
            diff2 = 0
            count1 = 0
            count2 = 0

            for ha in hole_angles:
                # 计算与选项1的最小角度差（考虑周期性）
                diff_to_option1 = abs(ha - pallet_angle_option1)
                diff_to_option1 = min(diff_to_option1, 180 - diff_to_option1)  # 处理周期性

                # 计算与选项2的最小角度差（考虑周期性）
                diff_to_option2 = abs(ha - pallet_angle_option2)
                diff_to_option2 = min(diff_to_option2, 180 - diff_to_option2)  # 处理周期性

                # 统计哪个选项更接近（角度差小于45度）
                if diff_to_option1 < 45:
                    diff1 += diff_to_option1
                    count1 += 1
                if diff_to_option2 < 45:
                    diff2 += diff_to_option2
                    count2 += 1

            config.log.logger.info("[WoodenPallet] 角度匹配 - 选项1: %s个孔洞匹配, 总差异:%.2f; 选项2: %s个孔洞匹配, 总差异:%.2f",
                                 count1, diff1, count2, diff2)

            # 选择匹配度更高的角度（优先考虑匹配数量，再考虑总差异）
            if count1 > count2:
                final_pallet_angle = pallet_angle_option1
            elif count2 > count1:
                final_pallet_angle = pallet_angle_option2
            else:
                # 匹配数量相同时，选择总差异更小的
                if diff1 <= diff2:
                    final_pallet_angle = pallet_angle_option1
                else:
                    final_pallet_angle = pallet_angle_option2

            config.log.logger.info("[WoodenPallet] 最终托盘角度: %s° (选项1: %s个匹配, 选项2: %s个匹配)",
                                 round(final_pallet_angle, 2), count1, count2)

            # 计算孔洞短边长度的中位数
            hole_short_edge_median = np.median(hole_short_edges)
            config.log.logger.info("[WoodenPallet] 孔洞短边长度统计 - 个数: %s, 中位数: %.2f px, 最小: %.2f px, 最大: %.2f px",
                                 len(hole_short_edges), hole_short_edge_median,
                                 min(hole_short_edges), max(hole_short_edges))

            # 步骤5: 计算抓取点
            # 计算所有孔洞中心到托盘短边的垂足
            # 托盘角度是长边方向，短边方向是长边旋转90度
            # 垂足：孔洞中心点投影到托盘短边方向上的点
            foot_points = []
            if final_pallet_angle >=0:
                short_edge_angle = -90 + final_pallet_angle
            else:
                short_edge_angle = 90 + final_pallet_angle
            # 计算短边方向（长边方向 + 90度）
            short_edge_rad = math.radians(short_edge_angle)  # 短边方向（弧度）
            config.log.logger.info("[WoodenPallet] short_edge_angle: %s° final_pallet_angle: %s°",
                                 round(short_edge_angle, 2), round(final_pallet_angle, 2))
            for hole in hole_contours:
                hx, hy = hole['center']

                # 计算孔洞中心到托盘中心的向量
                dx = hx - pallet_center_x
                dy = hy - pallet_center_y

                # 将孔洞中心投影到托盘短边方向（得到沿短边的位置）
                projection_along_short_edge = dx * math.cos(short_edge_rad) + dy * math.sin(short_edge_rad)

                # 垂足坐标 = 托盘中心 + 沿短边方向的投影
                foot_x = pallet_center_x + projection_along_short_edge * math.cos(short_edge_rad)
                foot_y = pallet_center_y + projection_along_short_edge * math.sin(short_edge_rad)

                # 垂足到托盘中心的距离（沿短边方向）
                foot_distance = abs(projection_along_short_edge)

                foot_points.append({
                    'foot': (foot_x, foot_y),
                    'hole_center': (hx, hy),
                    'distance': foot_distance
                })
            #pixels_per_10cm
            
            # 步骤6: 寻找满足距离范围的垂足对
            #hole_short_edge_median
            hole_distance_range = (int(1.1*pixels_per_10cm), int(1.7*pixels_per_10cm))  # 可配置参数
            valid_pairs = []

            for i in range(len(foot_points)):
                for j in range(i + 1, len(foot_points)):
                    dist_between_feet = math.sqrt(
                        (foot_points[i]['foot'][0] - foot_points[j]['foot'][0]) ** 2 +
                        (foot_points[i]['foot'][1] - foot_points[j]['foot'][1]) ** 2
                    )

                    if hole_distance_range[0] > dist_between_feet - hole_short_edge_median and hole_distance_range[1] < dist_between_feet + hole_short_edge_median:
                        # 计算这对垂足的中心点到托盘中心的距离
                        pair_center_x = (foot_points[i]['foot'][0] + foot_points[j]['foot'][0]) / 2
                        pair_center_y = (foot_points[i]['foot'][1] + foot_points[j]['foot'][1]) / 2
                        dist_to_pallet_center = math.sqrt(
                            (pair_center_x - pallet_center_x) ** 2 +
                            (pair_center_y - pallet_center_y) ** 2
                        )

                        valid_pairs.append({
                            'foot1': foot_points[i]['foot'],
                            'foot2': foot_points[j]['foot'],
                            'pair_center': (pair_center_x, pair_center_y),
                            'dist_to_center': dist_to_pallet_center,
                            'foot_distance': dist_between_feet
                        })

            if len(valid_pairs) == 0:
                config.log.logger.warning("[WoodenPallet] 未找到满足条件的垂足对")
                return False, None

            # 选择距离托盘中心最近的那对垂足
            best_pair = min(valid_pairs, key=lambda p: p['dist_to_center'])
            grab_point_img_x, grab_point_img_y = best_pair['pair_center']

            config.log.logger.info("[WoodenPallet] 找到抓取点: (%s, %s), 距离中心: %s",
                                 int(grab_point_img_x), int(grab_point_img_y),
                                 round(best_pair['dist_to_center'], 2))

            # 步骤7: 将图像坐标转换为3D坐标 pallet_depth_median
            pallet_3d = self.depth2xyz(int(pallet_center_x), int(pallet_center_y), pallet_depth_median)

            grab_3d = self.depth2xyz(int(grab_point_img_x), int(grab_point_img_y), pallet_depth_median)

            midX, midY, midZ = pallet_3d
            grabX, grabY, grabZ= grab_3d

            # 步骤8: 绘制结果
            result_img = mat_color.copy()

            # 绘制托盘轮廓
            cv2.drawContours(result_img, [pallet_contour], 0, (0, 255, 0), 2)

            # 绘制托盘中心
            cv2.circle(result_img, (int(pallet_center_x), int(pallet_center_y)), 5, (255, 0, 0), -1)
            cv2.putText(result_img, f"Pallet Center", (int(pallet_center_x) + 10, int(pallet_center_y) - 10),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 2)
            cv2.putText(result_img, f"Angle: {round(final_pallet_angle, 1)}",
                       (int(pallet_center_x) + 10, int(pallet_center_y) + 10),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 2)

            # 绘制抓取点
            cv2.circle(result_img, (int(grab_point_img_x), int(grab_point_img_y)), 5, (0, 0, 255), -1)
            cv2.putText(result_img, f"Grab Point", (int(grab_point_img_x) + 10, int(grab_point_img_y) + 50),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)
            cv2.putText(result_img, f"Angle: {round(final_pallet_angle, 1)}",
                       (int(grab_point_img_x) + 10, int(grab_point_img_y) + 70),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)

            # 绘制孔洞轮廓
            for hole in hole_contours:
                cv2.drawContours(result_img, [hole['contour']], 0, (255, 0, 255), 1)

            # 绘制所有孔洞中心到垂足的连线
            for fp in foot_points:
                hole_center = fp['hole_center']
                foot_point = fp['foot']

                # 绘制孔洞中心（紫色小圆点）
                cv2.circle(result_img, (int(hole_center[0]), int(hole_center[1])), 2, (255, 0, 255), -1)

                # 绘制垂足（青色小圆点）
                cv2.circle(result_img, (int(foot_point[0]), int(foot_point[1])), 2, (255, 255, 0), -1)

                # 绘制从孔洞中心到垂足的连线（青色细线）
                cv2.line(result_img,
                        (int(hole_center[0]), int(hole_center[1])),
                        (int(foot_point[0]), int(foot_point[1])),
                        (255, 255, 0), 1)

            # 绘制托盘长边方向线（经过托盘中心，沿长边方向，与孔洞长边平行）
            line_length = 150
            long_edge_rad = math.radians(final_pallet_angle)  # 长边方向
            long_edge_x1 = int(pallet_center_x - line_length * math.cos(long_edge_rad))
            long_edge_y1 = int(pallet_center_y - line_length * math.sin(long_edge_rad))
            long_edge_x2 = int(pallet_center_x + line_length * math.cos(long_edge_rad))
            long_edge_y2 = int(pallet_center_y + line_length * math.sin(long_edge_rad))
            cv2.line(result_img, (long_edge_x1, long_edge_y1), (long_edge_x2, long_edge_y2), (255, 0, 0), 1)

            # 绘制托盘短边方向线（经过托盘中心，沿短边方向，垂足投影方向，与孔洞长边垂直）
            short_edge_x1 = int(pallet_center_x - line_length * math.cos(short_edge_rad))
            short_edge_y1 = int(pallet_center_y - line_length * math.sin(short_edge_rad))
            short_edge_x2 = int(pallet_center_x + line_length * math.cos(short_edge_rad))
            short_edge_y2 = int(pallet_center_y + line_length * math.sin(short_edge_rad))
            cv2.line(result_img, (short_edge_x1, short_edge_y1), (short_edge_x2, short_edge_y2), (0, 255, 255), 2)

            # 绘制最佳垂足对和连线（黄色粗线，突出显示）
            cv2.line(result_img,
                    (int(best_pair['foot1'][0]), int(best_pair['foot1'][1])),
                    (int(best_pair['foot2'][0]), int(best_pair['foot2'][1])),
                    (0, 255, 255), 3)
            cv2.circle(result_img, (int(best_pair['foot1'][0]), int(best_pair['foot1'][1])), 5, (0, 255, 255), -1)
            cv2.circle(result_img, (int(best_pair['foot2'][0]), int(best_pair['foot2'][1])), 5, (0, 255, 255), -1)

            # 显示结果
            if config.params.get('DEBUG_SHOW_IMG', False):
                cv2.imshow("Wooden Pallet Detection", result_img)
                cv2.waitKey(1)

            # 返回结果
            mid_point = [int(midX), int(midY), int(midZ), round(final_pallet_angle, 2)]
            grab_point = [int(grabX), int(grabY), int(grabZ), round(final_pallet_angle, 2)]
            #width = int(max(pallet_width, pallet_height))

            config.log.logger.info("[WoodenPallet] 检测成功 - 中心: [%s, %s, %s, %s], 抓取点: [%s, %s, %s, %s]",
                                 mid_point[0], mid_point[1], mid_point[2], mid_point[3],
                                 grab_point[0], grab_point[1], grab_point[2], grab_point[3])

            return True, (mid_point, grab_point)

        except Exception as e:
            config.log.logger.error("[WoodenPallet] 检测失败: %s", e)
            import traceback
            config.log.logger.debug(traceback.format_exc())
            return False, None

    def task_box(self, np_depth, mat_color): #检测
        try:
            startTime = time.time()

            ret, code_result = self.task_qrcode(np_depth,mat_color)
            if ret is False:
                return False, None
            
            coordinate = {
                         "id": code_result[0][0],
                         "x": code_result[0][1],
                         "y": code_result[0][2],
                         "z": code_result[0][3],
                         "cx": code_result[0][4],
                         "cy": code_result[0][5],
                         "w": self.task["task"]["width"],
                         "l": self.task["task"]["length"],
                         "h": self.task["task"]["height"],
                         "Number": self.task["task"]["Number"]
                         }
            
            box_results = []
            #mat_color = cv2.imread("./test_1.png")
            self.pinhole_camera_intrinsic = o3d.camera.PinholeCameraIntrinsic(
                        self.img_w, self.img_h, self.depth_calib_intr[0], self.depth_calib_intr[4], self.depth_calib_intr[2], self.depth_calib_intr[5])
            box_coordinates = []
            addx = 24
            addy = 100
            for i in range(4):
                box_x = coordinate['x'] - self.task["task"]["height"] / 2 - i * self.task["task"]["height"] - addx
                box_y = coordinate['y']
                box_z = coordinate['z']
                tl_pt, br_pt = self.get_box_draw_rect(box_x, box_y, box_z, coordinate['h'], coordinate['w'])
                element = {
                    'id': i+1,
                    'loc': 0,#0:未放置，1：已放置
                    'x':box_x, 
                    'y':box_y, 
                    'z':box_z, 
                    'w':coordinate['h'], 
                    'l':coordinate['w'], 
                    'tl_pt':tl_pt, 
                    'br_pt':br_pt, 
                    'ptcnt':0
                    }
                box_coordinates.append(element)
            img_depth = o3d.geometry.Image(np_depth)
            img_color = o3d.geometry.Image(mat_color)
            rgbd = o3d.geometry.RGBDImage.create_from_color_and_depth(img_color, img_depth,depth_trunc=4.1)
            # 创建pcd
            pcd = o3d.geometry.PointCloud.create_from_rgbd_image(rgbd,self.pinhole_camera_intrinsic)#,depth_trunc=5.0
            points = np.asarray(pcd.points)
            location_grid = []
            min_bound = [(coordinate['x'] - addx - coordinate['h']*4.5 ) / 1000, (coordinate['y'] - coordinate['w'] / 2 - addy) / 1000, (coordinate['z'] - coordinate['l'] * 0.5) / 1000]
            max_bound = [(coordinate['x'] - addx ) / 1000, (coordinate['y'] + coordinate['w'] + addy) / 1000, (coordinate['z'] + coordinate['l'] * 2 + addy) / 1000]
            cropped_indice = np.where(((points >= min_bound) & (points <= max_bound)).all(axis=1))[0]
            pcd = pcd.select_by_index(cropped_indice)
            points = np.asarray(pcd.points)       
            min_bounds = np.array([[element['x']/1000 - coordinate['h']/4/1000, element['y']/1000 - (coordinate['w']/2 + addy)/1000, element['z']/1000 - coordinate['l'] * 0.5 / 1000] for element in box_coordinates])
            max_bounds = np.array([[element['x']/1000 + coordinate['h']/4/1000, element['y']/1000 + (coordinate['w']/2 + addy)/1000, element['z']/1000 + coordinate['l'] * 2 / 1000 + addy/1000] for element in box_coordinates])
            obbs = []
            for i, element in enumerate(box_coordinates):
                min_bound = min_bounds[i]
                max_bound = max_bounds[i]
                cropped_indices = np.where(((points >= min_bound) & (points <= max_bound)).all(axis=1))[0]
                cropped_point_cloud = pcd.select_by_index(cropped_indices)
                #o3d.visualization.draw_geometries([cropped_point_cloud])
                nb_neighbors = 20  # 指定邻居点的数量
                std_ratio = 1.5  # 标准偏差比率
                voxel_size = 0.002  # 体素大小，单位与点云数据单位一致
                cleaned_pcd = cropped_point_cloud.voxel_down_sample(voxel_size)
                cleaned_pcd, ind = cleaned_pcd.remove_statistical_outlier(nb_neighbors, std_ratio)
                # 计算法线后过滤异常方向
                cleaned_pcd.estimate_normals()
                normals = np.asarray(cleaned_pcd.normals)
                z_components = normals[:,2]
                valid_mask = np.abs(z_components) > 0.7  # 假设主要表面法线垂直
                cleaned_pcd = cleaned_pcd.select_by_index(np.where(valid_mask)[0])
                max_plane = None
                max_plane_size = 0
                inlier_cloud = None
                # RANSAC平面分割
                if len(cleaned_pcd.points) > 10:  # 确保有足够点
                    plane_model, inliers = cleaned_pcd.segment_plane(
                        distance_threshold=0.01, 
                        ransac_n=3, 
                        num_iterations=1000
                    )
                    inlier_cloud = cleaned_pcd.select_by_index(inliers)
                    #o3d.visualization.draw_geometries([inlier_cloud])
                    planes, remaining_pcd = self.segment_plane_instances(
                        inlier_cloud,
                        distance_threshold=0.01,
                        cluster_eps=0.02,      # 3cm邻域半径（确保分离5cm的平面）
                        instance_gap=0.03      # 5cm间距阈值
                    )
                    if planes is None:
                        config.log.logger.warning("未找到平面planes")
                        continue
                    # 可视化结果（为不同平面赋予颜色）
                    colors = [[1,0,0], [0,1,0], [0,0,1], [1,1,0]]
                    geometries = []

                    # 更新最大平面
                    


                    for j, plane in enumerate(planes):
                        plane_pcd = plane["point_cloud"]
                        plane_pcd.paint_uniform_color(colors[j % len(colors)])
                        current_size = len(plane_pcd.points)
                        if current_size > max_plane_size:
                            max_plane_size = current_size
                            max_plane = plane_pcd
                        geometries.append(plane_pcd)

                    if max_plane is not None:                       
                        config.log.logger.info("最大平面点数: %s", max_plane_size)
                        #o3d.visualization.draw_geometries([max_plane])
                    else:
                        config.log.logger.warning("未找到有效平面")
                        continue
                        
                    # 添加剩余点云（灰色）
                    #remaining_pcd.paint_uniform_color([0.5, 0.5, 0.5])
                    #geometries.append(remaining_pcd)
                    
                    # 显示所有平面和剩余点云
                    #o3d.visualization.draw_geometries(geometries)
                    
                    inlier_cloud = max_plane
                else:
                    config.log.logger.warning("未找到有效平面inlier_cloud")
                    continue
                if inlier_cloud is None:
                    config.log.logger.warning("未找到有效平面inlier_cloud")
                    continue
                else:
                    cleaned_pcd = inlier_cloud

                if len(cleaned_pcd.points)<= 10:
                    continue

                obb = cleaned_pcd.get_axis_aligned_bounding_box()
                if obb is not None:
                    obb.color = (1, 0, 0)
                    obbs.append(obb)

                    num_points_in_cropped_region = len(cropped_point_cloud.points)
                    box_coordinates[i]['x'] = int(obb.get_center()[0] * 1000)
                    box_coordinates[i]['y'] = int(obb.get_center()[1] * 1000)
                    box_coordinates[i]['z'] = int(obb.min_bound[2] * 1000)
                    if box_coordinates[i]['z'] > (coordinate['z'] + coordinate['l']):
                        if box_coordinates[i]['z'] < (coordinate['z'] + coordinate['l'] * 2):
                            box_coordinates[i]['loc'] = 2                        
                    else:
                        box_coordinates[i]['loc'] = 1
                    box_l = int(obb.get_extent()[1] * 1000)
                    if abs(box_l - box_coordinates[i]['l']) > 30:
                        box_coordinates[i]['l'] = box_l    
                    #element['ptcnt'] += num_points_in_cropped_region
                    tl_pt, br_pt = self.get_box_draw_rect(box_coordinates[i]['x'], box_coordinates[i]['y'], box_coordinates[i]['z'], self.task["task"]["height"], self.task["task"]["width"])
                    box_coordinates[i]['tl_pt'] = tl_pt
                    box_coordinates[i]['br_pt'] = br_pt
                    #location_grid.append(element)
                    #o3d.visualization.draw_geometries([pcd] + obbs)
            endTime = time.time()
            #o3d.visualization.draw_geometries([pcd] + obbs)
            #endTime = time.time()
            config.log.logger.info("程序运行时间：%s 秒", round(endTime - startTime, 2))
            box_loc = box_coordinates[0]['loc']
            box_results = []
            if box_loc != 0:
                for box in box_coordinates:
                    if box['loc'] == box_loc:
                        box_results.append(box)
                    else:
                        break
            else:
                box_results = []
            return True, [code_result[0],box_results]
        
        except Exception as e:
            config.log.logger.error("Error task_placementLocation: %s", e)
            return False, None

    def segment_plane_instances(self, pcd, distance_threshold=0.005, ransac_n=3, 
                            num_iterations=1000, min_plane_points=2000,
                            cluster_eps=0.03, cluster_min_points=50,
                            instance_gap=0.05):
        remaining_pcd = pcd
        planes = []
        
        while True:
            # 1. RANSAC平面分割
            plane_model, inliers = remaining_pcd.segment_plane(
                distance_threshold=distance_threshold,
                ransac_n=ransac_n,
                num_iterations=num_iterations
            )
            
            if len(inliers) < min_plane_points:
                break
            
            current_plane = remaining_pcd.select_by_index(inliers)
            
            # 2. 空间聚类分离实例
            labels = np.array(current_plane.cluster_dbscan(
                eps=cluster_eps, 
                min_points=cluster_min_points
            ))
            
            # 3. 实例分离校验
            unique_labels = [l for l in set(labels) if l != -1]
            instances = []
            for label in unique_labels:
                cluster_indices = np.where(labels == label)[0]
                if len(cluster_indices) < cluster_min_points:
                    continue
                cluster_pcd = current_plane.select_by_index(cluster_indices)
                
                # 计算实例的凸包或边界框
                points = np.asarray(cluster_pcd.points)
                hull = ConvexHull(points[:, :2])  # 投影到XY平面（假设平面近似水平）
                
                # 保存实例信息：凸包顶点、点云、平面方程
                instances.append({
                    "hull_vertices": points[hull.vertices, :2],
                    "point_cloud": cluster_pcd,
                    "plane_model": plane_model
                })
            
            # 4. 合并过近的实例（可选）
            filtered_instances = []
            for instance in instances:
                add_as_new = True
                for existing in filtered_instances:
                    # 计算两个凸包的最小距离
                    min_dist = np.min(np.linalg.norm(
                        instance["hull_vertices"][:, None] - existing["hull_vertices"], 
                        axis=2
                    ))
                    if min_dist < instance_gap:
                        add_as_new = False
                        break
                if add_as_new:
                    filtered_instances.append(instance)
            
            # 保存最终实例
            for instance in filtered_instances:
                planes.append(instance)
            
            # 从剩余点云中移除当前平面所有点
            remaining_pcd = remaining_pcd.select_by_index(inliers, invert=True)
            if len(remaining_pcd.points) == 0:
                break
        
        return planes, remaining_pcd

    def task_box_old(self, np_depth, mat_color): #检测
        try:
            box_results = []
            #mat_color = cv2.imread("./test_1.png")
            output, results = self.task_box_process(mat_color, np_depth, config.box_model)
            if results is not None:                 
                #x,y,z,a,px,py,w,l
                minz = 4000
                # for result in results:
                #     x,y,z,a,px,py,w,l = result
                #     if minz > z:
                #         minz = z
                #     w_mm, l_mm = self.get_box_wl(result)
                #     box_results.append([x,y,z,a,l_mm,w_mm])

                zmin = min(result[2] for result in results)

                threshold = zmin + 0.5 * self.task["task"]["height"]  # 假设h已定义

                # 第三步：筛选出满足条件（z值不大于阈值）的result
                filtered_results = [
                    result for result in results 
                    if result[2] <= threshold
                ]
                for result in filtered_results:
                    x, y, z, a, px, py, w, l = result
                    w_mm, l_mm = self.get_box_wl(result)
                    box_results.append([x,y,z,a,l_mm,w_mm])
                    label = f"w:{w_mm},l:{l_mm}"  # 格式化数值，保留两位小数
                    try:
                        cv2.putText(mat_color, label, (int(px)-60, int(py)+40), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2)
                    except:
                        pass
                #cv2.imshow("box"+self.id, mat_color)
                #cv2.waitKey(1)
                return True,box_results,mat_color
            else:
                return False, None, None
        except Exception as e:
            config.log.logger.error("Error task_box: %s", e)
            return False, None, None

    def get_box_wl(self, box):
        x,y,z,a,px,py,w,l = box
        pl = self.depth2xyz(-l/2, 0, z)
        pr = self.depth2xyz(l/2, 0, z)
        l_mm = int(self.pt_distance(pl, pr))
        w_mm = int(l_mm * w / l)
        return w_mm, l_mm

    def _detect_cylindrical_object(self, color_image, np_depth, config_key, diameter_key, task_name):
        """
        通用圆柱体检测方法（用于 grabPVC 和 locateCore）

        Args:
            color_image: 彩色图像
            np_depth: 深度图
            config_key: 配置键 (GRAB_PVC 或 LOCATE_CORE)
            diameter_key: 直径配置键 (pvc_diameter 或 core_diameter)
            task_name: 任务名称（用于日志）

        Returns:
            (success: bool, result: dict) - result包含 {x, y, z, w}
        """
        try:
            config.log.logger.info(f"{task_name} 任务开始, camera:{self.id}")

            # 读取配置参数
            pallet_cfg = config.params.get('camera', {}).get('pallet_center', {}).get(config_key, {})
            x_min = pallet_cfg.get('x_min', -500)
            x_max = pallet_cfg.get('x_max', 500)
            y_min = pallet_cfg.get('y_min', -200)
            y_max = pallet_cfg.get('y_max', 200)
            z_min = pallet_cfg.get('z_min', 600)
            z_max = pallet_cfg.get('z_max', 3000)
            diameter_min = pallet_cfg.get(f'{diameter_key}_min', 20)
            diameter_max = pallet_cfg.get(f'{diameter_key}_max', 60)

            

            # 步骤1: 第一阶段XYZ三维空间滤波（粗筛选）
            height, width = np_depth.shape
            fx, _, cx, _, fy, cy = self.depth_calib_intr

            # 创建像素坐标网格
            u_coords, v_coords = np.meshgrid(np.arange(width), np.arange(height))

            # 深度范围滤波
            depth_mask = (np_depth >= z_min) & (np_depth <= z_max)
            if not np.any(depth_mask):
                config.log.logger.warning(f"{task_name} 深度范围内无有效点")
                return False, None

            # 批量转换像素坐标到3D坐标（仅对有效深度点）
            valid_depths = np_depth[depth_mask]
            valid_u = u_coords[depth_mask]
            valid_v = v_coords[depth_mask]

            x_3d = (valid_u - cx) * valid_depths / fx
            y_3d = (valid_v - cy) * valid_depths / fy
            z_3d = valid_depths

            # XYZ范围滤波
            xyz_mask = (x_3d >= x_min) & (x_3d <= x_max) & \
                       (y_3d >= y_min) & (y_3d <= y_max)

            # 获取第一阶段滤波后的深度值
            stage1_depths = z_3d[xyz_mask]
            if len(stage1_depths) < 100:
                config.log.logger.warning(f"{task_name} 第一阶段滤波后点数量过少, count: {len(stage1_depths)}")
                if config_key == "LOCATE_CORE" or config_key == "LOCATE_CORE_RIGHT": #if config_key == "LOCATE_CORE" or config_key == "LOCATE_CORE_RIGHT":
                    self.err_id = 3002
                elif config_key == "GRAB_PVC":
                    self.err_id = 1002
                return False, None

            config.log.logger.debug(f"{task_name} 第一阶段滤波后点数量, count: {len(stage1_depths)}")

            # 步骤2: 分位数滤波确定代表性深度
            stage1_depths_sorted = np.sort(stage1_depths)
            # 取 10%-20% 分位数范围
            q_low_idx = int(len(stage1_depths_sorted) * 0.1)
            q_high_idx = int(len(stage1_depths_sorted) * 0.2)
            config.log.logger.debug(f"{task_name} 分位数索引, q_low: {q_low_idx}, q_high: {q_high_idx}")

            if q_high_idx > q_low_idx:
                representative_depth = np.median(stage1_depths_sorted[q_low_idx:q_high_idx])
            else:
                representative_depth = np.median(stage1_depths_sorted)

            config.log.logger.info(f"{task_name} 代表性深度, depth: {representative_depth:.1f}mm")

            # 步骤3: 第二阶段XYZ三维空间滤波（精筛选，深度范围 ±60mm）
            depth_range = 60
            refined_z_min = representative_depth - depth_range
            refined_z_max = representative_depth + depth_range

            # 使用新的深度范围进行滤波
            refined_depth_mask = (np_depth >= refined_z_min) & (np_depth <= refined_z_max) & depth_mask
            if not np.any(refined_depth_mask):
                config.log.logger.warning(f"{task_name} 精选深度范围内无有效点, range: {refined_z_min:.1f}-{refined_z_max:.1f}mm")
                return False, None

            # 批量转换像素坐标到3D坐标
            refined_depths = np_depth[refined_depth_mask]
            refined_u = u_coords[refined_depth_mask]
            refined_v = v_coords[refined_depth_mask]

            refined_x_3d = (refined_u - cx) * refined_depths / fx
            refined_y_3d = (refined_v - cy) * refined_depths / fy
            refined_z_3d = refined_depths

            # XYZ范围滤波
            refined_xyz_mask = (refined_x_3d >= x_min) & (refined_x_3d <= x_max) & \
                               (refined_y_3d >= y_min) & (refined_y_3d <= y_max)

            # 创建二值图像
            binary_img = np.zeros((height, width), dtype=np.uint8)
            # 将满足条件的点投影回2D
            refined_coords = np.where(refined_depth_mask)
            filtered_u = refined_coords[1][refined_xyz_mask]
            filtered_v = refined_coords[0][refined_xyz_mask]
            binary_img[filtered_v, filtered_u] = 255

            filtered_points = len(filtered_u)
            config.log.logger.debug(f"{task_name} 第二阶段滤波后点数量, count: {filtered_points}")

            if filtered_points < 50:
                config.log.logger.warning(f"{task_name} 第二阶段滤波后点数量过少, count: {filtered_points}")
                if config_key == "LOCATE_CORE" or config_key == "LOCATE_CORE_RIGHT": #if config_key == "LOCATE_CORE" or config_key == "LOCATE_CORE_RIGHT":
                    self.err_id = 3002
                elif config_key == "GRAB_PVC":
                    self.err_id = 1002
                    
                return False, None

            if config.params.get('DEBUG_SHOW_IMG', False):
                cv2.imshow("binary_img"+self.id, binary_img)
                cv2.waitKey(1)

            # 步骤4: 轮廓检测
            contours, _ = cv2.findContours(binary_img, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            config.log.logger.debug(f"{task_name} 候选轮廓数量, count: {len(contours)}")

            if len(contours) == 0:
                config.log.logger.warning(f"{task_name} 未检测到轮廓")
                return False, None

            # 步骤5: 处理最大轮廓
            max_contour = max(contours, key=cv2.contourArea)
            contour_area = cv2.contourArea(max_contour)
            config.log.logger.debug(f"{task_name} 最大轮廓面积, area: {contour_area}")

            # 获取最小外接旋转矩形
            rect = cv2.minAreaRect(max_contour)
            size, angle = rect[1], rect[2]
            w_px, h_px = size

            # 确定短边（直径方向）
            short_edge_px = min(w_px, h_px)

            # 创建轮廓掩码，获取轮廓内部的深度值
            contour_mask = np.zeros((height, width), dtype=np.uint8)
            cv2.fillPoly(contour_mask, [max_contour], 255)

            # 获取轮廓内部的有效深度值（向量化提取）
            masked_depths = np_depth[contour_mask > 0]
            # 使用精选深度范围进行滤波
            contour_valid_depths = masked_depths[(masked_depths >= refined_z_min) & (masked_depths <= refined_z_max)]

            if len(contour_valid_depths) == 0:
                config.log.logger.warning(f"{task_name} 轮廓内精选深度范围内无有效值")
                return False, None

            # 使用代表性深度计算直径
            diameter_mm = short_edge_px * representative_depth / fx

            config.log.logger.debug(f"{task_name} 计算直径: diameter_mm={diameter_mm:.1f}")

            # 根据直径筛选
            if not (diameter_min <= diameter_mm <= diameter_max):
                config.log.logger.warning(f"{task_name} 直径不符合条件: diameter={diameter_mm:.1f}mm, min={diameter_min}mm, max={diameter_max}mm")
                return False, None

            # 调整角度：OpenCV的angle是-90到90度，0度是水平向右
            # 将角度转换为0-360度范围，0度=X轴正向，逆时针为正
            if angle < -45:
                angle = 90 + angle
            elif angle > 45:
                angle = -90 + angle
            w_deg = float(angle)

            # 步骤6: 将中心点像素坐标转换为3D坐标
            center_u, center_v = int(rect[0][0]), int(rect[0][1])
            if config_key == "LOCATE_CORE" or config_key == "LOCATE_CORE_RIGHT":
                ret, point = self._calculate_left_edge_center(rect)
                if ret == False:
                    config.log.logger.warning(f"{task_name} 未找到短边")
                    return False, None
                center_u, center_v = point
            if not (0 <= center_v < height and 0 <= center_u < width):
                config.log.logger.error(f"{task_name} 中心点坐标超出图像范围")
                return False, None

            # 使用轮廓内的代表性深度值（已考虑圆柱面曲率）
            # 像素坐标转3D坐标
            x_3d = (center_u - cx) * representative_depth / fx
            y_3d = (center_v - cy) * representative_depth / fy
            z_3d = representative_depth

            result = {
                'x': int(x_3d),
                'y': int(y_3d),
                'z': int(z_3d),
                'w': round(w_deg, 1)
            }

            config.log.logger.info(f"{task_name} 检测成功: x={result['x']}, y={result['y']}, z={result['z']}, w={result['w']}")
            return True, result

        except Exception as e:
            config.log.logger.error(f"{task_name} 任务执行失败, error: {str(e)}, camera: {self.id}")
            return False, None

    def _calculate_left_edge_center(self, rect):
        """
        计算旋转矩形的左侧边缘中心位置（X坐标较小的短边中点）

        Args:
            rect: cv2.minAreaRect 返回的旋转矩形

        Returns:
            (success: bool, result: dict) - result包含 {x, y, z}
        """
        try:
            # 获取旋转矩形的四个角点
            box = cv2.boxPoints(rect)
            box = np.int0(box)

            # 计算四条边的长度
            edges = []
            for i in range(4):
                p1 = box[i]
                p2 = box[(i + 1) % 4]
                length = np.linalg.norm(p2 - p1)
                edges.append({
                    'start': p1,
                    'end': p2,
                    'length': length,
                    'center': (p1 + p2) / 2
                })

            # 按长度排序，找出两条短边
            edges.sort(key=lambda x: x['length'])
            short_edges = edges[:2]
            if self.task["task"]["lr"] == 0:
            # 比较两条短边的中点X坐标，选择X坐标较小的
                left_edge = min(short_edges, key=lambda x: x['center'][0])
            else:
                left_edge = max(short_edges, key=lambda x: x['center'][0])

            # 计算左侧边缘中心的3D坐标
            center_pixel = left_edge['center']
            u, v = int(center_pixel[0]), int(center_pixel[1])

            return True, [u,v]

        except Exception as e:
            config.log.logger.error(f"计算左侧边缘中心失败: error={str(e)}")
            return False, None

    def task_grabPVC(self, color_image, np_depth):
        """
        检测PVC管并返回抓取中心点xyzw

        Args:
            color_image: 彩色图像
            np_depth: 深度图

        Returns:
            (success: bool, result: dict) - result包含 {x, y, z, w}
        """
        return self._detect_cylindrical_object(color_image, np_depth, 'GRAB_PVC', 'pvc_diameter', 'grabPVC')

    def task_bundlingPVC(
        self,
        color_image: np.ndarray,
        np_depth: np.ndarray,
    ) -> Tuple[bool, Optional[Dict[str, Any]]]:
        """识别布捆端面漏出的 PVC 管，并返回上下边缘中心像素点。

        Args:
            color_image: 当前彩色图像。
            np_depth: 当前深度图像，仅用于保持任务接口一致。

        Returns:
            识别成功时返回 ``(True, frame_result)``，其中 ``frame_result`` 包含
            `end_uv`、`contact_uv`、`target_z`、`rect_points`、`segment_points`
            等字段；失败时返回 ``(False, None)``。
        """
        try:
            del np_depth
            config.log.logger.info(f"🔍 bundlingPVC 任务开始, camera:{self.id}")
            bundling_cfg = config.params.get('camera', {}).get('pallet_center', {}).get('BUNDLING_PVC', {})
            task_cfg = self.task.get("task", {})
            bundle_diameter = float(task_cfg.get("diameter", 0))
            if bundle_diameter <= 0:
                self.err_id = 1002
                config.log.logger.warning(
                    f"🟡 bundlingPVC 布捆直径无效, camera:{self.id}, diameter:{bundle_diameter}"
                )
                return False, None

            if len(self.depth_calib_intr) < 6 or self.depth_calib_intr[0] == 0 or self.depth_calib_intr[4] == 0:
                self.err_id = 1002
                config.log.logger.error(f"🔴 bundlingPVC 深度内参无效, camera:{self.id}")
                return False, None

            target_z = compute_target_z(
                bundle_diameter,
                float(bundling_cfg.get('bundle_surface_distance', 800)),
                float(bundling_cfg.get('pvc_radius', 30)),
            )
            if target_z <= 0:
                self.err_id = 1002
                config.log.logger.warning(
                    f"🟡 bundlingPVC 计算得到的 z 非法, camera:{self.id}, target_z:{target_z}"
                )
                return False, None

            model = getattr(config, "pvc_model", config.box_model)
            boxes, segments, _ = model(
                color_image,
                conf_threshold=float(bundling_cfg.get('conf_threshold', 0.25)),
                iou_threshold=float(bundling_cfg.get('iou_threshold', 0.45)),
            )
            if len(segments) == 0:
                self.err_id = 1002
                config.log.logger.warning(f"🟡 bundlingPVC 未检测到分割结果, camera:{self.id}")
                return False, None

            image_height, image_width = color_image.shape[:2]
            image_center = np.array([image_width / 2.0, image_height / 2.0], dtype=np.float32)
            min_mask_area = float(bundling_cfg.get('min_mask_area', 200))
            enable_diameter_filter = bool(bundling_cfg.get('enable_diameter_filter', True))
            target_diameter_mm = float(bundling_cfg.get('pvc_diameter_target', 60))
            tolerance_mm = float(bundling_cfg.get('pvc_diameter_tolerance', 15))
            x_min = float(bundling_cfg.get('x_min', -800))
            x_max = float(bundling_cfg.get('x_max', 800))
            y_min = float(bundling_cfg.get('y_min', -800))
            y_max = float(bundling_cfg.get('y_max', 800))

            candidates = []
            for box, segment in zip(boxes, segments):
                segment_points = np.asarray(segment, dtype=np.float32)
                if segment_points.ndim != 2 or segment_points.shape[0] < 4:
                    continue

                mask_area = float(cv2.contourArea(segment_points))
                if mask_area < min_mask_area:
                    continue

                rect = cv2.minAreaRect(segment_points)
                short_edge_px = float(min(rect[1][0], rect[1][1]))
                diameter_ok, diameter_mm = is_rect_short_edge_diameter_valid(
                    short_edge_px=short_edge_px,
                    z_value=target_z,
                    intrinsics=self.depth_calib_intr,
                    target_diameter_mm=target_diameter_mm,
                    tolerance_mm=tolerance_mm,
                )
                if enable_diameter_filter and not diameter_ok:
                    config.log.logger.debug(
                        f"🟡 bundlingPVC 候选直径过滤未通过, camera:{self.id}, "
                        f"diameter:{diameter_mm:.1f}mm, target:{target_diameter_mm:.1f}±{tolerance_mm:.1f}mm"
                    )
                    continue

                center_u = int(round(rect[0][0]))
                center_v = int(round(rect[0][1]))
                if not (0 <= center_u < image_width and 0 <= center_v < image_height):
                    continue

                projected_center = project_pixel_with_fixed_z(
                    (center_u, center_v),
                    target_z,
                    self.depth_calib_intr,
                )
                if not (x_min <= projected_center["x"] <= x_max and y_min <= projected_center["y"] <= y_max):
                    continue

                confidence = float(box[4]) if len(box) > 4 else 0.0
                distance_to_center = float(
                    np.linalg.norm(np.asarray([center_u, center_v], dtype=np.float32) - image_center)
                )
                candidates.append(
                    {
                        "confidence": confidence,
                        "distance_to_center": distance_to_center,
                        "segment_points": segment_points,
                        "rect": rect,
                        "mask_area": mask_area,
                        "diameter_mm": diameter_mm,
                    }
                )

            if not candidates:
                self.err_id = 1002
                config.log.logger.warning(
                    f"🟡 bundlingPVC 没有满足条件的候选目标, camera:{self.id}"
                )
                return False, None

            best_candidate = sorted(
                candidates,
                key=lambda item: (-item["confidence"], item["distance_to_center"]),
            )[0]
            rect_points = cv2.boxPoints(best_candidate["rect"]).astype(np.float32)
            end_uv, contact_uv = compute_rect_edge_centers(rect_points)

            frame_result = {
                "end_uv": end_uv,
                "contact_uv": contact_uv,
                "target_z": target_z,
                "rect_points": rect_points.astype(np.int32).tolist(),
                "segment_points": best_candidate["segment_points"].astype(np.int32).tolist(),
                "confidence": round(float(best_candidate["confidence"]), 4),
                "mask_area": int(round(best_candidate["mask_area"])),
                "diameter_mm": round(float(best_candidate["diameter_mm"]), 1),
            }
            config.log.logger.info(
                f"🟢 bundlingPVC 单帧候选成功, camera:{self.id}, "
                f"end_uv:{end_uv}, contact_uv:{contact_uv}, target_z:{target_z}, "
                f"diameter:{frame_result['diameter_mm']}mm"
            )
            return True, frame_result
        except Exception as e:
            self.err_id = 1002
            config.log.logger.error(f"🔴 bundlingPVC 任务执行失败, camera:{self.id}, error:{str(e)}")
            return False, None

    def task_locateCore(self, color_image, np_depth):
        """
        检测棒芯并返回左侧边缘中心位置xyzw

        Args:
            color_image: 彩色图像
            np_depth: 深度图

        Returns:
            (success: bool, result: dict) - result包含 {x, y, z, w}
        """
        # 先检测棒芯
        if self.task["task"]["lr"] == 0:
            success, detect_result = self._detect_cylindrical_object(
                color_image, np_depth, 'LOCATE_CORE', 'core_diameter', 'locateCore'
            )
        else:
            success, detect_result = self._detect_cylindrical_object(
                color_image, np_depth, 'LOCATE_CORE_RIGHT', 'core_diameter', 'locateCore'
            )

        if not success:
            return False, None

        # 从检测结果中获取旋转矩形
        # 需要重新检测以获取rect对象，这里简化处理
        # 在实际实现中，_detect_cylindrical_object 可以返回rect对象
        # 这里我们直接使用中心点坐标（grabPVC 和 locateCore 都返回中心点）
        # 如果需要真正的左侧边缘，需要修改 _detect_cylindrical_object 返回rect

        # 简化版本：直接返回检测到的中心点
        # 在实际应用中，可能需要更精确的左侧边缘计算
        return True, detect_result

    def task_rollDiameter(self, color_image, np_depth):
        """
        检测布捆直径（使用多个窄长条ROI进行点云检测）

        算法原理：
        1. 在图像中定义多个垂直窄长条ROI
        2. 对每个ROI内的点云提取有效点的Y坐标
        3. 计算Y坐标范围（点云在图像平面的投影长度）
        4. 使用相机内参将像素高度转换为实际直径
        5. 使用中值滤波得到最终直径

        Args:
            color_image: 彩色图像
            np_depth: 深度图

        Returns:
            (success: bool, result: dict) - result包含 {x, y, z, diameter}
        """
        try:
            config.log.logger.info(f"rollDiameter 任务开始, camera:{self.id}")

            # 读取配置参数
            pallet_cfg = config.params.get('camera', {}).get('pallet_center', {}).get('ROLL_DIAMETER', {})
            x_min = pallet_cfg.get('x_min', -400)
            x_max = pallet_cfg.get('x_max', 400)
            y_min = pallet_cfg.get('y_min', -500)
            y_max = pallet_cfg.get('y_max', 500)
            z_min = pallet_cfg.get('z_min', 200)
            z_max = pallet_cfg.get('z_max', 800)
            diameter_min = pallet_cfg.get('roll_diameter_min', 50)
            diameter_max = pallet_cfg.get('roll_diameter_max', 400)
            roi_count = pallet_cfg.get('roi_count', 10)
            roi_width = pallet_cfg.get('roi_width', 40)
            roi_y_start = pallet_cfg.get('roi_y_start', 100)
            roi_y_end = pallet_cfg.get('roi_y_end', 620)

            height, width = np_depth.shape
            fx, _, cx, _, fy, cy = self.depth_calib_intr

            # 计算ROI的X坐标中心位置（在图像中心区域均匀分布）
            center_x = width // 2 + width // 8
            roi_span = width // 2  # ROI分布在中间1/3区域
            roi_x_centers = np.linspace(center_x - roi_span // 2, center_x + roi_span // 2, roi_count, dtype=int)

            config.log.logger.debug(f"rollDiameter ROI中心X坐标: {roi_x_centers}")

            # 存储每个ROI的直径计算结果和相关信息
            diameter_results = []
            valid_rois = 0

            # 存储每个ROI的中心深度，用于计算布捆中心
            roi_depths = []

            # 存储每个ROI的有效性状态（用于查找连续有效ROI）
            roi_valid_info = []  # [(idx, roi_center_x, diameter_mm, avg_depth), ...]

            # 可视化图像副本
            vis_img = color_image#color_image.copy() if color_image is not None else None

            for idx, roi_center_x in enumerate(roi_x_centers):
                # 定义当前ROI的边界
                x_start = max(0, roi_center_x - roi_width // 2)
                x_end = min(width, roi_center_x + roi_width // 2)
                y_start = max(0, roi_y_start)
                y_end = min(height, roi_y_end)

                # 提取ROI区域
                roi_depth = np_depth[y_start:y_end, x_start:x_end]

                # 深度范围滤波
                valid_mask = (roi_depth >= z_min) & (roi_depth <= z_max)

                if np.sum(valid_mask) < 10:
                    config.log.logger.debug(f"rollDiameter ROI {idx} 有效点过少: {np.sum(valid_mask)}")
                    # 绘制无效ROI（红色）
                    if vis_img is not None:
                        cv2.rectangle(vis_img, (x_start, y_start), (x_end, y_end), (0, 0, 255), 1)
                    continue

                # 获取有效深度点的Y坐标（相对于ROI）
                valid_y_coords, valid_x_coords = np.where(valid_mask)

                # 转换为图像绝对坐标
                abs_y_coords = valid_y_coords + y_start
                abs_x_coords = valid_x_coords + x_start

                # 获取有效深度值
                valid_depths = roi_depth[valid_mask]

                # 统计滤波：去除异常值
                # 使用分位数方法确定有效深度范围
                sorted_depths = np.sort(valid_depths)
                n = len(sorted_depths)
                q_low_idx = int(n * 0.02)
                q_high_idx = int(n * 0.98)
                valid_depth_range = sorted_depths[q_low_idx:q_high_idx]

                # 计算该ROI的平均深度
                avg_depth = 560

                # 使用深度范围筛选Y坐标
                depth_filtered_mask = (valid_depths >= sorted_depths[q_low_idx]) & (valid_depths <= sorted_depths[q_high_idx])
                filtered_y_coords = abs_y_coords[depth_filtered_mask]

                # 计算Y坐标范围（点云在图像平面的投影高度）
                y_pixel_min = np.min(filtered_y_coords)
                y_pixel_max = np.max(filtered_y_coords)
                y_pixel_span = y_pixel_max - y_pixel_min

                # 根据深度将像素高度转换为实际直径
                # 公式: diameter = pixel_height * depth / fy
                diameter_mm = y_pixel_span * avg_depth / fy

                config.log.logger.debug(f"rollDiameter ROI {idx}: Y像素范围 {y_pixel_min}-{y_pixel_max}, 跨度={y_pixel_span}px, 深度={avg_depth:.1f}mm, 直径={diameter_mm:.1f}mm")

                # 直径合理性检查
                if diameter_min <= diameter_mm <= diameter_max:
                    diameter_results.append(diameter_mm)
                    roi_depths.append(avg_depth)
                    valid_rois += 1

                    # 记录有效ROI信息
                    roi_valid_info.append({
                        'idx': idx,
                        'center_x': roi_center_x,
                        'diameter': diameter_mm,
                        'depth': avg_depth,
                        'x_start': x_start,
                        'x_end': x_end,
                        'y_pixel_min': y_pixel_min,
                        'y_pixel_max': y_pixel_max
                    })

                    # 可视化该ROI（绿色）和投影范围
                    if vis_img is not None:
                        # 绘制ROI框
                        cv2.rectangle(vis_img, (x_start, y_start), (x_end, y_end), (0, 255, 0), 1)
                        # 绘制点云投影范围（水平线）
                        cv2.line(vis_img, (x_start, int(y_pixel_min)), (x_end, int(y_pixel_min)), (255, 0, 0), 1)
                        cv2.line(vis_img, (x_start, int(y_pixel_max)), (x_end, int(y_pixel_max)), (255, 0, 0), 1)
                        # 标注直径
                        cv2.putText(vis_img, f"D{idx}:{diameter_mm:.0f}", (x_start, y_start - 5),
                                   cv2.FONT_HERSHEY_SIMPLEX, 0.3, (0, 255, 0), 1)
                else:
                    config.log.logger.debug(f"rollDiameter ROI {idx} 直径不符合条件: {diameter_mm:.1f}mm")
                    if vis_img is not None:
                        cv2.rectangle(vis_img, (x_start, y_start), (x_end, y_end), (0, 0, 255), 1)
                        # 绘制投影范围（红色）
                        y_pixel_min_all = np.min(abs_y_coords)
                        y_pixel_max_all = np.max(abs_y_coords)
                        cv2.line(vis_img, (x_start, int(y_pixel_min_all)), (x_end, int(y_pixel_max_all)), (0, 0, 255), 1)

            # 检查有效ROI数量
            if valid_rois < 3:
                config.log.logger.warning(f"rollDiameter 有效ROI数量过少: {valid_rois}")
                self.err_id = 4002
                return False, None

            # 使用中值滤波得到最终直径
            final_diameter = np.median(diameter_results)
            avg_depth_all = np.mean(roi_depths)

            # 计算布捆中心位置：从左到右找到连续两个满足最小直径限制的ROI，取第一个ROI的中心坐标
            center_u = center_x
            center_v = (roi_y_start + roi_y_end) // 2
            found_consecutive = False

            # 按索引排序（从左到右）
            roi_valid_info_sorted = sorted(roi_valid_info, key=lambda x: x['idx'])

            # 查找连续两个满足最小直径限制的ROI
            for i in range(len(roi_valid_info_sorted) - 1):
                current_roi = roi_valid_info_sorted[i]
                next_roi = roi_valid_info_sorted[i + 1]

                # 检查是否连续（索引相邻）且都满足最小直径限制
                if (next_roi['idx'] == current_roi['idx'] + 1 and
                    current_roi['diameter'] >= diameter_min and
                    next_roi['diameter'] >= diameter_min):
                    # 找到了连续两个有效的ROI，取第一个（当前）ROI的中心坐标
                    center_u = current_roi['center_x']
                    # Y坐标取该ROI的投影中心
                    center_v = int((current_roi['y_pixel_min'] + current_roi['y_pixel_max']) / 2)
                    avg_depth_all = current_roi['depth']
                    found_consecutive = True
                    config.log.logger.info(f"rollDiameter 找到连续有效ROI: 索引{current_roi['idx']}和{next_roi['idx']}，使用索引{current_roi['idx']}的中心坐标")
                    # 特殊标记找到的ROI（用黄色框）
                    if vis_img is not None:
                        cv2.rectangle(vis_img, (current_roi['x_start'], int(current_roi['y_pixel_min'])),
                                   (current_roi['x_end'], int(current_roi['y_pixel_max'])), (255, 255, 0), 2)
                    break

            if not found_consecutive:
                config.log.logger.warning("rollDiameter 未找到连续两个满足最小直径限制的ROI，使用图像中心")
                self.err_id = 4002
                return False, None
                center_u = center_x
                center_v = (roi_y_start + roi_y_end) // 2
                
            center_v = 360
            # 转换为3D坐标
            x_3d = (center_u - cx) * avg_depth_all / fx
            y_3d = (center_v - cy) * avg_depth_all / fy
            z_3d = avg_depth_all

            result = {
                'x': int(x_3d),
                'y': 0,
                'z': int(z_3d),
                'diameter': round(float(final_diameter), 1)
            }

            config.log.logger.info(f"rollDiameter 检测成功: x={result['x']}, y={result['y']}, z={result['z']}, diameter={result['diameter']}mm")

            # 可视化结果
            if vis_img is not None:
                # 绘制中心点
                cv2.circle(vis_img, (center_u, center_v), 5, (255, 0, 0), -1)
                cv2.putText(vis_img, f"D:{final_diameter:.1f}mm", (center_u + 10, center_v-60),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 2)
                cv2.putText(vis_img, f"x:{result['x']}, y:{result['y']}, z:{result['z']}", (center_u + 10, center_v + 50),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 0, 0), 1)

                # 保存可视化结果到 mat_result 供 GUI 显示
                self.mat_result = vis_img.copy()

                if config.params.get('DEBUG_SHOW_IMG', False):
                    cv2.imshow(f"rollDiameter-{self.id}", vis_img)
                    cv2.waitKey(1)

            return True, result

        except Exception as e:
            config.log.logger.error(f"rollDiameter 任务执行失败, error: {str(e)}, camera: {self.id}")
            import traceback
            config.log.logger.error(traceback.format_exc())
            return False, None

    # ========== 胚布码垛核心算法函数 ==========

    def _get_depth_percentile(self, np_depth, xyz_range, percentile_min=10, percentile_max=20, min_points=1000):
        """获取指定范围内深度的分位数均值

        Args:
            np_depth: 深度图像
            xyz_range: xyz范围 (x_min, x_max, y_min, y_max, z_min, z_max)
            percentile_min: 分位数下限（默认10%）
            percentile_max: 分位数上限（默认20%）
            min_points: 最小有效点数

        Returns:
            {
                "success": True/False,
                "depth": z,        # 深度均值
                "count": n         # 有效点数
            }
        """
        try:
            config.log.logger.debug(f"[_get_depth_percentile] 开始计算深度分位数, range={xyz_range}")

            x_min, x_max, y_min, y_max, z_min, z_max = xyz_range

            # 获取深度内参
            intr = self.depth_calib_intr
            if len(intr) < 6:
                config.log.logger.error("[_get_depth_percentile] 深度内参无效")
                return {"success": False, "depth": 0, "count": 0}

            fx, fy = intr[0], intr[4]
            cx, cy = intr[2], intr[5]

            h, w = np_depth.shape

            # 创建像素坐标网格
            u_coords, v_coords = np.meshgrid(np.arange(w), np.arange(h))

            # 深度范围滤波
            depth_mask = (np_depth >= z_min) & (np_depth <= z_max)
            if not np.any(depth_mask):
                config.log.logger.warning("[_get_depth_percentile] 深度范围内无有效点")
                return {"success": False, "depth": 0, "count": 0}

            # 批量转换像素坐标到3D坐标（仅对有效深度点）
            valid_depths = np_depth[depth_mask]
            valid_u = u_coords[depth_mask]
            valid_v = v_coords[depth_mask]

            x_3d = (valid_u - cx) * valid_depths / fx
            y_3d = (valid_v - cy) * valid_depths / fy
            z_3d = valid_depths

            # XYZ范围滤波
            xyz_mask = (x_3d >= x_min) & (x_3d <= x_max) & \
                       (y_3d >= y_min) & (y_3d <= y_max)

            # 获取有效深度值
            valid_depths = z_3d[xyz_mask]
            valid_depths = valid_depths.astype(int)

            # 检查有效点数
            if len(valid_depths) < min_points:
                config.log.logger.warning(f"[_get_depth_percentile] 有效点数不足: {len(valid_depths)} < {min_points}")
                return {"success": False, "depth": 0, "count": len(valid_depths)}

            # 计算分位数
            depth_array = np.array(valid_depths)
            p_min = np.percentile(depth_array, percentile_min)
            p_max = np.percentile(depth_array, percentile_max)

            # 筛选在分位数范围内的值
            masked_depths = depth_array[(depth_array >= p_min) & (depth_array <= p_max)]

            # 计算均值
            mean_depth = np.mean(masked_depths) if len(masked_depths) > 0 else 0

            config.log.logger.info(f"[_get_depth_percentile] 成功: count={len(valid_depths)}, depth={mean_depth:.1f}")

            return {
                "success": True,
                "depth": int(mean_depth),
                "count": len(valid_depths)
            }

        except Exception as e:
            config.log.logger.error(f"[_get_depth_percentile] 异常: {e}")
            import traceback
            config.log.logger.error(traceback.format_exc())
            return {"success": False, "depth": 0, "count": 0}

    def _detect_pallet_edge_hough(self, color_image, np_depth, xyz_range):
        """基于霍夫直线检测的托盘边缘识别

        Args:
            color_image: 彩色图像
            np_depth: 深度图像
            xyz_range: xyz范围

        Returns:
            {
                "success": True/False,
                "center": [x, y, z],      # 托盘中心坐标
                "angle": w,                # 边缘线角度
                "edge_points": [[x1,y1,z1], [x2,y2,z2]]  # 边缘线端点
            }
        """
        try:
            config.log.logger.info("[_detect_pallet_edge_hough] 开始霍夫直线检测托盘边缘")

            # 获取配置参数
            cfg = config.params.get('finished_pallet', {})
            min_line_ratio = cfg.get('min_line_length_ratio', 0.67)
            max_angle_diff = cfg.get('max_angle_diff', 5.0)
            pallet_width = cfg.get('pallet_width', 1100)
            pallet_length = cfg.get('pallet_length', 2100)
            pixels_per_10cm, mm_per_pixel = self._calculate_pixel_ratio_at_depth(1200)
            distance_threshold = int(pixels_per_10cm/2)

            x_min, x_max, y_min, y_max, z_min, z_max = xyz_range

            # 获取深度内参
            intr = self.depth_calib_intr
            if len(intr) < 6:
                config.log.logger.error("[_detect_pallet_edge_hough] 深度内参无效")
                return {"success": False, "center": [0, 0, 0], "angle": 0, "edge_points": []}

            fx, fy = intr[0], intr[4]
            cx, cy = intr[2], intr[5]

            h, w = color_image.shape[:2]

            # 创建像素坐标网格
            u_coords, v_coords = np.meshgrid(np.arange(w), np.arange(h))

            # 深度范围滤波
            depth_mask = (np_depth >= z_min) & (np_depth <= z_max)
            if not np.any(depth_mask):
                self.err_id = 1003
                config.log.logger.warning("[_detect_pallet_edge_hough] 深度范围内无有效点")
                return {"success": False, "center": [0, 0, 0], "angle": 0, "edge_points": []}

            # 批量转换像素坐标到3D坐标（仅对有效深度点）
            valid_depths = np_depth[depth_mask]
            valid_u = u_coords[depth_mask]
            valid_v = v_coords[depth_mask]

            x_3d = (valid_u - cx) * valid_depths / fx
            y_3d = (valid_v - cy) * valid_depths / fy
            z_3d = valid_depths

            # XYZ范围滤波
            xyz_mask = (x_3d >= x_min) & (x_3d <= x_max) & \
                       (y_3d >= y_min) & (y_3d <= y_max)

            # 创建点云投影二值图像
            binary_img = np.zeros((h, w), dtype=np.uint8)
            # 将满足条件的点投影回2D
            coords = np.where(depth_mask)
            filtered_u = coords[1][xyz_mask]
            filtered_v = coords[0][xyz_mask]
            binary_img[filtered_v, filtered_u] = 255

            config.log.logger.debug(f"[_detect_pallet_edge_hough] 投影点数量: {len(filtered_u)}")

            # 高斯模糊降噪
            blurred = cv2.GaussianBlur(binary_img, (5, 5), 0)

            # Canny边缘检测
            edges = cv2.Canny(blurred, 50, 150)
            kernel_size = 7  # 可以调整这个值，比如 3, 5, 7
            kernel = np.ones((kernel_size, kernel_size), np.uint8)

            # 膨胀操作
            edges = cv2.dilate(edges, kernel, iterations=1)
            # cv2.imshow("edges",edges)
            # cv2.waitKey(1)
            # 霍夫直线检测
            min_line_length = int(w * min_line_ratio)
            lines = cv2.HoughLinesP(edges, 1, np.pi/180, threshold=50,
                                   minLineLength=min_line_length, maxLineGap=int(min_line_length/4))
            
            if lines is None or len(lines) == 0:
                config.log.logger.warning("[_detect_pallet_edge_hough] 未检测到直线")
                return {"success": False, "center": [0, 0, 0], "angle": 0, "edge_points": []}

            config.log.logger.info(f"[_detect_pallet_edge_hough] 检测到 {len(lines)} 条直线")

            # 画面中垂线x坐标
            center_x = w // 2

            # 筛选符合条件的直线：角度接近0度（水平线）
            valid_lines = []
            for line in lines:
                x1, y1, x2, y2 = line[0]

                # 计算角度
                angle = np.arctan2(y2 - y1, x2 - x1) * 180 / np.pi

                # 角度筛选（接近水平，角度接近0或180）
                if abs(angle) > max_angle_diff and abs(abs(angle) - 180) > max_angle_diff:
                    continue

                # 计算与中垂线的交点y坐标
                if abs(x2 - x1) < 1e-6:  # 垂直线，跳过
                    continue

                # 直线方程: y - y1 = m * (x - x1), m = (y2 - y1) / (x2 - x1)
                m = (y2 - y1) / (x2 - x1)
                y_intersect = y1 + m * (center_x - x1)

                valid_lines.append({
                    'line': line[0],
                    'angle': angle,
                    'y_intersect': y_intersect
                })

            if len(valid_lines) == 0:
                config.log.logger.warning("[_detect_pallet_edge_hough] 无符合条件的水平直线")
                return {"success": False, "center": [0, 0, 0], "angle": 0, "edge_points": []}

            # 找y_intersect最小的直线（最上方的水平线）
            best_line = min(valid_lines, key=lambda x: x['y_intersect'])
            x1, y1, x2, y2 = best_line['line']

            config.log.logger.info(f"[_detect_pallet_edge_hough] 选择边缘线: y_intersect={best_line['y_intersect']:.1f}, angle={best_line['angle']:.2f}")
            cv2.line(color_image, (x1, y1), (x2, y2), (0, 255, 244), 1)
            kernel = np.ones((5, 5), np.uint8)
            blurred = cv2.morphologyEx(blurred, cv2.MORPH_OPEN, kernel)
            blurred[0:h,0:3]=0
            blurred[0:h,w-3:w]=0
            # Canny边缘检测
            edges = cv2.Canny(blurred, 50, 150)

            # 查找轮廓
            contours, _ = cv2.findContours(edges, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

            if len(contours) == 0:
                config.log.logger.warning("[_detect_pallet_edge_hough] 未检测到轮廓")
                return {"success": False, "center": [0, 0, 0], "angle": 0, "edge_points": []}

            # 筛选轮廓：中心到边缘线的距离小于阈值
            line_pt1 = np.array([x1, y1])
            line_pt2 = np.array([x2, y2])

            leftmost_x = float('inf')
            rightmost_x = float('-inf')
            leftmost_foot = None
            rightmost_foot = None

            for contour in contours:
                M = cv2.moments(contour)
                if M['m00'] == 0:
                    continue

                cx_c = M['m10'] / M['m00']
                cy_c = M['m01'] / M['m00']
                contour_center = np.array([cx_c, cy_c])

                # 计算点到直线的距离
                distance = np.abs(np.cross(line_pt2 - line_pt1, contour_center - line_pt1)) / np.linalg.norm(line_pt2 - line_pt1)

                if distance > distance_threshold:
                    continue

                # 绘制轮廓
                cv2.drawContours(color_image, [contour], -1, (0, 124, 0), 1)

                # 找到轮廓的最左侧点和最右侧点
                contour_points = contour.reshape(-1, 2)
                leftmost_point_idx = np.argmin(contour_points[:, 0])
                rightmost_point_idx = np.argmax(contour_points[:, 0])

                leftmost_point = contour_points[leftmost_point_idx]
                rightmost_point = contour_points[rightmost_point_idx]

                # 计算最左侧点到边缘线的垂足
                foot_left_x = line_pt1[0] + ((leftmost_point[0] - line_pt1[0]) * (line_pt2[0] - line_pt1[0]) +
                                              (leftmost_point[1] - line_pt1[1]) * (line_pt2[1] - line_pt1[1])) / \
                                              ((line_pt2[0] - line_pt1[0])**2 + (line_pt2[1] - line_pt1[1])**2) * (line_pt2[0] - line_pt1[0])
                foot_left_y = line_pt1[1] + ((leftmost_point[0] - line_pt1[0]) * (line_pt2[0] - line_pt1[0]) +
                                              (leftmost_point[1] - line_pt1[1]) * (line_pt2[1] - line_pt1[1])) / \
                                              ((line_pt2[0] - line_pt1[0])**2 + (line_pt2[1] - line_pt1[1])**2) * (line_pt2[1] - line_pt1[1])

                # 计算最右侧点到边缘线的垂足
                foot_right_x = line_pt1[0] + ((rightmost_point[0] - line_pt1[0]) * (line_pt2[0] - line_pt1[0]) +
                                              (rightmost_point[1] - line_pt1[1]) * (line_pt2[1] - line_pt1[1])) / \
                                              ((line_pt2[0] - line_pt1[0])**2 + (line_pt2[1] - line_pt1[1])**2) * (line_pt2[0] - line_pt1[0])
                foot_right_y = line_pt1[1] + ((rightmost_point[0] - line_pt1[0]) * (line_pt2[0] - line_pt1[0]) +
                                              (rightmost_point[1] - line_pt1[1]) * (line_pt2[1] - line_pt1[1])) / \
                                              ((line_pt2[0] - line_pt1[0])**2 + (line_pt2[1] - line_pt1[1])**2) * (line_pt2[1] - line_pt1[1])

                # 更新最左和最右垂足
                if foot_left_x < leftmost_x:
                    leftmost_x = foot_left_x
                    leftmost_foot = [foot_left_x, foot_left_y]

                if foot_right_x > rightmost_x:
                    rightmost_x = foot_right_x
                    rightmost_foot = [foot_right_x, foot_right_y]

            if leftmost_foot is None or rightmost_foot is None:
                config.log.logger.warning("[_detect_pallet_edge_hough] 未能确定边缘线端点")
                return {"success": False, "center": [0, 0, 0], "angle": 0, "edge_points": []}

            # 边缘线端点像素坐标
            edge_pt1_pixel = leftmost_foot
            edge_pt2_pixel = rightmost_foot

            # 转换为3D坐标
            depth1 = 1200#np_depth[int(edge_pt1_pixel[1]), int(edge_pt1_pixel[0])] if 0 <= int(edge_pt1_pixel[1]) < h and 0 <= int(edge_pt1_pixel[0]) < w else 0
            depth2 = 1200#np_depth[int(edge_pt2_pixel[1]), int(edge_pt2_pixel[0])] if 0 <= int(edge_pt2_pixel[1]) < h and 0 <= int(edge_pt2_pixel[0]) < w else 0

            if depth1 < z_min or depth2 < z_min:
                config.log.logger.warning("[_detect_pallet_edge_hough] 边缘线端点深度无效")
                return {"success": False, "center": [0, 0, 0], "angle": 0, "edge_points": []}
            cv2.circle(color_image, (int(edge_pt1_pixel[0]), int(edge_pt1_pixel[1])), 5, (0, 0, 255), -1)
            cv2.circle(color_image, (int(edge_pt2_pixel[0]), int(edge_pt2_pixel[1])), 5, (0, 0, 255), -1)
            cv2.circle(color_image, (int((edge_pt1_pixel[0] + edge_pt2_pixel[0]) / 2), int((edge_pt1_pixel[1] + edge_pt2_pixel[1]) / 2)), 5, (255, 0, 0), -1)
            # 相机内参
            x1_3d = int((edge_pt1_pixel[0] - cx) * depth1 / fx)
            y1_3d = int((edge_pt1_pixel[1] - cy) * depth1 / fy)
            z1_3d = int(depth1)

            x2_3d = int((edge_pt2_pixel[0] - cx) * depth2 / fx)
            y2_3d = int((edge_pt2_pixel[1] - cy) * depth2 / fy)
            z2_3d = int(depth2)
            _pallet_length = self.distanceToP(x1_3d,y1_3d,x2_3d,y2_3d)
            
            config.log.logger.info(f"[_detect_pallet_edge_hough] 成功: _pallet_length={_pallet_length}")
            edge_midpoint = self._resolve_pallet_edge_midpoint(
                point_a=[x1_3d, y1_3d, z1_3d],
                point_b=[x2_3d, y2_3d, z2_3d],
                pallet_length=float(pallet_length),
                actual_length=float(_pallet_length),
            )
            if edge_midpoint is None:
                config.log.logger.warning("[_detect_pallet_edge_hough] 无法修正边缘线中心")
                return {"success": False, "center": [0, 0, 0], "angle": 0, "edge_points": []}
            mid_x, mid_y, mid_z = edge_midpoint

            # 计算边缘线角度
            dx = x2_3d - x1_3d
            dy = y2_3d - y1_3d
            angle = np.arctan2(dy, dx) * 180 / np.pi

            # 计算中垂线方向
            perp_angle = angle + 90
            if perp_angle > 180:
                perp_angle -= 180

            # 托盘中心到边缘线的距离 = 托盘宽度/2
            distance = pallet_width / 2

            # 计算托盘中心点（沿中垂线移动distance距离）
            rad = np.radians(perp_angle)
            center_x = int(mid_x + distance * np.cos(rad))
            center_y = int(mid_y + distance * np.sin(rad))
            center_z = mid_z  # 假设同一平面

            config.log.logger.info(f"[_detect_pallet_edge_hough] 成功: center=[{center_x}, {center_y}, {center_z}], angle={angle:.2f}")
            if config.params.get('DEBUG_SHOW_IMG', False):
                cv2.imshow(f"_detect_pallet_edge_hough-{self.id}", color_image)
                cv2.waitKey(1)
            return {
                "success": True,
                "center": [center_x, center_y, center_z],
                "angle": angle,
                "edge_points": [[x1_3d, y1_3d, z1_3d], [x2_3d, y2_3d, z2_3d]]
            }

        except Exception as e:
            config.log.logger.error(f"[_detect_pallet_edge_hough] 异常: {e}")
            import traceback
            config.log.logger.error(traceback.format_exc())
            return {"success": False, "center": [0, 0, 0], "angle": 0, "edge_points": []}

    def _detect_buffer_brackets(self, color_image, np_depth, xyz_range):
        """基于HSV颜色分割的双支架顶面识别

        Args:
            color_image: 彩色图像
            np_depth: 深度图像
            xyz_range: xyz范围

        Returns:
            {
                "success": True/False,
                "center": [x, y, z],      # 两支架中心点
                "angle": w,                # 连线角度
                "brackets": [              # 两个支架顶面信息
                    {"center": [x,y,z], "contour": [...]},
                    {"center": [x,y,z], "contour": [...]}
                ]
            }
        """
        try:
            config.log.logger.info("[_detect_buffer_brackets] 开始HSV双支架识别")

            # 获取配置参数
            cfg = config.params.get('buffer_pallet', {})
            hsv_yellow_lower = tuple(cfg.get('hsv_yellow_lower', [5, 97, 0]))
            hsv_yellow_upper = tuple(cfg.get('hsv_yellow_upper', [43, 255, 255]))
            bracket_length = cfg.get('bracket_length', 180)
            bracket_width = cfg.get('bracket_width', 30)
            bracket_distance = cfg.get('bracket_distance', 860)
            length_tol = cfg.get('length_tolerance', 20)
            width_tol = cfg.get('width_tolerance', 10)
            distance_tol = cfg.get('distance_tolerance', 30)

            x_min, x_max, y_min, y_max, z_min, z_max = xyz_range

            # 获取深度内参
            intr = self.depth_calib_intr
            if len(intr) < 6:
                config.log.logger.error("[_detect_buffer_brackets] 深度内参无效")
                return {"success": False, "center": [0, 0, 0], "angle": 0, "brackets": []}

            fx, fy = intr[0], intr[4]
            cx, cy = intr[2], intr[5]

            h, w = color_image.shape[:2]

            # HSV颜色分割
            hsv = cv2.cvtColor(color_image, cv2.COLOR_BGR2HSV)
            color_mask = cv2.inRange(hsv, hsv_yellow_lower, hsv_yellow_upper)
            # 形态学操作去噪
            kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (7, 7))
            color_mask = cv2.morphologyEx(color_mask, cv2.MORPH_CLOSE, kernel)
            #color_mask = cv2.morphologyEx(color_mask, cv2.MORPH_OPEN, kernel)

            # 点云深度蒙版（使用NumPy向量化）
            u_coords, v_coords = np.meshgrid(np.arange(w), np.arange(h))
            #显示深度图像

            # 深度范围滤波
            depth_filter = (np_depth >= z_min) & (np_depth <= z_max)

            # 批量转换像素坐标到3D坐标（仅对有效深度点）
            valid_depths = np_depth[depth_filter]
            valid_u = u_coords[depth_filter]
            valid_v = v_coords[depth_filter]

            x_3d = (valid_u - cx) * valid_depths / fx
            y_3d = (valid_v - cy) * valid_depths / fy
            z_3d = valid_depths

            # XYZ范围滤波
            xyz_filter = (x_3d >= x_min) & (x_3d <= x_max) & \
                         (y_3d >= y_min) & (y_3d <= y_max)

            # 创建点云深度蒙版
            depth_mask = np.zeros((h, w), dtype=np.uint8)
            # 将满足条件的点投影回2D
            coords = np.where(depth_filter)
            filtered_u = coords[1][xyz_filter]
            filtered_v = coords[0][xyz_filter]
            depth_mask[filtered_v, filtered_u] = 255
            kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (7, 7))
            depth_mask = cv2.morphologyEx(depth_mask, cv2.MORPH_CLOSE, kernel)
            depth_mask = cv2.morphologyEx(depth_mask, cv2.MORPH_OPEN, kernel)

            # 结合两个蒙版
            combined_mask = cv2.bitwise_and(color_mask, depth_mask)

            # 形态学操作去噪
            kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
            combined_mask = cv2.morphologyEx(combined_mask, cv2.MORPH_CLOSE, kernel)
            combined_mask = cv2.morphologyEx(combined_mask, cv2.MORPH_OPEN, kernel)

            # 轮廓检测
            contours, _ = cv2.findContours(combined_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

            if len(contours) < 2:
                config.log.logger.warning(f"[_detect_buffer_brackets] 双蒙版轮廓数量不足: {len(contours)} < 2")
                contours, _ = cv2.findContours(depth_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            
            # 显示图像
            # if config.params.get('DEBUG_SHOW_IMG', False):
            #     cv2.imshow('depth_mask', depth_mask)
            #     cv2.waitKey(1)

            if len(contours) < 2:
                config.log.logger.warning(f"[_detect_buffer_brackets] 深度蒙版轮廓数量不足: {len(contours)} < 2")
                return {"success": False, "center": [0, 0, 0], "angle": 0, "brackets": []}

            config.log.logger.info(f"[_detect_buffer_brackets] 检测到 {len(contours)} 个轮廓")

            # 分析每个轮廓
            bracket_candidates = []

            for contour in contours:
                # 最小外接矩形
                rect = cv2.minAreaRect(contour)
                box = cv2.boxPoints(rect)
                box = np.int0(box)

                # 计算矩形尺寸（像素）
                edge1 = np.linalg.norm(box[1] - box[0])
                edge2 = np.linalg.norm(box[2] - box[1])
                length_px = max(edge1, edge2)
                width_px = min(edge1, edge2)

                # 转换为实际尺寸（需要深度信息）
                M = cv2.moments(contour)
                if M['m00'] == 0:
                    continue

                cx_c = M['m10'] / M['m00']
                cy_c = M['m01'] / M['m00']

                # 获取中心点深度
                depth = 800
                if depth < z_min or depth > z_max:
                    continue

                # 像素转毫米（近似）
                scale = depth / fx  # mm/pixel
                length_mm = length_px * scale
                width_mm = width_px * scale

                # 尺寸验证
                if abs(length_mm - bracket_length) > length_tol:
                    continue
                if abs(width_mm - bracket_width) > width_tol:
                    continue

                # 计算3D坐标
                x_3d = int((cx_c - cx) * depth / fx)
                y_3d = int((cy_c - cy) * depth / fy)
                z_3d = int(depth)

                bracket_candidates.append({
                    'center': [x_3d, y_3d, z_3d],
                    'pxy': [int(cx_c), int(cy_c)],
                    'contour': contour,
                    'box': box,
                    'length_mm': length_mm,
                    'width_mm': width_mm
                })

            if len(bracket_candidates) != 2:
                config.log.logger.warning(f"[_detect_buffer_brackets] 有效支架数量不足: {len(bracket_candidates)} < 2")
                return {"success": False, "center": [0, 0, 0], "angle": 0, "brackets": []}

            # 找到中心距离最接近的两个支架
            best_pair = None
            min_distance_error = float('inf')

            for i in range(len(bracket_candidates)):
                for j in range(i + 1, len(bracket_candidates)):
                    b1 = bracket_candidates[i]
                    b2 = bracket_candidates[j]

                    # 计算中心距离
                    dist = np.sqrt((b1['center'][0] - b2['center'][0])**2 +
                                  (b1['center'][1] - b2['center'][1])**2 +
                                  (b1['center'][2] - b2['center'][2])**2)

                    distance_error = abs(dist - bracket_distance)

                    if distance_error < min_distance_error:
                        min_distance_error = distance_error
                        best_pair = (b1, b2)

            if best_pair is None or min_distance_error > distance_tol:
                config.log.logger.warning(f"[_detect_buffer_brackets] 未找到符合中心距的支架对, min_error={min_distance_error}")
                return {"success": False, "center": [0, 0, 0], "angle": 0, "brackets": []}

            b1, b2 = best_pair
            b1['pxy']
            #绘制两个坐标点，并连线
            cv2.circle(color_image, tuple(b1['pxy']), 5, (0, 0, 255), -1)
            cv2.circle(color_image, tuple(b2['pxy']), 5, (0, 0, 255), -1)
            cv2.line(color_image, tuple(b1['pxy']), tuple(b2['pxy']), (0, 255, 0), 2)
            
            # 计算两个支架的中心点
            center_x = (b1['center'][0] + b2['center'][0]) // 2
            center_y = (b1['center'][1] + b2['center'][1]) // 2
            center_z = (b1['center'][2] + b2['center'][2]) // 2

            # 计算连线角度
            dx = b2['center'][0] - b1['center'][0]
            dy = b2['center'][1] - b1['center'][1]
            angle = _normalize_angle_to_signed_90(np.arctan2(dy, dx) * 180 / np.pi)

            config.log.logger.info(f"[_detect_buffer_brackets] 成功: center=[{center_x}, {center_y}, {center_z}], angle={angle:.2f}, distance_error={min_distance_error:.1f}")

            return {
                "success": True,
                "center": [center_x, center_y, center_z],
                "angle": angle,
                "brackets": [
                    {"center": b1['center'], "contour": b1['contour'].tolist()},
                    {"center": b2['center'], "contour": b2['contour'].tolist()}
                ]
            }

        except Exception as e:
            config.log.logger.error(f"[_detect_buffer_brackets] 异常: {e}")
            import traceback
            config.log.logger.error(traceback.format_exc())
            return {"success": False, "center": [0, 0, 0], "angle": 0, "brackets": []}
        
    def _get_roi_depth_object(self, color_image, np_depth, xyz_range,  task_name):
        """
        区域深度检测方法

        Args:
            color_image: 彩色图像
            np_depth: 深度图
            xyz_range: 深度范围
            task_name: 任务名称（用于日志）

        Returns:
            (success: bool, result: dict) - result包含 {x, y, z, w}
        """
        try:
            config.log.logger.info(f"{task_name} 任务开始, camera:{self.id}")

            # 读取配置参数

            x_min, x_max, y_min, y_max, z_min, z_max = xyz_range
            z_min = z_min - 200

            # 步骤1: 第一阶段XYZ三维空间滤波（粗筛选）
            height, width = np_depth.shape
            fx, _, cx, _, fy, cy = self.depth_calib_intr

            # 创建像素坐标网格
            u_coords, v_coords = np.meshgrid(np.arange(width), np.arange(height))

            # 深度范围滤波
            depth_mask = (np_depth >= z_min) & (np_depth <= z_max)
            if not np.any(depth_mask):
                config.log.logger.warning(f"{task_name} 深度范围内无有效点")
                return {"success": False, "position": [0, 0, 0, 0], "depth": 0}

            # 批量转换像素坐标到3D坐标（仅对有效深度点）
            valid_depths = np_depth[depth_mask]
            valid_u = u_coords[depth_mask]
            valid_v = v_coords[depth_mask]

            x_3d = (valid_u - cx) * valid_depths / fx
            y_3d = (valid_v - cy) * valid_depths / fy
            z_3d = valid_depths

            # XYZ范围滤波
            xyz_mask = (x_3d >= x_min) & (x_3d <= x_max) & \
                       (y_3d >= y_min) & (y_3d <= y_max)

            # 获取第一阶段滤波后的深度值
            stage1_depths = z_3d[xyz_mask]
            if len(stage1_depths) < 1000:
                config.log.logger.warning(f"{task_name} 第一阶段滤波后点数量过少, count: {len(stage1_depths)}")
                return {"success": False, "position": [0, 0, 0, 0], "depth": 0}

            config.log.logger.debug(f"{task_name} 第一阶段滤波后点数量, count: {len(stage1_depths)}")

            # 步骤2: 分位数滤波确定代表性深度
            stage1_depths_sorted = np.sort(stage1_depths)
            # 取 10%-20% 分位数范围
            q_low_idx = int(len(stage1_depths_sorted) * 0.1)
            q_high_idx = int(len(stage1_depths_sorted) * 0.2)
            config.log.logger.debug(f"{task_name} 分位数索引, q_low: {q_low_idx}, q_high: {q_high_idx}")

            if q_high_idx > q_low_idx:
                representative_depth = np.median(stage1_depths_sorted[q_low_idx:q_high_idx])
            else:
                representative_depth = np.median(stage1_depths_sorted)

            config.log.logger.info(f"{task_name} 代表性深度, depth: {representative_depth:.1f}mm")
            return {
                "success": True,
                "position": [0, 0, representative_depth, 0],
                "depth": representative_depth
            }
        except Exception as e:
            config.log.logger.error(f"{task_name} 任务执行失败, error: {str(e)}, camera: {self.id}")
            return {"success": False, "position": [0, 0, 0, 0], "depth": 0}
        
    def _find_placement_blocks(self, np_depth, xyz_range):
        """基于区块分割的放置位置查找

        Args:
            np_depth: 深度图像
            xyz_range: xyz范围

        Returns:
            {
                "success": True/False,
                "position": [x, y, z, w],  # 放置位置坐标和角度
                "depth": z                  # 深度值
            }
        """
        try:
            config.log.logger.info("[_find_placement_blocks] 开始区块分割查找放置位置")

            cfg = config.params.get('placement', {})
            block_size = cfg.get('block_size', 10)
            percentile_min = cfg.get('percentile_min', 10)
            percentile_max = cfg.get('percentile_max', 20)
            max_height_ratio = cfg.get('max_height_ratio', 0.9)
            min_valid_points = cfg.get('min_valid_points', 100)

            x_min, x_max, y_min, y_max, z_min, z_max = xyz_range

            # 获取深度内参
            intr = self.depth_calib_intr
            if len(intr) < 6:
                config.log.logger.error("[_find_placement_blocks] 深度内参无效")
                return {"success": False, "position": [0, 0, 0, 0], "depth": 0}

            fx, fy = intr[0], intr[4]
            cx, cy = intr[2], intr[5]

            h, w = np_depth.shape

            # 获取基准深度（托盘中心深度）
            return {
                "success": True,
                "position": [center_x, center_y, center_z, angle],
                "depth": center_z
            }

        except Exception as e:
            config.log.logger.error(f"[_find_placement_blocks] 异常: {e}")
            import traceback
            config.log.logger.error(traceback.format_exc())
            return {"success": False, "position": [0, 0, 0, 0], "depth": 0}

    def _project_contour_extremes(self, contour, np_depth, intr):
        """计算轮廓在深度图中的极值点

        Args:
            contour: 轮廓点集
            np_depth: 深度图像
            intr: 深度内参

        Returns:
            {
                "min": [x, y, z],
                "max": [x, y, z]
            }
        """
        try:
            fx, fy = intr[0], intr[4]
            cx, cy = intr[2], intr[5]
            h, w = np_depth.shape

            points_3d = []
            for point in contour:
                px, py = point[0]
                if 0 <= px < w and 0 <= py < h:
                    depth = np_depth[py, px]
                    if depth > 0:
                        x = int((px - cx) * depth / fx)
                        y = int((py - cy) * depth / fy)
                        z = int(depth)
                        points_3d.append([x, y, z])

            if len(points_3d) == 0:
                return {"min": [0, 0, 0], "max": [0, 0, 0]}

            points_array = np.array(points_3d)
            min_point = points_array.min(axis=0).tolist()
            max_point = points_array.max(axis=0).tolist()

            return {"min": min_point, "max": max_point}

        except Exception as e:
            config.log.logger.error(f"[_project_contour_extremes] 异常: {e}")
            return {"min": [0, 0, 0], "max": [0, 0, 0]}

    def _find_strap_points(self, color_image, np_depth, xyz_range, roll_center):
        """检测布卷上的打捆带位置

        Args:
            color_image: 彩色图像
            np_depth: 深度图像
            xyz_range: xyz范围
            roll_center: 布卷中心 [x, y, z]

        Returns:
            {
                "success": True/False,
                "left": [x, y, z],
                "right": [x, y, z]
            }
        """
        try:
            config.log.logger.info("[_find_strap_points] 开始检测打捆带位置")

            # 简化实现：基于布卷中心计算打捆带位置
            # 实际应用中需要使用颜色分割或边缘检测

            if roll_center is None or len(roll_center) < 3:
                return {"success": False, "left": [0, 0, 0], "right": [0, 0, 0]}

            cx, cy, cz = roll_center
            strap_offset = 100  # 打捆带距离中心的偏移量（mm）

            # 假设打捆带在布卷的左右两侧
            left_point = [cx - strap_offset, cy, cz]
            right_point = [cx + strap_offset, cy, cz]

            config.log.logger.info(f"[_find_strap_points] 成功: left={left_point}, right={right_point}")

            return {
                "success": True,
                "left": left_point,
                "right": right_point
            }

        except Exception as e:
            config.log.logger.error(f"[_find_strap_points] 异常: {e}")
            return {"success": False, "left": [0, 0, 0], "right": [0, 0, 0]}

    def task_pvcPallet(self, color_image, np_depth):
        """
        检测PVC管托盘的立柱端面中心和底板边界角度（优化版）

        算法原理：
        1. 深度图按设定深度值范围切片 → 转成灰度图 → 寻找轮廓
        2. 找到符合尺寸的正方形轮廓（立柱端面），增加Y坐标范围和面积筛选
        3. 从左到右找到两个立柱端面中心，验证深度一致性
        4. 计算端面连线角度，得到垂直角度（托盘边界角度）
        5. 按托盘底部的深度值范围重新切片 → 霍夫直线检测（优化参数）
        6. 找到与端面连线垂直的直线作为托盘边界

        优化点：
        - 增加Y坐标范围筛选（立柱应在图像中上部区域）
        - 增加面积筛选（避免过小或过大的轮廓）
        - 增加深度一致性验证（两立柱深度差异应<200mm）
        - 使用带滤波的深度中位数计算（去除异常值）
        - 降低霍夫阈值提高检测率，增强边缘连接

        Args:
            color_image: 彩色图像
            np_depth: 深度图

        Returns:
            (success: bool, result: dict) - result包含 {pillar1: {x,y,z}, pillar2: {x,y,z}, angle}
        """
        try:
            config.log.logger.info(f"pvcPallet 任务开始, camera:{self.id}")

            # 1. 读取配置参数
            pallet_cfg = config.params.get('camera', {}).get('pallet_center', {}).get('PVC_PALLET', {})
            z_min = pallet_cfg.get('z_min', 600)
            z_max = pallet_cfg.get('z_max', 1200)
            pillar_size_min = pallet_cfg.get('pillar_size_min', 30)
            pillar_size_max = pallet_cfg.get('pillar_size_max', 100)
            pillar_aspect_ratio = pallet_cfg.get('pillar_aspect_ratio', 0.7)
            # 新增参数
            pillar_y_min_ratio = pallet_cfg.get('pillar_y_min_ratio', 0.1)
            pillar_y_max_ratio = pallet_cfg.get('pillar_y_max_ratio', 0.7)
            pillar_area_min = pallet_cfg.get('pillar_area_min', 500)
            pillar_area_max = pallet_cfg.get('pillar_area_max', 5000)
            pillar_depth_diff_max = pallet_cfg.get('pillar_depth_diff_max', 200)
            base_z_min = pallet_cfg.get('base_z_min', 1200)
            base_z_max = pallet_cfg.get('base_z_max', 1300)
            hough_threshold = pallet_cfg.get('hough_threshold', 30)  # 优化：默认30
            min_line_length = pallet_cfg.get('min_line_length', 80)  # 优化：默认80
            max_line_gap = pallet_cfg.get('max_line_gap', 30)  # 优化：默认30
            perpendicular_tolerance = pallet_cfg.get('perpendicular_tolerance', 15)
            debug_mode = pallet_cfg.get('debug_mode', False)

            # 图像尺寸
            height, width = np_depth.shape[:2]
            y_min_threshold = int(height * pillar_y_min_ratio)
            y_max_threshold = int(height * pillar_y_max_ratio)

            config.log.logger.debug(f"pvcPallet 图像尺寸: {width}x{height}, Y坐标范围: {y_min_threshold}-{y_max_threshold}")

            # 2. 黑色色块识别（新增）
            color_filter_enabled = pallet_cfg.get('enable_color_filter', False)
            black_mask = None

            if color_filter_enabled:
                # 转换到HSV颜色空间
                hsv = cv2.cvtColor(color_image, cv2.COLOR_BGR2HSV)

                # 定义黑色范围（H:0-180, S:0-255, V:0-50）
                black_v_max = pallet_cfg.get('black_v_max', 50)
                lower_black = np.array([0, 0, 0])
                upper_black = np.array([180, 255, black_v_max])

                # 生成黑色蒙版
                black_mask = cv2.inRange(hsv, lower_black, upper_black)

                # 形态学操作去噪
                kernel_size = pallet_cfg.get('color_morph_kernel', 5)
                kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (kernel_size, kernel_size))
                black_mask = cv2.morphologyEx(black_mask, cv2.MORPH_CLOSE, kernel)
                black_mask = cv2.morphologyEx(black_mask, cv2.MORPH_OPEN, kernel)

                config.log.logger.debug(f"pvcPallet 黑色区域像素数: {np.sum(black_mask > 0)}")

            # 3. 立柱端面深度切片
            pillar_mask = (np_depth >= z_min) & (np_depth <= z_max)
            pillar_binary = np.zeros_like(np_depth, dtype=np.uint8)
            pillar_binary[pillar_mask] = 255

            # 4. 合并蒙版（新增）
            if black_mask is not None:
                # AND操作：只保留既是黑色又在深度范围内的区域
                pillar_binary = cv2.bitwise_and(pillar_binary, black_mask)
                config.log.logger.debug(f"pvcPallet 合并后区域像素数: {np.sum(pillar_binary > 0)}")

            # 形态学操作
            kernel = np.ones((3, 3), np.uint8)
            pillar_binary = cv2.morphologyEx(pillar_binary, cv2.MORPH_CLOSE, kernel)
            pillar_binary = cv2.morphologyEx(pillar_binary, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))

            # 调试模式：保存深度切片结果
            if debug_mode:
                debug_pillar_slice = cv2.cvtColor(pillar_binary, cv2.COLOR_GRAY2BGR)

            # 3. 轮廓检测
            contours, _ = cv2.findContours(pillar_binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

            config.log.logger.debug(f"pvcPallet 检测到 {len(contours)} 个轮廓")

            # 4. 筛选正方形轮廓（增强版）
            square_contours = []
            all_candidate_contours = []  # 调试用：记录所有候选轮廓

            for contour in contours:
                rect = cv2.minAreaRect(contour)
                (cx, cy), (w, h), angle = rect
                ratio = min(w, h) / max(w, h) if max(w, h) > 0 else 0
                area = cv2.contourArea(contour)

                # 记录所有候选轮廓（调试用）
                all_candidate_contours.append({
                    'contour': contour,
                    'center': (cx, cy),
                    'w': w, 'h': h,
                    'area': area,
                    'ratio': ratio
                })

                # Y坐标范围检查（新增）
                if not (y_min_threshold <= cy <= y_max_threshold):
                    config.log.logger.debug(f"pvcPallet 轮廓Y坐标超出范围: {cy} (范围: {y_min_threshold}-{y_max_threshold})")
                    continue

                # 面积检查（新增）
                if not (pillar_area_min <= area <= pillar_area_max):
                    config.log.logger.debug(f"pvcPallet 轮廓面积不符合: {area} (范围: {pillar_area_min}-{pillar_area_max})")
                    continue

                # 原有：尺寸和长宽比检查
                if (pillar_size_min <= w <= pillar_size_max and
                    pillar_size_min <= h <= pillar_size_max and
                    ratio >= pillar_aspect_ratio):
                    square_contours.append({'contour': contour, 'rect': rect, 'center': (cx, cy), 'w': w, 'h': h, 'area': area})

            config.log.logger.debug(f"pvcPallet 筛选出 {len(square_contours)} 个正方形轮廓")

            # 5. 从左到右排序，选择前两个
            square_contours.sort(key=lambda x: x['center'][0])

            if len(square_contours) < 2:
                config.log.logger.error(f"pvcPallet 找不到两个立柱端面, 仅找到 {len(square_contours)} 个")
                self.err_id = 5001
                return False, None

            left_pillar = square_contours[0]
            right_pillar = square_contours[1]

            config.log.logger.debug(f"pvcPallet 左立柱: center={left_pillar['center']}, area={left_pillar.get('area', 0):.0f}")
            config.log.logger.debug(f"pvcPallet 右立柱: center={right_pillar['center']}, area={right_pillar.get('area', 0):.0f}")

            # 6. 计算3D坐标（使用带滤波的深度中位数）
            depth1 = self._get_contour_median_depth_filtered(left_pillar['contour'], np_depth, z_min, z_max)
            depth2 = self._get_contour_median_depth_filtered(right_pillar['contour'], np_depth, z_min, z_max)

            if depth1 is None or depth2 is None:
                config.log.logger.error("pvcPallet 立柱端面深度无效")
                self.err_id = 5003
                return False, None

            # 深度一致性验证（新增）
            depth_diff = abs(depth1 - depth2)
            if depth_diff > pillar_depth_diff_max:
                config.log.logger.warning(f"pvcPallet 立柱深度差异过大: {depth_diff:.0f}mm (阈值: {pillar_depth_diff_max}mm)")

            x1, y1, z1 = self.depth2xyz(left_pillar['center'][0], left_pillar['center'][1], depth1)
            x2, y2, z2 = self.depth2xyz(right_pillar['center'][0], right_pillar['center'][1], depth2)

            config.log.logger.debug(f"pvcPallet 左立柱3D: ({x1:.0f}, {y1:.0f}, {z1:.0f})")
            config.log.logger.debug(f"pvcPallet 右立柱3D: ({x2:.0f}, {y2:.0f}, {z2:.0f})")

            # 7. 计算端面连线角度
            pillar_angle = math.atan2(y2 - y1, x2 - x1) * 180 / np.pi
            perpendicular_angle = pillar_angle
            if perpendicular_angle > 180:
                perpendicular_angle -= 180
            if perpendicular_angle < -90:
                perpendicular_angle += 180

            config.log.logger.info(f"pvcPallet 端面角度: {pillar_angle:.1f}°")

            # 8. 托盘底板深度切片和直线检测（优化）
            base_mask = (np_depth >= base_z_min) & (np_depth <= base_z_max)
            base_binary = np.zeros_like(np_depth, dtype=np.uint8)
            base_binary[base_mask] = 255

            # 优化：降低Canny阈值，增强边缘连接
            base_edges = cv2.Canny(base_binary, 30, 80)  # 从50,100降低到30,80
            # 增加形态学闭运算连接断裂边缘
            kernel_edge = np.ones((5, 5), np.uint8)
            base_edges = cv2.morphologyEx(base_edges, cv2.MORPH_CLOSE, kernel_edge)
            base_edges = cv2.dilate(base_edges, np.ones((3, 3), np.uint8), iterations=2)  # 增加膨胀次数

            # 调试模式：保存边缘检测结果
            #if debug_mode:
            debug_edges = cv2.cvtColor(base_edges, cv2.COLOR_GRAY2BGR)
            if config.params.get('DEBUG_SHOW_IMG', False):
                cv2.imshow("debug_edges"+self.id, debug_edges)
                cv2.waitKey(1)
            # 9. 霍夫直线检测（使用优化后的参数）
            lines = cv2.HoughLinesP(base_edges, 1, np.pi/180,
                                    hough_threshold,
                                    min_line_length,
                                    max_line_gap)

            # 10. 找到垂直直线（增强版：添加直线验证）
            best_line = None
            min_angle_diff = float('inf')

            pallet_angle_temp = perpendicular_angle + 90
            if pallet_angle_temp <= -90:
                pallet_angle_temp += 180
            elif pallet_angle_temp > 90:
                pallet_angle_temp -= 180
            pallet_angle = pallet_angle_temp
            config.log.logger.info(f"pvcPallet 垂直角度: {pallet_angle:.1f}°")
            all_detected_lines = []  # 调试用

            # 计算两支柱中心连线（新增：用于计算与霍夫直线的交点）
            pillar_px1, pillar_py1 = left_pillar['center']
            pillar_px2, pillar_py2 = right_pillar['center']

            if lines is not None:
                config.log.logger.debug(f"pvcPallet 霍夫检测到 {len(lines)} 条直线")
                for line in lines:
                    x1_line, y1_line, x2_line, y2_line = line[0]
                    line_angle = math.atan2(y2_line - y1_line, x2_line - x1_line) * 180 / np.pi
                    line_length = math.sqrt((x2_line - x1_line)**2 + (y2_line - y1_line)**2)
                    line_center_y = (y1_line + y2_line) / 2
                    line_center_x = (x1_line + x2_line) / 2

                    if line_angle <= -90:
                        line_angle += 180
                    elif line_angle > 90:
                        line_angle -= 180

                    # 计算霍夫直线与支柱中心连线的交点（新增）
                    intersection_x = None
                    intersection_y = None
                    angle_diff = abs(abs(line_angle - perpendicular_angle) - 90)
                    if angle_diff > 5:
                        continue
                    # 判断直线是否平行（避免除以零）
                    denominator = (x2_line - x1_line) * (pillar_py2 - pillar_py1) - (y2_line - y1_line) * (pillar_px2 - pillar_px1)
                    if abs(denominator) > 1e-6:  # 不平行
                        # 使用参数方程求交点
                        t = ((pillar_px1 - x1_line) * (pillar_py2 - pillar_py1) - (pillar_py1 - y1_line) * (pillar_px2 - pillar_px1)) / denominator
                        intersection_x = x1_line + t * (x2_line - x1_line)
                        intersection_y = y1_line + t * (y2_line - y1_line)

                    # 记录所有检测到的直线（调试用）
                    all_detected_lines.append({
                        'line': line,
                        'angle': line_angle,
                        'length': line_length,
                        'center_y': line_center_y,
                        'intersection_x': intersection_x,  # 新增：交点X坐标
                        'intersection_y': intersection_y   # 新增：交点Y坐标
                    })


                    # 直线验证：长度足够
                    if line_length < min_line_length:
                        config.log.logger.info(f"pvcPallet 直线长度过短: {line_length:.0f}mm (阈值: {min_line_length}mm)")
                        continue

                    angle_diff = abs(abs(line_angle - perpendicular_angle) - 90)
                    if angle_diff < 5:
                        cv2.line(color_image, (x1_line, y1_line), (x2_line, y2_line), (255, 0, 0), 2)

                    config.log.logger.info(f"pvcPallet 检测到直线角度: {line_angle:.1f}°, 垂直角度差: {angle_diff:.1f}°, 交点X: {intersection_x:.1f}" if intersection_x is not None else f"pvcPallet 检测到直线角度: {line_angle:.1f}°, 垂直角度差: {angle_diff:.1f}°, 无交点")

                # 选择最佳直线：垂直度符合要求且交点X值最小（新增）
                min_intersection_x = float('inf')
                for line_data in all_detected_lines:
                    angle_diff = abs(abs(line_data['angle'] - perpendicular_angle) - 90)
                    if angle_diff < perpendicular_tolerance:
                        intersection_x = line_data.get('intersection_x')
                        if intersection_x is not None and intersection_x < min_intersection_x:
                            min_intersection_x = intersection_x
                            best_line = line_data['line']
                            pallet_angle = line_data['angle']
                if config.params.get('DEBUG_SHOW_IMG', False):
                    cv2.imshow("color_image_line"+self.id, color_image)
                    cv2.waitKey(1)
                if best_line is not None:
                    config.log.logger.info(f"pvcPallet 找到托盘边界直线, 角度: {pallet_angle:.1f}°, 角度差: {min_angle_diff:.1f}°")
                else:
                    config.log.logger.warning(f"pvcPallet 未找到符合条件的托盘边界直线, 使用计算角度: {perpendicular_angle:.1f}°")
            else:
                config.log.logger.warning(f"pvcPallet 霍夫直线检测失败, 使用计算角度: {perpendicular_angle:.1f}°")

            # 11. 保存可视化结果（增强版）
            self.mat_result = self._visualize_pvc_pallet_debug(
                color_image, left_pillar, right_pillar,
                best_line, (x1, y1, z1), (x2, y2, z2), pallet_angle,
                all_candidate_contours, all_detected_lines,
                debug_mode, debug_pillar_slice if debug_mode else None,
                debug_edges if debug_mode else None
            )

            # 12. 两立柱距离验证（新增）
            pillar_distance = math.sqrt((x2 - x1)**2 + (y2 - y1)**2 + (z2 - z1)**2)
            distance_expected = 100.0  # 期望距离 10cm = 100mm
            distance_tolerance = 10.0   # 误差 ±1cm = ±10mm
            distance_min = distance_expected - distance_tolerance  # 90mm
            distance_max = distance_expected + distance_tolerance  # 110mm

            if distance_min <= pillar_distance <= distance_max:
                config.log.logger.info(f"pvcPallet 两立柱距离正常: {pillar_distance:.1f}mm (期望: {distance_expected:.0f}±{distance_tolerance:.0f}mm)")
            else:
                config.log.logger.warning(f"pvcPallet 两立柱距离异常: {pillar_distance:.1f}mm (期望: {distance_expected:.0f}±{distance_tolerance:.0f}mm)")

            result = {
                'pillar1': {'x': int(x1), 'y': int(y1), 'z': int(z1)},
                'pillar2': {'x': int(x2), 'y': int(y2), 'z': int(z2)},
                'angle': round(float(pallet_angle), 1)
            }

            config.log.logger.info(f"pvcPallet 检测成功: pillar1={result['pillar1']}, pillar2={result['pillar2']}, angle={result['angle']}°")
            return True, result

        except Exception as e:
            config.log.logger.error(f"pvcPallet 任务执行失败: {e}")
            import traceback
            config.log.logger.error(traceback.format_exc())
            return False, None

    # ========== 胚布码垛任务函数 ==========

    def task_finished_pallet(self, color_image, np_depth):
        """成品托盘识别任务

        使用霍夫直线检测托盘边缘，计算托盘中心位置和角度

        Returns:
            (success_bool, result_dict)
            result_dict: {
                "x": int, "y": int, "z": int, "w": float  # 中心坐标和角度
            }
        """
        try:
            config.log.logger.info(f"[task_finished_pallet] 任务开始, camera:{self.id}")

            # 获取相机配置
            camera_cfg = config.params.get('camera', {}).get('pallet_center', {}).get('FINISHED_PALLET', {})
            x_min = camera_cfg.get('x_min', -1300)
            x_max = camera_cfg.get('x_max', 1300)
            y_min = camera_cfg.get('y_min', -300)
            y_max = camera_cfg.get('y_max', 300)

            depth_ranges = config.params.get('depth_ranges', {}).get('finished_pallet', [1100, 1300])
            z_min, z_max = depth_ranges

            xyz_range = (x_min, x_max, y_min, y_max, z_min, z_max)

            # 调用核心算法
            detection_result = self._detect_pallet_edge_hough(color_image, np_depth, xyz_range)

            if not detection_result["success"]:
                config.log.logger.warning("[task_finished_pallet] 托盘检测失败")
                return False, None

            center = detection_result["center"]
            angle = detection_result["angle"]

            # 计算2D投影点
            px, py = self.xyz2depth(center[0], center[1], center[2])
            result = {
                "x": center[0],
                "y": center[1],
                "z": center[2],
                "w": round(float(angle), 1),
                "draw_pt":[px, py]
            }

            config.log.logger.info(f"[task_finished_pallet] 检测成功: {result}")
            return True, result

        except Exception as e:
            config.log.logger.error(f"[task_finished_pallet] 任务执行失败: {e}")
            import traceback
            config.log.logger.error(traceback.format_exc())
            return False, None

    def task_buffer_pallet(self, color_image, np_depth):
        """缓冲托盘识别任务

        使用HSV颜色分割识别双支架顶面，计算托盘中心位置和角度

        Returns:
            (success_bool, result_dict)
            result_dict: {
                "x": int, "y": int, "z": int, "w": float  # 中心坐标和角度
            }
        """
        try:
            config.log.logger.info(f"[task_buffer_pallet] 任务开始, camera:{self.id}")

            # 获取相机配置
            camera_cfg = config.params.get('camera', {}).get('pallet_center', {}).get('BUFFER_PALLET', {})
            x_min = camera_cfg.get('x_min', -800)
            x_max = camera_cfg.get('x_max', 800)
            y_min = camera_cfg.get('y_min', -300)
            y_max = camera_cfg.get('y_max', 300)

            depth_ranges = config.params.get('depth_ranges', {}).get('buffer_pallet', [750, 850])
            z_min, z_max = depth_ranges

            xyz_range = (x_min, x_max, y_min, y_max, z_min, z_max)

            # 调用核心算法
            detection_result = self._detect_buffer_brackets(color_image, np_depth, xyz_range)

            if not detection_result["success"]:
                config.log.logger.warning("[task_buffer_pallet] 支架检测失败")
                return False, None

            center = detection_result["center"]
            angle = detection_result["angle"]

            # 计算2D投影点
            px, py = self.xyz2depth(center[0], center[1], center[2])

            result = {
                "x": center[0],
                "y": center[1],
                "z": center[2],
                "w": round(float(angle), 1),
                "draw_pt": [px, py]
            }

            config.log.logger.info(f"[task_buffer_pallet] 检测成功: {result}")
            return True, result

        except Exception as e:
            config.log.logger.error(f"[task_buffer_pallet] 任务执行失败: {e}")
            import traceback
            config.log.logger.error(traceback.format_exc())
            return False, None

    def task_partition_gap(self, color_image, np_depth):
        """缓存托盘隔板间距识别任务

        使用边缘检测识别两组隔板（上下分组），计算间距

        Returns:
            (success_bool, result_dict)
            result_dict: {
                "gap_distance": int,      # 间距值（mm）
                "gap_center": [x, y, z],  # 间距中心点
                "upper_center": [x, y, z],# 上组隔板中心
                "lower_center": [x, y, z],# 下组隔板中心
                "upper_count": int,       # 上组隔板数量
                "lower_count": int,       # 下组隔板数量
                "draw_pt": [px, py]       # 2D投影点
            }
        """
        try:
            config.log.logger.info(f"[task_partition_gap] 任务开始, camera:{self.id}")

            # 获取相机配置
            camera_cfg = config.params.get('camera', {}).get('pallet_center', {}).get('PARTITION_GAP', {})
            x_min = camera_cfg.get('x_min', -800)
            x_max = camera_cfg.get('x_max', 800)
            y_min = camera_cfg.get('y_min', -300)
            y_max = camera_cfg.get('y_max', 300)
            z_min = camera_cfg.get('z_min', 750)
            z_max = camera_cfg.get('z_max', 850)

            xyz_range = (x_min, x_max, y_min, y_max, z_min, z_max)

            # 调用核心算法
            detection_result = self._detect_partition_boards(color_image, np_depth, xyz_range)

            if not detection_result["success"]:
                config.log.logger.warning("[task_partition_gap] 隔板检测失败")
                return False, None

            # === 可视化绘制：在原始图像上绘制检测到的隔板 ===
            if "boards" in detection_result:
                upper_boards = detection_result["boards"].get("upper", [])
                lower_boards = detection_result["boards"].get("lower", [])

                # 收集上组隔板的中心点
                upper_centers_2d = []
                # 绘制上组隔板（绿色）
                for board in upper_boards:
                    contour = board["contour"]
                    center_2d = board["center_2d"]
                    center_3d = board["center_3d"]
                    upper_centers_2d.append(center_2d)

                    # 绘制轮廓
                    cv2.drawContours(color_image, [contour], -1, (0, 255, 0), 2)
                    # 绘制中心点
                    cv2.circle(color_image, center_2d, 5, (0, 255, 0), -1)
                    # 标注3D坐标
                    cv2.putText(color_image, f"U({center_3d[0]},{center_3d[1]},{center_3d[2]})",
                               (center_2d[0] + 10, center_2d[1] - 10),
                               cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 0), 1)

                # 绘制上组隔板之间的连线（绿色细线）
                for i in range(len(upper_centers_2d) - 1):
                    cv2.line(color_image, upper_centers_2d[i], upper_centers_2d[i + 1], (0, 200, 0), 1)

                # 收集下组隔板的中心点
                lower_centers_2d = []
                # 绘制下组隔板（蓝色）
                for board in lower_boards:
                    contour = board["contour"]
                    center_2d = board["center_2d"]
                    center_3d = board["center_3d"]
                    lower_centers_2d.append(center_2d)

                    # 绘制轮廓
                    cv2.drawContours(color_image, [contour], -1, (255, 0, 0), 2)
                    # 绘制中心点
                    cv2.circle(color_image, center_2d, 5, (255, 0, 0), -1)
                    # 标注3D坐标
                    cv2.putText(color_image, f"L({center_3d[0]},{center_3d[1]},{center_3d[2]})",
                               (center_2d[0] + 10, center_2d[1] - 10),
                               cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 0, 0), 1)

                # 绘制下组隔板之间的连线（蓝色细线）
                for i in range(len(lower_centers_2d) - 1):
                    cv2.line(color_image, lower_centers_2d[i], lower_centers_2d[i + 1], (200, 0, 0), 1)

                # 绘制上下组中心之间的连线（黄色）
                upper_center_2d = self.xyz2depth(
                    detection_result["upper_center"][0],
                    detection_result["upper_center"][1],
                    detection_result["upper_center"][2]
                )
                lower_center_2d = self.xyz2depth(
                    detection_result["lower_center"][0],
                    detection_result["lower_center"][1],
                    detection_result["lower_center"][2]
                )
                cv2.line(color_image, upper_center_2d, lower_center_2d, (0, 255, 255), 2)

                config.log.logger.debug(f"[task_partition_gap] 已绘制 {len(upper_boards)} 上组, {len(lower_boards)} 下组隔板")

            # 构造返回结果
            gap_center = detection_result["gap_center"]
            px, py = self.xyz2depth(gap_center[0], gap_center[1], gap_center[2])

            result = {
                "gap_distance": detection_result["gap_distance"],
                "gap_center": gap_center,
                "upper_center": detection_result["upper_center"],
                "lower_center": detection_result["lower_center"],
                "upper_count": detection_result["upper_count"],
                "lower_count": detection_result["lower_count"],
                "draw_pt": [px, py]
            }

            config.log.logger.info(f"[task_partition_gap] 检测成功: {result}")
            return True, result

        except Exception as e:
            config.log.logger.error(f"[task_partition_gap] 任务执行失败: {e}")
            import traceback
            config.log.logger.error(traceback.format_exc())
            return False, None

    def _detect_partition_boards(self, color_image, np_depth, xyz_range):
        """检测两组隔板并计算间距（上下分组）

        算法流程：
        1. XYZ空间范围滤波生成深度蒙版
        2. 形态学去噪
        3. 边缘检测（Canny）
        4. 轮廓检测与筛选
        5. 分组（上/下）- 按 Y 坐标分组
        6. 计算间距

        Args:
            color_image: 彩色图像
            np_depth: 深度图像
            xyz_range: (x_min, x_max, y_min, y_max, z_min, z_max)

        Returns:
            dict: {
                "success": bool,
                "gap_distance": int,
                "gap_center": [x, y, z],
                "upper_center": [x, y, z],
                "lower_center": [x, y, z],
                "upper_count": int,
                "lower_count": int
            }
        """
        try:
            config.log.logger.debug("[_detect_partition_boards] 开始检测隔板")

            x_min, x_max, y_min, y_max, z_min, z_max = xyz_range

            # 获取算法配置参数
            partition_cfg = config.params.get('partition_gap', {})
            canny_threshold_low = partition_cfg.get('canny_threshold_low', 50)
            canny_threshold_high = partition_cfg.get('canny_threshold_high', 150)
            board_area_min = partition_cfg.get('board_area_min', 500)
            board_area_max = partition_cfg.get('board_area_max', 10000)
            min_valid_points = partition_cfg.get('min_valid_points', 50)
            min_boards_per_group = partition_cfg.get('min_boards_per_group', 1)
            max_boards_per_group = partition_cfg.get('max_boards_per_group', 5)


            intr = self.depth_calib_intr
            if len(intr) < 6:
                config.log.logger.error("[_detect_buffer_brackets] 深度内参无效")
                return {"success": False, "center": [0, 0, 0], "angle": 0, "brackets": []}

            fx, fy = intr[0], intr[4]
            cx, cy = intr[2], intr[5]
            
            # 1. XYZ空间范围滤波生成深度蒙版
            h, w = np_depth.shape
            depth_mask = np.zeros((h, w), dtype=np.uint8)
            # 点云深度蒙版（使用NumPy向量化）
            u_coords, v_coords = np.meshgrid(np.arange(w), np.arange(h))
            #显示深度图像

            # 深度范围滤波
            depth_filter = (np_depth >= z_min) & (np_depth <= z_max)

            # 批量转换像素坐标到3D坐标（仅对有效深度点）
            valid_depths = np_depth[depth_filter]
            valid_u = u_coords[depth_filter]
            valid_v = v_coords[depth_filter]

            x_3d = (valid_u - cx) * valid_depths / fx
            y_3d = (valid_v - cy) * valid_depths / fy
            z_3d = valid_depths

            # XYZ范围滤波
            xyz_filter = (x_3d >= x_min) & (x_3d <= x_max) & \
                         (y_3d >= y_min) & (y_3d <= y_max)

            # 将满足条件的点投影回2D
            coords = np.where(depth_filter)
            filtered_u = coords[1][xyz_filter]
            filtered_v = coords[0][xyz_filter]
            depth_mask[filtered_v, filtered_u] = 255
            
            # for py in range(h):
            #     for px in range(w):
            #         depth_val = np_depth[py, px]
            #         if depth_val == 0:
            #             continue
            #         xyz = self.depth2xyz(px, py, depth_val)
            #         x, y, z = xyz
            #         if (x_min <= x <= x_max and y_min <= y <= y_max and z_min <= z <= z_max):
            #             depth_mask[py, px] = 255

            valid_pixel_count = cv2.countNonZero(depth_mask)
            if valid_pixel_count < min_valid_points:
                config.log.logger.warning(f"[_detect_partition_boards] 有效像素过少: {valid_pixel_count}")
                return {"success": False}

            # 2. 形态学去噪
            kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (25, 5))
            depth_mask = cv2.morphologyEx(depth_mask, cv2.MORPH_CLOSE, kernel)
            depth_mask = cv2.morphologyEx(depth_mask, cv2.MORPH_OPEN, kernel)

            # 3. 边缘检测（Canny）
            edges = cv2.Canny(depth_mask, canny_threshold_low, canny_threshold_high)

            # 4. 轮廓检测与筛选
            contours, _ = cv2.findContours(edges, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

            valid_boards = []
            for contour in contours:
                area = cv2.contourArea(contour)
                if board_area_min <= area <= board_area_max:
                    # 获取轮廓的边界框
                    x, y, w_rect, h_rect = cv2.boundingRect(contour)

                    # 获取轮廓的中心点
                    M = cv2.moments(contour)
                    if M["m00"] != 0:
                        cx = int(M["m10"] / M["m00"])
                        cy = int(M["m01"] / M["m00"])

                        # 判断cx在画面的左半边还是右半边
                        # 如果在左半边，使用轮廓最左侧坐标；如果在右半边，使用轮廓最右侧坐标
                        if cx < w / 2:
                            cx = x  # 使用轮廓最左侧坐标
                        else:
                            cx = x + w_rect  # 使用轮廓最右侧坐标

                        # 获取深度值
                        depth_val = 800#np_depth[cy, cx]
                        if depth_val > 0:
                            xyz = self.depth2xyz(cx, cy, depth_val)
                            valid_boards.append({
                                "contour": contour,
                                "center_2d": (cx, cy),
                                "center_3d": xyz
                            })

            if len(valid_boards) < 2:
                config.log.logger.warning(f"[_detect_partition_boards] 检测到的隔板数量不足: {len(valid_boards)}")
                return {"success": False}

            # 5. 分组（上/下）- 按 Y 坐标分组
            # 计算所有隔板的平均Y坐标作为分界线
            avg_y = sum(board["center_3d"][1] for board in valid_boards) / len(valid_boards)

            upper_boards = [board for board in valid_boards if board["center_3d"][1] < avg_y]
            lower_boards = [board for board in valid_boards if board["center_3d"][1] >= avg_y]

            if (len(upper_boards) < min_boards_per_group or len(upper_boards) > max_boards_per_group or
                len(lower_boards) < min_boards_per_group or len(lower_boards) > max_boards_per_group):
                config.log.logger.warning(f"[_detect_partition_boards] 隔板分组异常: 上{len(upper_boards)} 下{len(lower_boards)}")
                return {"success": False}

            # 计算每组隔板的中心
            upper_center_3d = [0, 0, 0]
            for board in upper_boards:
                upper_center_3d[0] += board["center_3d"][0]
                upper_center_3d[1] += board["center_3d"][1]
                upper_center_3d[2] += board["center_3d"][2]
            upper_center_3d = [int(x / len(upper_boards)) for x in upper_center_3d]

            lower_center_3d = [0, 0, 0]
            for board in lower_boards:
                lower_center_3d[0] += board["center_3d"][0]
                lower_center_3d[1] += board["center_3d"][1]
                lower_center_3d[2] += board["center_3d"][2]
            lower_center_3d = [int(x / len(lower_boards)) for x in lower_center_3d]

            # 6. 计算间距
            gap_distance = int(np.linalg.norm(np.array(lower_center_3d) - np.array(upper_center_3d)))

            # 计算间距中心点
            gap_center = [
                int((upper_center_3d[0] + lower_center_3d[0]) / 2),
                int((upper_center_3d[1] + lower_center_3d[1]) / 2),
                int((upper_center_3d[2] + lower_center_3d[2]) / 2)
            ]

            config.log.logger.debug(f"[_detect_partition_boards] 检测成功: 间距={gap_distance}mm, 上={len(upper_boards)}, 下={len(lower_boards)}")

            return {
                "success": True,
                "gap_distance": gap_distance,
                "gap_center": gap_center,
                "upper_center": upper_center_3d,
                "lower_center": lower_center_3d,
                "upper_count": len(upper_boards),
                "lower_count": len(lower_boards),
                "boards": {
                    "upper": upper_boards,
                    "lower": lower_boards
                }
            }

        except Exception as e:
            config.log.logger.error(f"[_detect_partition_boards] 检测失败: {e}")
            import traceback
            config.log.logger.error(traceback.format_exc())
            return {"success": False}

    def _classify_finished_placement_status(
        self,
        block_info: Sequence[Dict[str, float]],
        num_blocks: int,
        z_max: float,
        placement_z: float,
        diameter: float,
        height_threshold: float,
    ) -> int:
        """判定成品托盘为空、半满还是满托盘。"""
        if placement_z - diameter < height_threshold:
            return 2

        empty_threshold = z_max - 100
        if len(block_info) == num_blocks and all(
            float(block.get("z_height", empty_threshold - 1)) > empty_threshold
            for block in block_info
        ):
            return 0

        return 1

    def task_finished_placement(self, color_image, np_depth):
        """成品放置位置识别任务

        基于区块分割算法查找成品托盘上的可用放置位置

        算法流程：
        1. 点云XYZ范围滤波
        2. 按y方向分割区块（1cm或2cm）
        3. 每个区块内z值分位数统计
        4. 查找连续区块满足布捆直径要求
        5. 选择z值最大的位置（最低的可放置点）

        Returns:
            (success_bool, result_dict)
            result_dict: {
                "x": int, "y": int, "z": int, "w": float  # 放置位置坐标和角度
            }
        """
        try:
            config.log.logger.info(f"[task_finished_placement] 任务开始, camera:{self.id}")

            # 获取配置参数
            placement_cfg = config.params.get('finished_placement', {})
            x_min = placement_cfg.get('x_min', -1050)
            x_max = placement_cfg.get('x_max', 1050)
            y_min = placement_cfg.get('y_min', -600)
            y_max = placement_cfg.get('y_max', 600)
            z_min = placement_cfg.get('z_min', 1000)
            z_max = placement_cfg.get('z_max', 2300)

            placement_params = config.params.get('placement', {})
            block_size = placement_params.get('block_size', 10)  # 区块大小（mm）
            percentile_min = placement_params.get('percentile_min', 10)  # 分位数下限（%）
            percentile_max = placement_params.get('percentile_max', 20)  # 分位数上限（%）
            min_valid_points = placement_params.get('min_valid_points', 10)  # 最小有效点数
            roll_diameter = self.task["task"]["diameter"]+20  # 布捆直径（mm）
            height_threshold = placement_params.get('height_threshold', 1800)  # 托盘已满阈值（mm）

            # 计算需要的连续区块数量
            required_blocks = max(1, int(round(roll_diameter / block_size)))
            config.log.logger.info(f"[task_finished_placement] 需要连续区块数: {required_blocks} (区块大小={block_size}mm, 布捆直径={roll_diameter}mm)")

            # 获取深度内参
            intr = self.depth_calib_intr
            if len(intr) < 6:
                config.log.logger.error("[task_finished_placement] 深度内参无效")
                return False, None

            fx, fy = intr[0], intr[4]
            cx, cy = intr[2], intr[5]
            height, width = np_depth.shape

            # ========== 步骤1: 点云XYZ范围滤波 ==========
            # 创建像素坐标网格
            u_coords, v_coords = np.meshgrid(np.arange(width), np.arange(height))

            # 深度范围滤波
            depth_mask = (np_depth >= z_min) & (np_depth <= z_max)
            if not np.any(depth_mask):
                config.log.logger.warning("[task_finished_placement] 深度范围内无有效点")
                return False, None

            # 批量转换像素坐标到3D坐标
            valid_depths = np_depth[depth_mask]
            valid_u = u_coords[depth_mask]
            valid_v = v_coords[depth_mask]

            x_3d = (valid_u - cx) * valid_depths / fx
            y_3d = (valid_v - cy) * valid_depths / fy
            z_3d = valid_depths

            # XYZ范围滤波
            xyz_mask = (x_3d >= x_min) & (x_3d <= x_max) & \
                       (y_3d >= y_min) & (y_3d <= y_max)

            # 获取滤波后的点云
            filtered_x = x_3d[xyz_mask]
            filtered_y = y_3d[xyz_mask]
            filtered_z = z_3d[xyz_mask]

            if len(filtered_x) < 100:
                config.log.logger.warning(f"[task_finished_placement] 滤波后点数量过少: {len(filtered_x)}")
                return False, None

            config.log.logger.info(f"[task_finished_placement] 滤波后点数量: {len(filtered_x)}")

            # ========== 步骤2: 按y方向分割区块 ==========
            # 计算y方向区块边界
            y_blocks = np.arange(y_min, y_max + block_size, block_size)
            num_blocks = len(y_blocks) - 1

            config.log.logger.info(f"[task_finished_placement] Y方向区块数量: {num_blocks}, 区间: {y_min}~{y_max}mm")

            # 存储每个区块的信息
            block_info = []  # 每个元素: (y_center, x_center, z_height)

            for i in range(num_blocks):
                y_start = y_blocks[i]
                y_end = y_blocks[i + 1]

                # 找到当前y区间内的点
                in_block = (filtered_y >= y_start) & (filtered_y < y_end)
                block_x = filtered_x[in_block]
                block_y = filtered_y[in_block]
                block_z = filtered_z[in_block]

                # 检查有效点数量
                if len(block_z) < min_valid_points:
                    continue

                # ========== 步骤3: z值分位数统计 ==========
                # 对z值排序，提取10%-20%分位数
                sorted_z = np.sort(block_z)
                q_low_idx = max(0, int(len(sorted_z) * percentile_min / 100))
                q_high_idx = min(len(sorted_z), int(len(sorted_z) * percentile_max / 100))

                if q_high_idx > q_low_idx:
                    z_height = np.mean(sorted_z[q_low_idx:q_high_idx])
                else:
                    z_height = np.mean(sorted_z)

                # 计算区块中心坐标
                y_center = (y_start + y_end) / 2
                x_center = (x_min + x_max) / 2  # 使用x范围中心

                block_info.append({
                    'y_center': y_center,
                    'x_center': x_center,
                    'z_height': z_height,
                    'block_idx': i
                })

                config.log.logger.debug(f"[task_finished_placement] 区块{i}: y={y_center:.1f}, z={z_height:.1f}, 点数={len(block_z)}")

            if len(block_info) < required_blocks:
                config.log.logger.warning(f"[task_finished_placement] 有效区块数量不足: {len(block_info)} < {required_blocks}")
                return False, None

            # ========== 步骤4: 查找连续区块满足布捆直径要求 ==========
            # 按y值从小到大排序
            block_info.sort(key=lambda b: b['y_center'])

            # 存储所有满足条件的连续区块组合
            valid_placements = []

            for i in range(len(block_info) - required_blocks + 1):
                # 检查连续的required_blocks个区块
                continuous_blocks = block_info[i:i + required_blocks]

                # 验证y方向的连续性（相邻区块y差值应该接近block_size）
                is_continuous = True
                for j in range(len(continuous_blocks) - 1):
                    y_diff = continuous_blocks[j + 1]['y_center'] - continuous_blocks[j]['y_center']
                    if abs(y_diff - block_size) > block_size * 0.5:  # 允许50%误差
                        is_continuous = False
                        break

                if not is_continuous:
                    continue

                # 计算该连续区域的放置高度值（取z的最小值）
                z_min_in_region = min(b['z_height'] for b in continuous_blocks)

                # 计算该连续区域的中心坐标
                region_y_center = sum(b['y_center'] for b in continuous_blocks) / required_blocks
                region_x_center = sum(b['x_center'] for b in continuous_blocks) / required_blocks

                valid_placements.append({
                    'x': region_x_center,
                    'y': region_y_center,
                    'z': z_min_in_region,
                    'blocks': continuous_blocks
                })

                config.log.logger.debug(f"[task_finished_placement] 连续区块 {i}-{i+required_blocks-1}: y={region_y_center:.1f}, z={z_min_in_region:.1f}")

            if len(valid_placements) == 0:
                config.log.logger.warning("[task_finished_placement] 未找到满足条件的连续区块")
                return False, None

            # ========== 步骤5: 选择z值最大的位置（最低的可放置点） ==========
            # 按z值从大到小排序，选择z值最大的（最低位置）
            valid_placements.sort(key=lambda p: p['z'], reverse=True)
            best_placement = valid_placements[0]

            placement_x = best_placement['x']
            placement_y = best_placement['y']
            placement_z = best_placement['z']
            placement_status = self._classify_finished_placement_status(
                block_info=block_info,
                num_blocks=num_blocks,
                z_max=float(z_max),
                placement_z=float(placement_z),
                diameter=float(self.task["task"]["diameter"]),
                height_threshold=float(height_threshold),
            )

            config.log.logger.info(
                f"[task_finished_placement] 最佳放置位置: x={placement_x:.1f}, "
                f"y={placement_y:.1f}, z={placement_z:.1f}, status={placement_status}"
            )

            # ========== 步骤6: 计算最终结果 ==========
            px, py = self.xyz2depth(int(placement_x), int(placement_y), int(placement_z))

            result = {
                "x": int(placement_x),
                "y": int(placement_y),
                "z": int(placement_z),
                "w": 0.0,
                "draw_pt": [px, py],
                "status": placement_status,
            }

            if placement_status == 2:
                config.log.logger.warning(
                    f"[task_finished_placement] 托盘已满: z={placement_z:.1f}, "
                    f"threshold={height_threshold}, status={placement_status}"
                )
                self.err_id = 3002

            config.log.logger.info(f"[task_finished_placement] 检测成功: {result}")
            return True, result

        except Exception as e:
            config.log.logger.error(f"[task_finished_placement] 任务执行失败: {e}")
            import traceback
            config.log.logger.error(traceback.format_exc())
            return False, None

    def _classify_buffer_placement_status(
        self,
        placement_z: float,
        diameter: float,
        z_max: float,
        pla_z_min: float,
    ) -> int:
        """判定缓存托盘为空、半满还是满状态。"""
        if placement_z - diameter < pla_z_min:
            return 2

        if placement_z > z_max - 50:
            return 0

        return 1

    def task_buffer_placement(self, color_image, np_depth):
        """缓冲放置位置识别任务

        查找缓冲托盘上的可用放置位置

        Returns:
            (success_bool, result_dict)
            result_dict: {
                "x": int, "y": int, "z": int, "w": float  # 放置位置坐标和角度
            }
        """
        try:
            config.log.logger.info(f"[task_buffer_placement] 任务开始, camera:{self.id}")

            # 获取相机配置
            camera_cfg = config.params.get('camera', {}).get('pallet_center', {}).get('BUFFER_PLACEMENT', {})
            x_min = camera_cfg.get('x_min', -250)
            x_max = camera_cfg.get('x_max', 250)
            y_min = camera_cfg.get('y_min', -140)
            y_max = camera_cfg.get('y_max', 140)
            z_min = camera_cfg.get('z_min', 800)
            z_max = camera_cfg.get('z_max', 2000)
            pla_z_min = camera_cfg.get('pla_z_min', 1100)

            xyz_range = (x_min, x_max, y_min, y_max, z_min, z_max)

            # 调用核心算法查找放置位置
            placement_result = self._get_roi_depth_object(color_image, np_depth, xyz_range,  'BUFFER_PLACEMENT')
            #self._detect_cylindrical_object(color_image, np_depth, 'GRAB_PVC', 'pvc_diameter', 'grabPVC')
            
            if not placement_result["success"]:
                config.log.logger.warning("[task_buffer_placement] 放置位置查找失败")
                return False, None

            position = placement_result["position"]

            # 计算2D投影点
            px, py = self.xyz2depth(position[0], position[1], position[2])
            placement_status = self._classify_buffer_placement_status(
                placement_z=float(position[2]),
                diameter=float(self.task["task"]["diameter"]),
                z_max=float(z_max),
                pla_z_min=float(pla_z_min),
            )

            result = {
                "x": position[0],
                "y": position[1],
                "z": position[2],
                "w": round(float(position[3]), 1),
                "draw_pt": [px, py],
                "status": placement_status,
            }

            if placement_status == 2:
                self.err_id = 4002

            config.log.logger.info(
                f"[task_buffer_placement] 检测成功: {result}, "
                f"pla_z_min:{pla_z_min}, z_max:{z_max}"
            )
            return True, result

        except Exception as e:
            config.log.logger.error(f"[task_buffer_placement] 任务执行失败: {e}")
            import traceback
            config.log.logger.error(traceback.format_exc())
            return False, None

    def task_buffer_grab(self, color_image, np_depth):
        """缓冲布卷抓取任务

        检测缓冲托盘上的布卷位置和直径

        Returns:
            (success_bool, result_dict)
            result_dict: {
                "x": int, "y": int, "z": int, "w": float, "d": float  # 位置坐标、角度和直径
            }
        """
        try:
            config.log.logger.info(f"[task_buffer_grab] 任务开始, camera:{self.id}")

            # 简化实现：基于深度分位数统计查找布卷
            # 实际应用中需要使用YOLO检测圆柱体

            camera_cfg = config.params.get('camera', {}).get('pallet_center', {}).get('BUFFER_PLACEMENT', {})
            x_min = camera_cfg.get('x_min', -250)
            x_max = camera_cfg.get('x_max', 250)
            y_min = camera_cfg.get('y_min', -140)
            y_max = camera_cfg.get('y_max', 140)
            z_min = camera_cfg.get('z_min', 800)
            z_max = camera_cfg.get('z_max', 2000)

            xyz_range = (x_min, x_max, y_min, y_max, z_min, z_max)

            # 获取配置参数
            grab_cfg = config.params.get('grab', {})
            max_empty_depth = grab_cfg.get('max_empty_depth', 3000)
            min_diameter = grab_cfg.get('min_roi_diameter', 200)

            # 使用深度分位数查找空槽
            depth_result = self._get_depth_percentile(np_depth, xyz_range)

            if not depth_result["success"]:
                config.log.logger.warning("[task_buffer_grab] 深度检测失败")
                return False, None

            depth = depth_result["depth"]

            # 检查是否为空槽（深度大于阈值）
            if depth > max_empty_depth:
                config.log.logger.info("[task_buffer_grab] 检测到空槽")
                # 返回空槽位置
                px, py = 0, 0  # 空槽无有效投影点
                result = {
                    "x": 0,
                    "y": 0,
                    "z": depth,
                    "w": 0.0,
                    "d": 0,
                    "dif":0,
                    "draw_pt": [px, py]
                }
                self.err_id = 5002
                return False, result
            # 第二阶段xyz区间（获取布捆抓取线）
            x_min2, x_max2 = x_min, x_max
            y_min2, y_max2 = -150, 150
            z_min2, z_max2 = depth - 50, min(depth + 150, max_empty_depth - 20)
            xyz_range = (x_min2, x_max2, y_min2, y_max2, z_min2, z_max2)

            # 新的长方体区间（获取轮廓投影）
            new_x_min, new_x_max = -1200, 1200
            new_y_min, new_y_max = -140, 140
            new_z_min, new_z_max = depth - 50, min(depth + 200, max_empty_depth - 20)
            new_xyz_range = (new_x_min, new_x_max, new_y_min, new_y_max, new_z_min, new_z_max)

            # 获取深度内参
            intr = self.depth_calib_intr
            if len(intr) < 6:
                config.log.logger.error("[task_buffer_grab] 深度内参无效")
                return False, None

            fx, fy = intr[0], intr[4]
            cx, cy = intr[2], intr[5]
            height, width = np_depth.shape

            # ========== 步骤1: 获取布捆抓取线（参考_detect_cylindrical_object） ==========
            # 创建像素坐标网格
            u_coords, v_coords = np.meshgrid(np.arange(width), np.arange(height))

            # 使用新的深度范围进行滤波
            refined_depth_mask = (np_depth >= z_min2) & (np_depth <= z_max2)
            if not np.any(refined_depth_mask):
                config.log.logger.warning(f"[task_buffer_grab] 精选深度范围内无有效点")
                return False, None

            # 批量转换像素坐标到3D坐标
            refined_depths = np_depth[refined_depth_mask]
            refined_u = u_coords[refined_depth_mask]
            refined_v = v_coords[refined_depth_mask]

            refined_x_3d = (refined_u - cx) * refined_depths / fx
            refined_y_3d = (refined_v - cy) * refined_depths / fx

            # XYZ范围滤波
            refined_xyz_mask = (refined_x_3d >= x_min2) & (refined_x_3d <= x_max2) & \
                               (refined_y_3d >= y_min2) & (refined_y_3d <= y_max2)

            # 创建二值图像
            binary_img = np.zeros((height, width), dtype=np.uint8)
            # 将满足条件的点投影回2D
            refined_coords = np.where(refined_depth_mask)
            filtered_u = refined_coords[1][refined_xyz_mask]
            filtered_v = refined_coords[0][refined_xyz_mask]
            binary_img[filtered_v, filtered_u] = 255

            filtered_points = len(filtered_u)
            config.log.logger.debug(f"[task_buffer_grab] 第二阶段滤波后点数量, count: {filtered_points}")

            if filtered_points < 1000:
                config.log.logger.warning(f"[task_buffer_grab] 第二阶段滤波后点数量过少, count: {filtered_points}")
                return False, None

            #binary_img 形态学处理
            kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (10, 10))
            binary_img = cv2.morphologyEx(binary_img, cv2.MORPH_CLOSE, kernel)
            
            
            # 轮廓检测
            contours, _ = cv2.findContours(binary_img, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            config.log.logger.debug(f"[task_buffer_grab] 候选轮廓数量, count: {len(contours)}")

            if len(contours) == 0:
                config.log.logger.warning("[task_buffer_grab] 未检测到轮廓")
                return False, None

            # 处理最大轮廓
            max_contour = max(contours, key=cv2.contourArea)

            # 获取最小外接旋转矩形
            rect = cv2.minAreaRect(max_contour)
            # 绘制最小外接矩形
            box = cv2.boxPoints(rect)
            box = np.int0(box)
            cv2.drawContours(color_image, [box], 0, (0, 255, 0), 2)


            # 获取尺寸和角度
            size, angle = rect[1], rect[2]
            w_px, h_px = size

            # 确定短边（直径方向）
            short_edge_px = min(w_px, h_px)

            # 使用代表性深度计算直径
            diameter_mm = short_edge_px * depth_result["depth"] / fx

            config.log.logger.info(f"[task_buffer_grab] 计算直径: diameter={diameter_mm:.1f}mm")

            # 调整角度：OpenCV的angle是-90到90度
            if angle < -45:
                angle = 90 + angle
            elif angle > 45:
                angle = -90 + angle
            w_deg = float(angle)

            # 将中心点像素坐标转换为3D坐标（布捆抓取点）
            center_u, center_v = int(rect[0][0]), int(rect[0][1])
            if not (0 <= center_v < height and 0 <= center_u < width):
                config.log.logger.error("[task_buffer_grab] 中心点坐标超出图像范围")
                return False, None

            # 计算布捆抓取点的3D坐标
            grab_x = (center_u - cx) * depth_result["depth"] / fx
            grab_y = (center_v - cy) * depth_result["depth"] / fx
            grab_z = depth_result["depth"]

            config.log.logger.info(f"[task_buffer_grab] 布捆抓取点: x={grab_x:.1f}, y={grab_y:.1f}, z={grab_z:.1f}, w={w_deg:.1f}, d={diameter_mm:.1f}")

            # ========== 步骤2: 使用new_xyz_range获取轮廓投影 ==========
            # 深度范围滤波（使用new_xyz_range）
            new_depth_mask = (np_depth >= new_z_min) & (np_depth <= new_z_max)
            if not np.any(new_depth_mask):
                config.log.logger.warning("[task_buffer_grab] 新深度范围内无有效点")
                return False, None

            # 批量转换像素坐标到3D坐标
            new_valid_depths = np_depth[new_depth_mask]
            new_valid_u = u_coords[new_depth_mask]
            new_valid_v = v_coords[new_depth_mask]

            new_x_3d = (new_valid_u - cx) * new_valid_depths / fx
            new_y_3d = (new_valid_v - cy) * new_valid_depths / fx

            # XYZ范围滤波（使用new_xyz_range）
            new_xyz_mask = (new_x_3d >= new_x_min) & (new_x_3d <= new_x_max) & \
                           (new_y_3d >= new_y_min) & (new_y_3d <= new_y_max)

            # 创建二值图像
            new_binary_img = np.zeros((height, width), dtype=np.uint8)
            # 将满足条件的点投影回2D
            new_coords = np.where(new_depth_mask)
            new_filtered_u = new_coords[1][new_xyz_mask]
            new_filtered_v = new_coords[0][new_xyz_mask]
            new_binary_img[new_filtered_v, new_filtered_u] = 255

                        #binary_img 形态学处理
            kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (10, 10))
            new_binary_img = cv2.morphologyEx(new_binary_img, cv2.MORPH_CLOSE, kernel)
            
            new_filtered_points = len(new_filtered_u)
            config.log.logger.debug(f"[task_buffer_grab] 新区间滤波后点数量, count: {new_filtered_points}")

            if new_filtered_points < 50:
                config.log.logger.warning(f"[task_buffer_grab] 新区间滤波后点数量过少, count: {new_filtered_points}")
                return False, None

            # 轮廓检测
            new_contours, _ = cv2.findContours(new_binary_img, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            config.log.logger.debug(f"[task_buffer_grab] 新区间候选轮廓数量, count: {len(new_contours)}")
            
            
            if len(new_contours) == 0:
                config.log.logger.warning("[task_buffer_grab] 新区间未检测到轮廓")
                return False, None

            pixels_per_10cm, mm_per_pixel = self._calculate_pixel_ratio_at_depth(depth_result["depth"])
            distance_threshold = int(pixels_per_10cm*0.7)
            tl_pt, br_pt = self.get_box_draw_rect(0, 0, depth_result["depth"], 2100, 300)
            cv2.rectangle(color_image, tl_pt, br_pt, (0, 0, 255), 2)
            x1 = tl_pt[0]
            x2 = br_pt[0]
            # 筛选轮廓：中心到边缘线的距离小于阈值
            w_rad = math.radians(w_deg)
            
            # 计算斜率
            k = math.tan(w_rad)
            y1 = center_v + k * (x1 - center_u)
            y2 = center_v + k * (x2 - center_u)
            line_pt1 = np.array([x1, y1])
            line_pt2 = np.array([x2, y2])

            leftmost_x = float('inf')
            rightmost_x = float('-inf')
            leftmost_foot = None
            rightmost_foot = None

            for contour in new_contours:
                M = cv2.moments(contour)
                if M['m00'] == 0:
                    continue

                cx_c = M['m10'] / M['m00']
                cy_c = M['m01'] / M['m00']
                contour_center = np.array([cx_c, cy_c])

                # 计算点到直线的距离
                distance = np.abs(np.cross(line_pt2 - line_pt1, contour_center - line_pt1)) / np.linalg.norm(line_pt2 - line_pt1)

                if distance > distance_threshold:
                    continue

                # 绘制轮廓
                cv2.drawContours(color_image, [contour], -1, (0, 124, 0), 1)

                # 找到轮廓的最左侧点和最右侧点
                contour_points = contour.reshape(-1, 2)
                leftmost_point_idx = np.argmin(contour_points[:, 0])
                rightmost_point_idx = np.argmax(contour_points[:, 0])

                leftmost_point = contour_points[leftmost_point_idx]
                rightmost_point = contour_points[rightmost_point_idx]

                # 计算最左侧点到边缘线的垂足
                foot_left_x = line_pt1[0] + ((leftmost_point[0] - line_pt1[0]) * (line_pt2[0] - line_pt1[0]) +
                                              (leftmost_point[1] - line_pt1[1]) * (line_pt2[1] - line_pt1[1])) / \
                                              ((line_pt2[0] - line_pt1[0])**2 + (line_pt2[1] - line_pt1[1])**2) * (line_pt2[0] - line_pt1[0])
                foot_left_y = line_pt1[1] + ((leftmost_point[0] - line_pt1[0]) * (line_pt2[0] - line_pt1[0]) +
                                              (leftmost_point[1] - line_pt1[1]) * (line_pt2[1] - line_pt1[1])) / \
                                              ((line_pt2[0] - line_pt1[0])**2 + (line_pt2[1] - line_pt1[1])**2) * (line_pt2[1] - line_pt1[1])

                # 计算最右侧点到边缘线的垂足
                foot_right_x = line_pt1[0] + ((rightmost_point[0] - line_pt1[0]) * (line_pt2[0] - line_pt1[0]) +
                                              (rightmost_point[1] - line_pt1[1]) * (line_pt2[1] - line_pt1[1])) / \
                                              ((line_pt2[0] - line_pt1[0])**2 + (line_pt2[1] - line_pt1[1])**2) * (line_pt2[0] - line_pt1[0])
                foot_right_y = line_pt1[1] + ((rightmost_point[0] - line_pt1[0]) * (line_pt2[0] - line_pt1[0]) +
                                              (rightmost_point[1] - line_pt1[1]) * (line_pt2[1] - line_pt1[1])) / \
                                              ((line_pt2[0] - line_pt1[0])**2 + (line_pt2[1] - line_pt1[1])**2) * (line_pt2[1] - line_pt1[1])

                # 更新最左和最右垂足
                if foot_left_x < leftmost_x:
                    leftmost_x = foot_left_x
                    leftmost_foot = [foot_left_x, foot_left_y]

                if foot_right_x > rightmost_x:
                    rightmost_x = foot_right_x
                    rightmost_foot = [foot_right_x, foot_right_y]

            if leftmost_foot is None or rightmost_foot is None:
                config.log.logger.warning("[_detect_pallet_edge_hough] 未能确定边缘线端点")
                return False, None

            # 边缘线端点像素坐标
            edge_pt1_pixel = leftmost_foot
            edge_pt2_pixel = rightmost_foot
            cv2.circle(color_image, (int(edge_pt1_pixel[0]), int(edge_pt1_pixel[1])), 5, (0, 255, 0), -1)
            cv2.circle(color_image, (int(edge_pt2_pixel[0]), int(edge_pt2_pixel[1])), 5, (0, 255, 0), -1)




            # # 处理最大轮廓
            # new_max_contour = max(new_contours, key=cv2.contourArea)
            # cv2.drawContours(color_image, [new_max_contour], -1, (0, 124, 0), 1)
            # if config.params.get('DEBUG_SHOW_IMG', False):
            #     cv2.imshow('drawContours', color_image)
            #     cv2.waitKey(1)
            # # ========== 步骤3: 计算轮廓最左侧和最右侧坐标 ==========
            # contour_points = new_max_contour.reshape(-1, 2)
            # leftmost_point_idx = np.argmin(contour_points[:, 0])
            # rightmost_point_idx = np.argmax(contour_points[:, 0])
            # leftmost_point = contour_points[leftmost_point_idx]
            # rightmost_point = contour_points[rightmost_point_idx]

            # config.log.logger.debug(f"[task_buffer_grab] 轮廓最左侧点: u={leftmost_point[0]}, v={leftmost_point[1]}")
            # config.log.logger.debug(f"[task_buffer_grab] 轮廓最右侧点: u={rightmost_point[0]}, v={rightmost_point[1]}")

            # ========== 步骤4: 计算这两个坐标的3D投影 ==========
            # 棒芯depth值
            depth_core = int(depth_result["depth"] + diameter_mm/2)
            # 将2D点转换为3D坐标（使用代表性深度）
            leftmost_x = (leftmost_point[0] - cx) * depth_core / fx
            leftmost_y = (leftmost_point[1] - cy) * depth_core / fx
            leftmost_z = depth_result["depth"]

            rightmost_x = (rightmost_point[0] - cx) * depth_core / fx
            rightmost_y = (rightmost_point[1] - cy) * depth_core / fx
            rightmost_z = depth_result["depth"]

            config.log.logger.debug(f"[task_buffer_grab] 最左侧点3D: x={leftmost_x:.1f}, y={leftmost_y:.1f}, z={leftmost_z:.1f}")
            config.log.logger.debug(f"[task_buffer_grab] 最右侧点3D: x={rightmost_x:.1f}, y={rightmost_y:.1f}, z={rightmost_z:.1f}")

            # ========== 步骤5: 计算中心坐标 ==========
            center_x = (leftmost_x + rightmost_x) / 2
            center_y = (leftmost_y + rightmost_y) / 2
            center_z = (leftmost_z + rightmost_z) / 2

            config.log.logger.info(f"[task_buffer_grab] 轮廓中心3D: x={center_x:.1f}, y={center_y:.1f}, z={center_z:.1f}")

            # ========== 步骤6: 计算中心坐标到抓取点的距离D ==========
            # 在X方向上计算距离
            distance_d = center_x - grab_x
            # 如果中心在抓取点左侧，距离为负；右侧为正
            # 这里X轴向右为正，所以center_x > grab_x表示中心在右侧，距离为正

            config.log.logger.info(f"[task_buffer_grab] 中心到抓取点距离: d={distance_d:.1f}mm")

            # ========== 步骤7: 计算最终结果 ==========
            # 计算2D投影点（用于可视化）
            px, py = self.xyz2depth(int(grab_x), int(grab_y), int(grab_z))

            result = {
                "x": int(grab_x),
                "y": int(grab_y),
                "z": int(grab_z),
                "w": round(w_deg, 1),
                "d": int(diameter_mm),
                "dif": int(distance_d),
                "draw_pt": [px, py]
            }

            config.log.logger.info(f"[task_buffer_grab] 检测成功: {result}")
            return True, result

        except Exception as e:
            config.log.logger.error(f"[task_buffer_grab] 任务执行失败: {e}")
            import traceback
            config.log.logger.error(traceback.format_exc())
            return False, None

    def task_conveyor_grab(self, color_image, np_depth):
        """传送带抓取任务

        检测传送带上的布卷位置、直径和布捆两侧端点坐标

        算法流程：
        1. 点云XYZ范围滤波，创建二值投影图像
        2. 参考task_rollDiameter在中间区域绘制多个ROI
        3. 使用valid_depth_range与流水线深度值的平均值
        4. 在中间区域获取布捆抓取线与抓取中心
        5. 计算抓取坐标（中心点）和角度w
        6. 在更宽的XYZ范围内提取布捆轮廓
        7. 参考task_buffer_grab沿抓取线计算布捆左右端点
        8. 端点坐标兼容输出到 strapL/strapR

        Returns:
            (success_bool, result_dict)
            result_dict: {
                "x": int, "y": int, "z": int, "w": float,  # 布卷中心坐标和角度
                "d": float,  # 布卷直径
                "strapL": [x, y, z],  # 左侧端点坐标（兼容字段名）
                "strapR": [x, y, z]   # 右侧端点坐标（兼容字段名）
            }
        """
        try:
            config.log.logger.info(f"[task_conveyor_grab] 任务开始, camera:{self.id}")

            # 读取配置参数
            pallet_cfg = config.params.get('camera', {}).get('pallet_center', {}).get('CONVEYOR_GRAB', {})
            x_min = pallet_cfg.get('x_min', -400)
            x_max = pallet_cfg.get('x_max', 800)
            x_min_mid = pallet_cfg.get('x_min_mid', -220)
            x_max_mid = pallet_cfg.get('x_max_mid', 220)
            y_min = pallet_cfg.get('y_min', -500)
            y_max = pallet_cfg.get('y_max', 500)
            z_min = pallet_cfg.get('z_min', 600)
            z_max = pallet_cfg.get('z_max', 2000)
            diameter_min = pallet_cfg.get('roll_diameter_min', 80)
            diameter_max = pallet_cfg.get('roll_diameter_max', 400)
            roi_count = pallet_cfg.get('roi_count', 15)
            roi_width = pallet_cfg.get('roi_width', 40)
            roi_y_start = pallet_cfg.get('roi_y_start', 50)
            roi_y_end = pallet_cfg.get('roi_y_end', 670)
            conveyor_depth = pallet_cfg.get('conveyor_depth', 560)

            height, width = np_depth.shape
            fx, _, cx, _, fy, cy = self.depth_calib_intr

            xyz_range = (x_min_mid, x_max_mid, y_min, y_max, z_min, z_max)
            # 使用深度分位数查找空槽
            depth_result = self._get_depth_percentile(np_depth, xyz_range)
            if not depth_result["success"]:
                config.log.logger.warning("[task_buffer_grab] 深度检测失败")
                return False, None
            #depth = depth_result["depth"]
            # ========== 步骤1: 点云XYZ范围滤波，创建二值投影图像 ==========
            # 创建像素坐标网格
            u_coords, v_coords = np.meshgrid(np.arange(width), np.arange(height))

            # 深度范围滤波
            depth_mask = (np_depth >= z_min) & (np_depth <= z_max)
            if not np.any(depth_mask):
                config.log.logger.warning("[task_conveyor_grab] 深度范围内无有效点")
                return False, None

            # 批量转换像素坐标到3D坐标
            valid_depths = np_depth[depth_mask]
            valid_u = u_coords[depth_mask]
            valid_v = v_coords[depth_mask]

            x_3d = (valid_u - cx) * valid_depths / fx
            y_3d = (valid_v - cy) * valid_depths / fx

            # XYZ范围滤波
            xyz_mask = (x_3d >= x_min_mid) & (x_3d <= x_max_mid) & \
                       (y_3d >= y_min) & (y_3d <= y_max)

            # 创建二值图像
            binary_img = np.zeros((height, width), dtype=np.uint8)
            coords = np.where(depth_mask)
            filtered_u = coords[1][xyz_mask]
            filtered_v = coords[0][xyz_mask]
            binary_img[filtered_v, filtered_u] = 255

            config.log.logger.info(f"[task_conveyor_grab] 滤波后点数量: {len(filtered_u)}")

            if len(filtered_u) < 100:
                config.log.logger.warning("[task_conveyor_grab] 滤波后点数量过少")
                return False, None

            #binary_img 形态学处理
            kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (10, 10))
            binary_img = cv2.morphologyEx(binary_img, cv2.MORPH_CLOSE, kernel)
            binary_img = cv2.morphologyEx(binary_img, cv2.MORPH_OPEN, kernel)

            
            # ========== 步骤2: 轮廓检测 ==========
            contours, _ = cv2.findContours(binary_img, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

            if len(contours) == 0:
                config.log.logger.warning("[task_conveyor_grab] 未检测到轮廓")
                return False, None

            # 获取最大轮廓
            max_contour = max(contours, key=cv2.contourArea)

            # ========== 步骤3: 获取最小外接旋转矩形（布捆抓取线） ==========
            rect = cv2.minAreaRect(max_contour)
            size, angle = rect[1], rect[2]
            w_px, h_px = size

            # 绘制轮廓和最小外接矩形（用于调试）
            vis_img = color_image.copy()
            cv2.drawContours(vis_img, [max_contour], -1, (0, 255, 0), 2)  # 绿色轮廓
            box_points = np.int32(cv2.boxPoints(rect))
            cv2.drawContours(vis_img, [box_points], -1, (0, 0, 255), 2)  # 红色矩形框



            # 保存可视化结果到 mat_result 供 GUI 显示
            self.mat_result = vis_img

            # 调整角度
            if angle < -45:
                angle = 90 + angle
            elif angle > 45:
                angle = -90 + angle
            w_deg = float(angle)

            config.log.logger.info(f"[task_conveyor_grab] 布捆抓取线角度: {w_deg:.1f}度")

            # 计算布捆中心（抓取坐标）
            center_u, center_v = int(rect[0][0]), int(rect[0][1])
            if not (0 <= center_v < height and 0 <= center_u < width):
                config.log.logger.error("[task_conveyor_grab] 中心点坐标超出图像范围")
                return False, None

            # 计算抓取点的3D坐标
            grab_depth = int((depth_result["depth"] + conveyor_depth) / 2)  # 使用流水线设定深度值
            grab_x = (center_u - cx) * grab_depth / fx
            grab_y = (center_v - cy) * grab_depth / fx
            grab_z = conveyor_depth

            config.log.logger.info(f"[task_conveyor_grab] 布捆抓取点: x={grab_x:.1f}, y={grab_y:.1f}, z={grab_z:.1f}")

            # # ========== 步骤4: 计算轮廓最左侧和最右侧坐标 ==========
            # contour_points = max_contour.reshape(-1, 2)
            # leftmost_point_idx = np.argmin(contour_points[:, 0])
            # rightmost_point_idx = np.argmax(contour_points[:, 0])
            # leftmost_point = contour_points[leftmost_point_idx]
            # rightmost_point = contour_points[rightmost_point_idx]

            # config.log.logger.debug(f"[task_conveyor_grab] 轮廓最左侧点: u={leftmost_point[0]}, v={leftmost_point[1]}")
            # config.log.logger.debug(f"[task_conveyor_grab] 轮廓最右侧点: u={rightmost_point[0]}, v={rightmost_point[1]}")

            # # ========== 步骤5: 计算中心坐标（抓取坐标） ==========
            # # 计算这两个坐标的中心
            # center_x_pixel = (leftmost_point[0] + rightmost_point[0]) / 2
            # center_y_pixel = (leftmost_point[1] + rightmost_point[1]) / 2

            # # 使用抓取线角度重新计算抓取坐标
            # grab_x = (center_x_pixel - cx) * grab_depth / fx
            # grab_y = (center_y_pixel - cy) * grab_depth / fy

            # config.log.logger.info(f"[task_conveyor_grab] 最终抓取坐标: x={grab_x:.1f}, y={grab_y:.1f}, z={grab_z:.1f}")

            # ========== 步骤6: 参考task_rollDiameter绘制ROI，计算直径 ==========
            # 根据xyz_range动态计算ROI的边界
            # 将3D坐标转换为2D像素坐标: u = cx + x * fx / depth, v = cy + y * fy / depth
            roi_x_start = int(cx + x_min * fx / conveyor_depth)
            roi_x_end = int(cx + x_max * fx / conveyor_depth)
            roi_y_start = int(cy + y_min * fy / conveyor_depth)
            roi_y_end = int(cy + y_max * fy / conveyor_depth)

            # 动态计算ROI宽度（对应1cm物理宽度）
            # 公式: pixel_width = physical_width * depth / fx
            #roi_width = int(10 * conveyor_depth / fx)  # 10mm = 1cm
            roi_width = int((roi_x_end - roi_x_start)/(x_max - x_min) * 20)
            # 根据x方向的物理范围计算ROI数量（每个ROI对应1cm宽度）
            x_range_mm = x_max - x_min
            roi_count = max(1, int(x_range_mm / 10))  # 每个ROI对应10mm（1cm）

            config.log.logger.info(f"[task_conveyor_grab] ROI边界: x_start={roi_x_start}, x_end={roi_x_end}, y_start={roi_y_start}, y_end={roi_y_end} (基于xyz_range x_min={x_min}, x_max={x_max}, y_min={y_min}, y_max={y_max}), ROI数量={roi_count} (x范围={x_range_mm}mm), ROI宽度={roi_width}px (对应1cm)")

            # 计算ROI的X坐标中心位置（在计算得到的x范围内均匀分布）
            roi_span = roi_x_end - roi_x_start
            roi_x_centers = np.linspace(roi_x_start, roi_x_end, roi_count, dtype=int)

            # 存储每个ROI的有效性信息
            roi_valid_info = []

            for idx, roi_center_x in enumerate(roi_x_centers):
                # 定义当前ROI的边界
                x_start = max(0, roi_center_x - roi_width // 2)
                x_end = min(width, roi_center_x + roi_width // 2)

                y_start = max(0, roi_y_start)
                y_end = min(height, roi_y_end)

                # 提取ROI区域
                roi_depth = np_depth[y_start:y_end, x_start:x_end]

                # 深度范围滤波
                valid_mask = (roi_depth >= z_min) & (roi_depth <= z_max)

                if np.sum(valid_mask) < 10:
                    continue

                # 获取有效深度点
                valid_y_coords, valid_x_coords = np.where(valid_mask)
                abs_y_coords = valid_y_coords + y_start
                abs_x_coords = valid_x_coords + x_start
                valid_depths = roi_depth[valid_mask]

                # 统计滤波：去除异常值
                sorted_depths = np.sort(valid_depths)
                n = len(sorted_depths)
                q_low_idx = int(n * 0.02)
                q_high_idx = int(n * 0.98)
                valid_depth_range = sorted_depths[q_low_idx:q_high_idx]

                # ========== 步骤7: 使用valid_depth_range与流水线深度值的平均值 ==========
                avg_depth = (np.mean(valid_depth_range) + conveyor_depth) / 2

                # 使用深度范围筛选Y坐标
                depth_filtered_mask = (valid_depths >= sorted_depths[q_low_idx]) & (valid_depths <= sorted_depths[q_high_idx])
                filtered_y_coords = abs_y_coords[depth_filtered_mask]

                # 计算Y坐标范围
                y_pixel_min = np.min(filtered_y_coords)
                y_pixel_max = np.max(filtered_y_coords)
                y_pixel_span = y_pixel_max - y_pixel_min

                # 计算直径
                diameter_mm = y_pixel_span * avg_depth / fy

                config.log.logger.debug(f"[task_conveyor_grab] ROI {idx}: 直径={diameter_mm:.1f}mm, 深度={avg_depth:.1f}mm,x_start:x_end {x_start},{x_end}")

                # 直径合理性检查
                is_valid = diameter_min <= diameter_mm <= diameter_max

                if is_valid:
                    roi_valid_info.append({
                        'idx': idx,
                        'center_x': roi_center_x,
                        'diameter': diameter_mm,
                        'depth': avg_depth,
                        'x_start': x_start,
                        'x_end': x_end,
                        'y_pixel_min': y_pixel_min,
                        'y_pixel_max': y_pixel_max
                    })

                # ========== 可视化：绘制ROI方框和标注 ==========
                # 根据是否满足条件选择颜色
                if is_valid:
                    box_color = (0, 255, 0)  # 绿色 - 满足条件
                    line_thickness = 2
                else:
                    box_color = (0, 0, 255)  # 红色 - 不满足条件
                    line_thickness = 1
                    #cv2.rectangle(vis_img, (x_start, y_start), (x_end, y_end), box_color, line_thickness)

                # 绘制ROI方框
                #cv2.rectangle(vis_img, (x_start, y_start), (x_end, y_end), box_color, line_thickness)

                # 绘制上下边缘线（蓝色）
                edge_y_min = int(y_pixel_min)
                edge_y_max = int(y_pixel_max)
                cv2.line(vis_img, (x_start, edge_y_min), (x_end, edge_y_min), (255, 0, 0), 1)  # 上边缘 - 蓝色
                cv2.line(vis_img, (x_start, edge_y_max), (x_end, edge_y_max), (255, 0, 0), 1)  # 下边缘 - 蓝色

                # 标注直径值
                font = cv2.FONT_HERSHEY_SIMPLEX
                font_scale = 0.4
                text_color = box_color
                cv2.putText(vis_img, f"D{idx}:{diameter_mm:.0f}", (x_start, y_start - 5),
                           font, font_scale, text_color, 1)

            if len(roi_valid_info) < 4:
                config.log.logger.warning(f"[task_conveyor_grab] 有效ROI数量过少: {len(roi_valid_info)}")
                return False, None

            # 计算最终直径（中值）
            diameters = [roi['diameter'] for roi in roi_valid_info]
            final_diameter = np.median(diameters)

            config.log.logger.info(f"[task_conveyor_grab] 布捆直径: {final_diameter:.1f}mm")

            # ========== 步骤8: 参考 task_buffer_grab 提取布捆左右端点 ==========
            endpoint_depth = int((depth_result["depth"] + conveyor_depth) / 2)
            endpoint_z_min = max(z_min, int(depth_result["depth"] - 50))
            endpoint_z_max = max(endpoint_z_min + 1, int(conveyor_depth + 20))

            endpoint_depth_mask = (np_depth >= endpoint_z_min) & (np_depth <= endpoint_z_max)
            if not np.any(endpoint_depth_mask):
                config.log.logger.warning("[task_conveyor_grab] 端点检测深度范围内无有效点")
                return False, None

            endpoint_depths = np_depth[endpoint_depth_mask]
            endpoint_u = u_coords[endpoint_depth_mask]
            endpoint_v = v_coords[endpoint_depth_mask]

            endpoint_x_3d = (endpoint_u - cx) * endpoint_depths / fx
            endpoint_y_3d = (endpoint_v - cy) * endpoint_depths / fx
            endpoint_xyz_mask = (endpoint_x_3d >= x_min) & (endpoint_x_3d <= x_max) & \
                                (endpoint_y_3d >= y_min) & (endpoint_y_3d <= y_max)

            endpoint_binary_img = np.zeros((height, width), dtype=np.uint8)
            endpoint_coords = np.where(endpoint_depth_mask)
            endpoint_filtered_u = endpoint_coords[1][endpoint_xyz_mask]
            endpoint_filtered_v = endpoint_coords[0][endpoint_xyz_mask]
            endpoint_binary_img[endpoint_filtered_v, endpoint_filtered_u] = 255

            if len(endpoint_filtered_u) < 50:
                config.log.logger.warning(f"[task_conveyor_grab] 端点检测滤波后点数量过少: {len(endpoint_filtered_u)}")
                return False, None

            endpoint_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (10, 10))
            endpoint_binary_img = cv2.morphologyEx(endpoint_binary_img, cv2.MORPH_CLOSE, endpoint_kernel)

            endpoint_contours, _ = cv2.findContours(endpoint_binary_img, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if len(endpoint_contours) == 0:
                config.log.logger.warning("[task_conveyor_grab] 端点检测未检测到轮廓")
                return False, None

            line_pt1, line_pt2 = make_grab_line(center_u, center_v, w_deg, half_length=max(width, height))
            distance_threshold = max(10, int(70 * fx / max(endpoint_depth, 1)))
            focal_avg = (fx + fy) / 2
            endpoint_diameter_px = max(1.0, float(final_diameter) * focal_avg / max(endpoint_depth, 1))
            min_contour_area = max(50.0, 0.01 * endpoint_diameter_px * endpoint_diameter_px)
            segment_gap_threshold = max(20.0, 0.45 * endpoint_diameter_px)
            config.log.logger.debug(
                f"[task_conveyor_grab] 端点抗干扰参数: distance_threshold={distance_threshold}, "
                f"min_contour_area={min_contour_area:.1f}, segment_gap_threshold={segment_gap_threshold:.1f}"
            )
            left_pixel, right_pixel = select_roll_endpoints(
                endpoint_contours,
                line_pt1,
                line_pt2,
                distance_threshold=distance_threshold,
                min_contour_area=min_contour_area,
                segment_gap_threshold=segment_gap_threshold,
            )

            if left_pixel is None or right_pixel is None:
                config.log.logger.warning("[task_conveyor_grab] 未能确定布捆左右端点")
                return False, None

            left_pixel = np.asarray(left_pixel, dtype=float)
            right_pixel = np.asarray(right_pixel, dtype=float)
            left_pixel_int = tuple(np.round(left_pixel).astype(int))
            right_pixel_int = tuple(np.round(right_pixel).astype(int))

            cv2.line(vis_img, left_pixel_int, right_pixel_int, (0, 255, 255), 1)
            cv2.circle(vis_img, left_pixel_int, 5, (0, 255, 255), -1)
            cv2.circle(vis_img, right_pixel_int, 5, (255, 255, 0), -1)

            strapL_x = (left_pixel[0] - cx) * endpoint_depth / fx
            strapL_y = (left_pixel[1] - cy) * endpoint_depth / fy
            strapL_z = endpoint_depth

            strapR_x = (right_pixel[0] - cx) * endpoint_depth / fx
            strapR_y = (right_pixel[1] - cy) * endpoint_depth / fy
            strapR_z = endpoint_depth

            target_endpoint_distance = float(pallet_cfg.get('endpoint_target_distance', 2000))
            corrected_left, corrected_right, endpoint_distance = clamp_endpoint_span(
                [strapL_x, strapL_y, strapL_z],
                [strapR_x, strapR_y, strapR_z],
                target_distance=target_endpoint_distance,
            )
            if endpoint_distance > target_endpoint_distance:
                config.log.logger.info(
                    f"[task_conveyor_grab] 端点跨度校正: original={endpoint_distance:.1f}mm, "
                    f"target={target_endpoint_distance:.1f}mm"
                )
                strapL_x, strapL_y, strapL_z = corrected_left.tolist()
                strapR_x, strapR_y, strapR_z = corrected_right.tolist()

            config.log.logger.info(f"[task_conveyor_grab] 左侧端点: x={strapL_x:.1f}, y={strapL_y:.1f}, z={strapL_z:.1f}")
            config.log.logger.info(f"[task_conveyor_grab] 右侧端点: x={strapR_x:.1f}, y={strapR_y:.1f}, z={strapR_z:.1f}")

            # ========== 步骤10: 计算最终结果 ==========
            # 计算2D投影点（用于可视化）
            px, py = self.xyz2depth(int(grab_x), int(grab_y), int(depth_result["depth"]))

            result = {
                "x": int(grab_x),
                "y": int(grab_y),
                "z": int(grab_z),
                "w": round(w_deg, 1),
                "d": round(float(final_diameter), 1),
                "strapL": [int(strapL_x), int(strapL_y), int(strapL_z)],
                "strapR": [int(strapR_x), int(strapR_y), int(strapR_z)],
                "draw_pt": [px, py]
            }
            if config.params.get('DEBUG_SHOW_IMG', False):
                cv2.imshow(f'[task_conveyor_grab] binary_img-{self.id}', binary_img)
                cv2.imshow(f'[task_conveyor_grab] contour_rect-{self.id}', vis_img)
                cv2.waitKey(1)
            config.log.logger.info(f"[task_conveyor_grab] 检测成功: {result}")
            return True, result

        except Exception as e:
            config.log.logger.error(f"[task_conveyor_grab] 任务执行失败: {e}")
            import traceback
            config.log.logger.error(traceback.format_exc())
            return False, None

    def _get_contour_median_depth(self, contour, depth_image, z_min, z_max):
        """获取轮廓内深度的中位数"""
        mask = np.zeros(depth_image.shape, dtype=np.uint8)
        cv2.fillPoly(mask, [contour], 255)
        depths = depth_image[mask > 0]
        valid_depths = depths[(depths >= z_min) & (depths <= z_max)]
        return np.median(valid_depths) if len(valid_depths) > 0 else None

    def _get_contour_median_depth_filtered(self, contour, depth_image, z_min, z_max):
        """获取轮廓内深度的稳健中位数（带异常值过滤）

        优化点：
        - 使用分位数滤波去除异常值（10%-90%分位数）
        - 提高深度计算的鲁棒性

        Args:
            contour: 轮廓点集
            depth_image: 深度图像
            z_min: 最小深度值
            z_max: 最大深度值

        Returns:
            过滤后的中位数深度值，如果无效则返回None
        """
        mask = np.zeros(depth_image.shape, dtype=np.uint8)
        cv2.fillPoly(mask, [contour], 255)
        depths = depth_image[mask > 0]
        valid_depths = depths[(depths >= z_min) & (depths <= z_max)]

        if len(valid_depths) < 10:
            config.log.logger.warning(f"轮廓内有效深度点数量不足: {len(valid_depths)}")
            return None

        # 分位数滤波去除异常值
        q_low = np.percentile(valid_depths, 10)
        q_high = np.percentile(valid_depths, 90)
        filtered_depths = valid_depths[(valid_depths >= q_low) & (valid_depths <= q_high)]

        if len(filtered_depths) == 0:
            return None

        return np.median(filtered_depths)

    def _visualize_pvc_pallet(self, color_img, left_pillar, right_pillar, best_line, p1_3d, p2_3d, angle):
        """可视化pvcPallet检测结果（基础版，保持兼容性）"""
        return self._visualize_pvc_pallet_debug(
            color_img, left_pillar, right_pillar, best_line, p1_3d, p2_3d, angle,
            None, None, False, None, None
        )

    def _visualize_pvc_pallet_debug(self, color_img, left_pillar, right_pillar, best_line,
                                    p1_3d, p2_3d, angle, all_candidate_contours=None,
                                    all_detected_lines=None, debug_mode=False,
                                    debug_pillar_slice=None, debug_edges=None):
        """可视化pvcPallet检测结果（增强版）

        Args:
            color_img: 原始彩色图像
            left_pillar: 左立柱信息字典
            right_pillar: 右立柱信息字典
            best_line: 最佳边界直线
            p1_3d: 左立柱3D坐标元组
            p2_3d: 右立柱3D坐标元组
            angle: 检测到的角度
            all_candidate_contours: 所有候选轮廓列表（调试用）
            all_detected_lines: 所有检测到的直线列表（调试用）
            debug_mode: 是否启用调试模式
            debug_pillar_slice: 立柱深度切片图像（调试用）
            debug_edges: 边缘检测图像（调试用）

        Returns:
            可视化后的图像
        """
        vis_img = color_img

        # 如果是调试模式且有中间结果，拼接显示
        if debug_mode and debug_pillar_slice is not None and debug_edges is not None:
            # 调整尺寸使所有图像一致
            h, w = color_img.shape[:2]
            debug_pillar_slice = cv2.resize(debug_pillar_slice, (w // 2, h // 2))
            debug_edges = cv2.resize(debug_edges, (w // 2, h // 2))

            # 创建调试视图：左侧原图，右上深度切片，右下边缘检测
            debug_view = np.zeros((h, w + w // 2, 3), dtype=np.uint8)
            debug_view[:h, :w] = vis_img
            debug_view[:h//2, w:w+w//2] = debug_pillar_slice
            debug_view[h//2:h, w:w+w//2] = debug_edges

            # 在原图位置绘制标注
            vis_img = debug_view[:, :w]
            main_offset_x = 0
            slice_offset_x = w
            edges_offset_x = w
        else:
            main_offset_x = 0
            slice_offset_x = 0
            edges_offset_x = 0

        # 绘制所有候选轮廓（灰色）- 仅调试模式
        if debug_mode and all_candidate_contours is not None:
            for candidate in all_candidate_contours:
                contour = candidate['contour']
                cv2.drawContours(vis_img, [contour], -1, (128, 128, 128), 1)

        # 绘制检测到的所有正方形轮廓（蓝色）- 仅调试模式
        if debug_mode and all_candidate_contours is not None:
            for candidate in all_candidate_contours:
                contour = candidate['contour']
                w_px, h_px = candidate['w'], candidate['h']
                ratio = candidate['ratio']
                # 检查是否符合正方形条件
                if ratio >= 0.7 and 30 <= w_px <= 100 and 30 <= h_px <= 100:
                    cv2.drawContours(vis_img, [contour], -1, (255, 100, 0), 1)

        # 绘制最终选中的立柱端面轮廓（绿色）
        cv2.drawContours(vis_img, [left_pillar['contour']], -1, (0, 255, 0), 2)
        cv2.drawContours(vis_img, [right_pillar['contour']], -1, (0, 255, 0), 2)

        # 绘制中心点（p1_3d和p2_3d是元组格式 (x, y, z)）
        px1, py1 = self.xyz2depth(p1_3d[0], p1_3d[1], p1_3d[2])
        px2, py2 = self.xyz2depth(p2_3d[0], p2_3d[1], p2_3d[2])
        cv2.circle(vis_img, (int(px1), int(py1)), 5, (0, 0, 255), -1)
        cv2.circle(vis_img, (int(px2), int(py2)), 5, (0, 0, 255), -1)

        # 绘制底板边界直线（蓝色）
        if best_line is not None:
            x1, y1, x2, y2 = best_line[0]
            cv2.line(vis_img, (x1, y1), (x2, y2), (255, 0, 0), 2)

        # 绘制所有检测到的直线（浅蓝色）- 仅调试模式
        if debug_mode and all_detected_lines is not None:
            for line_info in all_detected_lines:
                line = line_info['line']
                x1_l, y1_l, x2_l, y2_l = line[0]
                cv2.line(vis_img, (x1_l, y1_l), (x2_l, y2_l), (200, 200, 255), 1)

        # 标注文字（p1_3d和p2_3d是元组格式 (x, y, z)）
        font = cv2.FONT_HERSHEY_SIMPLEX
        cv2.putText(vis_img, f"P1:({int(p1_3d[0])},{int(p1_3d[1])},{int(p1_3d[2])})",
                    (int(px1)+10, int(py1)-10), font, 0.4, (125, 125, 0), 2)
        cv2.putText(vis_img, f"P2:({int(p2_3d[0])},{int(p2_3d[1])},{int(p2_3d[2])})",
                    (int(px2)+10, int(py2)-10), font, 0.4, (125, 125, 0), 2)
        cv2.putText(vis_img, f"Angle: {angle:.1f} deg", (50, 50), font, 0.6, (255, 255, 0), 2)

        # 调试模式添加额外标注
        if debug_mode:
            if all_candidate_contours is not None:
                cv2.putText(vis_img, f"Candidates: {len(all_candidate_contours)}",
                            (50, 80), font, 0.4, (128, 128, 128), 1)
            if all_detected_lines is not None:
                cv2.putText(vis_img, f"Lines: {len(all_detected_lines)}",
                            (50, 100), font, 0.4, (128, 128, 128), 1)

        # 如果创建了调试视图，返回完整视图
        if debug_mode and debug_pillar_slice is not None:
            return debug_view

        return vis_img

    def task_box_process(self, img, depthimg, model):
        try:
            starTime = time.time()
            # 推理
            boxes, segments, _ = model(img, conf_threshold=0.35, iou_threshold=0.45)
            # 画图
            config.log.logger.info(f"len(boxes) = {len(boxes)}")
            if len(boxes) > 0:
                output_image, result = model.draw_and_visualize(img, boxes, segments, depthimg, self.depth_calib_intr, vis=False, save=True, xyz_range = self.xyz_range)
            else:
                output_image = img
                result = None
            config.log.logger.info("图片完成检测")
            useTime = time.time() - starTime
            useTime = round(useTime, 2)
            textTime = f"useTime: {useTime} seconds - {self.image_id}"
            cv2.putText(output_image, textTime, (int(10), int(30)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)
            if config.params.get('DEBUG_SHOW_IMG', False):
                cv2.imshow("box"+self.id, output_image)
                cv2.waitKey(1)
            return output_image, result

        except Exception as e:            
            config.log.logger.error("Error task_box_process: %s", e)
            return None, None

    def set_status_callback(self, callback):
        """设置状态变化回调函数

        Args:
            callback: 回调函数，签名：callback(camera_id, is_online)
        """
        self.status_callback = callback
        config.log.logger.info(f"Camera {self.id} status callback set")

    def _check_connection(self):
        """检测相机是否仍然连接

        Returns:
            bool: True表示连接正常，False表示掉线
        """
        try:
            if not hasattr(self, 'pipeline') or self.pipeline is None:
                return False, None

            # 尝试获取一帧数据，超时2秒
            frames = self.pipeline.wait_for_frames(timeout_ms=5000)#
            if frames is None:
                return False, None

            return True, frames
        except Exception as e:
            config.log.logger.debug(f"Camera {self.id} connection check failed: {e}")
            return False, None

    def _reconnect(self):
        """尝试重新连接相机

        Returns:
            bool: True表示重连成功，False表示重连失败
        """
        config.log.logger.info(f"Camera {self.id} attempting to reconnect...")

        try:
            # 停止当前pipeline
            if hasattr(self, 'pipeline') and self.pipeline is not None:
                try:
                    self.pipeline.stop()
                    config.log.logger.info(f"Camera {self.id} pipeline stopped for reconnection")
                except Exception as e:
                    config.log.logger.warning(f"Error stopping camera {self.id} pipeline: {e}")

            # 重新初始化相机（类似__init__中的连接逻辑）
            self.context = rs.context()
            self.devices = self.context.query_devices()

            connect_flag = False
            for i, device in enumerate(self.devices):
                connect_flag = True
                config.log.logger.info(f"Device {i}:")
                config.log.logger.info(f"Name: {device.get_info(rs.camera_info.name)}")
                config.log.logger.info(f"Serial Number: {device.get_info(rs.camera_info.serial_number)}")
                config.log.logger.info(f"Firmware Version: {device.get_info(rs.camera_info.firmware_version)}")

            if connect_flag:
                try:
                    # 创建一个管道
                    self.pipeline = rs.pipeline()

                    # 创建设备配置对象
                    self.config = rs.config()
                    if device.get_info(rs.camera_info.name) == "Intel RealSense D455":
                        self.config.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 5)
                        self.config.enable_stream(rs.stream.depth, 1280, 720, rs.format.z16, 5)
                    else:
                        self.config.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 6)
                        self.config.enable_stream(rs.stream.depth, 1280, 720, rs.format.z16, 6)

                    # 启动管道
                    self.profile = self.pipeline.start(self.config)
                    self._apply_runtime_camera_settings(self.profile.get_device())
                    self.align_to = rs.stream.color
                    self.align = rs.align(self.align_to)

                    # 重置状态
                    self.consecutive_failures = 0
                    self.last_connection_time = time.time()
                    self.offline = False
                    self.is_online = True

                    config.log.logger.info(f"Camera {self.id} reconnected successfully")

                    # 调用状态回调上报在线状态
                    if self.status_callback is not None:
                        self.status_callback(self.id, True)

                    return True
                except Exception as e:
                    config.log.logger.error(f"Camera {self.id} reconnection failed: {e}")
                    self.offline = True
                    self.is_online = False
                    return False
            else:
                config.log.logger.error(f"Camera {self.id} reconnection failed: no devices found")
                self.offline = True
                self.is_online = False
                return False

        except Exception as e:
            config.log.logger.error(f"Camera {self.id} reconnection error: {e}")
            self.offline = True
            self.is_online = False
            return False

    def run_camera_in_main_thread(self):
        try:
            config.log.logger.info('run_camera_in_main_thread:')
            while self.running:
                try:
                    # 检测相机连接状态
                    # if not self._check_connection():
                    #     config.log.logger.warning(f"Camera {self.id} connection lost")
                    ret, frames = self._check_connection()
                    if ret and frames is not None:
                        self.frames = frames
                        self.aligned_frames = self.align.process(self.frames)
                        depth_frame = self.aligned_frames.get_depth_frame()
                        color_frame = self.aligned_frames.get_color_frame()
                        if self.depth_calib_intr[2] == 0:
                            intr = depth_frame.profile.as_video_stream_profile().intrinsics
                            self.img_w = intr.width
                            self.img_h = intr.height
                            self.depth_calib_intr = [intr.fx,0,intr.ppx,0,intr.fy,intr.ppy]
                        if depth_frame is not None and color_frame is not None:
                            depth_frame = self._apply_depth_post_processing(depth_frame)
                            if self.getImg == False:
                                if self.status_callback is not None:
                                    self.status_callback(self.id, True)
                            self.getImg = True
                            depth_image = np.asanyarray(depth_frame.get_data())
                            color_image = np.asanyarray(color_frame.get_data())
                            self.process_images(depth_image,color_image)
                    else:
                        # 调用状态回调上报离线状态
                        config.log.logger.warning(f"相机 {self.id} 连接丢失")
                        if self.is_online and self.status_callback is not None:
                            self.status_callback(self.id, False)
                        self.is_online = False
                        self.offline = True

                        # 增加连续失败次数
                        self.consecutive_failures += 1

                        # 如果连续失败次数达到阈值，降低重连频率
                        if self.consecutive_failures >= self.max_consecutive_failures:
                            config.log.logger.warning(f"相机 {self.id} 连续失败达到阈值，延长等待时间")
                            time.sleep(self.reconnect_interval * 2)
                        else:
                            time.sleep(self.reconnect_interval)

                        # 尝试重连
                        if self._reconnect():
                            config.log.logger.info(f"相机 {self.id} 重连成功，恢复正常运行")
                            continue
                        else:
                            # 重连失败，继续等待
                            continue
                        

                    # 更新最后成功连接时间
                    self.last_connection_time = time.time()

                except RuntimeError as e:
                    if "cannot be called before start()" in str(e):
                        config.log.logger.info(f"Camera {self.id} pipeline stopped, exiting thread")
                        break
                    else:
                        config.log.logger.error(f"Camera {self.id} runtime error: {e}")
                        time.sleep(0.1)
                except Exception as e:
                    config.log.logger.error(f"Camera {self.id} error: {e}")
                    time.sleep(0.1)
        except Exception as e:
            config.log.logger.error(f"Camera {self.id} thread error: {e}")
        finally:
            config.log.logger.info(f"Camera {self.id} thread stopped")
            # 如果外部已停止 pipeline，跳过（避免重复停止）
            if self._pipeline_stopped_externally:
                config.log.logger.debug(f"Camera {self.id} pipeline 由外部停止，跳过")
                return
            # 否则停止 pipeline（正常退出流程）
            try:
                if hasattr(self, 'pipeline') and self.pipeline is not None:
                    self.pipeline.stop()
                    config.log.logger.info(f"Camera {self.id} pipeline stopped")
            except RuntimeError as e:
                if "cannot be called before start()" in str(e):
                    config.log.logger.debug(f"Camera {self.id} pipeline already stopped")
                else:
                    config.log.logger.error(f"RuntimeError stopping camera {self.id} pipeline: {e}")
            except Exception as e:
                config.log.logger.error(f"Error stopping camera {self.id} pipeline: {e}")

    def get_code_depth(self, depthImage,  cX, cY, minDistance, id):
        """
        根据深度图像和编码信息获取编码的深度信息。
        :param depthImage: 深度图像，用于获取编码区域的深度信息
        :param code: 编码信息，包含编码的位置和尺寸等信息
        :return: 返回一个元组，包含编码
        """
        try:
            distancesList = []
            # (cX, cY) = (int(code.center[0]), int(code.center[1]))
            # distances = [self.ptDistance((cX, cY), corner) for corner in code.corners]
            # minDistance = min(distances)
            randomPoints = self.generate_random_points(cX, cY, minDistance, 50)
            for (px,py) in randomPoints:
                dist = depthImage[py,px]
                if dist != 0 and dist < 4000 and dist > 350:
                    distancesList.append(dist)
            if len(distancesList) > 0:
                meanDistance = int(np.mean(distancesList))
                ptDepth = self.depth2xyz(cX, cY, meanDistance)
                return True, [id, int(ptDepth[0]), int(ptDepth[1]), int(ptDepth[2]), cX, cY]
            return False, None
        except:
            return False, None

    def get_rect_depth(self, depthImage,  cX, cY, minDistance):
        """
        根据深度图像和编码信息获取编码的深度信息。
        :param depthImage: 深度图像，用于获取编码区域的深度信息
        :param code: 编码信息，包含编码的位置和尺寸等信息
        :return: 返回一个元组，包含编码
        """
        try:
            distancesList = []
            # (cX, cY) = (int(code.center[0]), int(code.center[1]))
            # distances = [self.ptDistance((cX, cY), corner) for corner in code.corners]
            # minDistance = min(distances)
            randomPoints = self.generate_random_points(cX, cY, minDistance, 100)
            for (px,py) in randomPoints:
                dist = depthImage[py,px]
                if dist != 0 and dist < 4000 and dist > 350:
                    distancesList.append(dist)
            if len(distancesList) > 0:
                meanDistance = int(np.mean(distancesList))
                ptDepth = self.depth2xyz(cX, cY, meanDistance)
                return True, [int(ptDepth[0]), int(ptDepth[1]), int(ptDepth[2]), cX, cY]
            return False, None
        except:
            return False, None

    def get_code_points(self, code):
        """
        计算给定二维码的中心坐标和其到四个角的最短距离。
        :param code: 二维码对象，包含二维码的中心和四个角的信息。
        :return: 返回一个元组，包含二维码中心的X坐标、Y坐标以及中心到四个角的最短距离（单位为像素）。
        """
        (cX, cY) = (int(code.center[0]), int(code.center[1]))
        distances = [self.pt_distance((cX, cY), corner) for corner in code.corners]
        minDistance = min(distances)
        return cX, cY, int(minDistance)

    def generate_random_points(self, x, y, R, n):
        """
        生成在以(x, y)为圆心、半径为R的圆内的随机点。
        param:
        x, y: 圆心的坐标
        R: 圆的半径
        n: 需要生成的点的数量
        return:
        一个包含n个在圆内的随机点的列表，每个点都是一个(x, y)坐标元组。
        """
        points = []
        while len(points) < n:
            theta = random.uniform(0, 2 * np.pi)
            r = random.uniform(0, R)
            xp = x + r * np.cos(theta)
            yp = y + r * np.sin(theta)
            if 0 <= xp < self.img_w and 0 <= yp < self.img_h:
                points.append((int(xp), int(yp)))
        return points

    def pt_distance(self, p1, p2):
        return np.sqrt((p1[0] - p2[0])**2 + (p1[1] - p2[1])**2)

    def save_img(self, img, image_id,img_ori = None,img_depth = None):
        save_data = {}
        #识别开始时间
        #imageId = 1
        #识别结束时间
        end_time = time.time()
        #识别使用时间

        #文件名
        save_time = time.strftime('_%Y_%m_%d_%H_%M_%S')


        #dates.update(dict2)
        save_name = "error_img_" + save_time + "-" + str(image_id) #截图
        try:
            # 设置目录路径
            directory = "./data"
            # 获取当前的年月日
            today = datetime.datetime.now().strftime("%Y%m%d")
            # 构建完整的文件夹路径
            folderPath = os.path.join(directory, today)
            # 检查文件夹是否存在
            if not os.path.exists(folderPath):
                # 如果文件夹不存在，则创建它
                os.makedirs(folderPath)
            save_path = os.path.join(folderPath, save_name + ".jpg")
            config.log.logger.info(f"save_path {save_path}")
            #print("save_path: ", save_path)
            cv2.imwrite(save_path, img)
            if img_ori is not None:
                save_path = os.path.join(folderPath, save_name + "_ori" + ".jpg")
                cv2.imwrite(save_path, img_ori)
            if img_depth is not None:
                save_path = os.path.join(folderPath, save_name + "_depth" + ".png")
                cv2.imwrite(save_path, img_depth)
        except Exception as e:
            config.log.logger.error("Error save_img: %s", e)

    def save_csv(self, img, datas, image_id, start_time,img_ori = None,img_depth = None):
        save_data = {}
        #识别开始时间
        #imageId = 1
        #识别结束时间
        end_time = time.time()
        #识别使用时间
        useT_time = end_time - start_time
        #文件名
        save_time = time.strftime('_%Y_%m_%d_%H_%M_%S')
        datas["useT_time"] = useT_time
        datas["save_time"] = save_time
        datas["image_id"] = image_id
        # 将'task'中的键提到上一级
        if 'task' in datas:
            for key, value in datas['task'].items():
                datas[key] = value  # 将'task'中的键值对添加到data中
            del datas['task']
        #dates.update(dict2)
        save_name = str(datas["dev"]) + "-" + str(datas["type"]) + save_time + "-" + str(image_id) 
        try:
            # 设置目录路径
            directory = "./data"
            # 获取当前的年月日
            today = datetime.datetime.now().strftime("%Y%m%d")
            # 构建完整的文件夹路径
            folderPath = os.path.join(directory, today)
            # 检查文件夹是否存在
            if not os.path.exists(folderPath):
                # 如果文件夹不存在，则创建它
                os.makedirs(folderPath)
            save_path = os.path.join(folderPath, save_name + ".jpg")
            config.log.logger.debug("save_path: %s", save_path)
            cv2.imwrite(save_path, img)
            if img_ori is not None:
                save_path = os.path.join(folderPath, save_name + "_ori" + ".jpg")
                cv2.imwrite(save_path, img_ori)
            if img_depth is not None:
                save_path = os.path.join(folderPath, save_name + "_depth" + ".png")
                cv2.imwrite(save_path, img_depth)
            WriteDataFile = os.path.join(folderPath, 'Data.csv')
            with open(WriteDataFile, "a+", newline='') as f:
                # with open(birth_weight_file, "w") as f:
                writer = csv.writer(f)
                writer.writerow(datas.values())
                f.close()
        except Exception as e:
            config.log.logger.error("save_csv error: %s", e)

def run_camera(sn,id):
    camera = CameraHandler(sn,id)
    camera.start_stream()
    try:
        while True:
            image_list = camera.get_images()
            if image_list:
                camera.process_images(image_list)
    finally:
        camera.stop_stream()
        camera.close_camera()
