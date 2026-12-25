#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
D435Vision GUI主界面
基于PyQt5实现的多相机实时监控和识别结果显示系统
"""

# PyQt5导入必须在其他库之前，避免COM组件冲突
import sys
from PyQt5.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout,
                             QHBoxLayout, QGridLayout, QLabel, QPushButton,
                             QComboBox, QTabWidget, QScrollArea, QFrame,
                             QSplitter, QMessageBox, QFileDialog, QGroupBox,
                             QTextEdit)
from PyQt5.QtCore import Qt, QTimer, pyqtSignal, QThread, QObject
from PyQt5.QtGui import QImage, QPixmap, QFont, QTextCursor

# 其他库的导入
import cv2
import numpy as np
from datetime import datetime
import csv
import os
import copy
import logging

import config


class CameraImageWidget(QWidget):
    """相机图像显示组件 - 支持彩色图和深度图"""

    def __init__(self, camera_id, parent=None):
        super().__init__(parent)
        self.camera_id = camera_id
        self.camera_name = f"相机 {camera_id}"
        self.setMinimumSize(400, 300)

        layout = QVBoxLayout()
        layout.setContentsMargins(5, 5, 5, 5)

        # 相机标题
        title_label = QLabel(self.camera_name)
        title_label.setFont(QFont("Arial", 12, QFont.Bold))
        title_label.setAlignment(Qt.AlignCenter)
        layout.addWidget(title_label)

        # 图像显示区域
        self.image_label = QLabel()
        self.image_label.setAlignment(Qt.AlignCenter)
        self.image_label.setStyleSheet("border: 2px solid #00ff00; background-color: #000;")
        self.image_label.setMinimumSize(380, 280)
        # 启用鼠标追踪，便于检测点击位置
        self.image_label.setMouseTracking(True)
        # 安装事件过滤器来捕获鼠标点击
        self.image_label.installEventFilter(self)
        layout.addWidget(self.image_label)

        # 信息显示
        self.info_label = QLabel("等待连接...")
        self.info_label.setFont(QFont("Arial", 9))
        self.info_label.setStyleSheet("color: #888;")
        layout.addWidget(self.info_label)

        # 添加保存按钮
        save_btn_layout = QHBoxLayout()
        self.save_rgb_btn = QPushButton("保存RGB图")
        self.save_rgb_btn.setEnabled(False)
        self.save_rgb_btn.clicked.connect(self.save_rgb_image)
        save_btn_layout.addWidget(self.save_rgb_btn)

        self.save_depth_btn = QPushButton("保存深度图")
        self.save_depth_btn.setEnabled(False)
        self.save_depth_btn.clicked.connect(self.save_depth_image)
        save_btn_layout.addWidget(self.save_depth_btn)

        # 添加一键保存 RGB 和深度图按钮
        self.save_both_btn = QPushButton("一键保存双图")
        self.save_both_btn.setEnabled(False)
        self.save_both_btn.clicked.connect(self.save_both_images)
        save_btn_layout.addWidget(self.save_both_btn)

        layout.addLayout(save_btn_layout)

        self.setLayout(layout)
        self.current_image = None
        self.current_color_img = None
        self.current_depth_img = None
        # 保存原始图像尺寸，用于坐标转换
        self.original_image_size = None
        self.display_scale_x = 1.0
        self.display_scale_y = 1.0
        # 保存相机内参，用于坐标转换
        self.depth_calib_intr = None

    def set_camera_intrinsics(self, intrinsics):
        """设置相机内参

        Args:
            intrinsics: 相机内参 [fx, 0, cx, 0, fy, cy]
        """
        self.depth_calib_intr = intrinsics

    def depth2xyz(self, px, py, depth):
        """将像素坐标和深度转换为3D空间坐标

        Args:
            px: 像素x坐标
            py: 像素y坐标
            depth: 深度值（mm）

        Returns:
            [x, y, z] 3D坐标（mm）
        """
        if self.depth_calib_intr is None or len(self.depth_calib_intr) < 6:
            return None

        cx = self.depth_calib_intr[2]
        cy = self.depth_calib_intr[5]
        fx = self.depth_calib_intr[0]
        fy = self.depth_calib_intr[4]

        z = int(depth)
        x = int((px - cx) * z / fx)
        y = int((py - cy) * z / fy)
        return [x, y, z]

    def eventFilter(self, obj, event):
        """事件过滤器，处理鼠标点击事件"""
        if obj == self.image_label and event.type() == event.MouseButtonPress:
            if event.button() == Qt.LeftButton:
                self.on_image_clicked(event.pos())
        return super().eventFilter(obj, event)

    def on_image_clicked(self, pos):
        """处理图像点击事件，显示点击位置的深度值"""
        try:
            if self.current_image is None or self.current_depth_img is None:
                return

            # 获取显示区域的图像
            pixmap = self.image_label.pixmap()
            if pixmap is None:
                return

            # 计算显示图像的实际尺寸和位置
            label_size = self.image_label.size()
            pixmap_size = pixmap.size()

            # 计算缩放后的图像在标签中的偏移（居中显示）
            offset_x = (label_size.width() - pixmap_size.width()) // 2
            offset_y = (label_size.height() - pixmap_size.height()) // 2

            # 将点击坐标转换为图像坐标
            img_x = pos.x() - offset_x
            img_y = pos.y() - offset_y

            # 检查点击是否在图像范围内
            if img_x < 0 or img_y < 0 or img_x >= pixmap_size.width() or img_y >= pixmap_size.height():
                return

            # 转换为原始图像坐标
            if self.original_image_size:
                orig_h, orig_w = self.original_image_size
                scale_x = orig_w / pixmap_size.width()
                scale_y = orig_h / pixmap_size.height()

                # 由于图像可能使用了 KeepAspectRatio 缩放，需要计算实际缩放
                # 获取原图的显示区域（可能是垂直拼接的图像）
                display_h = self.current_image.shape[0]
                display_w = self.current_image.shape[1]

                # 计算实际缩放比例
                scale_x = display_w / pixmap_size.width()
                scale_y = display_h / pixmap_size.height()

                orig_x = int(img_x * scale_x)
                orig_y = int(img_y * scale_y)

                # 确保坐标在原图范围内
                orig_x = max(0, min(orig_x, display_w - 1))
                orig_y = max(0, min(orig_y, display_h - 1))

                # 判断点击的是彩色图区域还是深度图区域
                color_h = display_h // 2 if self.current_depth_img is not None else display_h

                if orig_y < color_h:
                    # 点击在彩色图区域，映射到深度图
                    depth_y = int(orig_y * (self.current_depth_img.shape[0] / color_h))
                    depth_y = min(depth_y, self.current_depth_img.shape[0] - 1)
                else:
                    # 点击在深度图区域，直接使用
                    depth_y = int((orig_y - color_h) * (self.current_depth_img.shape[0] / (display_h - color_h)))
                    depth_y = min(depth_y, self.current_depth_img.shape[0] - 1)

                depth_x = min(orig_x, self.current_depth_img.shape[1] - 1)

                # 获取深度值
                depth_value = self.current_depth_img[depth_y, depth_x]

                # 计算 XYZ 空间坐标
                xyz_coords = self.depth2xyz(depth_x, depth_y, depth_value)
                if xyz_coords is not None:
                    x, y, z = xyz_coords
                    # 显示深度信息和空间坐标
                    depth_info = f"像素: ({orig_x}, {orig_y}) | 深度: {depth_value}mm | XYZ: ({x}, {y}, {z})mm"
                    self.info_label.setText(depth_info)
                    config.log.logger.info(f"[GUI] 相机{self.camera_id} 点击像素: ({orig_x}, {orig_y}), 深度: {depth_value}mm, XYZ: ({x}, {y}, {z})mm")
                else:
                    # 仅显示深度信息（无内参）
                    depth_info = f"像素: ({orig_x}, {orig_y}) | 深度: {depth_value}mm"
                    self.info_label.setText(depth_info)
                    config.log.logger.info(f"[GUI] 相机{self.camera_id} 点击像素: ({orig_x}, {orig_y}), 深度: {depth_value}mm")

        except Exception as e:
            config.log.logger.error(f"[GUI] 获取深度值失败: {e}")

    def draw_guide_lines(self, img):
        """在图像上绘制辅助线（水平和垂直中线、中心点、1/4和3/4线）

        Args:
            img: 要绘制的图像

        Returns:
            绘制了辅助线的图像
        """
        try:
            h, w = img.shape[:2]
            center_x = w // 2
            center_y = h // 2
            h_quarter = h // 4
            h_three_quarter = h * 3 // 4

            # 绘制水平中线（绿色，较粗）
            cv2.line(img, (0, center_y), (w, center_y), (0, 255, 0), 2)
            # 绘制垂直中线（绿色，较粗）
            cv2.line(img, (center_x, 0), (center_x, h), (0, 255, 0), 2)

            # 绘制1/4水平线（绿色，较细）
            cv2.line(img, (0, h_quarter), (w, h_quarter), (0, 255, 0), 2)
            # 绘制3/4水平线（绿色，较细）
            cv2.line(img, (0, h_three_quarter), (w, h_three_quarter), (0, 255, 0), 2)

            # 绘制中心点（红色十字）
            cv2.drawMarker(img, (center_x, center_y), (0, 0, 255),
                         markerType=cv2.MARKER_CROSS, markerSize=20,
                         thickness=2, line_type=cv2.LINE_8)
            cv2.drawMarker(img, (center_x, h_three_quarter), (0, 0, 255),
                         markerType=cv2.MARKER_CROSS, markerSize=20,
                         thickness=2, line_type=cv2.LINE_8)
            cv2.drawMarker(img, (center_x, h_quarter), (0, 0, 255),
                         markerType=cv2.MARKER_CROSS, markerSize=20,
                         thickness=2, line_type=cv2.LINE_8)
            return img
        except Exception as e:
            config.log.logger.error(f"[GUI] 绘制辅助线失败: {e}")
            return img

    def update_image(self, color_img, depth_img=None, result_img=None, info_text=""):
        """更新显示图像

        Args:
            color_img: OpenCV彩色图像 (BGR格式)
            depth_img: OpenCV深度图像 (可选)
            result_img: 识别结果可视化图 (可选,优先显示)
            info_text: 附加信息文本
        """
        try:
            # 保存原始图像数据用于保存功能
            self.current_color_img = color_img
            self.current_depth_img = depth_img

            if color_img is None:
                return

            # 如果有识别结果图，优先显示识别结果图（已包含可视化标注）
            if result_img is not None:
                display_img = result_img
                # 如果有深度图，在识别结果图下方拼接深度图
                if depth_img is not None:
                    depth_colored = cv2.applyColorMap(
                        cv2.convertScaleAbs(depth_img, alpha=0.05), cv2.COLORMAP_JET
                    )
                    # 调整深度图高度使其与彩色图宽度匹配（保持比例）
                    h, w = result_img.shape[:2]
                    depth_colored = cv2.resize(depth_colored, (w, h // 2))
                    display_img = np.vstack([result_img, depth_colored])
            # 如果没有识别结果图，但有深度图，上下拼接彩色图和深度图
            elif depth_img is not None:
                depth_colored = cv2.applyColorMap(
                    cv2.convertScaleAbs(depth_img, alpha=0.05), cv2.COLORMAP_JET
                )
                # 深度图与彩色图等高等宽（1:1比例，不压缩）
                h, w = color_img.shape[:2]
                depth_colored = cv2.resize(depth_colored, (w, h))
                display_img = np.vstack([color_img, depth_colored])
            else:
                display_img = color_img

            # 在显示图像上绘制辅助线（不影响原图）
            # 只在彩色图区域绘制辅助线
            display_img = self.draw_guide_lines(display_img.copy())

            # 转换为Qt图像
            rgb_image = cv2.cvtColor(display_img, cv2.COLOR_BGR2RGB)
            h, w, ch = rgb_image.shape
            bytes_per_line = ch * w
            qt_image = QImage(rgb_image.data, w, h, bytes_per_line, QImage.Format_RGB888)

            # 保存原始图像尺寸，用于坐标转换
            self.original_image_size = (h, w)

            # 缩放到标签大小
            scaled_pixmap = QPixmap.fromImage(qt_image).scaled(
                self.image_label.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation
            )

            self.image_label.setPixmap(scaled_pixmap)
            self.current_image = display_img

            # 更新信息
            if info_text:
                self.info_label.setText(info_text)
            elif result_img is not None and depth_img is not None:
                self.info_label.setText("识别结果 / 深度图")
            elif result_img is not None:
                self.info_label.setText("识别结果")
            elif depth_img is not None:
                self.info_label.setText("彩色图 / 深度图")
            else:
                self.info_label.setText("彩色图")

            # 启用/禁用保存按钮
            self.save_rgb_btn.setEnabled(self.current_color_img is not None)
            self.save_depth_btn.setEnabled(self.current_depth_img is not None)
            self.save_both_btn.setEnabled(self.current_color_img is not None or self.current_depth_img is not None)

        except Exception as e:
            config.log.logger.error(f"[GUI] 更新相机{self.camera_id}图像失败: {e}")

    def update_info(self, text):
        """更新信息文本"""
        self.info_label.setText(text)

    def save_rgb_image(self):
        """保存RGB图像"""
        if self.current_color_img is None:
            QMessageBox.warning(self, "警告", "没有可保存的RGB图像")
            return

        try:
            # 创建保存目录
            save_dir = os.path.join(os.getcwd(), "data", "saved_images", "rgb")
            os.makedirs(save_dir, exist_ok=True)

            # 生成文件名
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            filename = f"camera{self.camera_id}_rgb_{timestamp}.png"
            file_path = os.path.join(save_dir, filename)

            # 保存图像
            cv2.imwrite(file_path, self.current_color_img)

            config.log.logger.info(f"[GUI] 相机{self.camera_id} RGB图像已保存: {file_path}")
            QMessageBox.information(self, "成功", f"RGB图像已保存:\n{file_path}")

        except Exception as e:
            config.log.logger.error(f"[GUI] 保存RGB图像失败: {e}")
            QMessageBox.critical(self, "错误", f"保存失败:\n{str(e)}")

    def save_depth_image(self):
        """保存深度图"""
        if self.current_depth_img is None:
            QMessageBox.warning(self, "警告", "没有可保存的深度图")
            return

        try:
            # 创建保存目录
            save_dir = os.path.join(os.getcwd(), "data", "saved_images", "depth")
            os.makedirs(save_dir, exist_ok=True)

            # 生成文件名
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            filename = f"camera{self.camera_id}_depth_{timestamp}.png"
            file_path = os.path.join(save_dir, filename)

            # 保存深度图（16位PNG格式保留精度）
            cv2.imwrite(file_path, self.current_depth_img)

            config.log.logger.info(f"[GUI] 相机{self.camera_id} 深度图已保存: {file_path}")
            QMessageBox.information(self, "成功", f"深度图已保存:\n{file_path}")

        except Exception as e:
            config.log.logger.error(f"[GUI] 保存深度图失败: {e}")
            QMessageBox.critical(self, "错误", f"保存失败:\n{str(e)}")

    def save_both_images(self):
        """一键同时保存RGB图和深度图"""
        if self.current_color_img is None and self.current_depth_img is None:
            QMessageBox.warning(self, "警告", "没有可保存的图像")
            return

        try:
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            saved_files = []

            # 保存 RGB 图像
            if self.current_color_img is not None:
                rgb_dir = os.path.join(os.getcwd(), "data", "saved_images", "rgb")
                os.makedirs(rgb_dir, exist_ok=True)
                rgb_filename = f"camera{self.camera_id}_rgb_{timestamp}.png"
                rgb_path = os.path.join(rgb_dir, rgb_filename)
                cv2.imwrite(rgb_path, self.current_color_img)
                saved_files.append(f"RGB图: {rgb_path}")
                config.log.logger.info(f"[GUI] 相机{self.camera_id} RGB图已保存: {rgb_path}")

            # 保存深度图
            if self.current_depth_img is not None:
                depth_dir = os.path.join(os.getcwd(), "data", "saved_images", "depth")
                os.makedirs(depth_dir, exist_ok=True)
                depth_filename = f"camera{self.camera_id}_depth_{timestamp}.png"
                depth_path = os.path.join(depth_dir, depth_filename)
                cv2.imwrite(depth_path, self.current_depth_img)
                saved_files.append(f"深度图: {depth_path}")
                config.log.logger.info(f"[GUI] 相机{self.camera_id} 深度图已保存: {depth_path}")

            if saved_files:
                message = "已保存以下图像:\n" + "\n".join(saved_files)
                QMessageBox.information(self, "成功", message)

        except Exception as e:
            config.log.logger.error(f"[GUI] 一键保存图像失败: {e}")
            QMessageBox.critical(self, "错误", f"保存失败:\n{str(e)}")


class ResultTabWidget(QWidget):
    """识别结果标签页组件"""

    def __init__(self, task_type, parent=None):
        super().__init__(parent)
        self.task_type = task_type
        #识别功能添加
        self.task_names = {
            #'BOX': 'BOX物体检测',
            
            #'PLACEMENT': '放置位置识别',
            #'STEEL_PALLET': '钢托盘识别',
            #'WOODEN_PALLET': '木托盘识别',
            #'STACKING_DISTANCE': '高度识别',
            # 'GRAB_PVC': 'PVC管抓取',
            # 'LOCATE_CORE': '棒芯定位',
            # 'ROLL_DIAMETER': '布捆直径识别',
            # 'PVC_PALLET': 'PVC管托盘识别',
            # 胚布码垛任务
            'FINISHED_PALLET': '成品区-托盘识别',
            'FINISHED_PLACEMENT': '成品区-放置位置识别',
            'BUFFER_PALLET': '缓存区-托盘识别',
            'BUFFER_PLACEMENT': '缓存区-放置位置识别',
            'BUFFER_GRAB': '缓存区-布卷抓取',
            'CONVEYOR_GRAB': '传送带-布捆抓取',
            'PARTITION_GAP': '缓存区-隔板间距识别',
            'BUNDLING_PVC': '布捆-PVC端面识别',
            'QR': '二维码识别',
        }
        self.task_name = self.task_names.get(task_type, task_type)

        layout = QVBoxLayout()
        layout.setContentsMargins(10, 10, 10, 10)

        # 标题和导出按钮
        header_layout = QHBoxLayout()

        title_label = QLabel(f"{self.task_name} - 最新结果")
        title_label.setFont(QFont("Arial", 12, QFont.Bold))
        header_layout.addWidget(title_label)

        header_layout.addStretch()

        # 导出按钮
        self.export_img_btn = QPushButton("导出图片")
        self.export_img_btn.clicked.connect(self.export_image)
        header_layout.addWidget(self.export_img_btn)

        self.export_csv_btn = QPushButton("导出CSV")
        self.export_csv_btn.clicked.connect(self.export_csv)
        header_layout.addWidget(self.export_csv_btn)

        layout.addLayout(header_layout)

        # 结果显示区域
        result_frame = QFrame()
        result_frame.setFrameStyle(QFrame.StyledPanel | QFrame.Sunken)
        result_layout = QVBoxLayout()

        # 图像显示
        self.image_label = QLabel()
        self.image_label.setAlignment(Qt.AlignCenter)
        self.image_label.setStyleSheet("border: 2px solid #0088ff; background-color: #000;")
        self.image_label.setMinimumSize(400, 300)
        result_layout.addWidget(self.image_label, 5)  # 占5份

        # 文本结果显示
        self.result_text = QLabel("暂无识别结果")
        self.result_text.setAlignment(Qt.AlignLeft | Qt.AlignTop)
        self.result_text.setStyleSheet("background-color: #f0f0f0; padding: 10px; border-radius: 5px;")
        self.result_text.setMinimumSize(400, 50)
        self.result_text.setFont(QFont("Consolas", 9))
        result_layout.addWidget(self.result_text, 1)  # 占1份

        result_frame.setLayout(result_layout)
        layout.addWidget(result_frame)

        self.setLayout(layout)

        # 存储当前结果
        self.current_result = None
        self.current_image = None

    def update_result(self, result_data, result_image):
        """更新识别结果

        Args:
            result_data: 识别结果数据字典
            result_image: 标注后的OpenCV图像
        """
        try:
            config.log.logger.info(f"[GUI] {self.task_name} 收到结果 - 数据: {result_data is not None}, 图像: {result_image is not None}")

            self.current_result = result_data
            self.current_image = result_image

            # 更新图像
            if result_image is not None:
                config.log.logger.info(f"[GUI] {self.task_name} 更新结果图像, 尺寸: {result_image.shape}")
                rgb_image = cv2.cvtColor(result_image, cv2.COLOR_BGR2RGB)
                h, w, ch = rgb_image.shape
                bytes_per_line = ch * w
                qt_image = QImage(rgb_image.data, w, h, bytes_per_line, QImage.Format_RGB888)

                scaled_pixmap = QPixmap.fromImage(qt_image).scaled(
                    self.image_label.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation
                )
                self.image_label.setPixmap(scaled_pixmap)
            else:
                config.log.logger.warning(f"[GUI] {self.task_name} 结果图像为空")

            # 更新文本结果
            if result_data:
                text = self.format_result_text(result_data)
                self.result_text.setText(text)
                config.log.logger.info(f"[GUI] {self.task_name} 更新结果文本成功")
            else:
                self.result_text.setText("识别失败或无结果")
                config.log.logger.warning(f"[GUI] {self.task_name} 结果数据为空")

        except Exception as e:
            config.log.logger.error(f"[GUI] 更新{self.task_name}结果失败: {e}")
            import traceback
            config.log.logger.debug(traceback.format_exc())

    def format_result_text(self, result_data):
        """格式化结果显示"""
        # 添加时间戳
        timestamp = datetime.now().strftime("%Y-%m-%d %H:%M:%S")

        lines = [f"识别时间: {timestamp}"]
        lines.append("-" * 40)

        for key, value in result_data.items():
            # 跳过时间相关字段（避免重复）
            if key in ['sendTime', 'timestamp', 'time']:
                continue

            if isinstance(value, (list, tuple)):
                value_str = str([round(v, 2) if isinstance(v, float) else v for v in value])
            elif isinstance(value, float):
                value_str = f"{value:.2f}"
            else:
                value_str = str(value)
            lines.append(f"{key}: {value_str}")

        return "\n".join(lines)

    def export_image(self):
        """导出结果图片"""
        if self.current_image is None:
            QMessageBox.warning(self, "警告", "没有可导出的图像")
            return

        try:
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            default_filename = f"{self.task_type}_result_{timestamp}.png"

            file_path, _ = QFileDialog.getSaveFileName(
                self, "保存结果图片", default_filename, "Images (*.png *.jpg *.jpeg)"
            )

            if file_path:
                cv2.imwrite(file_path, self.current_image)
                config.log.logger.info(f"[GUI] 导出{self.task_name}图片: {file_path}")
                QMessageBox.information(self, "成功", f"图片已保存到:\n{file_path}")

        except Exception as e:
            config.log.logger.error(f"[GUI] 导出{self.task_name}图片失败: {e}")
            QMessageBox.critical(self, "错误", f"导出失败:\n{str(e)}")

    def export_csv(self):
        """导出结果数据到CSV"""
        if self.current_result is None:
            QMessageBox.warning(self, "警告", "没有可导出的数据")
            return

        try:
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            default_filename = f"{self.task_type}_result_{timestamp}.csv"

            file_path, _ = QFileDialog.getSaveFileName(
                self, "保存结果数据", default_filename, "CSV Files (*.csv)"
            )

            if file_path:
                with open(file_path, 'w', newline='', encoding='utf-8-sig') as f:
                    writer = csv.writer(f)
                    writer.writerow(['参数名', '参数值'])
                    for key, value in self.current_result.items():
                        if isinstance(value, (list, tuple)):
                            value_str = str([round(v, 2) if isinstance(v, float) else v for v in value])
                        elif isinstance(value, float):
                            value_str = f"{value:.6f}"
                        else:
                            value_str = str(value)
                        writer.writerow([key, value_str])

                config.log.logger.info(f"[GUI] 导出{self.task_name}CSV: {file_path}")
                QMessageBox.information(self, "成功", f"数据已保存到:\n{file_path}")

        except Exception as e:
            config.log.logger.error(f"[GUI] 导出{self.task_name}CSV失败: {e}")
            QMessageBox.critical(self, "错误", f"导出失败:\n{str(e)}")


class ControlPanel(QWidget):
    """控制面板组件"""

    # 定义信号
    test_mode_changed = pyqtSignal(bool, str, str)  # (是否启动, 任务类型, 相机ID)
    camera_selected = pyqtSignal(str)  # 相机ID

    def __init__(self, parent=None):
        super().__init__(parent)
        self.init_ui()

    def init_ui(self):
        layout = QVBoxLayout()
        layout.setContentsMargins(10, 10, 10, 10)

        # 测试模式控制组
        test_group = QGroupBox("测试模式控制")
        test_layout = QVBoxLayout()

        # 相机选择
        camera_label = QLabel("选择相机:")
        test_layout.addWidget(camera_label)

        self.camera_combo = QComboBox()
        self.camera_combo.addItem("全部相机", "ALL")
        test_layout.addWidget(self.camera_combo)

        # 任务类型选择
        task_label = QLabel("任务类型:")
        test_layout.addWidget(task_label)
        #识别功能添加
        self.task_combo = QComboBox()
        #self.task_combo.addItem("BOX物体检测", "BOX")
        
        #self.task_combo.addItem("放置位置识别", "PLACEMENT")
        #self.task_combo.addItem("钢托盘识别", "STEEL_PALLET")
        #self.task_combo.addItem("木托盘识别", "WOODEN_PALLET")
        #self.task_combo.addItem("高度识别", "STACKING_DISTANCE")
        # self.task_combo.addItem("PVC管抓取", "GRAB_PVC")
        # self.task_combo.addItem("棒芯定位", "LOCATE_CORE")
        # self.task_combo.addItem("布捆直径识别", "ROLL_DIAMETER")
        # self.task_combo.addItem("PVC管托盘识别", "PVC_PALLET")

        self.task_combo.addItem("成品区-托盘识别", "FINISHED_PALLET")
        self.task_combo.addItem("成品区-放置位置识别", "FINISHED_PLACEMENT")
        self.task_combo.addItem("缓存区-托盘识别", "BUFFER_PALLET")
        self.task_combo.addItem("缓存区-放置位置识别", "BUFFER_PLACEMENT")
        self.task_combo.addItem("缓存区-布卷抓取", "BUFFER_GRAB")
        self.task_combo.addItem("传送带-布卷抓取", "CONVEYOR_GRAB")
        self.task_combo.addItem("缓存区-隔板间距识别", "PARTITION_GAP")
        self.task_combo.addItem("布捆-PVC端面识别", "BUNDLING_PVC")
        self.task_combo.addItem("二维码识别", "QR")
        test_layout.addWidget(self.task_combo)

        # 控制按钮
        button_layout = QHBoxLayout()

        self.start_btn = QPushButton("开始测试")
        self.start_btn.setStyleSheet("background-color: #4CAF50; color: white; font-weight: bold;")
        self.start_btn.clicked.connect(self.on_start_test)
        button_layout.addWidget(self.start_btn)

        self.stop_btn = QPushButton("停止测试")
        self.stop_btn.setStyleSheet("background-color: #f44336; color: white; font-weight: bold;")
        self.stop_btn.setEnabled(False)
        self.stop_btn.clicked.connect(self.on_stop_test)
        button_layout.addWidget(self.stop_btn)

        test_layout.addLayout(button_layout)

        # 状态显示
        self.status_label = QLabel("状态: 待机")
        self.status_label.setStyleSheet("color: #888; font-weight: bold;")
        test_layout.addWidget(self.status_label)

        test_group.setLayout(test_layout)
        layout.addWidget(test_group)

        # 系统信息组
        info_group = QGroupBox("系统信息")
        info_layout = QVBoxLayout()

        self.fps_label = QLabel("FPS: --")
        info_layout.addWidget(self.fps_label)

        self.task_count_label = QLabel("已完成任务: 0")
        info_layout.addWidget(self.task_count_label)

        info_group.setLayout(info_layout)
        layout.addWidget(info_group)

        layout.addStretch()

        # 退出按钮
        exit_btn = QPushButton("退出系统")
        exit_btn.setStyleSheet("background-color: #607D8B; color: white;")
        exit_btn.clicked.connect(self.on_exit)
        layout.addWidget(exit_btn)

        self.setLayout(layout)

        # 统计数据
        self.task_count = 0

    def set_camera_list(self, camera_ids):
        """设置相机列表"""
        self.camera_combo.clear()
        # 不再添加"全部相机"选项，直接列出具体相机
        for cam_id in camera_ids:
            self.camera_combo.addItem(f"相机 {cam_id}", cam_id)

    def on_start_test(self):
        """开始测试"""
        camera_id = self.camera_combo.currentData()
        task_type = self.task_combo.currentData()

        self.start_btn.setEnabled(False)
        self.stop_btn.setEnabled(True)
        self.status_label.setText(f"状态: 循环测试中 ({self.task_combo.currentText()})")
        self.status_label.setStyleSheet("color: #4CAF50; font-weight: bold;")

        # 发送信号（包含camera_id）
        self.test_mode_changed.emit(True, task_type, camera_id)

    def on_stop_test(self):
        """停止测试"""
        self.start_btn.setEnabled(True)
        self.stop_btn.setEnabled(False)
        self.status_label.setText("状态: 待机")
        self.status_label.setStyleSheet("color: #888; font-weight: bold;")

        # 发送信号（停止测试，参数为空）
        self.test_mode_changed.emit(False, "", "")

    def update_status(self, fps, task_count):
        """更新系统状态"""
        self.fps_label.setText(f"FPS: {fps}")
        self.task_count_label.setText(f"已完成任务: {task_count}")

    def on_exit(self):
        """退出系统"""
        QApplication.quit()


class D435VisionGUI(QMainWindow):
    """D435Vision主窗口"""

    # 定义信号用于与主程序通信
    request_test_start = pyqtSignal(str, str)  # (task_type, camera_id)
    request_test_stop = pyqtSignal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.camera_widgets = {}  # 相机ID -> CameraImageWidget
        self.result_tabs = {}  # task_type -> ResultTabWidget
        self.is_running = False

        self.init_ui()
        config.log.logger.info("[GUI] D435Vision界面初始化完成 - 新布局: 左右1:3分割，日志窗口占右侧1/4高度")

    def init_ui(self):
        """初始化UI"""
        self.setWindowTitle("D435Vision 视觉识别监控系统 V1.0A")
        self.setGeometry(100, 100, 1600, 900)

        # 创建中心部件
        central_widget = QWidget()
        self.setCentralWidget(central_widget)

        # 主布局：左右分割，比例1:3
        main_layout = QHBoxLayout()
        main_layout.setContentsMargins(5, 5, 5, 5)
        main_layout.setSpacing(5)

        # ========== 左侧区域 (1/4宽度) ==========
        left_widget = QWidget()
        left_layout = QVBoxLayout()
        left_layout.setContentsMargins(0, 0, 0, 0)
        left_layout.setSpacing(5)
        left_widget.setLayout(left_layout)

        # 左侧上方：控制面板
        self.control_panel = ControlPanel()
        self.control_panel.setMaximumHeight(300)  # 恢复原始高度
        self.control_panel.test_mode_changed.connect(self.on_test_mode_changed)
        left_layout.addWidget(self.control_panel)

        # 左侧下方：实时相机图像区域（上下拼接彩色图和深度图）
        camera_area = QWidget()
        camera_area_layout = QVBoxLayout()
        camera_area_layout.setContentsMargins(0, 0, 0, 0)
        camera_area.setLayout(camera_area_layout)

        # 标题
        camera_title = QLabel("实时相机图像")
        camera_title.setFont(QFont("Arial", 12, QFont.Bold))
        camera_title.setAlignment(Qt.AlignCenter)
        camera_area_layout.addWidget(camera_title)

        # 相机图像容器（使用网格布局，每个相机显示上下拼接的图像）
        self.camera_scroll = QScrollArea()
        self.camera_scroll.setWidgetResizable(True)
        self.camera_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAsNeeded)
        self.camera_scroll.setVerticalScrollBarPolicy(Qt.ScrollBarAsNeeded)

        camera_container = QWidget()
        self.camera_layout = QGridLayout()
        self.camera_layout.setSpacing(10)
        camera_container.setLayout(self.camera_layout)
        self.camera_scroll.setWidget(camera_container)
        camera_area_layout.addWidget(self.camera_scroll)

        left_layout.addWidget(camera_area, 1)  # 占据剩余空间

        # ========== 右侧区域 (3/4宽度) ==========
        right_widget = QWidget()
        right_layout = QVBoxLayout()
        right_layout.setContentsMargins(0, 0, 0, 0)
        right_layout.setSpacing(5)
        right_widget.setLayout(right_layout)

        # 右侧上方：识别结果标签页 (4/5高度)
        self.tab_widget = QTabWidget()
        #识别功能添加
        # 创建各个任务的标签页
        #for task_type in ['BOX', 'QR', 'PLACEMENT', 'STEEL_PALLET', 'WOODEN_PALLET', 'STACKING_DISTANCE', 'GRAB_PVC', 'LOCATE_CORE', 'ROLL_DIAMETER', 'PVC_PALLET']:
        for task_type in ['FINISHED_PALLET', 'FINISHED_PLACEMENT', 'BUFFER_PALLET',
                            'BUFFER_PLACEMENT', 'BUFFER_GRAB', 'CONVEYOR_GRAB', 'PARTITION_GAP', 'BUNDLING_PVC', 'QR']:
            tab = ResultTabWidget(task_type)
            self.tab_widget.addTab(tab, task_type)
            self.result_tabs[task_type] = tab

        right_layout.addWidget(self.tab_widget, 4)  # 占4份

        # 右侧下方：实时LOG显示窗口 (1/5高度)
        log_area = QWidget()
        log_layout = QVBoxLayout()
        log_layout.setContentsMargins(0, 0, 0, 0)
        log_area.setLayout(log_layout)

        # 标题
        log_title = QLabel("实时日志")
        log_title.setFont(QFont("Arial", 12, QFont.Bold))
        log_title.setAlignment(Qt.AlignCenter)
        log_layout.addWidget(log_title)

        # 创建日志显示框
        self.log_text = QTextEdit()
        self.log_text.setReadOnly(True)
        self.log_text.setStyleSheet("""
            QTextEdit {
                background-color: #1e1e1e;
                color: #00ff00;
                font-family: Consolas, Monaco, monospace;
                font-size: 9pt;
                border: 2px solid #0088ff;
            }
        """)
        log_layout.addWidget(self.log_text)

        right_layout.addWidget(log_area, 1)  # 占1份

        # ========== 添加到主布局 (1:3比例) ==========
        main_layout.addWidget(left_widget, 1)  # 左侧占1份
        main_layout.addWidget(right_widget, 3)  # 右侧占3份

        central_widget.setLayout(main_layout)

        # 设置日志处理器
        self.setup_log_handler()

        config.log.logger.info("[GUI] D435Vision界面初始化完成 - 新布局: 左右1:3，结果:日志4:1，图像:文本5:1，深度图1:1，控制面板300px")

    def setup_log_handler(self):
        """设置日志处理器，将日志输出到GUI"""
        try:
            # 创建自定义日志处理器
            class GUILogHandler(logging.Handler):
                def __init__(self, text_widget):
                    super().__init__()
                    self.text_widget = text_widget

                def emit(self, record):
                    try:
                        msg = self.format(record)
                        # 在主线程中更新文本
                        QTimer.singleShot(0, lambda: self.append_text(msg))
                    except Exception:
                        pass

                def append_text(self, text):
                    cursor = self.text_widget.textCursor()
                    cursor.movePosition(cursor.End)
                    cursor.insertText(text + '\n')
                    self.text_widget.setTextCursor(cursor)
                    # 自动滚动到底部
                    self.text_widget.ensureCursorVisible()
                    # 限制文本行数，避免内存溢出
                    if self.text_widget.document().blockCount() > 1000:
                        cursor.movePosition(cursor.Start)
                        cursor.select(QTextCursor.Document)
                        cursor.removeSelectedText()

            # 创建日志格式化器
            formatter = logging.Formatter('%(asctime)s - %(levelname)s - %(message)s', datefmt='%H:%M:%S')

            # 创建GUI日志处理器
            gui_handler = GUILogHandler(self.log_text)
            gui_handler.setFormatter(formatter)

            # 直接添加到config.log.logger（不添加到根logger，避免重复）
            if hasattr(config, 'log') and hasattr(config.log, 'logger'):
                config.log.logger.addHandler(gui_handler)
                config.log.gui_handler = gui_handler  # 保存引用

            config.log.logger.info("[GUI] 日志显示已启动")

        except Exception as e:
            if hasattr(config, 'log') and hasattr(config.log, 'logger'):
                config.log.logger.error(f"[GUI] 设置日志处理器失败: {e}")

        # 状态栏
        self.statusBar().showMessage("就绪")

    def add_camera(self, camera_id):
        """添加相机显示组件"""
        if camera_id in self.camera_widgets:
            return

        widget = CameraImageWidget(camera_id)

        # 计算网格位置（每行2个）
        num_cameras = len(self.camera_widgets)
        row = num_cameras // 2
        col = num_cameras % 2

        self.camera_layout.addWidget(widget, row, col)
        self.camera_widgets[camera_id] = widget

        config.log.logger.info(f"[GUI] 添加相机{camera_id}显示组件")

    def set_camera_list(self, camera_ids):
        """设置相机列表"""
        self.control_panel.set_camera_list(camera_ids)
        for cam_id in camera_ids:
            self.add_camera(cam_id)

    def update_camera_image(self, camera_id, color_img, depth_img=None, result_img=None, info="", intrinsics=None):
        """更新相机图像

        Args:
            camera_id: 相机ID
            color_img: 彩色图像
            depth_img: 深度图像（可选）
            result_img: 识别结果图（可选）
            info: 附加信息
            intrinsics: 相机内参 [fx, 0, cx, 0, fy, cy]（可选）
        """
        if camera_id in self.camera_widgets:
            # 如果提供了相机内参，设置到组件中
            if intrinsics is not None:
                self.camera_widgets[camera_id].set_camera_intrinsics(intrinsics)
            self.camera_widgets[camera_id].update_image(color_img, depth_img, result_img, info)

    def update_task_result(self, task_type, result_data, result_image):
        """更新识别结果"""
        if task_type in self.result_tabs:
            self.result_tabs[task_type].update_result(result_data, result_image)
            config.log.logger.debug(f"[GUI] 更新{task_type}识别结果")

    def on_test_mode_changed(self, is_start, task_type, camera_id):
        """测试模式改变"""
        if is_start:
            self.statusBar().showMessage(f"循环测试运行中: {task_type} ({camera_id})")
            self.request_test_start.emit(task_type, camera_id)
            config.log.logger.info(f"[GUI] 启动循环测试: {task_type}, 相机: {camera_id}")
        else:
            self.statusBar().showMessage("测试已停止")
            self.request_test_stop.emit()
            config.log.logger.info("[GUI] 停止测试")

    def update_system_stats(self, fps, task_count):
        """更新系统统计信息"""
        self.control_panel.update_status(fps, task_count)

    def closeEvent(self, event):
        """窗口关闭事件处理"""
        config.log.logger.info("[GUI] 窗口关闭事件触发")
        event.accept()


def create_gui_app():
    """创建GUI应用实例"""
    app = QApplication(sys.argv)
    app.setStyle('Fusion')  # 使用Fusion风格

    # 设置全局样式
    app.setStyleSheet("""
        QMainWindow {
            background-color: #f5f5f5;
        }
        QGroupBox {
            font-weight: bold;
            border: 2px solid #cccccc;
            border-radius: 5px;
            margin-top: 10px;
            padding-top: 10px;
        }
        QGroupBox::title {
            subcontrol-origin: margin;
            left: 10px;
            padding: 0 5px;
        }
        QPushButton {
            padding: 8px;
            border-radius: 4px;
        }
        QPushButton:hover {
            opacity: 0.9;
        }
        QTabWidget::pane {
            border: 1px solid #cccccc;
            background-color: white;
        }
        QTabBar::tab {
            background-color: #e0e0e0;
            padding: 8px 16px;
            margin-right: 2px;
            border-top-left-radius: 4px;
            border-top-right-radius: 4px;
        }
        QTabBar::tab:selected {
            background-color: white;
            font-weight: bold;
        }
    """)

    window = D435VisionGUI()
    window.show()

    return app, window


if __name__ == '__main__':
    # 从配置文件读取 GUI 开关
    config.loginit()
    config.reparam()
    enable_gui = config.params.get('ENABLE_GUI', False)

    if enable_gui:
        # 测试运行
        app, window = create_gui_app()

        # 模拟添加相机
        window.set_camera_list(['DC1', 'DC2', 'DC3'])

        sys.exit(app.exec_())
    else:
        print("GUI 界面已禁用，请在 params.yaml 中设置 ENABLE_GUI: true 来启用")

