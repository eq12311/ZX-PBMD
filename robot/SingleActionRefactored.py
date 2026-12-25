import copy
import numpy as np
import math
import queue
import datetime
import time
import threading
import logging
import os
from ScaraDriver import *


class LogManager:
    """日志管理类"""
    _instance = None
    
    def __new__(cls):
        if cls._instance is None:
            cls._instance = super(LogManager, cls).__new__(cls)
            cls._instance.logger = cls._init_logger()
        return cls._instance
    
    @staticmethod
    def _init_logger():
        """初始化日志"""
        logger = logging.getLogger("SingleAction")
        logger.setLevel(logging.INFO)
        
        # 确保日志目录存在
        log_dir = os.path.join(os.path.dirname(__file__), "logs")
        if not os.path.exists(log_dir):
            os.makedirs(log_dir)
        
        # 创建文件处理器
        log_file = os.path.join(log_dir, f"single_action_{datetime.datetime.now().strftime('%Y%m%d')}.log")
        file_handler = logging.FileHandler(log_file, encoding='utf-8')
        file_handler.setLevel(logging.INFO)
        
        # 创建控制台处理器
        console_handler = logging.StreamHandler()
        console_handler.setLevel(logging.INFO)
        
        # 设置日志格式
        formatter = logging.Formatter('%(asctime)s - %(name)s - %(levelname)s - %(message)s')
        file_handler.setFormatter(formatter)
        console_handler.setFormatter(formatter)
        
        # 添加处理器
        logger.addHandler(file_handler)
        logger.addHandler(console_handler)
        
        return logger


class SingleAction(threading.Thread):
    """单动作执行类"""
    
    def __init__(self, scara):
        threading.Thread.__init__(self, name="SingleAction")
        self.lock = threading.Lock()
        self.scara = scara
        self.links = []
        self.step_enble = True
        self.log = LogManager().logger
        self.log.info("单动作程序模块初始化")
        self.current_pos = {'x': 460, 'y': 0, 'z': 500, 'u': 0, 'v': 0, 'w': 180, 'ID': 0}
        self.current_axle = {'J1': 0, 'J2': 0, 'J3': 0, 'J4': 0, 'J5': 0, 'J6': 0, 'ID': 0}
        self.flag = 1
    
    def run(self):
        """线程运行函数"""
        while True:
            if self.step_enble:
                link = self.get_step()
                if link:
                    self.execute_step(link)
            time.sleep(0.01)
    
    def get_step(self):
        """获取机械臂动作步骤"""
        try:
            if not self.links:
                return False
            for link in self.links:
                if link['State']:
                    return link
            return False
        except Exception as e:
            self.log.error(f'SCARA Error: {str(e.args)}')
            return False
    
    def execute_step(self, link):
        """执行动作步骤"""
        if not link:
            return
        
        # 执行不同类型的动作
        action_map = {
            "getPostion": self._handle_get_position,
            "Postionaxle": self._handle_get_axle_position,
            "modifyOutput": self._handle_modify_output,
            "rewriteDataList": self._handle_rewrite_data_list,
            "setSpeed": self._handle_set_speed,
            "getAngle": self._handle_get_angle,
            "startButton": self._handle_start_button,
            "stopButton": self._handle_stop_button,
            "actionStop": self._handle_action_stop,
            "modifyCounter": self._handle_modify_counter,
            "setOfCoordinates": self._handle_set_of_coordinates,
            "delay": self._handle_delay
        }
        
        action_type = link.get('typeID')
        if action_type in action_map:
            action_map[action_type](link)
    
    def _handle_get_position(self, link):
        """处理获取位置动作"""
        result = self.scara.GetPostion()
        if result:
            if hasattr(config, 'currentPos'):
                self.current_pos = config.currentPos
                if (self.current_pos['ID'] >= link.get('minID', 0) and 
                    self.current_pos['ID'] <= link.get('maxID', float('inf'))) or self.flag == 1:
                    link['State'] = False
    
    def _handle_get_axle_position(self, link):
        """处理获取轴位置动作"""
        result = self.scara.Postionaxle()
        if result:
            if hasattr(config, 'currentaxle'):
                self.current_axle = config.currentaxle
                if (self.current_axle['ID'] >= link.get('minID', 0) and 
                    self.current_axle['ID'] <= link.get('maxID', float('inf'))) or self.flag == 1:
                    link['State'] = False
                    self.flag = 0
    
    def _handle_modify_output(self, link):
        """处理修改输出动作"""
        if self.scara.modifyOutput(link):
            link['State'] = False
    
    def _handle_rewrite_data_list(self, link):
        """处理重写数据列表动作"""
        if self.scara.rewriteDataList(link):
            link['State'] = False
    
    def _handle_set_speed(self, link):
        """处理设置速度动作"""
        if self.scara.setSpeed(link):
            link['State'] = False
    
    def _handle_get_angle(self, link):
        """处理获取角度动作"""
        if self.scara.Postionaxle():
            link['State'] = False
    
    def _handle_start_button(self, link):
        """处理启动按钮动作"""
        if self.scara.startButton():
            link['State'] = False
    
    def _handle_stop_button(self, link):
        """处理停止按钮动作"""
        if self.scara.stopButton():
            link['State'] = False
    
    def _handle_action_stop(self, link):
        """处理动作停止动作"""
        # 检查scara对象是否有actionStop方法
        if hasattr(self.scara, 'actionStop'):
            if self.scara.actionStop():
                link['State'] = False
        else:
            # 如果没有actionStop方法，使用stopButton方法作为替代
            if hasattr(self.scara, 'stopButton') and self.scara.stopButton():
                link['State'] = False
            else:
                # 如果也没有stopButton方法，直接标记为完成
                link['State'] = False
    
    def _handle_modify_counter(self, link):
        """处理修改计数器动作"""
        if self.scara.modifyCounter(link):
            link['State'] = False
    
    def _handle_set_of_coordinates(self, link):
        """处理设置坐标动作"""
        if self.scara.rewriteDataListStr(link):
            link['State'] = False
    
    def _handle_delay(self, link):
        """处理延迟动作"""
        time.sleep(link.get('time', 0))
        link['State'] = False
    
    def timeout_detection(self, timeout):
        """超时检测"""
        time_count = 0
        single_time = 0.01
        error_code = ""
        
        while self.get_step():
            time.sleep(single_time)
            time_count += single_time
            if time_count > timeout:
                error_code = "timed out"
                self.links = []
                return False, error_code
        
        return True, error_code
    
    def robot_init(self, speed, timeout):
        """机器人初始化"""
        links = [
            {'State': True, 'typeID': "stopButton"},
            {'State': True, 'typeID': "stopButton"},
            {'State': True, 'typeID': "delay", 'time': 1},
            {'State': True, 'typeID': "modifyCounter", 'number': 0, 'value': 0},
            {'State': True, 'typeID': "getPostion", 'minID': 0, 'maxID': 0},
            {'State': True, 'typeID': "Postionaxle", 'minID': 0, 'maxID': 0},
            {'State': True, 'typeID': "setSpeed", 'speed': min(int(speed * 10), 1000)}
        ]
        
        # 添加M010-M017 OFF指令
        for point in range(8):
            links.append({'State': True, 'typeID': "modifyOutput", 'borad': 4, 'point': point, 'funtion': 0})
        
        links.append({'State': True, 'typeID': "startButton"})
        self.links = links
        
        return self.timeout_detection(timeout)
    
    def robot_init_50(self, timeout):
        """获取当前位置"""
        links = [
            {'State': True, 'typeID': "getPostion", 'minID': 0, 'maxID': 30},
            {'State': True, 'typeID': "Postionaxle", 'minID': 0, 'maxID': 30}
        ]
        self.links = links
        
        return self.timeout_detection(timeout), self.current_pos
    
    def robot_init_55(self, timeout):
        """暂停程序"""
        links = [{'State': True, 'typeID': "actionStop"}]
        self.links = links
        
        return self.timeout_detection(timeout), self.current_pos
    
    def straight_line_motion(self, target_point, speed, timeout):
        """直线运动"""
        poss1 = self._format_coordinates([target_point])
        links = [{'State': True, 'typeID': "setSpeed", 'speed': min(int(speed * 10), 1000)}]
        
        if self.current_pos['ID'] != 1 and self.current_pos['ID'] != 2:
            links.extend([
                {'State': True, 'typeID': "setOfCoordinates", 'addr': 800, 'poslen': 6, 'pos': poss1},
                {'State': True, 'typeID': "modifyOutput", 'borad': 4, 'point': 0, 'funtion': 1},
                {'State': True, 'typeID': "getPostion", 'minID': 2, 'maxID': 2},
                {'State': True, 'typeID': "Postionaxle", 'minID': 2, 'maxID': 2}
            ])
        else:
            links.extend([
                {'State': True, 'typeID': "setOfCoordinates", 'addr': 806, 'poslen': 6, 'pos': poss1},
                {'State': True, 'typeID': "modifyOutput", 'borad': 4, 'point': 1, 'funtion': 1},
                {'State': True, 'typeID': "getPostion", 'minID': 4, 'maxID': 4},
                {'State': True, 'typeID': "Postionaxle", 'minID': 4, 'maxID': 4}
            ])
        
        self.links = links
        return self.timeout_detection(timeout)
    
    def send_coordinates(self, target_point, height, speed, timeout):
        """发送坐标"""
        ss = self.route_planning(target_point, height)
        if not ss[0]:
            return False, ss[1]
        
        poss = ss[1]
        line = len(poss)
        if line != 6:
            return False, "坐标长度不等于6"
        
        try:
            poss1 = self._format_coordinates(poss)
            links = [
                {'State': True, 'typeID': "setSpeed", 'speed': min(int(speed * 10), 1000)},
                {'State': True, 'typeID': "setOfCoordinates", 'addr': 848, 'poslen': line * 6, 'pos': poss1},
                {'State': True, 'typeID': "modifyOutput", 'borad': 4, 'point': 3, 'funtion': 1},
                {'State': True, 'typeID': "getPostion", 'minID': 8, 'maxID': 8},
                {'State': True, 'typeID': "Postionaxle", 'minID': 8, 'maxID': 8}
            ]
            self.links = links
        except Exception as e:
            return False, "坐标格式错误"
        
        return self.timeout_detection(timeout)
    
    def send_coordinates_11(self, target_point, height, speed, timeout):
        """发送坐标11"""
        poss = self.ladder_planning_13(target_point, height)
        line = len(poss)
        if line != 3:
            return False, "坐标长度不等于3"
        
        try:
            poss1 = self._format_coordinates(poss)
            links = [
                {'State': True, 'typeID': "setSpeed", 'speed': min(int(speed * 10), 1000)},
                {'State': True, 'typeID': "setOfCoordinates", 'addr': 800, 'poslen': line * 6, 'pos': poss1},
                {'State': True, 'typeID': "modifyOutput", 'borad': 4, 'point': 10, 'funtion': 1},
                {'State': True, 'typeID': "getPostion", 'minID': 22, 'maxID': 22},
                {'State': True, 'typeID': "Postionaxle", 'minID': 22, 'maxID': 22}
            ]
            self.links = links
        except Exception as e:
            return False, "坐标格式错误"
        
        return self.timeout_detection(timeout)
    
    def send_coordinates_1(self, start_pos, target_point, height, speed, timeout):
        """发送坐标1"""
        ss = self.route_planning_1(start_pos, target_point, height)
        if not ss[0]:
            return False, ss[1]
        
        poss = ss[1]
        line = len(poss)
        if line != 6:
            return False, "坐标长度不等于6"
        
        try:
            poss1 = self._format_coordinates(poss)
            links = [
                {'State': True, 'typeID': "setSpeed", 'speed': min(int(speed * 10), 1000)},
                {'State': True, 'typeID': "setOfCoordinates", 'addr': 848, 'poslen': line * 6, 'pos': poss1},
                {'State': True, 'typeID': "modifyOutput", 'borad': 4, 'point': 3, 'funtion': 1},
                {'State': True, 'typeID': "getPostion", 'minID': 8, 'maxID': 8},
                {'State': True, 'typeID': "Postionaxle", 'minID': 8, 'maxID': 8}
            ]
            self.links = links
        except Exception as e:
            return False, "坐标格式错误"
        
        return self.timeout_detection(timeout)
    
    def send_coordinates_1_11(self, start_pos, target_point, height, speed, timeout):
        """发送坐标1-11"""
        poss = self.ladder_planning_14(start_pos, target_point, height)
        line = len(poss)
        if line != 3:
            return False, "坐标长度不等于3"
        
        try:
            poss1 = self._format_coordinates(poss)
            links = [
                {'State': True, 'typeID': "setSpeed", 'speed': min(int(speed * 10), 1000)},
                {'State': True, 'typeID': "setOfCoordinates", 'addr': 800, 'poslen': line * 6, 'pos': poss1},
                {'State': True, 'typeID': "modifyOutput", 'borad': 4, 'point': 10, 'funtion': 1},
                {'State': True, 'typeID': "getPostion", 'minID': 22, 'maxID': 22},
                {'State': True, 'typeID': "Postionaxle", 'minID': 22, 'maxID': 22}
            ]
            self.links = links
        except Exception as e:
            return False, "坐标格式错误"
        
        return self.timeout_detection(timeout)
    
    def send_coordinates_3(self, target_point, end_pos1, end_pos2, end_pos3, height, speed, timeout):
        """发送坐标3"""
        ss = self.route_planning(target_point, height)
        if not ss[0]:
            return False, ss[1]
        
        poss = ss[1]
        poss.extend([end_pos1, end_pos2, end_pos3])
        line = len(poss)
        if line != 9:
            return False, "坐标长度不等于9"
        
        try:
            poss1 = self._format_coordinates(poss)
            links = [
                {'State': True, 'typeID': "setSpeed", 'speed': min(int(speed * 10), 1000)},
                {'State': True, 'typeID': "setOfCoordinates", 'addr': 812, 'poslen': line * 6, 'pos': poss1},
                {'State': True, 'typeID': "modifyOutput", 'borad': 4, 'point': 2, 'funtion': 1},
                {'State': True, 'typeID': "getPostion", 'minID': 6, 'maxID': 6},
                {'State': True, 'typeID': "Postionaxle", 'minID': 6, 'maxID': 6}
            ]
            self.links = links
        except Exception as e:
            return False, "坐标格式错误"
        
        return self.timeout_detection(timeout)
    
    def send_coordinates_3_11(self, target_point, end_pos1, end_pos2, end_pos3, height, speed, timeout):
        """发送坐标3-11"""
        poss = self.ladder_planning_13(target_point, height)
        poss.extend([end_pos1, end_pos2, end_pos3])
        line = len(poss)
        if line != 6:
            return False, "坐标长度不等于6"
        
        try:
            poss1 = self._format_coordinates(poss)
            links = [
                {'State': True, 'typeID': "setSpeed", 'speed': min(int(speed * 10), 1000)},
                {'State': True, 'typeID': "setOfCoordinates", 'addr': 800, 'poslen': line * 6, 'pos': poss1},
                {'State': True, 'typeID': "modifyOutput", 'borad': 4, 'point': 11, 'funtion': 1},
                {'State': True, 'typeID': "getPostion", 'minID': 24, 'maxID': 24},
                {'State': True, 'typeID': "Postionaxle", 'minID': 24, 'maxID': 24}
            ]
            self.links = links
        except Exception as e:
            return False, "坐标格式错误"
        
        return self.timeout_detection(timeout)
    
    def ladder_planning_motion(self, target_point, target_point1, height, speed, timeout):
        """阶梯规划运动"""
        ss = self.route_planning(target_point, height)
        if not ss[0]:
            return False, ss[1]
        
        poss = ss[1]
        poss.append(target_point1)
        line = len(poss)
        if line != 7:
            return False, "坐标长度不等于7,无法执行阶梯型动作"
        
        try:
            poss1 = self._format_coordinates(poss)
            links = [{'State': True, 'typeID': "setSpeed", 'speed': min(int(speed * 10), 1000)}]
            
            if self.current_pos['ID'] != 9 and self.current_pos['ID'] != 10:
                links.extend([
                    {'State': True, 'typeID': "setOfCoordinates", 'addr': 800, 'poslen': line * 6, 'pos': poss1},
                    {'State': True, 'typeID': "modifyOutput", 'borad': 4, 'point': 4, 'funtion': 1},
                    {'State': True, 'typeID': "getPostion", 'minID': 10, 'maxID': 10},
                    {'State': True, 'typeID': "Postionaxle", 'minID': 10, 'maxID': 10}
                ])
            else:
                links.extend([
                    {'State': True, 'typeID': "setOfCoordinates", 'addr': 800, 'poslen': line * 6, 'pos': poss1},
                    {'State': True, 'typeID': "modifyOutput", 'borad': 4, 'point': 5, 'funtion': 1},
                    {'State': True, 'typeID': "getPostion", 'minID': 12, 'maxID': 12},
                    {'State': True, 'typeID': "Postionaxle", 'minID': 12, 'maxID': 12}
                ])
            
            self.links = links
        except Exception as e:
            return False, "坐标格式错误"
        
        return self.timeout_detection(timeout)
    
    def ladder_planning_motion_11(self, target_point, target_point1, height, speed, timeout):
        """阶梯规划运动11"""
        poss = self.ladder_planning_13(target_point, height)
        poss.append(target_point1)
        line = len(poss)
        if line != 4:
            return False, "坐标长度不等于4,无法执行阶梯型动作"
        
        try:
            poss1 = self._format_coordinates(poss)
            links = [
                {'State': True, 'typeID': "setSpeed", 'speed': min(int(speed * 10), 1000)},
                {'State': True, 'typeID': "setOfCoordinates", 'addr': 800, 'poslen': line * 6, 'pos': poss1},
                {'State': True, 'typeID': "modifyOutput", 'borad': 4, 'point': 9, 'funtion': 1},
                {'State': True, 'typeID': "getPostion", 'minID': 20, 'maxID': 20},
                {'State': True, 'typeID': "Postionaxle", 'minID': 20, 'maxID': 20}
            ]
            self.links = links
        except Exception as e:
            return False, "坐标格式错误"
        
        return self.timeout_detection(timeout)
    
    def door_ladder_planning_motion(self, handoff, end_pos, end_pos1, height, height1, speed, timeout):
        """门字+阶梯规划运动"""
        poss = self.door_ladder_planning(handoff, end_pos, end_pos1, height, height1)
        line = len(poss)
        if line != 12:
            return False, "坐标长度不等于12,无法执行门字移动+阶梯放置动作"
        
        try:
            poss1 = self._format_coordinates(poss)
            links = [
                {'State': True, 'typeID': "setSpeed", 'speed': min(int(speed * 10), 1000)},
                {'State': True, 'typeID': "setOfCoordinates", 'addr': 800, 'poslen': line * 6, 'pos': poss1},
                {'State': True, 'typeID': "modifyOutput", 'borad': 4, 'point': 7, 'funtion': 1},
                {'State': True, 'typeID': "getPostion", 'minID': 16, 'maxID': 16},
                {'State': True, 'typeID': "Postionaxle", 'minID': 16, 'maxID': 16}
            ]
            self.links = links
        except Exception as e:
            return False, "坐标格式错误"
        
        return self.timeout_detection(timeout)
    
    def door_ladder_planning_motion_1(self, handoff, end_pos, end_pos1, end_pos2, end_pos3, height, height1, speed, timeout):
        """门字+阶梯规划运动1"""
        poss = self.door_ladder_planning(handoff, end_pos, end_pos1, height, height1)
        poss.extend([end_pos2, end_pos3])
        line = len(poss)
        if line != 14:
            return False, "坐标长度不等于14,无法执行门字移动+阶梯放置动作"
        
        try:
            poss1 = self._format_coordinates(poss)
            links = [
                {'State': True, 'typeID': "setSpeed", 'speed': min(int(speed * 10), 1000)},
                {'State': True, 'typeID': "setOfCoordinates", 'addr': 806, 'poslen': line * 6, 'pos': poss1},
                {'State': True, 'typeID': "modifyOutput", 'borad': 4, 'point': 6, 'funtion': 1},
                {'State': True, 'typeID': "getPostion", 'minID': 14, 'maxID': 14},
                {'State': True, 'typeID': "Postionaxle", 'minID': 14, 'maxID': 14}
            ]
            self.links = links
        except Exception as e:
            return False, "坐标格式错误"
        
        return self.timeout_detection(timeout)
    
    def door_ladder_planning_motion_11(self, handoff, end_pos, end_pos1, end_pos2, end_pos3, height, height1, speed, timeout):
        """门字+阶梯规划运动11"""
        poss = self.door_ladder_planning_11(handoff, end_pos, end_pos1, height, height1)
        poss.extend([end_pos2, end_pos3])
        line = len(poss)
        if line != 12:
            return False, "坐标长度不等于12,无法执行门字移动+阶梯放置动作"
        
        try:
            poss1 = self._format_coordinates(poss)
            links = [
                {'State': True, 'typeID': "setSpeed", 'speed': min(int(speed * 10), 1000)},
                {'State': True, 'typeID': "setOfCoordinates", 'addr': 800, 'poslen': line * 6, 'pos': poss1},
                {'State': True, 'typeID': "modifyOutput", 'borad': 4, 'point': 8, 'funtion': 1},
                {'State': True, 'typeID': "getPostion", 'minID': 18, 'maxID': 18},
                {'State': True, 'typeID': "Postionaxle", 'minID': 18, 'maxID': 18}
            ]
            self.links = links
        except Exception as e:
            return False, "坐标格式错误"
        
        return self.timeout_detection(timeout)
    
    def gripper_control(self, point, state, timeout):
        """夹爪控制"""
        links = [{'State': True, 'typeID': "modifyOutput", 'borad': 0, 'point': point, 'funtion': state}]
        self.links = links
        return self.timeout_detection(timeout)
    
    def initial_position(self, timeout):
        """回起始点"""
        links = []
        if self.current_pos['ID'] != 9 and self.current_pos['ID'] != 10:
            links.extend([
                {'State': True, 'typeID': "modifyOutput", 'borad': 4, 'point': 4, 'funtion': 1},
                {'State': True, 'typeID': "getPostion", 'minID': 10, 'maxID': 10},
                {'State': True, 'typeID': "Postionaxle", 'minID': 10, 'maxID': 10}
            ])
        else:
            links.extend([
                {'State': True, 'typeID': "modifyOutput", 'borad': 4, 'point': 5, 'funtion': 1},
                {'State': True, 'typeID': "getPostion", 'minID': 12, 'maxID': 12},
                {'State': True, 'typeID': "Postionaxle", 'minID': 12, 'maxID': 12}
            ])
        self.links = links
        return self.timeout_detection(timeout)
    
    def rotate(self, end_pos, height, timeout):
        """旋转运动"""
        try:
            result = self.scara.GetPostion()
            if not result:
                return False, "get postion error"
            
            if hasattr(config, 'currentPos'):
                self.current_pos = config.currentPos
            
            p = self.current_pos
            poss1 = self._format_coordinates([p])
            
            # 修改z坐标为height
            p_z_modified = copy.deepcopy(p)
            p_z_modified['z'] = height
            poss1 = self._format_coordinates([p_z_modified])
            
            euler_tar = {'u': end_pos['u'], 'v': end_pos['v'], 'w': end_pos['w']}
            vector_tar = np.array([end_pos['x'], end_pos['y'], end_pos['z']])
            result = self.inverse_solution(euler_tar, vector_tar)
            
            if not result[0]:
                return False, "inverse solution error"
            
            if len(result[1]) == 2:
                angle1 = result[1][0]
                angle2 = result[1][1]
                J = angle1 if abs(angle1[3]) <= abs(angle2[3]) else angle2
            else:
                J = result[1][0]
            
            # 添加关节坐标
            joint_pos = {'x': J[0], 'y': J[1], 'z': J[2], 'u': J[3], 'v': J[4], 'w': J[5]}
            poss1 += self._format_coordinates([joint_pos])[1:]
            
            links = []
            if self.current_pos['ID'] != 13 and self.current_pos['ID'] != 14:
                links.extend([
                    {'State': True, 'typeID': "setOfCoordinates", 'addr': 884, 'poslen': 2 * 6, 'pos': poss1},
                    {'State': True, 'typeID': "modifyOutput", 'borad': 4, 'point': 6, 'funtion': 1},
                    {'State': True, 'typeID': "getPostion", 'minID': 14, 'maxID': 14}
                ])
            else:
                links.extend([
                    {'State': True, 'typeID': "setOfCoordinates", 'addr': 884, 'poslen': 2 * 6, 'pos': poss1},
                    {'State': True, 'typeID': "modifyOutput", 'borad': 4, 'point': 7, 'funtion': 1},
                    {'State': True, 'typeID': "getPostion", 'minID': 16, 'maxID': 16}
                ])
            self.links = links
        except Exception as e:
            return False, "坐标错误"
        
        return self.timeout_detection(timeout)
    
    def revolve(self, euler, vector):
        """旋转向量"""
        vector2 = vector.T
        u = euler['u'] / 180 * math.pi
        v = euler['v'] / 180 * math.pi
        w = euler['w'] / 180 * math.pi
        
        a = np.array([[1, 0, 0], [0, math.cos(u), -math.sin(u)], [0, math.sin(u), math.cos(u)]])
        b = np.array([[math.cos(v), 0, math.sin(v)], [0, 1, 0], [-math.sin(v), 0, math.cos(v)]])
        c = np.array([[math.cos(w), -math.sin(w), 0], [math.sin(w), math.cos(w), 0], [0, 0, 1]])
        
        d = np.dot(c, b)
        d = np.dot(d, a)
        e = d @ vector2
        
        return e.T
    
    def ladder_planning(self, end_pos, height):
        """阶梯规划"""
        poss = []
        start_pos = self.current_pos
        vector1 = copy.deepcopy(start_pos)
        vector1['z'] = height
        vector2 = copy.deepcopy(end_pos)
        vector2['z'] = height
        
        ww = self.route_planning_2(vector1, vector2, height)
        if ww[0]:
            poss.extend(ww[1])
            poss.append(end_pos)
        
        return poss
    
    def ladder_planning_1(self, start_pos, end_pos, height):
        """阶梯规划1"""
        poss = []
        vector1 = copy.deepcopy(start_pos)
        vector1['z'] = height
        vector2 = copy.deepcopy(end_pos)
        vector2['z'] = height
        
        ww = self.route_planning_1(vector1, vector2, height)
        if ww[0] and len(ww[1]) >= 6:
            poss.extend(ww[1][1:6])
            poss.append(end_pos)
        
        return poss
    
    def ladder_planning_2(self, start_pos, end_pos, height):
        """阶梯规划2"""
        poss = []
        vector1 = copy.deepcopy(start_pos)
        vector1['z'] = height
        vector2 = copy.deepcopy(end_pos)
        vector2['z'] = height
        
        ww = self.route_planning_2(vector1, vector2, height)
        if ww[0] and len(ww[1]) >= 6:
            poss.extend(ww[1][1:6])
            poss.append(end_pos)
        
        return poss
    
    def ladder_planning_3(self, end_pos):
        """计算关节坐标位置"""
        euler_tar = {'u': end_pos['u'], 'v': end_pos['v'], 'w': end_pos['w']}
        vector_tar = np.array([end_pos['x'], end_pos['y'], end_pos['z']])
        result = self.inverse_solution(euler_tar, vector_tar)
        
        if not result[0]:
            return False, "inverse solution error"
        
        if len(result[1]) == 2:
            angle1 = result[1][0]
            angle2 = result[1][1]
            J = angle1 if abs(angle1[3]) <= abs(angle2[3]) else angle2
        else:
            J = result[1][0]
        
        return J
    
    def ladder_planning_13(self, target_point, height):
        """阶梯规划13"""
        poss1 = []
        ss = self.route_planning(target_point, height)
        if ss[0] and len(ss[1]) >= 5:
            poss = ss[1]
            bb = self.ladder_planning_3(poss[4])
            if bb:
                bb1 = {'x': bb[0], 'y': bb[1], 'z': bb[2], 'u': bb[3], 'v': bb[4], 'w': bb[5]}
                poss1.append(poss[0])
                poss1.append(bb1)
                poss1.append(poss[5])
        
        return poss1
    
    def ladder_planning_14(self, start_pos, target_point, height):
        """阶梯规划14"""
        poss1 = []
        ss = self.route_planning_1(start_pos, target_point, height)
        if ss[0] and len(ss[1]) >= 5:
            poss = ss[1]
            bb = self.ladder_planning_3(poss[4])
            if bb:
                bb1 = {'x': bb[0], 'y': bb[1], 'z': bb[2], 'u': bb[3], 'v': bb[4], 'w': bb[5]}
                poss1.append(poss[0])
                poss1.append(bb1)
                poss1.append(poss[5])
        
        return poss1
    
    def door_ladder_planning(self, handoff, end_pos, end_pos1, height, height1):
        """门字+阶梯规划"""
        poss = []
        ww = self.route_planning(handoff, height)
        if ww[0] and len(ww[1]) >= 6:
            poss.extend(ww[1][0:4])
            poss.append(ww[1][5])
            poss.extend(self.ladder_planning_1(handoff, end_pos, height1))
            poss.append(end_pos1)
        
        return poss
    
    def door_ladder_planning_11(self, handoff, end_pos, end_pos1, height, height1):
        """门字+阶梯规划11"""
        poss = []
        ww = self.ladder_planning_13(handoff, height)
        poss.extend(ww)
        poss.extend(self.ladder_planning_1(handoff, end_pos, height1))
        poss.append(end_pos1)
        
        return poss
    
    def door_ladder_planning_2(self, start_pos, handoff, end_pos, end_pos1, height, height1):
        """门字+阶梯规划2"""
        poss = []
        ww = self.route_planning_1(start_pos, handoff, height)
        if ww[0] and len(ww[1]) >= 6:
            poss.extend(ww[1][0:4])
            poss.append(ww[1][5])
            poss.extend(self.ladder_planning_2(handoff, end_pos, height1))
            poss.append(end_pos1)
        
        return poss
    
    def rotation_matrix(self, euler):
        """计算旋转矩阵"""
        u = euler['u'] / 180 * math.pi
        v = euler['v'] / 180 * math.pi
        w = euler['w'] / 180 * math.pi
        
        a = np.array([[1, 0, 0], [0, math.cos(u), -math.sin(u)], [0, math.sin(u), math.cos(u)]])
        b = np.array([[math.cos(v), 0, math.sin(v)], [0, 1, 0], [-math.sin(v), 0, math.cos(v)]])
        c = np.array([[math.cos(w), -math.sin(w), 0], [math.sin(w), math.cos(w), 0], [0, 0, 1]])
        
        d = np.dot(c, b)
        d = np.dot(d, a)
        
        return d
    
    def angle_J1(self, euler_tar, vector_tar):
        """计算J1角度"""
        # 机械臂参数
        a = np.array([169.588, 0.498, 494.6])  # (X1ecc,-Y1ecc,Z)
        b = np.array([0, 0, 730.870])          # (0,0,L23)
        c = np.array([826.042, 0, 99.301])     # (L34b,0,L34a)
        d = np.array([164.00, 0, 0])           # (L56,0,0)
        d2 = np.array([0, 0, 164.00])          # (0,0,L56)
        P2 = vector_tar - self.revolve(euler_tar, d2)
        
        J1 = math.atan2(vector_tar[1], vector_tar[0]) / math.pi * 180
        return J1
    
    def route_planning(self, end_pos, height):
        """路径规划"""
        return self._route_planning_base(self.current_pos, end_pos, height)
    
    def route_planning_1(self, start_pos, end_pos, height):
        """路径规划1"""
        return self._route_planning_base(start_pos, end_pos, height)
    
    def route_planning_2(self, start_pos, end_pos, height):
        """路径规划2"""
        return self._route_planning_base(start_pos, end_pos, height)
    
    def _route_planning_base(self, start_pos, end_pos, height):
        """路径规划基础方法"""
        poss = []
        J6 = self.current_axle['J6']
        
        vector_start = np.array([start_pos['x'], start_pos['y'], start_pos['z']])
        euler_start = {'u': start_pos['u'], 'v': start_pos['v'], 'w': start_pos['w']}
        JStart = self.angle_J1(euler_start, vector_start)
        
        vector_end = np.array([end_pos['x'], end_pos['y'], end_pos['z']])
        euler_end = {'u': end_pos['u'], 'v': end_pos['v'], 'w': end_pos['w']}
        JEnd = self.angle_J1(euler_end, vector_end)
        
        if euler_end['u'] != 0 or euler_end['v'] != 180:
            return False, "输入坐标格式错误"
        
        t_start = self.revolve(euler_start, np.array([-100, 0, 0]))
        t_end = self.revolve(euler_end, np.array([-100, 0, 0]))
        
        w_start = math.atan2(t_start[1], t_start[0]) / math.pi * 180
        w_end = math.atan2(t_end[1], t_end[0]) / math.pi * 180
        
        w_point_start = math.atan2(start_pos['y'], start_pos['x']) / math.pi * 180
        w_point_end = math.atan2(end_pos['y'], end_pos['x']) / math.pi * 180
        
        r_start = (start_pos['x'] ** 2 + start_pos['y'] ** 2) ** 0.5
        r_end = (end_pos['x'] ** 2 + end_pos['y'] ** 2) ** 0.5
        
        # 添加起始点
        point = copy.deepcopy(start_pos)
        point['z'] = height
        poss.append(point)
        
        # 标准化角度
        w_start = self._normalize_angle(w_start)
        w_end = self._normalize_angle(w_end)
        angle_diff = self._shortest_angle_diff(w_start, w_end)
        
        # 添加中间点
        if -10 <= angle_diff <= 10:
            for i in range(3):
                point = self._create_waypoint(w_point_start, w_point_end, r_start, r_end, height, w_start, angle_diff, i)
                poss.append(point)
        else:
            if J6 > 170:
                # 当 J6 大于 170 时，W 的值由小到大分布
                if angle_diff < 0:
                    angle_diff += 360
                for i in range(3):
                    point = self._create_waypoint(w_point_start, w_point_end, r_start, r_end, height, w_start, angle_diff, i, normalize=True)
                    poss.append(point)
            elif J6 < -170:
                # 当 J6 小于 -170 时，W 的值由大到小分布
                if angle_diff > 0:
                    angle_diff -= 360
                for i in range(3):
                    point = self._create_waypoint(w_point_start, w_point_end, r_start, r_end, height, w_start, angle_diff, i, normalize=True)
                    poss.append(point)
            else:
                for i in range(3):
                    point = self._create_waypoint(w_point_start, w_point_end, r_start, r_end, height, w_start, angle_diff, i)
                    poss.append(point)
        
        # 添加结束点
        point = copy.deepcopy(end_pos)
        point['z'] = height
        poss.append(point)
        poss.append(end_pos)
        
        return True, poss
    
    def _normalize_angle(self, angle):
        """标准化角度到 [-180, 180) 范围"""
        angle = angle % 360
        if angle > 180:
            angle -= 360
        return angle
    
    def _shortest_angle_diff(self, start, end):
        """计算最短路径的角度差"""
        diff = end - start
        if diff > 180:
            diff -= 360
        elif diff < -180:
            diff += 360
        return diff
    
    def _create_waypoint(self, w_point_start, w_point_end, r_start, r_end, height, w_start, angle_diff, i, normalize=False):
        """创建路径中间点"""
        point = {'x': 0, 'y': 0, 'z': 0, 'u': 0, 'v': 180, 'w': 0}
        w_point = w_point_start + (w_point_end - w_point_start) / 4 * (i + 1)
        r = r_start + (r_end - r_start) / 4 * (i + 1)
        point['x'] = r * math.cos(w_point / 180 * math.pi)
        point['y'] = r * math.sin(w_point / 180 * math.pi)
        point['z'] = height
        w = w_start + angle_diff / 4 * (i + 1)
        if normalize:
            w = self._normalize_angle(w)
        point['w'] = w
        return point
    
    def _format_coordinates(self, positions):
        """格式化坐标为字符串"""
        poss1 = ""
        for p in positions:
            poss1 += '","' + str(int(p['x'] * 1000)) + '","' + str(int(p['y'] * 1000)) + '","' + str(int(p['z'] * 1000)) + '","' + str(int(p['u'] * 1000)) + '","' + str(int(p['v'] * 1000)) + '","' + str(int(p['w'] * 1000)) + '","'
        return poss1
    
    def inverse_solution(self, euler_tar, vector_tar):
        """逆解计算"""
        JS = []
        # 机械臂参数
        a = np.array([400.389, -127.627, 616.5])  # (X1ecc,-Y1ecc,Z)
        b = np.array([0, 0, 1200.858])            # (0,0,L23)
        c = np.array([1647.775, 0, 251.261])       # (L34b,0,L34a)
        d = np.array([277, 0, 0])                 # (L56,0,0)
        d2 = np.array([0, 0, 277])                # (0,0,L56)

        P2 = vector_tar - self.revolve(euler_tar, d2)

        P2_L = (P2[0] ** 2 + P2[1] ** 2) ** 0.5
        P2_angle = math.atan2(P2[1], P2[0]) / math.pi * 180
        P2_der_angle = math.asin(a[1] / P2_L) / math.pi * 180
        J1 = P2_angle - P2_der_angle

        P1 = self.revolve({'u': 0, 'v': 0, 'w': J1}, a)
        P3 = P2 - P1

        h = P3[2]
        l = (P3[0] ** 2 + P3[1] ** 2) ** 0.5

        l1 = b[2]
        l2 = (c[0] ** 2 + c[2] ** 2) ** 0.5
        l3 = (P3[0] ** 2 + P3[1] ** 2 + P3[2] ** 2) ** 0.5

        if (l1 + l2 < l3) or (l1 + l3 < l2) or (l2 + l3 < l1):
            return False, "Error1"

        angle1 = math.acos((l2 ** 2 + l3 ** 2 - l1 ** 2) / (2 * l2 * l3)) / math.pi * 180
        angle2 = math.acos((l1 ** 2 + l3 ** 2 - l2 ** 2) / (2 * l1 * l3)) / math.pi * 180
        angle3 = math.acos((l1 ** 2 + l2 ** 2 - l3 ** 2) / (2 * l1 * l2)) / math.pi * 180
        J2 = math.asin(h / l3) / math.pi * 180 + angle2 - 90
        J3 = angle3 - (90 + math.atan(c[2] / c[0]) / math.pi * 180)
        
        T1 = self.rotation_matrix({'u': 0, 'v': 0, 'w': J1})
        T2 = self.rotation_matrix({'u': 0, 'v': -J2, 'w': 0})
        T3 = self.rotation_matrix({'u': 0, 'v': -J3, 'w': 0})
        T0 = self.rotation_matrix({'u': 0, 'v': 90, 'w': 0})
        T_tar = self.rotation_matrix(euler_tar)
        
        T12 = np.dot(T1, T2)
        T123 = np.dot(T12, T3)
        T123I = (np.mat(T123)).I
        T0I = (np.mat(T0)).I
        T456 = np.array(T123I @ T_tar @ T0I)

        J51 = math.acos(T456[0, 0]) / math.pi * 180
        J52 = -math.acos(T456[0, 0]) / math.pi * 180

        S51 = math.sin(J51 / 180 * math.pi)
        S52 = math.sin(J52 / 180 * math.pi)

        if abs(T456[0, 0] - 1) > 0.0001:
            J41 = math.atan2(-T456[1, 0] / S51, T456[2, 0] / S51) / math.pi * 180
            J42 = math.atan2(-T456[1, 0] / S52, T456[2, 0] / S52) / math.pi * 180

            J61 = math.atan2(-T456[0, 1] / S51, -T456[0, 2] / S51) / math.pi * 180
            J62 = math.atan2(-T456[0, 1] / S52, -T456[0, 2] / S52) / math.pi * 180

            JS.append([J1, J2, J3, J41, J51, J61])
            JS.append([J1, J2, J3, J42, J52, J62])

        else:
            J41 = 0
            J42 = 180
        
            if T456[2, 1] == 0:
                J61 = J41
                J62 = J42
            else:
                J61 = math.atan2(T456[2, 1], T456[1, 1]) / math.pi * 180        
                J62 = math.atan2(T456[2, 1], T456[1, 1]) / math.pi * 180 
    
            JS.append([J1, J2, J3, J41, J51, J61])
            JS.append([J1, J2, J3, J42, J52, J62])

        JS2 = []

        for i in JS:
            flag = 0
            if i[0] >= 170 or i[0] <= -170:  # J1极限
                flag = 1
            if i[1] >= 80 or i[1] <= -100:   # J2极限
                flag = 1
            if i[2] >= 95 or i[2] <= -80:    # J3极限
                flag = 1
            if i[3] >= 180 or i[3] <= -180:  # J4极限
                flag = 1
            if i[4] >= 120 or i[4] <= -120:  # J5极限
                flag = 1
            if i[5] >= 360 or i[5] <= -360:  # J6极限
                flag = 1
            if flag == 0:
                JS2.append(i)

        if len(JS2) != 0:
            return True, JS2
        else:
            return False, JS
