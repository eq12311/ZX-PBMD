#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
胚布包装码垛上位机

作为服务器接收RCS客户端的指令
实现以下流程：
1. 自动上料：上料台抬升并进料
2. 封膜：布卷封膜并下料
3. 打印标签: 接收rcs数据并打印标签
4. 贴标：贴标签到布卷上
5. 捆扎：捆扎布卷
6. 流水线码垛到成品托盘
7. 流水线码垛到缓存托盘
8. 缓存托盘码垛到成品托盘
"""
import threading
import socket
import json
import time
import logging
import os
import math
import yaml
from PLCcp import PLCConnect
from film import FilmWinderModbus, MODBUS_IP, MODBUS_PORT, CLIENT_TIMEOUT, ADDR_SEND_DIAMETER
from Printer1 import HoneywellPrinterDriver
from ScaraDriver import SCARAConnect
from SingleAction import SingleAction  
from visual1 import VisualConnect  
import time
import logging
import sys
import os
import threading
import json
import queue
import io
import time
import logging
import sys
import os
import threading
import json
import queue
import numpy as np
from BufferMaterialManager import BufferMaterialManager
# 相机旋转矩阵 (3x3) 
CAMERA_R_MATRIX = np.array([
    [ 0.9683,  0.021 ,  0.0224],
    [-0.0167,  0.9781,  0.0021],
    [ 0.0126, -0.0267,  0.9221]
    ])
CAMERA_T_VECTOR = np.array([ -48.03 , -528.25 ,  361.578])
# 夹爪偏移矩阵 TCP 
GRIPPER_T_VECTOR = np.array([ 0, 0 ,  807.34207])
def resolve_target_point(photo_pos, cam_x, cam_y, cam_z, cam_w, target_u=0, target_v=180, target_w_base=0, force_z=1200, tune_x=0.0, tune_y=0.0):
    """
    严谨眼在手解算器：基于 calculation.py 中的 GetRealPoint 和 GetThePinchPoint 方法
    """
    # 构建视觉坐标
    heightvs =  650 -120
    visual_coordinate = np.array([cam_x, cam_y, cam_z])
    
    # 识别点（拍照时的机械臂位置）
    ident_point = np.array([photo_pos['x'], photo_pos['y'], photo_pos['z']])
    
    # 识别姿态（拍照时的机械臂姿态）
    ident_euler = {'u': photo_pos['u'], 'v': photo_pos['v'], 'w': photo_pos['w']}
    
    # 相机偏移
    camera_T = CAMERA_T_VECTOR
    
    # 步骤1：计算相机偏移在当前姿态下的旋转结果
    camera_T_R = revolve_vector(ident_euler, camera_T)
    
    # 步骤2：计算视觉坐标经过旋转矩阵和姿态旋转的结果
    visual_coordinate_transformed = np.dot(CAMERA_R_MATRIX, visual_coordinate)
    visual_coordinate_R = revolve_vector(ident_euler, visual_coordinate_transformed)
    
    # 步骤3：计算物体的实际位置
    real_point = ident_point + camera_T_R + visual_coordinate_R
    
    # 步骤4：计算夹爪抓取点（如果需要TCP补偿）
    # 定义夹爪姿态
    clamp_euler = {'u': target_u, 'v': target_v, 'w': target_w_base } #+ cam_w
    # 夹爪偏移矩阵
    clamp_T = GRIPPER_T_VECTOR
    # 计算TCP补偿
    clamp_T_R = revolve_vector(clamp_euler, clamp_T)
    
    # 最终抓取点 = 物体实际位置 - TCP补偿
    final_position = real_point - clamp_T_R
    
    # 应用微调
    final_position[0] += tune_x
    final_position[1] += tune_y
    
    # 如果指定了force_z，则使用指定的Z值
    # final_z = force_z if force_z is not None else final_position[2]
    final_z = photo_pos['z'] - (cam_z-heightvs)
    return {
        'x': float(final_position[0]),
        'y': float(final_position[1]),
        'z': float(final_z),    
        'u': float(clamp_euler['u']),  
        'v': float(clamp_euler['v']),    
        'w': float(clamp_euler['w']- cam_w)
    }

def revolve_vector(euler, vector):
    """
    旋转向量函数，对应 calculation.py 中的 revolve 方法
    """
    vector2 = vector.T if hasattr(vector, 'T') else np.array(vector)
    u = euler['u'] / 180 * math.pi
    v = euler['v'] / 180 * math.pi
    w = euler['w'] / 180 * math.pi

    a = np.array([[1,0,0],[0,math.cos(u),-math.sin(u)],[0,math.sin(u),math.cos(u)]])
    b = np.array([[math.cos(v),0,math.sin(v)],[0,1,0],[-math.sin(v),0,math.cos(v)]])
    c = np.array([[math.cos(w),-math.sin(w),0],[math.sin(w),math.cos(w),0],[0,0,1]])

    d = np.dot(c, b)
    d = np.dot(d, a)
    e = d @ vector2
    
    return e.T

# 加载配置文件 (使用基于脚本位置的绝对路径)
script_dir = os.path.dirname(os.path.abspath(__file__))
config_path = os.path.join(script_dir, 'params.yaml')
with open(config_path, 'r', encoding='utf-8') as f:
    config = yaml.safe_load(f)
# ==============================================================================
# 【FANUC工业级】全局输出拦截器
# ==============================================================================
class GlobalOutputFilter(io.TextIOBase):
    def __init__(self, original_stream):
        self.original_stream = original_stream
        self._filters = [
            "heartbeat_sec",
            "Write OK",
            "【",
            "】",
            "指令入队:",
            "指令入队："
        ]
        
    def write(self, data):
        if not data or not isinstance(data, str): return 0
        for keyword in self._filters:
            if keyword in data: return len(data)
        self.original_stream.write(data)
        return len(data)
    
    def flush(self):
        self.original_stream.flush()
    
    def writable(self): return True
    def __getattr__(self, name): return getattr(self.original_stream, name)

# 1. 拦截标准输出与错误
sys.stdout = GlobalOutputFilter(sys.stdout)
sys.stderr = GlobalOutputFilter(sys.stderr)

print("🔇 [GlobalFilter] 全局输出拦截器已激活，底层杂音已屏蔽")

# 确保能引用到上级目录的模块
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

# ------------------------------------------------------------------------------
# 1. 导入核心驱动与 RCS 通信层
# ------------------------------------------------------------------------------
try:
    from RCS import RCSServer
    from PLC import PLCConnect
    from FilmMachine import FilmMachineConnect
    from ScaraDriver import SCARAConnect
    from SingleAction import SingleAction
    from SetLink import SetLinks
    from ConfigLoader import ConfigLoader
    from ProcessExecutor import ProcessExecutor
    
    try:
        from Printer import PrinterClient
    except ImportError:
        try:
            from Printer import HoneywellPrinterDriver as PrinterClient
        except ImportError:
            PrinterClient = None

except ImportError as e:
    print(f"❌ 严重错误: 缺少必要的驱动文件 -> {e}")
    sys.exit(1)

# 配置日志
logging.basicConfig(
    level=logging.INFO,
    format='%(asctime)s - [RCS_SingleStep] - %(levelname)s - %(message)s'
)
logger = logging.getLogger("RCS_SingleStep")

# 降低第三方模块日志级别
logging.getLogger('ConfigLoader').setLevel(logging.WARNING)
logging.getLogger('PLC').setLevel(logging.WARNING)
logging.getLogger('FilmMachine').setLevel(logging.WARNING)
logging.getLogger('ScaraDriver').setLevel(logging.WARNING)

# 自动清理超过30天的日志文件（程序启动时执行一次）
def _cleanup_old_logs(keep_days=30):
    """清理脚本目录下所有日志子目录中超过 keep_days 的日志文件"""
    try:
        _cutoff = time.time() - keep_days * 24 * 3600
        _subdirs = ['BusinessLogs', 'filmLogs', 'PLCLogs', 'PrinterLogs',
                    'ProcessExecutorLogs', 'scaraLogs', 'SingleActionLogs',
                    'visualLogs', 'logs']
        for _sd in _subdirs:
            _d = os.path.join(script_dir, _sd)
            if os.path.isdir(_d):
                for _fn in os.listdir(_d):
                    _fp = os.path.join(_d, _fn)
                    if os.path.isfile(_fp) and os.path.getmtime(_fp) < _cutoff:
                        try:
                            os.remove(_fp)
                        except OSError:
                            pass
    except Exception:
        pass

_cleanup_old_logs()

# ------------------------------------------------------------------------------
# 2. 硬件网络配置
# ------------------------------------------------------------------------------
CONFIG_IP = {
    'plc':      '192.168.10.8',   
    'film':     '192.168.10.11',  
    'robot':    '192.168.4.4',    
    'printer':  '192.168.8.30',   
    'printer_port': 9100          
}

def status_callback(task_id, code, msg, sa=None, ea=None):
    logger.info(f"📡 [Local Monitor] 任务:{task_id} | 状态:{code} ({msg})")

# ==============================================================================
# 3. 增强版硬件连接策略 
# ==============================================================================
def initialize_hardware():
    logger.info("🔌 [初始化] 开始硬件连接自检...")
    hardware_status = {
        'plc': None, 'film': None, 'scara': None,
        'printer': None, 'single_action': None, 'set_link': None
    }
    
    try:
        plc = PLCConnect(st_host=CONFIG_IP['plc'], n_port=502)
        plc.start()
        time.sleep(1.0)
        if plc.connected: hardware_status['plc'] = plc
        else: logger.warning("⚠️ PLC连接失败 (将继续模拟测试)")
    except Exception as e: logger.error(f"❌ PLC连接异常: {e}")
    
    try:
        film = FilmMachineConnect(host=CONFIG_IP['film'], port=502)
        film.start()
        time.sleep(1.0)
        if film.connected: hardware_status['film'] = film
        else: logger.warning("⚠️ 卷膜机连接失败")
    except Exception as e: logger.error(f"❌ 卷膜机连接异常: {e}")
    
    
    if PrinterClient:
        try:
            printer = PrinterClient(host=CONFIG_IP['printer'], port=CONFIG_IP['printer_port'])
            hardware_status['printer'] = printer
        except Exception: pass

    if hardware_status['scara']:
        single_action = SingleAction(hardware_status['scara'])
        single_action.start()
        hardware_status['single_action'] = single_action
        class DummyConfigLoader:
            def __init__(self): self._config_data = {}  
            def get(self, key, default=None): return default
        hardware_status['set_link'] = SetLinks(single_action.instruction_queue, DummyConfigLoader())
    
    return hardware_status

# 配置日志
class Logger(object):
    level_relations = {
        'debug': logging.DEBUG,
        'info': logging.INFO,
        'warning': logging.WARNING,
        'error': logging.ERROR,
        'crit': logging.CRITICAL
    }

    def __init__(self, filename, level='info', when='D', backCount=3, fmt='【%(asctime)s】  %(message)s'):
        self.logger = logging.getLogger(filename)
        format_str = logging.Formatter(fmt)
        self.logger.setLevel(self.level_relations.get(level))
        sh = logging.StreamHandler()
        sh.setFormatter(format_str)
        th = logging.handlers.TimedRotatingFileHandler(filename=filename, when=when, backupCount=backCount, encoding='utf-8')
        th.setFormatter(format_str)
        self.logger.addHandler(sh)
        self.logger.addHandler(th)

def loginit():
    basedir = os.path.abspath(os.path.dirname(__file__))
    log_path = os.path.join(basedir, 'BusinessLogs')
    if not os.path.exists(log_path):
        os.mkdir(log_path)
    log_filename = time.strftime("%F") + '.log'
    log_name = os.path.join(log_path, log_filename)
    return Logger(log_name, level='debug')

class FabricPackagingBusinessServer(threading.Thread):
    """胚布包装上位机服务器类"""
    def __init__(self,  host, port, executor=None, peer=None, init_visual=True):
        super().__init__()
        # self.plc = plc #PLC 连接实例
        self.log = loginit() #日志实例
        self.host = host #服务器 IP 地址
        self.port = port #服务器端口
        self.server_socket = None #服务器 socket
        self.executor = executor  # 任务执行器实例
        self.peer = peer  # 引用另一个服务器实例，实现数据互通
        
        # 从executor获取设备引用
        self.plc = executor.plc if executor else None
        self.printer = executor.printer if executor else None
        self.ret_code = 0 #返回代码
        self.act_status = 0 #动作状态
        self.arm_status = 0 #机械臂状态
        self.act_name = "" #动作名称
        self.act_id = "" #动作ID
        self.act_paremeter = {} #动作参数
        self.materialID = "" #物料ID
        self.count = 0 #数量
        self.roll_diameter = "" #布卷直径
        self.error_message = "" #错误信息
        self.tb_200 = 209 #捆扎流程计算的偏移量，LH任务pickup_vpoint使用；默认209使y=-2740+209=-2531
        self.task_error_msg = "" #任务错误信息(英文)
        self.task_status = 0 #任务状态
        self.over_task_status = 0 #任务完成状态

        # 急停状态数据
        self.emer_date = {
            "emergency": False,
            "driver_emc": False,
            "arm_emc": False,
            "soft_emc": False
        }

        # 报警状态数据
        self.alarm_list = []     # 报警列表
        self.alarm_counter = {}  # 报警计数器 {code: alarm_item}

        # 机械臂控制实例
        self.robot = None #机械臂控制实例
        self.scara_connect = None #SCARA连接实例
        self.single_action = None #单动作控制实例
        
        # 视觉模块实例
        self.visual_connect = None #视觉连接实例
        
        # 初始化机械臂控制
        try:
            # 创建SCARA连接
            self.scara_connect = SCARAConnect(config['robot']['ip'], config['robot']['port'])  # 从配置文件加载机械臂IP和端口
            self.scara_connect.start()  # 启动SCARA连接线程
            time.sleep(1)  # 等待连接建立
            
            # 创建单动作控制实例
            self.single_action = SingleAction(self.scara_connect)  # 初始化单动作控制实例
            self.single_action.start()  # 启动单动作控制线程
            self.single_action.RCS = self  # 注入服务器引用，供软限位报警1007上报
            time.sleep(1)  # 等待线程启动
            
            # 初始化机械臂
            success, error = self.single_action.robotInit(50, 30)  # 初始化机械臂
            if success:
                self.log.logger.info("机械臂初始化成功")
            else:
                self.log.logger.error(f"机械臂初始化失败: {error}")
            
            self.robot = self.single_action  # 机械臂控制实例
            self.log.logger.info("机械臂控制实例初始化完成")
        except Exception as e:
            self.log.logger.error(f"机械臂初始化异常: {e}")
        
        # 初始化视觉模块
        if init_visual:
            try:
                # 创建视觉连接
                self.visual_connect = VisualConnect(config['visual']['ip'], config['visual']['port'])  # 从配置文件加载视觉模块IP和端口
                self.visual_connect.start()  # 启动视觉连接线程
                time.sleep(1)  # 等待连接建立
                self.log.logger.info("视觉模块初始化成功")
            except Exception as e:
                self.log.logger.error(f"视觉模块初始化异常: {e}")
        else:
            self.log.logger.info("跳过视觉模块初始化")
        
        # 启动设备状态心跳检测线程
        self.device_heartbeat_thread = threading.Thread(target=self._device_heartbeat_check, daemon=True)
        self.device_heartbeat_thread.start()
        self.log.logger.info("设备状态心跳检测线程已启动")

        print("\n--- [D34] 执行清除告警 ---")
        print("⏳ 正在发送 D34 = 1 (清除)...")
        self.executor.plc.write_cmd('clear_alarm_cmd', 1)
        time.sleep(1.5)
        print("⏳ 正在发送 D34 = 0 (复位按钮)...")
        self.executor.plc.write_cmd('clear_alarm_cmd', 0)
        time.sleep(0.5)
        print("✅ 清除指令已发送，请检查故障代码是否归零。")

        # 状态信息
        self.status = {
            "plc_status": "Disconnected",
            "safety_status": {
                "emergency_stop": False,
                "safety_door": True,
                "safety_light_curtain": True,
                "safety_relay": True
                },
            "progress": 0,
            "errors": []
            }

        # 流水线状态信息
        self.L_date = {
            "locations": "",
            "number": "",
            "count": 0,
            "stateList": ""
            }
        # 成品托盘状态信息
        self.C_date = {
            "locations": "",
            "number": "",
            "count": 0,
            "stateList": ""
            }
        # 缓存托盘状态信息
        self.H_date = {
            "locations": "",
            "number": "",
            "count": 0,
            "stateList": "",
            "buff": 0,
            "buffCount": [],
            "buffState":[]
            }
        # H_H任务放料侧缓存托盘槽位状态信息（缓存→缓存）
        self.HH_date = {
            "locations": "",
            "number": "",
            "count": 0,
            "stateList": "",
            "buff": 0,
            "buffCount": [],
            "buffState":[]
            }
        # 缓存托盘物料管理（4槽×最多4层胚布，持久化到 buffer_material.json）
        self.buffer_material = BufferMaterialManager()
        
        # 标签参数
        self.label_date = {
            "po_no" : "",
            "grade" : "",
            "machine_no" : "",
            "shift" : "",
            "weaver" : "",
            "art_no" : "",
            "item_name" : "",
            "roll_no" : "",
            "net_weight" : "",
            "rough_weight" : "",
            "prod_date" : "",
            "batch_no" : ""
        }

        # 急停状态信息
        self.emer_date = {
            "emergency" : False,
            "driver_emc" : False,
            "arm_emc" : False,
            "soft_emc" : False
            }

        # 设备报警信息 - 已迁移到alarm_fatals/errors/warnings/notices
        
        # 安全状态监控线程
        self.safety_monitor_thread = threading.Thread(target=self.monitor_safety_status, daemon=True)  # 初始化安全状态监控线程
        self.safety_monitor_thread.start()  # 启动安全状态监控线程
        
        # 机械臂连接状态监控线程
        self.robot_connection_monitor_thread = threading.Thread(target=self.monitor_robot_connection, daemon=True)  # 初始化机械臂连接状态监控线程
        self.robot_connection_monitor_thread.start()  # 启动机械臂连接状态监控线程
        
        # 服务器socket将在run方法中创建
        self.server_socket = None
    
    def _device_heartbeat_check(self):
        """设备状态心跳检测线程"""
        while True:
            try:
                time.sleep(5)  # 每5秒检测一次
                
                # 检查PLC状态
                if self.plc:
                    if not self.plc.is_connected():
                        self.log.logger.warning(f"PLC掉线检测: {CONFIG_IP['plc']}")
                        self._add_alarm("error", "1021", "PLC disconnected")
                        self.status['plc_status'] = 'Disconnected'
                    else:
                        self._clear_alarm("1021")
                        self.status['plc_status'] = 'Connected'
                
                # 检查打印机状态
                if self.printer:
                    if not self.printer.is_connected():
                        self.log.logger.warning(f"打印机掉线检测: {CONFIG_IP['printer']}")
                        self._add_alarm("error", "1022", "Printer disconnected")
                    else:
                        self._clear_alarm("1022")
                
                # 检查视觉模块状态
                if self.visual_connect:
                    if self.visual_connect.is_camera_offline():
                        self.log.logger.warning("相机掉线检测")
                        self._add_alarm("error", "1009", "Camera offline")
                    else:
                        self._clear_alarm("1009")
                
            except Exception as e:
                self.log.logger.error(f"设备心跳检测异常: {e}")
    
    def run(self):
        try:
            # 创建服务器socket
            self.server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)  # 初始化服务器socket
            self.server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)  # 允许地址重用
            self.server_socket.bind((self.host, self.port))  # 绑定IP和端口
            self.server_socket.listen(5)
            self.log.logger.info(f"胚布包装上位机服务器启动，监听 {self.host}:{self.port}")
            
            while True:
                client, addr = self.server_socket.accept()  # 接受新连接
                self.log.logger.info(f"新连接: {addr}")
                t = threading.Thread(target=self.handle_client, args=(client, addr))  # 创建处理线程
                t.daemon = True  # 设置为守护线程，确保服务器退出时自动关闭
                t.start()
        except Exception as e:
            self.log.logger.error(f"服务器崩溃: {e}")
            import traceback
            traceback.print_exc()
    
    def handle_client(self, sock, addr):
        """处理客户端连接"""
        try:
            while True:
                # 接收 10 字节头部
                header = self.recv_all(sock, 10)
                if not header:
                    break
                
                # 解析头部
                sync_byte = header[0]
                version = header[1]
                seq_num = int.from_bytes(header[2:4], 'big')
                msg_type = int.from_bytes(header[4:6], 'big')
                data_len = int.from_bytes(header[6:10], 'big')

                # 验证同步字节和版本
                if sync_byte != 0xAC or version != 0x01:
                    self.log.logger.warning(f"无效包头: sync={hex(sync_byte)}, ver={version}")
                    continue

                # 接收 JSON 数据
                json_data = b''
                if data_len > 0:
                    json_data = self.recv_all(sock, data_len)
                    if not json_data:
                        self.log.logger.warning(f"空 JSON 数据: seq={seq_num}, type={msg_type}")
                        break

                # 解析 JSON
                payload = {}
                if json_data:
                    try:
                        payload = json.loads(json_data.decode('utf-8'))
                        self.log.logger.info(f"收到消息 [seq={seq_num}, type={msg_type}]: {payload}")
                    except Exception as e:
                        self.log.logger.error(f"JSON 解析失败: {e}")
                        continue

                # 消息处理
                if msg_type == 2200:  # 接收任务指令
                    # 只有控制服务器（端口23311）处理任务指令，避免重复处理
                    if self.port == 23311:
                        response = self.handle_task(sock, seq_num, payload)
                        if response:
                            sock.sendall(response)
                    else:
                        # 状态服务器不处理任务指令，由控制服务器处理
                        self.log.logger.info(f"状态服务器不处理任务指令，由控制服务器处理")
                    
                elif msg_type == 1007:  # 获取紧急状态
                    response = self.emergency_status(sock, seq_num)
                    if response:
                        sock.sendall(response)

                elif msg_type == 1013:  # 获取报警状态
                    response = self.alam_status(sock, seq_num)
                    if response:
                        sock.sendall(response)

                elif msg_type == 1024:  # 获取动作状态
                    response = self.action_status(sock, seq_num)
                    if response:
                        sock.sendall(response)
                
                elif msg_type == 2201:  # 继续动作
                    self.act_status = 2  # 继续动作
                    self.arm_status = 1  # 机械臂状态：运行中
                    resp = {
                        "ret_code": self.ret_code,
                        "create_time": str(time.time()),
                        "err_msg": self.error_message
                    }
                    new_msg_type = msg_type + 10000
                    packet = self.build_packet(seq_num, new_msg_type, resp)
                    sock.sendall(packet)

                elif msg_type == 2202:  # 暂停动作
                    self.act_status = 3  # 暂停动作
                    self.arm_status = 2  # 机械臂状态：暂停中
                    resp = {
                        "ret_code": self.ret_code,
                        "create_time": str(time.time()),
                        "err_msg": self.error_message
                    }
                    new_msg_type = msg_type + 10000
                    packet = self.build_packet(seq_num, new_msg_type, resp)
                    sock.sendall(packet)

                elif msg_type == 2203:  # 取消动作
                    self.act_status = 6  # 取消动作
                    self.arm_status = 0  # 机械臂状态：空闲
                    self.over_task_status = 0  # 清空任务
                    # 清除任务相关报警，避免下一个任务接收到残留报警
                    self._clear_alarm("1030")
                    self._clear_alarm("1032")
                    self._clear_alarm("1023")
                    self.ret_code = 0
                    self.err_msg = "0"
                    self.task_error_msg = ""
                    # 同步清除 peer 的报警与错误状态
                    if self.peer:
                        self.peer._clear_alarm("1030")
                        self.peer._clear_alarm("1032")
                        self.peer._clear_alarm("1023")
                        self.peer.ret_code = 0
                        self.peer.err_msg = "0"
                        self.peer.task_error_msg = ""
                        self.peer.act_status = self.act_status
                        self.peer.arm_status = self.arm_status
                        self.peer.CurrentStatus = "Idle"
                    resp = {
                        "ret_code": self.ret_code,
                        "create_time": str(time.time()),
                        "err_msg": self.err_msg
                    }
                    self.CurrentStatus = "Idle"  # 状态：空闲
                    new_msg_type = msg_type + 10000
                    packet = self.build_packet(seq_num, new_msg_type, resp)
                    sock.sendall(packet)
                    self.log.logger.info("任务已取消，清除任务报警(1030, 1032, 1023)")
                
                else:
                    resp = {
                        "ret_code": 60001,
                        "create_time": str(time.time()),
                        "err_msg": "Unknown message type",
                    }
                    new_msg_type = msg_type + 10000
                    packet = self.build_packet(seq_num, new_msg_type, resp)
                    sock.sendall(packet)
                    self.log.logger.warning(f"未知报文类型: {msg_type}")

        except Exception as e:
            self.log.logger.error(f"客户端 {addr} 异常: {e}")
            import traceback
            traceback.print_exc()
        finally:
            sock.close()
            self.log.logger.info(f"连接 {addr} 关闭")
    
    def handle_task(self, sock, seq_num, payload):
        """处理任务指令"""
        try:
            self.act_name = payload.get('act_name')
            self.act_id = payload.get('act_id')
            self.act_paremeter = payload.get('act_parameter', {})
            self.raw_params = payload.get('act_parameter', {})
            roll_dia = self.raw_params.get('roll_diameter', 200)
            pvc_length = self.raw_params.get('pvc_length', 240)
            # pvc_length = '240'
            print(f"pvc_length{pvc_length}")
            # input(1)
            self.ret_code = 0
            self.task_error_msg = ""
            self.act_status = 2
            self.arm_status = 1
            if getattr(self.single_action, 'soft_limit_abort', False):
                self.single_action.soft_limit_abort = False  # 新任务开始，解除软限位中止状态

            # 同步到peer服务器
            if self.peer:
                self.peer.act_name = self.act_name
                self.peer.act_id = self.act_id
                self.peer.act_paremeter = self.act_paremeter
                self.peer.act_status = self.act_status 
                self.peer.arm_status = self.arm_status    
            # 检查任务名称是否为空，避免误处理无效任务
            if not self.act_name: 
                act_data = {
                    "ret_code": 1,
                    "create_time": str(time.time()),
                    "err_msg": "Missing act_name"
                }
                new_msg_type = 2200 + 10000
                return self.build_packet(seq_num, new_msg_type, act_data)
            
            # 检查系统是否安全
            if not self.is_safe():
                self.log.logger.warning("系统安全状态异常，拒绝执行任务")
                act_data = {
                    "ret_code": 1,
                    "create_time": str(time.time()),
                    "err_msg": "System is not in safe state",
                    "safety_status": self.get_safety_status()
                }
                new_msg_type = 2200 + 10000
                return self.build_packet(seq_num, new_msg_type, act_data)
            
            # 立即返回收到任务请求成功响应，避免阻塞客户端请求
            act_data = {
                "ret_code": 0,
                "create_time": str(time.time()),
                "err_msg": "Success",
            }
            new_msg_type = 2200 + 10000
            response = self.build_packet(seq_num, new_msg_type, act_data)
            # hardware = initialize_hardware()
            # class DummyConfigLoaderMain:
            #     def __init__(self): self._config_data = {}
            #     def get(self, key, default=None): return default
                    
            # drivers = {
            #     'plc': hardware['plc'], 'film': hardware['film'],
            #     'scara': hardware['scara'], 'robot': hardware['scara'],
            #     'printer': hardware['printer'],
            #     'single_action': hardware['single_action'], 'set_link': hardware['set_link']
            # }
            # executor = ProcessExecutor(drivers, DummyConfigLoaderMain(), status_callback)
            # executor.start()
            # # 在后台线程中执行任务，避免阻塞主线程
            def execute_task():

                try:
                    # 检查相机状态
                    if self.visual_connect and self.visual_connect.is_camera_offline():
                        self.log.logger.error("相机掉线，任务终止!")
                        self._add_alarm("error", "1009", "Camera offline",
                            describe="Visual camera disconnected",
                            method="Check camera network connection and power supply",
                            reason="Camera network cable loose or camera powered off")
                        self.ret_code = 1009
                        self.task_error_msg = "Camera offline"
                        self.act_status = 5
                        self.arm_status = 2
                        self.CurrentStatus = "Idle"
                        if self.peer:
                            self.peer.ret_code = self.ret_code
                            self.peer.act_status = self.act_status
                            self.peer.arm_status = self.arm_status
                            self.peer.CurrentStatus = self.CurrentStatus
                            self.peer.task_error_msg = self.task_error_msg
                        return
                    
                    # 检查PLC状态
                    if self.plc and not self.plc.is_connected():
                        self.log.logger.error("PLC掉线，任务终止!")
                        self._add_alarm("error", "1021", "PLC disconnected",
                            describe="PLC Modbus connection lost",
                            method="Check PLC power and network cable",
                            reason="PLC powered off or network disconnected")
                        self.ret_code = 1021
                        self.task_error_msg = "PLC disconnected"
                        self.act_status = 5
                        self.arm_status = 2
                        self.CurrentStatus = "Idle"
                        if self.peer:
                            self.peer.ret_code = self.ret_code
                            self.peer.act_status = self.act_status
                            self.peer.arm_status = self.arm_status
                            self.peer.CurrentStatus = self.CurrentStatus
                            self.peer.task_error_msg = self.task_error_msg
                        return
                    
                    # 检查打印机状态
                    if self.printer and not self.printer.is_connected():
                        self.log.logger.error("打印机掉线，任务终止!")
                        self._add_alarm("error", "1022", "Printer disconnected",
                            describe="Printer connection lost",
                            method="Check printer power and network cable",
                            reason="Printer powered off or network disconnected")
                        self.ret_code = 1022
                        self.task_error_msg = "Printer disconnected"
                        self.act_status = 5
                        self.arm_status = 2
                        self.CurrentStatus = "Idle"
                        if self.peer:
                            self.peer.ret_code = self.ret_code
                            self.peer.act_status = self.act_status
                            self.peer.arm_status = self.arm_status
                            self.peer.CurrentStatus = self.CurrentStatus
                            self.peer.task_error_msg = self.task_error_msg
                        return
                    
                    # 执行任务
                    if self.act_name == "LC":
                        self.log.logger.info("流水线到成品托盘")
                        self.L_C()

                    elif self.act_name == "LH":
                        self.log.logger.info("流水线到缓存托盘")
                        self.L_H()

                    elif self.act_name == "HC":
                        self.log.logger.info("缓存到成品托盘")
                        self.H_C()

                    elif self.act_name == "HH":
                        self.log.logger.info("缓存托盘槽位到缓存托盘槽位")
                        self.H_H()

                    elif self.act_name == "PK":
                        
                        
                        # self.executor.e8_atomic()
                        task_success = True
                        try:
                            final_params = self._patch_rcs_data(self.raw_params)
                            self.log.logger.info("自动包装流程")
                            # if not self.executor.run_task("PK", final_params, self.act_id, roll_dia):
                            #     self.log.logger.error("❌ PK run_task failed")
                            #     task_success = False
                            # time.sleep(2)
                            # if task_success and not self.bundle(pvc_length, roll_dia):
                            #     self.log.logger.error(f"❌ PK bundle failed: {self.task_error_msg}")
                            #     task_success = False
                            # time.sleep(1)
                                
                            if task_success and not self.executor._subtask_labeling(final_params):
                                self.log.logger.error("❌ PK _subtask_labeling failed")
                                self.ret_code = 1023
                                self.task_error_msg = "Labeling failed"
                                self._add_alarm("error", "1023", "Labeling failed",
                                    describe="贴标动作失败：贴标机故障或动作超时",
                                    method="Check labeling machine ",
                                    reason="Labeling action timeout or labeling machine fault")
                                self._auto_clear_plc_alarm()
                                task_success = False
                            if task_success:
                                time.sleep(35)
                                self.log.logger.info("✅ PK 流程执行完成，返回空闲状态")
                            
                        except Exception as e:
                            self.log.logger.error(f"❌ PK 流程执行异常：{e}")
                            self._add_alarm("error", "1032", "Task exception",
                                describe=f"PK task exception: {str(e)}",
                                method="Check device connections and retry",
                                reason="Device communication error or hardware failure")
                            task_success = False
                        
                        # self.P_K()
                        self.task_status += 1
                        if task_success and not getattr(self.single_action, 'soft_limit_abort', False):
                            self.ret_code = 0
                            self.task_error_msg = ""
                            self.act_status = 4
                            self.arm_status = 0
                            self.CurrentStatus = "Idle"
                        else:
                            if self.ret_code == 0:
                                self.ret_code = 1030
                                self.task_error_msg = "Task execution failed"
                                self._add_alarm("error", "1030", "Task failed",
                                    describe="PK task execution failed",
                                    method="Check device status and retry",
                                    reason="Subtask returned failure")
                            self.act_status = 5
                            self.arm_status = 2
                            self.CurrentStatus = "Error"
                        self.peer.ret_code = self.ret_code
                        self.peer.task_error_msg = self.task_error_msg
                        self.peer.task_status = self.task_status
                        self.peer.act_status = self.act_status
                        self.peer.arm_status = self.arm_status
                        self.peer.CurrentStatus = self.CurrentStatus
                        print(f"自动包装流程完成，{self.peer.CurrentStatus}{self.peer.task_status}{self.peer.act_status}{self.peer.arm_status}")
                        
                    elif self.act_name == "STEP_LOAD":
                        self.log.logger.info("自动上料流程")
                        self.executor._subtask_infeed_atomic()
                        self.task_status += 1
                        if getattr(self.single_action, 'soft_limit_abort', False):
                            # 软限位已终止任务：保持失败状态，不覆盖为成功
                            self.act_status = 5
                            self.arm_status = 2
                        else:
                            self.act_status = 4
                            self.arm_status = 0
                        self.CurrentStatus = "Idle"
                        self.peer.task_status = self.task_status
                        self.peer.act_status = self.act_status
                        self.peer.arm_status = self.arm_status
                        self.peer.CurrentStatus = self.CurrentStatus
                        print(f"自动上料流程完成，{self.peer.CurrentStatus}{self.peer.task_status}{self.peer.act_status}{self.peer.arm_status}")
                        # self.LOAD()
                    elif self.act_name == "STEP_FILM":
                        self.log.logger.info("封膜流程")
                        dia_int = int(float(str(roll_dia))) if roll_dia else 200
                        self.executor._subtask_film_wrap(dia_int)
                        self.task_status += 1
                        if getattr(self.single_action, 'soft_limit_abort', False):
                            # 软限位已终止任务：保持失败状态，不覆盖为成功
                            self.act_status = 5
                            self.arm_status = 2
                        else:
                            self.act_status = 4
                            self.arm_status = 0
                        self.CurrentStatus = "Idle"
                        self.peer.task_status = self.task_status
                        self.peer.act_status = self.act_status
                        self.peer.arm_status = self.arm_status
                        self.peer.CurrentStatus = self.CurrentStatus
                        print(f"封膜流程完成，{self.peer.CurrentStatus}{self.peer.task_status}{self.peer.act_status}{self.peer.arm_status}")
                        # self.FILM()
                    elif self.act_name == "STEP_PRINT":
                        self.log.logger.info("打印标签流程")
                        try:
                            if hasattr(self.executor, '_subtask_print_label'):
                                self.log.logger.info("使用 _subtask_print_label 方法")
                                self.executor._subtask_print_label(self.raw_params)
                            else:
                                self.log.logger.info("使用 _subtask_print 方法")
                                self.executor._subtask_print(self.raw_params)
                            self.log.logger.info("✅ 打印方法返回，开始 2 秒延时...")
                            time.sleep(2.0) 
                            self.log.logger.info("✅ 延时结束，设置状态为 Idle")
                        except Exception as e:
                            self.log.logger.error(f"❌ 打印流程异常：{e}")
                        self.task_status += 1
                        if getattr(self.single_action, 'soft_limit_abort', False):
                            # 软限位已终止任务：保持失败状态，不覆盖为成功
                            self.act_status = 5
                            self.arm_status = 2
                        else:
                            self.act_status = 4
                            self.arm_status = 0
                        self.CurrentStatus = "Idle"
                        self.peer.task_status = self.task_status
                        self.peer.act_status = self.act_status
                        self.peer.arm_status = self.arm_status
                        self.peer.CurrentStatus = self.CurrentStatus
                        print(f"打印标签流程完成，{self.peer.CurrentStatus}{self.peer.task_status}{self.peer.act_status}{self.peer.arm_status}")
                        # self.PRINT()

                    elif self.act_name == "STEP_LABEL":
                        self.log.logger.info("贴标流程")
                        # while True:
                        #     input(f"按一次贴标一次")
                        label_ok = self.executor._subtask_label()
                        if label_ok:
                            time.sleep(47.0)
                        self.task_status += 1
                        if not label_ok:
                            self.log.logger.error("❌ STEP_LABEL 贴标失败")
                            self.ret_code = 1023
                            self.task_error_msg = "Labeling failed"
                            self._add_alarm("error", "1023", "Labeling failed",
                                describe="贴标动作失败：贴标机故障或动作超时",
                                method="Check labeling machine ",
                                reason="Labeling action timeout ")
                            self._auto_clear_plc_alarm()
                            self.act_status = 5
                            self.arm_status = 2
                            self.CurrentStatus = "Error"
                        elif getattr(self.single_action, 'soft_limit_abort', False):
                            # 软限位已终止任务：保持失败状态，不覆盖为成功
                            self.act_status = 5
                            self.arm_status = 2
                            self.CurrentStatus = "Idle"
                        else:
                            self.act_status = 4
                            self.arm_status = 0
                            self.CurrentStatus = "Idle"
                        
                        self.peer.task_status = self.task_status
                        self.peer.act_status = self.act_status
                        self.peer.arm_status = self.arm_status
                        self.peer.CurrentStatus = self.CurrentStatus
                        print(f"贴标流程完成，{self.peer.CurrentStatus}{self.peer.task_status}{self.peer.act_status}{self.peer.arm_status}")
            
                            # return True
                            # self.LABEL()

                    elif self.act_name == "STEP_BUNDLE":
                        self.log.logger.info("捆扎流程")
                        # self.executor._subtask_bundle()
                        # self.BUNDLE()
                        self.bundle(pvc_length,roll_dia)
                        self.task_status += 1
                        if getattr(self.single_action, 'soft_limit_abort', False):
                            # 软限位已终止任务：保持失败状态，不覆盖为成功
                            self.act_status = 5
                            self.arm_status = 2
                        else:
                            self.act_status = 4
                            self.arm_status = 0
                        self.CurrentStatus = "Idle"
                        self.peer.task_status = self.task_status
                        self.peer.act_status = self.act_status
                        self.peer.arm_status = self.arm_status
                        self.peer.CurrentStatus = self.CurrentStatus
                        print(f"捆扎流程完成，{self.peer.CurrentStatus}{self.peer.task_status}{self.peer.act_status}{self.peer.arm_status}")

                    elif self.act_name == "HFGN":
                        # 一键恢复：机械臂门字移动回到初始位
                        self.log.logger.info("一键恢复流程：机械臂门字移动回到初始位")
                        task_success = False
                        try:
                            self.log.logger.info("夹爪打开")
                            success, error = self.robot.gripperControl(9, 1, 10)  # 9是夹爪控制点，1表示打开
                            # 初始化机械臂
                            self.log.logger.info("一键恢复前初始化机械臂")
                            success, error = self.robot.robotInit(50, 30)  # 初始化机械臂
                            if success:
                                self.log.logger.info("机械臂初始化成功")
                            else:
                                self.log.logger.error(f"机械臂初始化失败: {error}")
                                self.task_error_msg = f"HFGN robotInit failed: {error}"
                                raise Exception(f"robotInit failed: {error}")
                            # 初始位（与布卷识别点相同）
                            init_point = {'x': -202, 'y': -2728, 'z': 1650, 'u': 0, 'v': 180, 'w': -270}
                            # speed = config.get('SCARAServer', {}).get('speed', 30)
                            speed20 = 20
                            self.log.logger.info(f"门字移动回初始位: {init_point}, 过渡高度: 1650")
                            success, error = self.robot.senCoordinates11(
                                init_point,  # 目标点（初始位）
                                1650,  # 过渡高度
                                speed20,  # 速度
                                120  # 超时
                            )
                            if success:
                                success, error = self._wait_at_target(init_point, "初始位")
                            if success:
                                task_success = True
                                self.log.logger.info("✅ 一键恢复完成，机械臂已回到初始位")
                            else:
                                self.log.logger.error(f"❌ 一键恢复移动失败: {error}")
                                self.task_error_msg = f"HFGN move to init position failed: {error}"
                        except Exception as e:
                            self.log.logger.error(f"❌ 一键恢复流程异常: {e}")
                            self.task_error_msg = f"HFGN exception: {e}"

                        self.task_status += 1
                        if task_success and not getattr(self.single_action, 'soft_limit_abort', False):
                            self.ret_code = 0
                            self.task_error_msg = ""
                            self.act_status = 4
                            self.arm_status = 0
                        else:
                            if self.ret_code == 0:
                                self.ret_code = 1030
                                self.task_error_msg = "Task execution failed"
                            self.act_status = 5
                            self.arm_status = 2
                        self.CurrentStatus = "Idle"
                        self.peer.ret_code = self.ret_code
                        self.peer.task_error_msg = self.task_error_msg
                        self.peer.task_status = self.task_status
                        self.peer.act_status = self.act_status
                        self.peer.arm_status = self.arm_status
                        self.peer.CurrentStatus = self.CurrentStatus
                        print(f"一键恢复流程完成，{self.peer.CurrentStatus}{self.peer.task_status}{self.peer.act_status}{self.peer.arm_status}")

                    else:
                        self.log.logger.warning(f"未知任务类型: {self.act_name}")
                except Exception as e:
                    self.log.logger.error(f"执行任务时发生异常: {e}")
            
            # 启动后台线程执行任务
            task_thread = threading.Thread(target=execute_task)
            task_thread.daemon = True
            task_thread.start()
            
            return response
            
        except Exception as e:
            self.log.logger.error(f"处理任务时发生异常: {e}")
            # self.status["errors"].append(str(e))
            act_data = {
                "ret_code": 1,
                "create_time": str(time.time()),
                "err_msg": f"Server error: {str(e)}"
            }
            new_msg_type = 2200 + 10000
            return self.build_packet(seq_num, new_msg_type, act_data)
        
    def emergency_status(self,sock,seq_num):
        """急停状态查询"""
        try:
            # self.log.logger.info(f"开始处理1007指令，seq_num={seq_num}")
            
            # 确保安全状态是最新的
            try:
                # self.log.logger.info("开始获取急停状态")
                # self.emer_date = self.get_emer_status()
                time.sleep(0.1)
            except Exception as e:
                self.log.logger.warning(f"获取急停状态时发生异常: {e}，使用默认状态")
                # 使用默认状态
                if not hasattr(self, 'emer_date'):
                    self.emer_date = {
                        "emergency": False,
                        "driver_emc": False,
                        "arm_emc": False,
                        "soft_emc": False
                    }
            
            # 总是使用自身的数据，不依赖peer服务器
            target_server = self
            
            resp = {
                "emergency" : target_server.emer_date["emergency"],
                "driver_emc": target_server.emer_date["driver_emc"],
                "arm_emc" : target_server.emer_date["arm_emc"],
                "soft_emc" : target_server.emer_date["soft_emc"],
                "ret_code" : 0,
                "create_time": str(time.time()),
                "err_msg": ""
            }
            new_msg_type = 1007 + 10000
            packet = self.build_packet(seq_num, new_msg_type, resp)
            return packet
        except Exception as e:
            self.log.logger.error(f"处理急停状态查询时发生异常: {e}")
            error_resp = {
                "ret_code": 1,
                "create_time": str(time.time()),
                "err_msg": f"Server error: {str(e)}"
            }
            new_msg_type = 1007 + 10000
            packet = self.build_packet(seq_num, new_msg_type, error_resp)
            return packet

    def _wait_at_target(self, target, desc="", timeout=60):
        """
        到位检测：等待机械臂到达目标位置
        轮询当前位置，直到与目标点 x/y/z 误差小于容差(1.5mm)
        target: 目标点 {'x','y','z',...}
        desc: 动作描述
        timeout: 最长等待时间(秒)，超时记录错误并返回失败
        返回: (True, '') 或 (False, error_info)
        """
        def is_at_target(cur, tgt, tol=1.5):
            return (abs(cur['x'] - tgt['x']) < tol and
                    abs(cur['y'] - tgt['y']) < tol and
                    abs(cur['z'] - tgt['z']) < tol)
        # 软限位已触发时不等待
        if self.single_action and self.single_action.soft_limit_abort:
            return False, "soft limit abort: 软限位已触发，当前任务已终止"
        if self.scara_connect is None:
            return False, "SCARA未连接，无法到位检测"
        timeCount = 0
        ret, cur_pos = self.scara_connect.GetPostion()
        while not (ret and is_at_target(cur_pos, target)):
            if self.single_action and self.single_action.soft_limit_abort:
                return False, "soft limit abort: 软限位已触发，当前任务已终止"
            time.sleep(0.1)
            timeCount += 0.1
            if timeCount > timeout:
                err = (f"到位检测超时 [{desc}]: 目标 x={target['x']:.2f} y={target['y']:.2f} z={target['z']:.2f}, "
                       f"当前 x={cur_pos['x'] if ret else '?'} y={cur_pos['y'] if ret else '?'} z={cur_pos['z'] if ret else '?'}")
                self.log.logger.error(err)
                print(err)
                # 上报2044报警：机械臂在指定时间内未到达目标位置
                self._add_alarm("error", "2044", "Wait timeout",
                    describe=f"机械臂在指定时间内未到达目标位置 [{desc}]: {err}",
                    method="检查机械臂是否卡死、负载是否过重、目标位置是否可达",
                    reason="机械臂运动异常、负载过大、目标位置超出工作范围")
                return False, err
            ret, cur_pos = self.scara_connect.GetPostion()
        self.log.logger.info(f"到位检测通过 [{desc}]: 已到达 x={cur_pos['x']:.2f} y={cur_pos['y']:.2f} z={cur_pos['z']:.2f}")
        return True, ''

    def _add_alarm(self, level, code, desc, describe="", method="", reason=""):
        """添加报警信息（自动同步 peer，保证 23310/23311 两台服务器报警列表一致）"""
        # 任务指令只由 23311 处理，但 RCS 可能从 23310 查询 1013 报警状态，
        # 因此报警必须同时写入两台服务器实例
        targets = [self]
        if self.peer:
            targets.append(self.peer)
        for target in targets:
            if code in target.alarm_counter:
                target.alarm_counter[code]["times"] += 1
            else:
                alarm_item = {
                    "code": str(code),
                    "desc": desc,
                    "times": 1,
                    "stime": int(time.time())
                }
                target.alarm_counter[code] = alarm_item
                target.alarm_list.append(alarm_item)

    def _auto_clear_plc_alarm(self, reason="贴标失败"):
        """
        [D34] 自动执行 PLC 清除告警（贴标失败/捆扎前故障后调用）
        流程: 写 D34=1 -> 轮询等待 PLC 清除完成反馈 (D34=2, 最多5s) -> 写 D34=0 复位
        """
        try:
            if not self.plc:
                self.log.logger.warning("⚠️ [D34] PLC 未连接，跳过自动清除告警")
                return
            self.log.logger.info(f"[D34] {reason}，自动执行 PLC 清除告警: D34=1")
            self.plc.write_cmd('clear_alarm_cmd', 1)
            # 等待 PLC 清除完成反馈 (D34=2)
            deadline = time.time() + 5.0
            done = False
            while time.time() < deadline:
                if self.plc.get_signal('clear_alarm_cmd') == 2:
                    done = True
                    break
                time.sleep(0.2)
            self.plc.write_cmd('clear_alarm_cmd', 0)  # 无论是否收到反馈都复位
            time.sleep(0.5)
            if done:
                self.log.logger.info("✅ [D34] PLC 清除告警完成 (收到 D34=2 反馈)")
            else:
                self.log.logger.warning("⚠️ [D34] 5s 内未收到 PLC 清除完成反馈(D34=2)，已复位 D34=0")
        except Exception as e:
            self.log.logger.error(f"❌ [D34] 自动清除告警异常: {e}")

    def _clear_alarm(self, code):
        """清除指定报警（自动同步 peer，保证 23310/23311 两台服务器报警列表一致）"""
        targets = [self]
        if self.peer:
            targets.append(self.peer)
        for target in targets:
            if code in target.alarm_counter:
                del target.alarm_counter[code]
                target.alarm_list[:] = [a for a in target.alarm_list if a["code"] != str(code)]

    def _plc_precheck_stale_trigger(self, signal_name, desc=""):
        """
        触发捆扎/进带前预检：读取信号寄存器，若残留为1（上次触发PLC未响应，
        导致小概率不动作），先写2（完成/自动复位）清除残留，
        使调用方后续写1时形成新的触发边沿。
        """
        try:
            plc = self.plc or (self.executor.plc if self.executor else None)
            if not plc:
                return
            val = plc.get_signal(signal_name)
            if val == 1:
                self.log.logger.warning(f"⚠️ [{desc}] {signal_name} 触发前读到残留值1（PLC未响应上次触发），先写2复位再触发")
                plc.write_cmd(signal_name, 2)
                time.sleep(1.0)  # 等待PLC处理复位，确保后续写1是新边沿
        except Exception as e:
            self.log.logger.error(f"❌ [{desc}] {signal_name} 触发前预检异常: {e}")

    def _sync_buffer_address_state(self, slot, addr_container=None):
        """
        [物料管理] 将槽位最新数量同步到缓存托盘地址的 buffCount/buffState（RCS 1024 查询可见）
        :param slot: 槽位号 1~4
        :param addr_container: 地址列表（self.H_date 或 self.HH_date），默认 H_date
        """
        try:
            container = self.H_date if addr_container is None else addr_container
            addr = container[0] if isinstance(container, list) and container else None
            if addr is not None and isinstance(addr.get('buffCount'), list) and 0 < int(slot) <= len(addr['buffCount']):
                idx = int(slot) - 1
                cnt = self.buffer_material.get_slot_count(slot)
                addr['buffCount'][idx] = cnt
                if isinstance(addr.get('buffState'), list) and idx < len(addr['buffState']):
                    # 状态语义: 0根=empty, 剩余空间不足23cm=full, 其余=occupied
                    remaining = self.buffer_material.slot_remaining(slot)
                    addr['buffState'][idx] = 'empty' if cnt == 0 else ('full' if remaining < self.buffer_material.min_usable_mm else 'occupied')
                self.buffer_material.set_tray_number(addr.get('number', ''))
        except Exception as e:
            self.log.logger.warning(f"📦 [物料管理] 更新buffCount/buffState失败: {e}")

    def _buffer_material_add(self, slot, diameter=0, addr_container=None, material_id=None):
        """[物料管理] 缓存托盘槽位入库一根胚布（默认物料ID取当前任务self.materialID，倒垛时可指定）"""
        try:
            mid = self.materialID if material_id is None else material_id
            ok = self.buffer_material.add_roll(slot, mid, diameter)
            if ok:
                self.log.logger.info(f"📦 [物料管理] 槽位{slot} 入库: 物料ID={mid}, 直径={diameter}mm")
                self.log.logger.info("\n" + self.buffer_material.display())
            else:
                self.log.logger.warning(f"📦 [物料管理] 槽位{slot} 入库失败（槽位不存在或剩余空间不足以放置直径{diameter}mm胚布）")
        except Exception as e:
            self.log.logger.error(f"📦 [物料管理] 入库异常: {e}")
        self._sync_buffer_address_state(slot, addr_container)

    def _buffer_material_remove(self, slot, addr_container=None):
        """[物料管理] 缓存托盘槽位出库一根胚布"""
        try:
            roll = self.buffer_material.remove_roll(slot)
            if roll:
                self.log.logger.info(f"📦 [物料管理] 槽位{slot} 出库: 物料ID={roll.get('物料ID', '')}, 直径={roll.get('直径mm', 0)}mm")
                self.log.logger.info("\n" + self.buffer_material.display())
            else:
                self.log.logger.warning(f"📦 [物料管理] 槽位{slot} 出库失败（记录中该槽位为空，可与实际核对后手工编辑 buffer_material.json）")
        except Exception as e:
            self.log.logger.error(f"📦 [物料管理] 出库异常: {e}")
        self._sync_buffer_address_state(slot, addr_container)

    def alam_status(self, sock, seq_num):
        """处理报警状态查询"""
        try:
            target_server = self
            
            resp = {
                "ret_code": 0,
                "create_time": str(time.time()),
                "err_msg": "0"
            }
            if target_server.alarm_list:
                resp = {
                    "errors": target_server.alarm_list,
                    "ret_code": 0,
                    "create_time": str(time.time()),
                    "err_msg": "0"
                }
            new_msg_type = 1013 + 10000
            return self.build_packet(seq_num, new_msg_type, resp)
        except Exception as e:
            self.log.logger.error(f"处理报警状态查询时发生异常: {e}")
            error_resp = {
                "ret_code": 1,
                "create_time": str(time.time()),
                "err_msg": f"Server error: {str(e)}"
            }
            new_msg_type = 1013 + 10000
            return self.build_packet(seq_num, new_msg_type, error_resp)
        
    def action_status(self, sock, seq_num):
        """处理状态查询"""
        try:
            # 确保安全状态是最新的
            # self.status["safety_status"] = self.get_safety_status()
            
            # 总是使用自身的数据，不依赖peer服务器
            target_server = self
            # self.log.logger.info("使用自身的动作状态数据")
            
            if target_server.act_name =="LC":
                resp = {
                    "ret_code": target_server.ret_code,
                    "create_time": str(time.time()),
                    "err_msg": target_server.task_error_msg,
                    "act_status": target_server.act_status,
                    "arm_status": target_server.arm_status,
                    "act_name": target_server.act_name,
                    "act_id": target_server.act_id,
                    "progress":  f"{target_server.task_status}/{target_server.over_task_status}" if target_server.over_task_status != 0 else "0/0",
                    "startAddress":[target_server.L_date],
                    "endAddress":[target_server.C_date]
                }
            elif target_server.act_name == "LH":
                resp = {
                    "ret_code": 0,
                    "create_time": str(time.time()),
                    "err_msg": target_server.task_error_msg,
                    "act_status": target_server.act_status,
                    "arm_status": target_server.arm_status,
                    "act_name": target_server.act_name,
                    "act_id": target_server.act_id,
                    "progress":  f"{target_server.task_status}/{target_server.over_task_status}" if target_server.over_task_status != 0 else "0/0",
                    "startAddress":[target_server.L_date],
                    "endAddress":[target_server.H_date]
                }
            elif target_server.act_name == "HC":
                resp = {
                    "ret_code": target_server.ret_code,
                    "create_time": str(time.time()),
                    "err_msg": target_server.task_error_msg,
                    "act_status": target_server.act_status,
                    "arm_status": target_server.arm_status,
                    "act_name": target_server.act_name,
                    "act_id": target_server.act_id,
                    "progress":  f"{target_server.task_status}/{target_server.over_task_status}" if target_server.over_task_status != 0 else "0/0",
                    "startAddress":[target_server.H_date],
                    "endAddress":[target_server.C_date]
                }
            elif target_server.act_name == "HH":
                resp = {
                    "ret_code": target_server.ret_code,
                    "create_time": str(time.time()),
                    "err_msg": target_server.task_error_msg,
                    "act_status": target_server.act_status,
                    "arm_status": target_server.arm_status,
                    "act_name": target_server.act_name,
                    "act_id": target_server.act_id,
                    "progress":  f"{target_server.task_status}/{target_server.over_task_status}" if target_server.over_task_status != 0 else "0/0",
                    "startAddress":[target_server.H_date],
                    "endAddress":[target_server.HH_date]
                }
            else:
                # resp = {
                #     "act_id" : target_server.act_id,
                #     "act_name" : target_server.act_name,
                #     "act_status" : target_server.act_status,
                #     "arm_status" : target_server.arm_status,
                #     "create_time" : str(time.time()),
                #     "ret_code" : 0,
                #     "err_msg" : "",
                #     "act_data" : {}
                # }
                resp = {
                    "ret_code": target_server.ret_code,
                    "create_time": str(time.time()),
                    "err_msg": target_server.task_error_msg,
                    "act_status": target_server.act_status,
                    "arm_status": target_server.arm_status,
                    "act_name": target_server.act_name,
                    "act_id": target_server.act_id,
                    "progress":  "1/1",
                    "startAddress":[],
                    "endAddress":[]
                }
            new_msg_type = 1024 + 10000
            return self.build_packet(seq_num, new_msg_type, resp)
        except Exception as e:
            self.log.logger.error(f"处理任务状态查询时发生异常: {e}")
            error_resp = {
                "ret_code": 1,
                "create_time": str(time.time()),
                "err_msg": f"Server error: {str(e)}"
            }
            new_msg_type = 1024 + 10000
            return self.build_packet(seq_num, new_msg_type, error_resp)
    
    def recv_all(self, sock, n):
        """可靠接收 n 字节"""
        data = bytearray()
        while len(data) < n:
            packet = sock.recv(n - len(data))
            if not packet:
                return None
            data.extend(packet)
        return data

    def build_packet(self, seq_num, msg_type, json_dict):
        """构造符合协议的二进制包"""
        json_bytes = json.dumps(json_dict, ensure_ascii=False).encode('utf-8')
        header = bytearray(10)
        header[0] = 0xAC               # 同步字节
        header[1] = 0x01               # 协议版本
        header[2:4] = seq_num.to_bytes(2, 'big')      # 序号
        header[4:6] = msg_type.to_bytes(2, 'big')     # 报文类型
        header[6:10] = len(json_bytes).to_bytes(4, 'big')  # 数据长度
        return header + json_bytes
    
    def get_emer_status(self): # 获取急停状态
        # 急停
        emergency_value = self.plc.upperReadHoldingRegisters(address=0x101F,quantity=1)
        # 处理返回值，确保它是布尔值
        emergency_state = False
        if emergency_value is not None and len(emergency_value) > 0:
            emergency_state = bool(emergency_value[0])
        # 更新当前服务器的急停状态
        self.emer_date["emergency"] = emergency_state
        # 同时更新peer服务器的急停状态，确保数据同步
        if self.peer:
            self.peer.emer_date["emergency"] = emergency_state
        # 驱动器急停
        # self.emer_date["driver_emc"] = 
        # 机械臂急停
        # self.emer_date["arm_emc"] = 
        # 软急停
        # self.emer_date["soft_emc"] = 
        return self.emer_date

    def _patch_rcs_data(self, params):
        if not isinstance(params, dict): return params
        raw_dia = str(params.get('roll_diameter', ''))
        if raw_dia == '200':
            self.log.logger.warning("⚠️ [Patch] 检测到 200mm，强制修正为 150mm！")
            params['roll_diameter'] = 150

        label_data = params.get('label_data', {})
        if 'art_no' in label_data: label_data['material_no'] = label_data['art_no']
        if 'item_name' in label_data: label_data['material_name'] = label_data['item_name']
        if 'machine_no' in label_data: label_data['machine'] = label_data.pop('machine_no')

        shift_map = {"1": "早班", "2": "中班", "3": "晚班"}
        raw_shift = str(label_data.get('shift', ''))
        if raw_shift in shift_map: label_data['shift'] = shift_map[raw_shift]

        raw_weaver = str(label_data.get('weaver', ''))
        if raw_weaver.isdigit(): label_data['weaver'] = raw_weaver.zfill(3)

        for key in ['net_weight', 'rough_weight']:
            if key in label_data:
                val = str(label_data[key])
                if val and 'KG' not in val.upper():
                    label_data[key] = f"{val} KG"
        
        params['label_data'] = label_data
        self.log.logger.info(f"✅ [Data Patch] 数据清洗完成。货号：{label_data.get('material_no')}, 净重：{label_data.get('net_weight')}")
        return params
    def get_safety_status(self):
        """获取安全状态"""
        return self.status["safety_status"]
    
    def is_safe(self):
        """检查系统是否安全"""
        safety_status = self.status["safety_status"]
        # 当有一个急停被触发时，系统不处于安全环境
        # 检查safety_status中的emergency_stop
        if safety_status["emergency_stop"]:
            return False
        # 检查emer_date中的所有元素
        for key, value in self.emer_date.items():
            if value:
                return False
        # 其他安全条件检查
        return safety_status["safety_door"] and safety_status["safety_light_curtain"] and safety_status["safety_relay"]
    
    def monitor_safety_status(self):
        """安全状态监控线程"""
        while True:
            try:
                # 检查系统是否安全
                if not self.is_safe():
                    # 系统不安全，停止任务进行
                    self.log.logger.warning("系统安全状态异常，停止任务进行")
                    # 停止当前任务
                    self.act_status = 3  # 设置为暂停状态
                    self.arm_status = 2  # 设置为停止状态
                    # 更新状态信息
                    self.status["errors"].append("系统安全状态异常，任务已停止")
                # 每3秒检查一次
                time.sleep(3)
            except Exception as e:
                self.log.logger.error(f"安全状态监控线程发生异常: {e}")
                time.sleep(1)
    
    def monitor_robot_connection(self):
        """机械臂连接状态监控线程"""
        while True:
            try:
                # 检查机械臂是否正常连接
                if self.robot and self.robot.scara:
                    # 尝试获取当前位置来检测连接状态
                    try:
                        # 尝试获取当前位置
                        if hasattr(self.robot.scara, 'GetPostion'):
                            success, current_pos = self.robot.scara.GetPostion()
                            if success:
                                self.log.logger.info(f"机械臂连接正常，当前位置: {current_pos}")
                            else:
                                self.log.logger.warning("机械臂连接异常，无法获取当前位置")
                        else:
                            self.log.logger.warning("机械臂连接异常，缺少GetPostion方法")
                    except Exception as e:
                        self.log.logger.warning(f"机械臂连接异常: {e}")
                else:
                    self.log.logger.warning("机械臂未初始化")
                # 每15秒检查一次
                time.sleep(15)
            except Exception as e:
                self.log.logger.error(f"机械臂连接监控线程发生异常: {e}")
                time.sleep(3)
    
    def control_robot(self, action, params=None):
        """控制机械臂"""
        self.log.logger.info(f"控制机械臂执行 {action} 动作，参数: {params}")
        
        if not self.robot:
            self.log.logger.error("机械臂未初始化")
            return False
        
        try:
            if action == "move":
                # 移动到指定位置
                target_point = params.get('target_point')
                speed = params.get('speed', 50)
                timeout = params.get('timeout', 30)
                if target_point:
                    success, error = self.robot.Straight_line_Motion(target_point, speed, timeout)
                    if success:
                        success, error = self._wait_at_target(target_point, "移动目标点")
                    if success:
                        self.log.logger.info("机械臂移动成功")
                        return True
                    else:
                        self.log.logger.error(f"机械臂移动失败: {error}")
                        return False
            elif action == "gripper":
                # 控制夹爪
                point = params.get('point', 9)  # 默认Y021
                state = params.get('state', 0)  # 0为打开，1为闭合
                timeout = params.get('timeout', 10)
                success, error = self.robot.gripperControl(point, state, timeout)
                if success:
                    self.log.logger.info(f"夹爪控制成功，状态: {state}")
                    return True
                else:
                    self.log.logger.error(f"夹爪控制失败: {error}")
                    return False
            elif action == "initial_position":
                # 回起始点
                timeout = params.get('timeout', 30)
                success, error = self.robot.initialPosition(timeout)
                if success:
                    self.log.logger.info("机械臂回到起始点成功")
                    return True
                else:
                    self.log.logger.error(f"机械臂回到起始点失败: {error}")
                    return False
            elif action == "set_speed":
                # 设置速度
                speed = params.get('speed', 50)
                timeout = params.get('timeout', 10)
                # 通过发送速度设置指令
                links = [{'State': True, 'typeID': "setSpeed", 'speed': min(int(speed * 10), 1000)}]
                self.robot.links = links
                success, error = self.robot.timeout_detection(timeout)
                if success:
                    self.log.logger.info(f"机械臂速度设置成功: {speed}")
                    return True
                else:
                    self.log.logger.error(f"机械臂速度设置失败: {error}")
                    return False
            else:
                self.log.logger.warning(f"未知的机械臂动作: {action}")
                return False
        except Exception as e:
            self.log.logger.error(f"控制机械臂时发生异常: {e}")
            return False
    
    def control_visual(self, action, params=None):
        """控制视觉模块"""
        self.log.logger.info(f"控制视觉模块执行 {action} 动作，参数: {params}")
        
        # 检查当前实例的视觉模块是否初始化
        if not self.visual_connect:
            # 尝试使用 peer 服务器的视觉模块实例
            if self.peer and self.peer.visual_connect:
                self.log.logger.info("使用 peer 服务器的视觉模块实例")
                visual_instance = self.peer.visual_connect
            else:
                self.log.logger.error("视觉模块未初始化")
                return None
        else:
            visual_instance = self.visual_connect
        
        # 检查相机是否掉线
        if visual_instance.is_camera_offline():
            self.log.logger.error(f"相机掉线，无法执行 {action} 动作")
            return None
        
        try:
            dev = params.get('dev', 'DC1')
            task = params.get('task', {})
            
            if action == "conveyorGrab":
                # 识别输送带胚布，对应 visual1.py 的 conveyorGrab
                return visual_instance.Identification(dev, task, 'conveyorGrab')
            elif action == "finishedPlacement":
                # 识别放置位置，对应 visual1.py 的 finishedPlacement
                return visual_instance.Identification(dev, task, 'finishedPlacement')
            elif action == "finishedPallet":
                # 识别托盘中心，对应 visual1.py 的 finishedPallet
                return visual_instance.Identification(dev, task, 'finishedPallet')
            elif action == "bufferGrab":
                # 识别缓冲区，对应 visual1.py 的 bufferGrab
                return visual_instance.Identification(dev, task, 'bufferGrab')
            elif action == "bufferPlacement":
                # 识别缓冲区放置位置，对应 visual1.py 的 bufferPlacement
                return visual_instance.Identification(dev, task, 'bufferPlacement')
            elif action == "bufferPallet":
                # 识别缓冲区托盘，对应 visual1.py 的 bufferPallet
                return visual_instance.Identification(dev, task, 'bufferPallet')
            elif action == "qrCode":
                # 识别二维码，对应 visual1.py 的 qrCode
                return visual_instance.Identification(dev, task, 'qrCode')
            elif action == "selfCheck":
                # 自检，对应 visual1.py 的 selfCheck
                return visual_instance.Identification(dev, task, 'selfCheck')
            elif action == "bundlingPVC":
                # 识别 PVC 管端面和捆扎点，对应 visual1.py 的 bundlingPVC
                return visual_instance.Identification(dev, task, 'bundlingPVC')
            else:
                self.log.logger.warning(f"未知的视觉模块动作：{action}")
                return None
        except Exception as e:
            self.log.logger.error(f"控制视觉模块时发生异常: {e}")
            return None
    
    def L_C(self): 
        # 流水线到产品托盘
        self.executor.film.write_cmd('blocker_up', False) 
        self.executor.film.write_cmd('blocker_down', False) 
        time.sleep(2)
        self.executor.film.write_cmd('blocker_up', True) #降
        self.log.logger.info("夹爪打开")
        success, error = self.robot.gripperControl(9, 1, 10)  # 9是夹爪控制点，1表示打开
        time.sleep(1)
        if not success:
            self.log.logger.error(f"夹爪打开失败: {error}")
            return False
        self.over_task_status += 1
        self.act_status = 2
        self.arm_status = 1
        self.materialID = self.act_paremeter.get('materialID')
        self.count = self.act_paremeter.get('count')
        self.L_date = self.act_paremeter.get('startAddress', {})
        self.C_date = self.act_paremeter.get('endAddress', {})
        
        # 同步到peer服务器
        if self.peer:
            self.peer.over_task_status = self.over_task_status
            self.peer.act_status = self.act_status
            self.peer.arm_status = self.arm_status
            self.peer.materialID = self.materialID
            self.peer.count = self.count
            self.peer.L_date = self.L_date
            self.peer.C_date = self.C_date
        
        # 实际机械臂移动动作  
        try:
            # 从流水线取料到产品托盘
            
            # 放置位置限位
            tray_top_height = 320  # 无物料的托盘中的最高点（单位：mm）
            place_min_height = tray_top_height + 20  # 最低限位：托盘最高点+2CM
            place_max_height = 1700  # 最高限位：离地高度+170CM(1700)
            place_min_xx = 1145  # 最低限位：托盘中心-450MM
            place_max_xx = 2000  # 最高限位：托盘中心+400MM
            place_min_yy = 700  # 最低限位：托盘中心-660MM
            place_max_yy = 1700  # 最高限位：托盘中心+240MM

            # 夹取位置限位
            tray_bottom_height = 560  # 无物料的托盘底板最高点（单位：mm）
            pickup_min_height = tray_bottom_height + 50  # 最低限位：托盘底板最高点+5CM
            pickup_max_height = 1700  # 最高限位：离地高度+170CM(1700)8
            pickup_min_xx = -500  # 最低限位：托盘中心-330MM
            pickup_max_xx = 310  # 最高限位：托盘中心+480MM
            pickup_min_yy = -2740  # 最低限位：托盘中心-140MM
            pickup_max_yy = -2170  # 最高限位：托盘中心+430MM

            # 默认位置，当视觉识别失败时使用
            # pickup_point = {'x': 275, 'y': -2650, 'z': 602, 'u': 0, 'v': 180, 'w': 0}
            # place_point = {'x': 1590, 'y': 1290, 'z': 350, 'u': 0, 'v': 180, 'w': 0}
            for i in range(self.count):
                # 视觉识别点位
                # pickup_vpoint = {'x': -202, 'y': -2728, 'z': 1650, 'u': 0, 'v': 180, 'w': -267}
                pickup_vpoint = {'x': -264, 'y': -2531, 'z': 1650, 'u': 0, 'v': 180, 'w': -270} 
                # place_vpoint = {'x': 1118, 'y': 1290, 'z': 1870, 'u': 0, 'v': 180, 'w': -269}
                # 根据endlocation选择成品托盘点位
                endlocation = self.C_date[0].get('location', 'R15') if self.C_date else 'R15'
                # endlocation = self.C_date[0].get('number', 'R15') if self.C_date else 'R15'
                if endlocation == "R14":
                    pallet_vpoint = {'x': 1737, 'y': -1092, 'z': 1904, 'u': 0, 'v': 180, 'w': -273} #R14
                else:
                    pallet_vpoint = {'x': 1847, 'y': 1358, 'z': 1904, 'u': 0, 'v': 180, 'w': -275} #R15
                self.log.logger.info(f"成品托盘位置: {endlocation}, pallet_vpoint: {pallet_vpoint}")
                place_vpoint = pallet_vpoint.copy()
                # 速度
                speed = config.get('SCARAServer', {}).get('speed', 30)
                # 过渡高度
                transition_height = 1650
                
                # 先前往流水线识别点
                self.log.logger.info(f"前往流水线识别点: {pickup_vpoint}")
                success, error = self.robot.senCoordinates(
                    pickup_vpoint,  # 目标点
                    transition_height,  # 过渡高度
                    speed,  # 速度
                    120  # 超时
                )
                if success:
                    success, error = self._wait_at_target(pickup_vpoint, "取料识别点")
                time.sleep(2)
                # 调用视觉模块识别流水线胚布位置，最多尝试3次
                max_attempts = 3
                visual_result = None
                for attempt in range(max_attempts):
                    self.log.logger.info(f"第 {attempt+1} 次调用视觉模块识别流水线胚布位置")
                    visual_result = self.control_visual("conveyorGrab", {
                        'dev': 'DC1',
                        'task': {
                            "length": 1600,
                            "width": 1100,
                            "height": 400
                        }
                    })

                    # 检查视觉识别是否成功
                    if visual_result and 'data' in visual_result and 'result' in visual_result['data'] and visual_result['data']['result'] == 'pass':
                        self.log.logger.info("视觉识别成功")
                        if 'point' in visual_result['data']:
                            point_data = visual_result['data']['point']
                            diameter = visual_result['data']['diameter']
                            strappointl_data_L = visual_result['data']['StrapPointL']
                            strappointr_data_R = visual_result['data']['StrapPointR']
                            # 使用 resolve_target_point 函数进行坐标转换
                            pickup_point = resolve_target_point(
                                photo_pos=pickup_vpoint,
                                cam_x=point_data[0] ,
                                cam_y=point_data[1] ,
                                cam_z=point_data[2] ,
                                cam_w=point_data[3] ,   
                                target_u=0,
                                target_v=180,
                                target_w_base=pickup_vpoint['w'] +270,
                                force_z=602,
                                tune_x=0.0,
                                tune_y=0.0
                            )
                            pickup_point['x'] = 194  # 流水线抓取线固定x：相机转装90°后x由cam_y主导，卷料横向居中时恒为194，直接固定消除视觉波动
                            self.log.logger.info(f"使用视觉识别点与视觉偏移后的取料位置: {pickup_point}")
                            pickup_point['z'] = max(590.089, pickup_point['z'])
                            
                            self.log.logger.info(f"应用缓存位限位后的取料位置: {pickup_point}")
                        break
                    else:
                        self.log.logger.warning(f"第 {attempt+1} 次视觉识别失败")
                        if attempt < max_attempts - 1:
                            self.log.logger.info("准备进行下一次识别...")
                            time.sleep(1)  # 等待1秒后重试

                # 如果所有尝试都失败，使用默认位置
                if not (visual_result and 'data' in visual_result and 'result' in visual_result['data'] and visual_result['data']['result'] == 'pass'):
                    self.log.logger.warning("视觉识别失败，使用默认位置")
                # kunzha_vpoint_R1 = {'x': 260, 'y': -2958, 'z': 843, 'u': 0, 'v': 180, 'w': 0}
                kunzha_vpoint_L1 = {'x': 217, 'y': -2220, 'z': 843, 'u': 0, 'v': 180, 'w': -180}
                #前往视觉识别取料位置
                self.log.logger.info(f"前往视觉识别捆扎左位置: {kunzha_vpoint_L1}")
                success, error = self.robot.senCoordinates(
                    kunzha_vpoint_L1,  # 目标点
                    1300,  # 过渡高度
                    speed,  # 速度
                    120  # 超时
                )
                if success:
                    success, error = self._wait_at_target(kunzha_vpoint_L1, "捆扎识别点L1")
                time.sleep(2)
                # 调用视觉模块识别 PVC 管端面和捆扎点，最多尝试 3 次
                max_attempts_pvc = 20
                pvc_visual_result = None
                for attempt_pvc in range(max_attempts_pvc):
                    self.log.logger.info(f"第 {attempt_pvc+1} 次调用视觉模块识别 PVC 管端面和捆扎点")
                    pvc_visual_result = self.control_visual("bundlingPVC", {
                        'dev': 'DC1',
                        'task': {
                            "diameter": diameter  # PVC 管直径，单位：mm
                        }
                    })
                    
                    # 检查视觉识别是否成功
                    if pvc_visual_result and 'data' in pvc_visual_result:
                        pvc_data_L = pvc_visual_result['data']
                        pvc_code_L = pvc_data_L.get('code', 0)
                        
                        # 检查是否识别成功
                        if pvc_data_L.get('result') == 'pass' and pvc_code_L == 0:
                            self.log.logger.info("PVC 管端面识别成功")
                            
                            # 获取 PVC 管端面坐标（上边缘中心点）
                            if 'endPoint' in pvc_data_L:
                                end_point_data_L = pvc_data_L['endPoint']
                                self.log.logger.info(f"PVC 管端面坐标：{end_point_data_L}")
                            
                            # 获取布捆接触点坐标（下边缘中心点）
                            if 'contactPoint' in pvc_data_L:
                                contact_point_data_L = pvc_data_L['contactPoint']
                                self.log.logger.info(f"布捆接触点坐标：{contact_point_data_L}")
                            
                            # 识别成功，跳出循环
                            break
                        elif pvc_code_L in [1001, 1002]:
                            self.log.logger.warning(f"第 {attempt_pvc+1} 次 PVC 管识别失败，code={pvc_code_L}")
                        else:
                            self.log.logger.warning(f"第 {attempt_pvc+1} 次 PVC 管识别异常，code={pvc_code_L}")
                    else:
                        self.log.logger.warning(f"第 {attempt_pvc+1} 次 PVC 管识别失败")
                    
                    if attempt_pvc < max_attempts_pvc - 1:
                        self.log.logger.info("准备进行下一次识别...")
                        time.sleep(1)
                fzd = kunzha_vpoint_L1['y'] - pickup_vpoint['y'] + 500 - end_point_data_L['y']
                self.log.logger.info(f"fzd={fzd}")
                # input("请确认视觉识别结果，确认后按任意键继续...")
                # 先前往托盘中心位置识别点
                self.log.logger.info(f"前往托盘中心位置识别点: {pallet_vpoint}")
                success, error = self.robot.senCoordinates(
                    pallet_vpoint,  # 目标点
                    transition_height,  # 过渡高度
                    speed,  # 速度
                    60   # 超时
                )
                if success:
                    success, error = self._wait_at_target(pallet_vpoint, "托盘识别点")
                time.sleep(2)
                
                # 步骤 1：识别成品托盘位置
                self.log.logger.info("识别成品托盘位置")
                pallet_result = None
                # pallet_center = {"x": 1590, "y": 1290, "z": 0, "w": 0}  # 默认托盘中心位置
                max_attempts = 100
                placement_result = None
                无托盘次数 = 0  # pallet_code==1003 累计次数，超过5次判定为无可用放置托盘
                for attempt in range(max_attempts):
                    self.log.logger.info(f"第 {attempt+1} 次调用视觉模块识别放置位置")
                    pallet_result = self.control_visual("finishedPallet", {
                        "dev": "DC1",
                        "task": {}
                    })
                
                    # 检查托盘识别结果
                    if pallet_result and "data" in pallet_result:
                        pallet_data = pallet_result["data"]
                        pallet_code = pallet_data.get("code", 0)
                        
                        if pallet_data.get("result") == "pass" and pallet_code == 0:
                            self.log.logger.info("托盘识别成功")
                            if "point" in pallet_data:
                                pallet_center = {
                                    "x": pallet_data["point"][0],
                                    "y": pallet_data["point"][1],
                                    "z": pallet_data["point"][2],
                                    "w": pallet_data["point"][3] 
                                }
                                self.log.logger.info(f"托盘中心位置：{pallet_center}")
                                break
                        elif pallet_code == 1001:
                            self.log.logger.error("托盘识别超时")
                        elif pallet_code == 1002:
                            self.log.logger.error("托盘偏移过大")
                        elif pallet_code == 1003:
                            无托盘次数 += 1
                            self.log.logger.error(f"无托盘，累计第 {无托盘次数} 次（pallet_code=1003）")
                            if 无托盘次数 > 5:
                                # 超过5次识别到无托盘：直接任务失败并报警1003（无可用放置托盘）
                                self.log.logger.error("❌ 超过5次识别到无托盘，任务失败")
                                self.ret_code = 1003
                                self.task_error_msg = "No placement pallet"
                                self._add_alarm("error", "1003", "No placement pallet",
                                    describe="无可用放置托盘",
                                    method="检查放置托盘状态，确认是否有空闲托盘",
                                    reason="托盘已被占用、托盘未配置或托盘故障")
                                return False
                        else:
                            self.log.logger.warning(f"托盘识别异常，code={pallet_code}，使用默认位置")
                    else:
                        self.log.logger.warning("托盘识别失败，使用默认位置")
                place_vpoint['y'] = place_vpoint['y'] -pallet_data["point"][0]
                place_vpoint['x'] = place_vpoint['x'] -pallet_data["point"][1]+30
                place_vpoint['w'] = place_vpoint['w'] -pallet_data["point"][3]
                # 放置识别高度：R14 用 1790，其余（R15 等）用 1870
                place_vpoint['z'] = 1790 if endlocation == "R14" else 1870
                # 先前往放置位置识别点
                self.log.logger.info(f"前往放置位置识别点: {place_vpoint}")
                success, error = self.robot.senCoordinates(
                    place_vpoint,  # 目标点
                    transition_height,  # 过渡高度
                    speed,  # 速度
                    60   # 超时
                )
                if success:
                    success, error = self._wait_at_target(place_vpoint, "放置识别点")
                time.sleep(2)
                # 调用视觉模块识别放置位置，最多尝试3次
                max_attempts = 3
                placement_result = None
                for attempt in range(max_attempts):
                    self.log.logger.info(f"第 {attempt+1} 次调用视觉模块识别放置位置")
                    placement_result = self.control_visual("finishedPlacement", {
                        'dev': 'DC1',
                        'task': {
                            "length": 1600,
                            "width": 1100,
                            "height": 400,
                            "diameter": 250  # 布捆直径，单位：mm
                        }
                    })

                    # 检查视觉识别结果（result / point / status / code）
                    #   result: pass/fail 识别成功失败
                    #   point:  放置位置的 x y z w（单位 mm / °）
                    #   status: 0 空托盘 / 1 半满 / 2 满托盘
                    #   code:   0 正常；1001、3001 识别超时；3002 托盘已满
                    placement_data = placement_result.get('data', {}) if placement_result else {}
                    placement_code = placement_data.get('code', 0)
                    placement_status = placement_data.get('status', 0)
                    if placement_code == 3002 or placement_status == 2:
                        # 托盘已满，无法继续放置：任务失败并报警1006（放置位置已满）
                        self.log.logger.error(f"❌ 放置托盘已满（code={placement_code}, status={placement_status}），任务失败")
                        self.ret_code = 1006
                        self.task_error_msg = "Placement position full"
                        self._add_alarm("error", "1006", "Placement position full",
                            describe="放置位置已满",
                            method="检查放置位置状态，确认是否需要清理",
                            reason="放置位置已满、物料堆积或位置故障")
                        return False
                    if placement_data.get('result') == 'pass':
                        self.log.logger.info(f"放置位置识别成功，status={placement_status}(0空托盘/1半满/2满托盘)")
                        if 'point' in placement_data:
                            point_data = placement_data['point']
                            # 使用 resolve_target_point 函数进行坐标转换
                            place_point = resolve_target_point(
                                photo_pos=place_vpoint,
                                cam_x=point_data[0] ,
                                cam_y=point_data[1] ,
                                cam_z=point_data[2] ,
                                cam_w=point_data[3] ,
                                target_u=0,
                                target_v=180,
                                target_w_base=place_vpoint['w'] +270, #0
                                force_z=350,
                                tune_x=0.0,
                                tune_y=0.0
                            )
                            
                        break
                    elif placement_code in (1001, 3001):
                        self.log.logger.error(f"第 {attempt+1} 次放置位置识别超时，code={placement_code}")
                    else:
                        self.log.logger.warning(f"第 {attempt+1} 次放置位置识别失败，result={placement_data.get('result')}, code={placement_code}, status={placement_status}")
                    if attempt < max_attempts - 1:
                        self.log.logger.info("准备进行下一次识别...")
                        time.sleep(1)  # 等待1秒后重试
                place_point['y'] = place_point['y'] - ( fzd - 1000)  #+(strappointr_data_R[0] + strappointl_data_L[0]) + 70  #- 120
                place_point['z'] = place_point['z'] + 110  
                place_point['z'] = max(376.396, place_point['z'])
                place_point1 = place_point.copy()
                # 根据成品托盘位置选择阈值
                threshold = 1772 if endlocation == "R14" else 1772
                self.log.logger.info(f"成品托盘 {endlocation} 对应的放置点 X 轴阈值: {threshold}, 当前 place_point['x']: {place_point['x']}")
                if place_point['x'] > threshold:
                    place_point['x'] = place_point['x'] -70
                    place_point['z'] = place_point['z'] +200
                else :
                    place_point['x'] = place_point['x'] +70
                    place_point['z'] = place_point['z'] +200
                self.log.logger.info(f"使用视觉识别点与视觉偏移后的放置位置: {place_point}")
                # 如果所有尝试都失败，使用默认位置
                if not (placement_result and 'data' in placement_result and 'result' in placement_result['data'] and placement_result['data']['result'] == 'pass'):
                    self.log.logger.warning("放置位置识别失败，使用默认位置")

                self.log.logger.info("启动机械臂")
                links = []
                links.append({'State':True, 'typeID': "startButton"})
                self.robot.links = links
                self.robot.timeoutDetection(10)
                
                # 执行门字形移动，次数由count决定
            
                self.log.logger.info(f"执行第 {i+1} 次胚布移动")
                # 步骤1：门字前往抓取点
                self.log.logger.info("前往抓取点（流水线）")
                success, error = self.robot.senCoordinates(
                    pickup_point,  # 抓取点
                    transition_height,  # 过渡高度
                    speed,  # 速度
                    60   # 超时
                )
                if success:
                    success, error = self._wait_at_target(pickup_point, "抓取点")
            
                if not success:
                    self.log.logger.error(f"前往抓取点（流水线）失败: {error}")
                    break
            
                # 步骤2：夹爪闭合
                self.log.logger.info("夹爪闭合")
                success, error = self.robot.gripperControl(9, 0, 10)  # 9是夹爪控制点，0表示闭合
                time.sleep(1)
                if not success:
                    self.log.logger.error(f"夹爪闭合失败: {error}")
                    break
                self.log.logger.info("夹取成功")
                
                # 步骤3：门字前往放置点
                self.log.logger.info("前往放置点（产品托盘）")
                success, error = self.robot.senCoordinates(
                    place_point,  # 放置点
                    transition_height,  # 过渡高度
                    speed,  # 速度
                    60   # 超时
                )
                if success:
                    success, error = self._wait_at_target(place_point, "放置点")
            
                if not success:
                    self.log.logger.error(f"前往放置点（产品托盘）失败: {error}")
                    break
            
                success, error = self.robot.senCoordinates(
                    place_point1,  # 放置点
                    place_point['z'],
                    speed,  # 速度
                    60   # 超时
                )
                if success:
                    success, error = self._wait_at_target(place_point1, "放置点1")
                # 步骤4：夹爪打开
                self.log.logger.info("夹爪打开")
                success, error = self.robot.gripperControl(9, 1, 10)  # 9是夹爪控制点，1表示打开
                time.sleep(1)
                if not success:
                    self.log.logger.error(f"夹爪打开失败: {error}")
                    break
            
                self.log.logger.info(f"放置成功，结束第{i+1}次胚布移动")
                # 等待移动完成
                time.sleep(2)  # 等待2秒，确保移动完全完成
                # 先前往流水线识别点
                self.log.logger.info(f"前往流水线识别点: {pickup_vpoint}")
                success, error = self.robot.senCoordinates(
                    pickup_vpoint,  # 目标点
                    transition_height,  # 过渡高度
                    speed,  # 速度
                    120  # 超时
                )
                if success:
                    success, error = self._wait_at_target(pickup_vpoint, "取料识别点")
                time.sleep(2)
        except Exception as e:
            self.log.logger.error(f"执行L_C任务时发生异常: {e}")
        finally:
            self.task_status += 1
            if getattr(self.single_action, 'soft_limit_abort', False) or self.ret_code != 0:
                # 软限位已终止任务 或 任务已标记失败(如1003无放置托盘)：保持失败状态，不覆盖为成功
                self.act_status = 5
                self.arm_status = 2
            else:
                self.act_status = 4
                self.arm_status = 0
            self.CurrentStatus = "Idle"

            # 同步状态到peer服务器，确保23310和23311服务器的数据一致
            if self.peer:
                self.log.logger.info("同步任务状态到peer服务器")
                self.peer.task_status = self.task_status
                self.peer.act_status = self.act_status
                self.peer.arm_status = self.arm_status
                self.peer.CurrentStatus = self.CurrentStatus
                self.peer.ret_code = self.ret_code
                self.peer.task_error_msg = self.task_error_msg
            
            return True

    def L_H(self): 
        # 流水线到缓存托盘
        self.executor.film.write_cmd('blocker_up', False) 
        self.executor.film.write_cmd('blocker_down', False) 
        time.sleep(2)
        self.executor.film.write_cmd('blocker_up', True) #降
        self.log.logger.info("夹爪打开")
        success, error = self.robot.gripperControl(9, 1, 10)  # 9是夹爪控制点，1表示打开
        time.sleep(1)
        if not success:
            self.log.logger.error(f"夹爪打开失败: {error}")
            return False
        self.over_task_status += 1
        self.act_status = 2
        self.arm_status = 1
        self.materialID = self.act_paremeter.get('materialID')
        self.count = self.act_paremeter.get('count')
        self.L_date = self.act_paremeter.get('startAddress', {})
        self.H_date = self.act_paremeter.get('endAddress', {})
        
        # 同步到peer服务器
        if self.peer:
            self.peer.over_task_status = self.over_task_status
            self.peer.act_status = self.act_status
            self.peer.arm_status = self.arm_status
            self.peer.materialID = self.materialID
            self.peer.count = self.count
            self.peer.L_date = self.L_date
            self.peer.H_date = self.H_date
        
        # 实际机械臂移动动作
        try:
            # 从流水线取料到缓存托盘
            speedlow = 30  
            # 放置位置限位
            tray_top_height = 380  # 无物料的托盘中的最高点（单位：mm）
            place_min_height = tray_top_height + 20  # 最低限位：托盘最高点+2CM
            place_max_height = 1600  # 最高限位：离地高度+170CM(1700)
            place_min_xx = -1470  # 最低限位：托盘中心-450MM
            place_max_xx = -1550  # 最高限位：托盘中心+400MM
            place_min_yy = 1280  # 最低限位：托盘中心-660MM
            place_max_yy = 2295  # 最高限位：托盘中心+240MM

            # 夹取位置限位
            tray_bottom_height = 560  # 无物料的托盘底板最高点（单位：mm）
            pickup_min_height = tray_bottom_height + 50  # 最低限位：托盘底板最高点+5CM
            pickup_max_height = 1600  # 最高限位：离地高度+170CM(1700)
            pickup_min_xx = -500  # 最低限位：托盘中心-330MM
            pickup_max_xx = 310  # 最高限位：托盘中心+480MM
            pickup_min_yy = -2740  # 最低限位：托盘中心-140MM
            pickup_max_yy = -2170  # 最高限位：托盘中心+430MM
            
            # 预设流水线位置和缓存托盘位置
            # pickup_point = {'x': 275, 'y': -2650, 'z': 602, 'u': 0, 'v': 180, 'w': 0}
            # place_point = {'x': -1505, 'y': 1619, 'z': 602, 'u': 0, 'v': 180, 'w': 88}
            
            # 获取槽位编号（从endAddress中获取buff值，1=1号槽位，2=2号槽位，3=3号槽位）
            # LH任务是放置到缓存托盘，所以buff在endAddress中
            end_address = self.act_paremeter.get('endAddress', [])
            if end_address and len(end_address) > 0:
                sbd = end_address[0].get('buff', 1)
            else:
                sbd = 1
            self.log.logger.info(f"当前操作缓存托盘槽位: {sbd}")
            # 视觉识别点位
            # pickup_vpoint = {'x': -202, 'y': -2728, 'z': 1650, 'u': 0, 'v': 180, 'w': -267}
            # pickup_vpoint = {'x': -202, 'y': -2531, 'z': 1650, 'u': 0, 'v': 180, 'w': -270}
            # pickup_vpoint = {'x': -264, 'y': -2531, 'z': 1650, 'u': 0, 'v': 180, 'w': -270}
            # y = -2740 + tb_200（捆扎流程计算并保存的self.tb_200）；无tb_200时默认-2531（即tb_200=209）
            pickup_vpoint = {'x': -264, 'y': -2730 + getattr(self, 'tb_200', 219) , 'z': 1650, 'u': 0, 'v': 180, 'w': -270}
            # buffer_pallet_vpoints = {'x': -1452, 'y': 1253, 'z': 1511, 'u': 0, 'v': 180, 'w': -181} #5.8
            # buffer_pallet_vpoints = {'x': -1519, 'y': 1253, 'z': 1511, 'u': 0, 'v': 180, 'w': -181}
            buffer_pallet_vpoints = {'x': -1519, 'y': 1253, 'z': 1549.5, 'u': 0, 'v': 180, 'w': -181}
            # place_vpoint = {'x': -1452, 'y': 1154, 'z': 1543, 'u': 0, 'v': 180, 'w': -181}
            # 定义3个槽位的放置视觉识别点位
            # place_vpoints = {
            #     1: {'x': -1452, 'y': 1820, 'z': 1701, 'u': 0, 'v': 180, 'w': -181},  # 1号槽位识别点
            #     2: {'x': -1452, 'y': 1488, 'z': 1701, 'u': 0, 'v': 180, 'w': -181},  # 2号槽位识别点（X偏移100）
            #     3: {'x': -1452, 'y': 1154, 'z': 1701, 'u': 0, 'v': 180, 'w': -181},  # 3号槽位识别点（X偏移200）
            #     4: {'x': -1452, 'y': 801, 'z': 1701, 'u': 0, 'v': 180, 'w': -181},  # 4号槽位识别点（X偏移300）
            # }
            
            # place_vpoint = place_vpoints.get(sbd, place_vpoints[1])
            
            
            self.log.logger.info(f"抓取识别点位: {pickup_vpoint}")
            # self.log.logger.info(f"放置识别点位: {place_vpoint}")
            # for i in range(self.count):
            number_grab = 0
            grab_diameter = 0  # 本卷布卷直径（视觉识别，用于缓存托盘物料管理）
            while number_grab < self.count:
                # 过渡高度
                transition_height = 1600

                # 速度
                speed = config.get('SCARAServer', {}).get('speed', 30)

                # 前往视觉识别取料点
                self.log.logger.info(f"前往视觉识别取料点: {pickup_vpoint}")
                success, error = self.robot.senCoordinates11(
                    pickup_vpoint,  # 取料点
                    transition_height,  # 过渡高度
                    speed,  # 速度
                    120   # 超时
                )
                if success:
                    success, error = self._wait_at_target(pickup_vpoint, "取料识别点")
                time.sleep(1)
                
                # 调用视觉模块识别流水线胚布位置，最多尝试3次
                max_attempts = 3
                visual_result = None
                for attempt in range(max_attempts):
                    self.log.logger.info(f"第 {attempt+1} 次调用视觉模块识别流水线胚布位置")
                    visual_result = self.control_visual("conveyorGrab", {
                        'dev': 'DC1',
                        'task': {
                            "length": 1600,
                            "width": 1100,
                            "height": 400
                        }
                    })

                    # 检查视觉识别是否成功
                    if visual_result and 'data' in visual_result and 'result' in visual_result['data'] and visual_result['data']['result'] == 'pass':
                        self.log.logger.info("视觉识别成功")
                        if 'point' in visual_result['data']:
                            point_data = visual_result['data']['point']
                            # 使用 resolve_target_point 函数进行坐标转换
                            pickup_point = resolve_target_point(
                                photo_pos=pickup_vpoint,
                                cam_x=point_data[0] ,
                                cam_y=point_data[1] ,
                                cam_z=point_data[2] ,
                                cam_w=point_data[3] ,
                                target_u=0,
                                target_v=180,
                                target_w_base=0,
                                force_z=602,
                                tune_x=0.0,
                                tune_y=0.0
                            )
                            pickup_point['x'] = 194  # 流水线抓取线固定x：同站点1，消除视觉x波动
                            pickup_point['z'] = max(590.089, pickup_point['z'])
                            self.log.logger.info(f"使用视觉识别点与视觉偏移后的取料位置: {pickup_point}")
                        # 记录本卷布卷直径（用于缓存托盘物料管理）
                        grab_diameter = visual_result['data'].get('diameter', 0)
                        break
                    else:
                        self.log.logger.warning(f"第 {attempt+1} 次视觉识别失败")
                        if attempt < max_attempts - 1:
                            self.log.logger.info("准备进行下一次识别...")
                            time.sleep(1)  # 等待1秒后重试

                # 如果所有尝试都失败，使用默认位置
                if not (visual_result and 'data' in visual_result and 'result' in visual_result['data'] and visual_result['data']['result'] == 'pass'):
                    self.log.logger.warning("视觉识别失败，使用默认位置")

                # —— 物料管理：按剩余空间选择放置槽位（槽深1050mm，按胚布直径扣减）——
                if grab_diameter > 0:
                    if self.buffer_material.all_remaining_below_min():
                        # 所有槽位剩余空间均不足23cm：托盘无可用放置空间，任务失败并报警
                        self.log.logger.error("❌ 缓存托盘所有槽位剩余空间均不足23cm，无可用放置空间，任务失败")
                        self.ret_code = 1006
                        self.task_error_msg = "Buffer tray no usable space"
                        self._add_alarm("error", "1006", "Placement position full",
                            describe="缓存托盘所有槽位剩余空间均不足23cm，无可用放置空间",
                            method="清理或更换缓存托盘后重新下发任务",
                            reason="各槽位剩余空间均小于最小可用空间23cm")
                        return False
                    if not self.buffer_material.can_fit(sbd, grab_diameter):
                        # 目标槽位放不下：根据其它槽位剩余空间寻找可用槽位
                        alt = self.buffer_material.find_slot_with_space(grab_diameter, preferred=sbd)
                        if alt:
                            self.log.logger.warning(f"⚠️ 槽位{sbd}剩余空间不足以放置直径{grab_diameter}mm胚布，自动切换到槽位{alt}")
                            sbd = alt
                        else:
                            # 识别到胚布直径大于所有槽位剩余空间：任务失败并报警
                            self.log.logger.error(f"❌ 胚布直径{grab_diameter}mm大于缓存托盘所有槽位剩余空间，任务失败")
                            self.ret_code = 1006
                            self.task_error_msg = "Roll diameter exceeds remaining space"
                            self._add_alarm("error", "1006", "Placement position full",
                                describe=f"胚布直径{grab_diameter}mm大于缓存托盘所有槽位剩余空间",
                                method="清理缓存托盘或更换托盘后重新下发任务",
                                reason="识别到胚布直径大于所有槽位剩余空间")
                            return False

                # 添加中转点，避免w轴角度问题
                # 中转点使用与目标点相同的x、y、z坐标，但w轴角度设为0
                transit_point_place = buffer_pallet_vpoints.copy()
                transit_point_place['w'] = -267
                
                # 先前往中转点
                self.log.logger.info(f"前往中转点: {transit_point_place}")
                success, error = self.robot.senCoordinates11(
                    buffer_pallet_vpoints,  # 中转点
                    transition_height,  # 过渡高度
                    speedlow,  # 速度
                    120   # 超时
                )
                if success:
                    success, error = self._wait_at_target(buffer_pallet_vpoints, "缓存托盘中转点")
                
                # if success:
                #     # 再前往视觉识别取料位置（使用直线运动）
                #     self.log.logger.info(f"前往视觉识别取料位置: {buffer_pallet_vpoints}")
                #     success, error = self.robot.Straight_line_Motion(
                #         buffer_pallet_vpoints,  # 目标点
                #         speed,  # 速度
                #         30   # 超时
                #     )
                time.sleep(1)
                # 步骤 1：识别缓存托盘位置
                self.log.logger.info("识别缓存托盘位置")
                buffer_pallet_result = None
                buffer_pallet_vpoints1 = buffer_pallet_vpoints.copy()
                # buffer_pallet_center = {"x": -1452, "y": 1321, "z": 0, "w": 0}  # 默认缓存托盘中心位置
                max_attempts = 100
                visual_result = None
                for attempt in range(max_attempts):
                    self.log.logger.info(f"第 {attempt+1} 次调用视觉模块识别缓存托盘的胚布位置")
                    buffer_pallet_result = self.control_visual("bufferPallet", {
                        "dev": "DC1",
                        "task": {}
                    })
                    
                    # 检查缓存托盘识别结果
                    if buffer_pallet_result and "data" in buffer_pallet_result:
                        buffer_pallet_data = buffer_pallet_result["data"]
                        buffer_pallet_code = buffer_pallet_data.get("code", 0)
                        
                        if buffer_pallet_data.get("result") == "pass" and buffer_pallet_code == 0:
                            self.log.logger.info("缓存托盘识别成功")
                            if "point" in buffer_pallet_data:
                                buffer_pallet_center = {
                                    "x": buffer_pallet_data["point"][0],
                                    "y": buffer_pallet_data["point"][1],
                                    "z": buffer_pallet_data["point"][2],
                                    "w": buffer_pallet_data["point"][3] 
                                }
                                self.log.logger.info(f"缓存托盘中心位置：{buffer_pallet_center}")
                                break
                        elif buffer_pallet_code in [1001, 2001]:
                            self.log.logger.error("缓存托盘识别超时")
                        elif buffer_pallet_code == 2002:
                            self.log.logger.error("缓存托盘偏移过大")
                        else:
                            self.log.logger.warning(f"缓存托盘识别异常，code={buffer_pallet_code}，使用默认位置")
                    else:
                        self.log.logger.warning("缓存托盘识别失败，使用默认位置")
                    
                    # 步骤 2：根据缓存托盘位置调整放置点识别位置
                    # 使用识别到的托盘中心位置调整 place_vpoint
                if buffer_pallet_result and "data" in buffer_pallet_result and buffer_pallet_data.get("result") == "pass":
                    # 根据托盘识别结果调整放置点识别位置
                    buffer_pallet_vpoints1['y'] = buffer_pallet_vpoints1['y'] - buffer_pallet_data["point"][1]
                    buffer_pallet_vpoints1['x'] = buffer_pallet_vpoints1['x'] + buffer_pallet_data["point"][0]
                    # buffer_pallet_vpoints1['z'] = 1701
                    # print(f"buffer_pallet_vpoints1 w: {buffer_pallet_vpoints1['w']} - buffer_pallet_data w: {buffer_pallet_data['point'][3]}")
                    buffer_pallet_vpoints1['w'] = buffer_pallet_vpoints1['w'] - buffer_pallet_data["point"][3]
                    
                    place_vpoints ={
                    1: {'x': buffer_pallet_vpoints1['x'], 'y': buffer_pallet_vpoints1['y'] + 3*175, 'z': 1701, 'u': buffer_pallet_vpoints1['u'], 'v': buffer_pallet_vpoints1['v'], 'w': buffer_pallet_vpoints1['w']},  # 1号槽位识别点
                    2: {'x': buffer_pallet_vpoints1['x'], 'y': buffer_pallet_vpoints1['y'] + 175, 'z': 1701, 'u': buffer_pallet_vpoints1['u'], 'v': buffer_pallet_vpoints1['v'], 'w': buffer_pallet_vpoints1['w']},  # 2号槽位
                    3: {'x': buffer_pallet_vpoints1['x'], 'y': buffer_pallet_vpoints1['y'] - 175, 'z': 1701, 'u': buffer_pallet_vpoints1['u'], 'v': buffer_pallet_vpoints1['v'], 'w': buffer_pallet_vpoints1['w']},  # 3号槽位识别点（X偏移200）
                    4: {'x': buffer_pallet_vpoints1['x'], 'y': buffer_pallet_vpoints1['y'] - 3*175, 'z': 1701, 'u': buffer_pallet_vpoints1['u'], 'v': buffer_pallet_vpoints1['v'], 'w': buffer_pallet_vpoints1['w']},  # 4号槽位识别点（X偏移300）
                    }
                    self.log.logger.info(f"调整后的放置识别点位置：{place_vpoints}")
                    # 添加中转点，避免w轴角度问题
                    # 中转点使用与目标点相同的x、y、z坐标，但w轴角度设为0
                # transit_point = pickup_vpoint.copy()
                # transit_point['w'] = -270

                # # 先前往中转点
                # self.log.logger.info(f"前往中转点: {transit_point}")
                # success, error = self.robot.senCoordinates(
                #     transit_point,  # 中转点
                #     transition_height,  # 过渡高度
                #     speed,  # 速度
                #     120   # 超时
                # )
                
                # if success:
                # 再前往视觉识别取料位置（使用直线运动）
                # 根据sbd选择对应的识别点位
                place_vpoint = place_vpoints.get(sbd, place_vpoints[1])
                self.log.logger.info(f"前往视觉识别放置位置: {place_vpoint}")
                success, error = self.robot.Straight_line_Motion(
                    place_vpoint,  # 目标点
                    speed,  # 速度
                    30   # 超时
                )
                if success:
                    success, error = self._wait_at_target(place_vpoint, "放置识别点")
                time.sleep(2)
                
                if success:
                    # 再前往视觉识别放置位置（使用直线运动）
                    self.log.logger.info(f"前往视觉识别放置位置: {place_vpoint}")
                    success, error = self.robot.Straight_line_Motion(
                        place_vpoint,  # 目标点
                        speed,  # 速度
                        30   # 超时
                    )
                    if success:
                        success, error = self._wait_at_target(place_vpoint, "放置识别点")
                time.sleep(2)

                # 调用视觉模块识别放置位置，最多尝试3次
                max_attempts = 3
                slot_full_detected = False  # 标记是否检测到槽位已满
                
                placement_result = None
                for attempt in range(max_attempts):
                    self.log.logger.info(f"第 {attempt+1} 次调用视觉模块识别放置位置")
                    placement_result = self.control_visual("bufferPlacement", {
                        'dev': 'DC1',
                        'task': {
                            "length": 1600,
                            "width": 1100,
                            "height": 400,
                            "diameter": 250  # 布捆直径，单位：mm
                        }
                    })

                    # 检查视觉识别结果
                    if placement_result and 'data' in placement_result:
                        placement_data = placement_result['data']
                        placement_code = placement_data.get('code', 0)
                        
                        # 检查是否识别成功
                        if placement_data.get('result') == 'pass' and placement_code == 0:
                            self.log.logger.info("放置位置识别成功")
                            if 'point' in placement_data:
                                point_data = placement_data['point']
                                # 使用 resolve_target_point 函数进行坐标转换
                                place_point = resolve_target_point(
                                    photo_pos=place_vpoint,
                                    cam_x=point_data[0] ,
                                    cam_y=point_data[1] ,
                                    cam_z=point_data[2] ,
                                    cam_w=point_data[3] ,
                                    target_u=0,
                                    target_v=180,
                                    target_w_base=88, #0
                                    force_z=580,
                                    tune_x=0.0,
                                    tune_y=0.0
                                )
                                
                            break
                        elif placement_code in [4002]:  # 槽位已满
                            self.log.logger.warning(f"检测到槽位已满 (code={placement_code})")
                            slot_full_detected = True
                            break
                        elif placement_code in [1001, 4001]:  # 识别超时
                            self.log.logger.warning(f"第 {attempt+1} 次放置位置识别超时")
                        else:
                            self.log.logger.warning(f"第 {attempt+1} 次放置位置识别失败，code={placement_code}")
                    else:
                        self.log.logger.warning(f"第 {attempt+1} 次放置位置识别失败")
                    
                    if attempt < max_attempts - 1:
                        self.log.logger.info("准备进行下一次识别...")
                        time.sleep(1)  # 等待 1 秒后重试
                
                # 如果检测到槽位已满，自动切换到下一个槽位
                if slot_full_detected:
                    self.log.logger.info(f"槽位 {sbd} 已满，尝试切换到下一个槽位")
                    # 定义最大槽位数
                    max_slots = 4
                    # 切换到下一个槽位
                    next_slot = sbd + 1
                    if next_slot <= max_slots:
                        sbd = next_slot
                        self.log.logger.info(f"已切换到槽位 {sbd}")
                        # 更新放置点位
                        place_vpoint = place_vpoints.get(sbd, place_vpoints[1])
                        self.log.logger.info(f"新槽位的放置点位：{place_vpoint}")
                        # 重置标志
                        slot_full_detected = False
                        # 重新执行当前循环（number_grab 不变）
                        continue  # 重新进行视觉识别和放置
                    else:
                        self.log.logger.error(f"所有槽位 (1-{max_slots}) 都已满，任务失败")
                        return False
                
                place_point['z'] = place_point['z'] + 110
                place_point['x'] = place_point['x'] #-36
                self.log.logger.info(f"放置位置x值: {place_point['x']}")
                # 缓存位限位：X轴在-1463.5到-1526.7之间，Y轴在1541.8到1710.2之间
                place_point['x'] = max(-1560, min(place_point['x'], -1477))
                # place_point['x'] = max(-1505.7, min(place_point['x'], -1463.5))
                place_point['z'] = max(363.015, place_point['z'])
                # place_point['y'] = max(1541.8, min(place_point['y'], 1710.2))
                self.log.logger.info(f"使用视觉识别点与视觉偏移后的放置位置: {place_point}")
                # 如果所有尝试都失败，使用默认位置
                if not (placement_result and 'data' in placement_result and 'result' in placement_result['data'] and placement_result['data']['result'] == 'pass'):
                    self.log.logger.warning("放置位置识别失败，使用默认位置")

                # # 夹取位置限位
                # pickup_point['z'] = max(pickup_min_height, min(pickup_point['z'], pickup_max_height))
                # pickup_point['x'] = max(pickup_min_xx, min(pickup_point['x'], pickup_max_xx))
                # pickup_point['y'] = max(pickup_min_yy, min(pickup_point['y'], pickup_max_yy))
                
                # # 放置位置需要额外抬高5CM
                # place_point['z'] = max(place_min_height, min(place_point['z'] + 50, place_max_height))
                # place_point['x'] = max(place_min_xx, min(place_point['x'], place_max_xx))
                # place_point['y'] = max(place_min_yy, min(place_point['y'], place_max_yy))
                # y值取1281、1616、1951、2292四个值，就近取值，避免胚布撞击挡板，导致移动失败
                # 取值后续可以根据bufferpallet修改


                # valid_y_values = [1281, 1616, 1951, 2292]
                # current_y = place_point['y']
                # # 找到最接近的y值
                # closest_y = min(valid_y_values, key=lambda x: abs(x - current_y))
                # place_point['y'] = closest_y
                # self.log.logger.info(f"放置位的y坐标值为: {closest_y}")
                
                # self.log.logger.info("执行胚布移动：从流水线到缓存托盘")
                
                # 启动机械臂，确保上一步的stopbutton不会影响当前动作
                self.log.logger.info("启动机械臂")
                links = []
                links.append({'State':True, 'typeID': "startButton"})
                self.robot.links = links
                self.robot.timeoutDetection(10)
                
                # 执行门字形移动，次数由count决定
            
                # self.log.logger.info(f"执行第 {i+1} 次胚布移动")
                transit_pickup_point = pickup_point.copy()
                transit_pickup_point['w'] = -267
                transit_pickup_point['z'] = transition_height
                pickup_point1 = pickup_point.copy()
                pickup_point1['z'] = pickup_point['z'] + 800
                # 步骤1：门字前往抓取点
                self.log.logger.info("前往抓取点（流水线）")
                success, error = self.robot.senCoordinates11(
                    # transit_pickup_point,  # 抓取点
                    pickup_point,  # 抓取点
                    transition_height,  # 过渡高度
                    speed,  # 速度
                    120   # 超时
                )
                if success:
                    success, error = self._wait_at_target(pickup_point, "抓取点（流水线）")
                # self.robot.Straight_line_Motion(
                #     pickup_point1,  # 目标点
                #     speed,  # 速度
                #     30   # 超时
                # )
                # self.robot.Straight_line_Motion(
                #     pickup_point,  # 目标点
                #     speed,  # 速度
                #     30   # 超时
                # )
                if not success:
                    self.log.logger.error(f"前往抓取点（流水线）失败: {error}")
                    break

                # 步骤2：夹爪闭合
                self.log.logger.info("夹爪闭合")
                success, error = self.robot.gripperControl(9, 0, 10)  # 9是夹爪控制点，0表示闭合
                time.sleep(1)
                if not success:
                    self.log.logger.error(f"夹爪闭合失败: {error}")
                    break
                self.log.logger.info("夹取成功")

                # 步骤2.1：直线前往抓取点z轴上方500mm处
                lift_point = pickup_point.copy()
                lift_point['z'] = pickup_point['z'] + 500
                self.log.logger.info(f"前往抓取点z轴上方500mm处: {lift_point}")
                # success, error = self.robot.Straight_line_Motion(
                #     lift_point,  # 目标点
                #     speed,  # 速度
                #     30   # 超时
                # )
                # if not success:
                #     self.log.logger.error(f"前往抓取点z轴上方500mm处失败: {error}")
                #     break
            
                # 步骤3：门字前往放置点（先到z=1280的位置）
                place_point_z1280 = place_point.copy()
                place_point_z1280['z'] = 1600
                place_point_transition_height = place_point.copy()
                place_point_transition_height['z'] = transition_height
                self.log.logger.info(f"前往放置点（缓存托盘，z=1280）: {place_point_z1280}")
                success, error = self.robot.senCoordinates(
                    # place_point_z1280,  # 放置点（z=1280）
                    place_point,  # 放置点（z=1280）
                    place_point_z1280['z'],  # 过渡高度
                    speed,  # 速度
                    120   # 超时
                )
                if success:
                    success, error = self._wait_at_target(place_point, "放置点（z=1280）")
            
                if not success:
                    self.log.logger.error(f"前往放置点（缓存托盘，z=1280）失败: {error}")
                    break
                
                # 步骤4：直线移动到原坐标
                self.log.logger.info(f"直线移动到原放置点: {place_point}")
                success, error = self.robot.Straight_line_Motion(
                    place_point,  # 原放置点
                    speed,  # 速度
                    30   # 超时
                )
                if success:
                    success, error = self._wait_at_target(place_point, "原放置点")
                
                if not success:
                    self.log.logger.error(f"直线移动到原放置点失败: {error}")
                    break

                # 步骤5：夹爪打开
                self.log.logger.info("夹爪打开")
                success, error = self.robot.gripperControl(9, 1, 10)  # 9是夹爪控制点，1表示打开
                time.sleep(1)
                if not success:
                    self.log.logger.error(f"夹爪打开失败: {error}")
                    break

                # 物料管理：本卷已放入缓存托盘槽位，记录物料ID与直径
                self._buffer_material_add(sbd, grab_diameter, self.H_date)

                success, error = self.robot.senCoordinates11(
                    pickup_vpoint,  # 放置点（z=1280）
                    1600,  # 过渡高度
                    # place_point_z1280['z'],  # 过渡高度
                    speedlow,  # 速度
                    120   # 超时
                )
                if success:
                    success, error = self._wait_at_target(pickup_vpoint, "取料识别点")
                number_grab += 1
                if not success:
                    self.log.logger.error(f"前往放置点（缓存托盘，z=1280）失败: {error}")
                    break
                # self.log.logger.info(f"放置成功，结束第{i+1}次胚布移动")
                # 等待移动完成
                time.sleep(2)  # 等待2秒，确保移动完全完成
        except Exception as e:
            self.log.logger.error(f"执行L_H任务时发生异常: {e}")
        finally:
            self.task_status += 1
            if getattr(self.single_action, 'soft_limit_abort', False) or self.ret_code != 0:
                # 软限位已终止任务 或 任务已标记失败(如1006缓存托盘无可用空间)：保持失败状态，不覆盖为成功
                self.act_status = 5
                self.arm_status = 2
            else:
                self.act_status = 4
                self.arm_status = 0
            self.CurrentStatus = "Idle"

            # 同步状态到peer服务器，确保23310和23311服务器的数据一致
            if self.peer:
                self.log.logger.info("同步任务状态到peer服务器")
                self.peer.task_status = self.task_status
                self.peer.act_status = self.act_status
                self.peer.arm_status = self.arm_status
                self.peer.CurrentStatus = self.CurrentStatus
                self.peer.ret_code = self.ret_code
                self.peer.task_error_msg = self.task_error_msg

            return True

    def H_C(self): 
        # 缓存托盘到成品托盘
        self.executor.film.write_cmd('blocker_up', False) 
        self.executor.film.write_cmd('blocker_down', False) 
        time.sleep(2)
        self.executor.film.write_cmd('blocker_up', True) #降
        self.log.logger.info("夹爪打开")
        success, error = self.robot.gripperControl(9, 1, 10)  # 9是夹爪控制点，1表示打开
        time.sleep(1)
        if not success:
            self.log.logger.error(f"夹爪打开失败: {error}")
            return False
        self.over_task_status += 1
        self.act_status = 2
        self.arm_status = 1
        self.materialID = self.act_paremeter.get('materialID')
        self.count = self.act_paremeter.get('count')
        self.H_date = self.act_paremeter.get('startAddress', {})
        self.C_date = self.act_paremeter.get('endAddress', {})
        
        # 同步到peer服务器
        if self.peer:
            self.peer.over_task_status = self.over_task_status
            self.peer.act_status = self.act_status
            self.peer.arm_status = self.arm_status
            self.peer.materialID = self.materialID
            self.peer.count = self.count
            self.peer.H_date = self.H_date
            self.peer.C_date = self.C_date
        
        # 实际机械臂移动动作
        try:
            # 从缓存托盘取料到产品托盘

            # 夹取位置限位
            tray_top_height = 380  # 无物料的托盘中的最高点（单位：mm）
            pickup_min_height = tray_top_height + 20  # 最低限位：托盘最高点+2CM
            pickup_max_height = 1700  # 最高限位：离地高度+170CM(1700)
            pickup_min_xx = -1470  # 最低限位：托盘中心-450MM
            pickup_max_xx = -1550  # 最高限位：托盘中心+400MM
            pickup_min_yy = 1280  # 最低限位：托盘中心-660MM
            pickup_max_yy = 2295  # 最高限位：托盘中心+240MM
            
            # 放置位置限位
            tray_top_height = 310  # 无物料的托盘中的最高点（单位：mm）
            place_min_height = tray_top_height + 20  # 最低限位：托盘最高点+2CM
            place_max_height = 1700  # 最高限位：离地高度+170CM(1700)
            place_min_xx = 1145  # 最低限位：托盘中心-450MM
            place_max_xx = 2000  # 最高限位：托盘中心+400MM
            place_min_yy = 700  # 最低限位：托盘中心-660MM
            place_max_yy = 1700  # 最高限位：托盘中心+240MM
            # 根据endlocation选择成品托盘点位
            endlocation = self.C_date[0].get('location', 'R15') if self.C_date else 'R15'
            # endlocation = self.C_date[0].get('number', 'R15') if self.C_date else 'R15'
            if endlocation == "R14":
                pallet_vpoint = {'x': 1737, 'y': -1092, 'z': 1904, 'u': 0, 'v': 180, 'w': -273} #R14
            else:
                pallet_vpoint = {'x': 1847, 'y': 1358, 'z': 1904, 'u': 0, 'v': 180, 'w': -275} #R15
            self.log.logger.info(f"成品托盘位置: {endlocation}, pallet_vpoint: {pallet_vpoint}")
            place_vpoint = pallet_vpoint.copy()
            # place_vpoint = {'x': 1118, 'y': 1290, 'z': 1870, 'u': 0, 'v': 180, 'w': -269}
            # 获取槽位编号（从startAddress中获取buff值，1=1号槽位，2=2号槽位，3=3号槽位）
            # HC任务是从缓存托盘抓取，所以buff在startAddress中
            start_address = self.act_paremeter.get('startAddress', [])
            if start_address and len(start_address) > 0:
                sbd = start_address[0].get('buff', 1)
            else:
                sbd = 1
            self.log.logger.info(f"当前操作缓存托盘槽位: {sbd}")
            # input("请确认槽位后按任意键继续...")
            # buffer_pallet_vpoints = {'x': -1452, 'y': 1253, 'z': 1511, 'u': 0, 'v': 180, 'w': -181}
            buffer_pallet_vpoints = {'x': -1479, 'y': 1253, 'z': 1549.5, 'u': 0, 'v': 180, 'w': -181}

            # —— 物料管理：若目标物料不在槽位最上方，先将上方胚布倒垛到其它槽位 ——
            if self.materialID and self.buffer_material.get_slot_count(sbd) > 0:
                _top = self.buffer_material.top_roll(sbd)
                if _top and str(_top.get('物料ID', '')) != str(self.materialID):
                    self.log.logger.info(f"🔄 [倒垛] 槽位{sbd}最上方为物料[{_top.get('物料ID', '')}]，目标物料[{self.materialID}]，先将上方胚布搬运到其它槽位")
                    dig_speed = config.get('SCARAServer', {}).get('speed', 30)
                    dig_transition = 1600
                    # 前往缓存托盘识别点（倒垛期间托盘不动，识别一次复用）
                    success, error = self.robot.senCoordinates(buffer_pallet_vpoints, dig_transition, dig_speed, 120)
                    if success:
                        success, error = self._wait_at_target(buffer_pallet_vpoints, "倒垛中转点")
                    if success:
                        success, error = self.robot.Straight_line_Motion(buffer_pallet_vpoints, dig_speed, 30)
                        if success:
                            success, error = self._wait_at_target(buffer_pallet_vpoints, "倒垛识别点")
                    time.sleep(2)
                    # 识别托盘位置（失败则使用默认位置，与主流程一致）
                    buffer_pallet_vpoints_dig = buffer_pallet_vpoints.copy()
                    for attempt in range(100):
                        self.log.logger.info(f"[倒垛] 第 {attempt+1} 次调用视觉模块识别缓存托盘位置")
                        buffer_pallet_result = self.control_visual("bufferPallet", {"dev": "DC1", "task": {}})
                        if buffer_pallet_result and "data" in buffer_pallet_result:
                            _d = buffer_pallet_result["data"]
                            if _d.get("result") == "pass" and _d.get("code", 0) == 0 and "point" in _d:
                                self.log.logger.info("[倒垛] 缓存托盘识别成功")
                                buffer_pallet_vpoints_dig['y'] = buffer_pallet_vpoints['y'] - _d["point"][1]
                                buffer_pallet_vpoints_dig['x'] = buffer_pallet_vpoints['x'] + _d["point"][0]
                                buffer_pallet_vpoints_dig['w'] = buffer_pallet_vpoints['w'] - _d["point"][3]
                                break
                        time.sleep(0.5)
                    dig_pickup_vpoints = {
                        1: {'x': buffer_pallet_vpoints_dig['x'], 'y': buffer_pallet_vpoints_dig['y'] + 3*170, 'z': 1701, 'u': buffer_pallet_vpoints_dig['u'], 'v': buffer_pallet_vpoints_dig['v'], 'w': buffer_pallet_vpoints_dig['w']},
                        2: {'x': buffer_pallet_vpoints_dig['x'], 'y': buffer_pallet_vpoints_dig['y'] + 170, 'z': 1701, 'u': buffer_pallet_vpoints_dig['u'], 'v': buffer_pallet_vpoints_dig['v'], 'w': buffer_pallet_vpoints_dig['w']},
                        3: {'x': buffer_pallet_vpoints_dig['x'], 'y': buffer_pallet_vpoints_dig['y'] - 170, 'z': 1701, 'u': buffer_pallet_vpoints_dig['u'], 'v': buffer_pallet_vpoints_dig['v'], 'w': buffer_pallet_vpoints_dig['w']},
                        4: {'x': buffer_pallet_vpoints_dig['x'], 'y': buffer_pallet_vpoints_dig['y'] - 3*170, 'z': 1701, 'u': buffer_pallet_vpoints_dig['u'], 'v': buffer_pallet_vpoints_dig['v'], 'w': buffer_pallet_vpoints_dig['w']},
                    }
                    dig_place_vpoints = {
                        1: {'x': buffer_pallet_vpoints_dig['x'], 'y': buffer_pallet_vpoints_dig['y'] + 3*170, 'z': 1701, 'u': buffer_pallet_vpoints_dig['u'], 'v': buffer_pallet_vpoints_dig['v'], 'w': buffer_pallet_vpoints_dig['w']},
                        2: {'x': buffer_pallet_vpoints_dig['x'], 'y': buffer_pallet_vpoints_dig['y'] + 170, 'z': 1701, 'u': buffer_pallet_vpoints_dig['u'], 'v': buffer_pallet_vpoints_dig['v'], 'w': buffer_pallet_vpoints_dig['w']},
                        3: {'x': buffer_pallet_vpoints_dig['x'], 'y': buffer_pallet_vpoints_dig['y'] - 170, 'z': 1701, 'u': buffer_pallet_vpoints_dig['u'], 'v': buffer_pallet_vpoints_dig['v'], 'w': buffer_pallet_vpoints_dig['w']},
                        4: {'x': buffer_pallet_vpoints_dig['x'], 'y': buffer_pallet_vpoints_dig['y'] - 3*170, 'z': 1701, 'u': buffer_pallet_vpoints_dig['u'], 'v': buffer_pallet_vpoints_dig['v'], 'w': buffer_pallet_vpoints_dig['w']},
                    }
                    # 逐根把目标物料上方的胚布搬到其它槽位，直到目标物料暴露在最上方
                    while True:
                        _top = self.buffer_material.top_roll(sbd)
                        if not _top or str(_top.get('物料ID', '')) == str(self.materialID):
                            break  # 目标物料已在最上方（或记录已空）
                        _dig_dia = _top.get('直径mm', 0)
                        self.log.logger.info(f"🔄 [倒垛] 搬移槽位{sbd}上方的物料[{_top.get('物料ID', '')}] 直径{_dig_dia}mm")
                        # 取料侧识别（视觉看到的就是最上方那根）
                        pickup_point = None
                        slot_empty = False
                        for attempt in range(3):
                            _pv = dig_pickup_vpoints.get(sbd, dig_pickup_vpoints[1])
                            self.log.logger.info(f"[倒垛] 前往取料识别位置: {_pv}")
                            success, error = self.robot.Straight_line_Motion(_pv, dig_speed, 30)
                            if success:
                                success, error = self._wait_at_target(_pv, "倒垛取料识别点")
                            time.sleep(2)
                            visual_result = self.control_visual("bufferGrab", {
                                'dev': 'DC1',
                                'task': {"length": 1600, "width": 1100, "height": 400}
                            })
                            if visual_result and 'data' in visual_result:
                                _vd = visual_result['data']
                                _vc = _vd.get('code', 0)
                                if _vd.get('result') == 'pass' and _vc == 0 and 'point' in _vd:
                                    _pd = _vd['point']
                                    pickup_point = resolve_target_point(
                                        photo_pos=_pv, cam_x=_pd[0], cam_y=_pd[1], cam_z=_pd[2], cam_w=_pd[3],
                                        target_u=0, target_v=180, target_w_base=_pv['w'] + 270,
                                        force_z=602, tune_x=0.0, tune_y=0.0)
                                    break
                                if _vc in [5002]:
                                    self.log.logger.warning(f"[倒垛] 视觉上报槽位{sbd}已空，与物料记录不一致，结束倒垛按原流程执行")
                                    slot_empty = True
                                    break
                                self.log.logger.warning(f"[倒垛] 第 {attempt+1} 次取料识别失败 code={_vc}")
                            else:
                                self.log.logger.warning(f"[倒垛] 第 {attempt+1} 次取料识别失败")
                            if attempt < 2:
                                time.sleep(1)
                        if slot_empty:
                            break
                        if not pickup_point:
                            self.log.logger.error("[倒垛] 取料位置识别失败，结束倒垛按原流程执行")
                            break
                        # 取料限位（与主流程一致）
                        pickup_point['x'] = max(-1560, min(pickup_point['x'], -1477))
                        pickup_point['z'] = pickup_point['z'] - 160
                        pickup_point['z'] = max(363.015, pickup_point['z'])
                        # 放料侧：寻找有空间的其它槽位并识别放置点（尚未夹取，可安全换槽）
                        place_point = None
                        _dest_used = None
                        _tried = [sbd]
                        for _place_try in range(self.buffer_material.max_slots):
                            dest = self.buffer_material.find_slot_with_space(_dig_dia, preferred=(sbd % self.buffer_material.max_slots) + 1, exclude=_tried)
                            if not dest:
                                break
                            _tried.append(dest)
                            _plv = dig_place_vpoints.get(dest, dig_place_vpoints[1])
                            self.log.logger.info(f"[倒垛] 前往放置识别位置（槽位{dest}）: {_plv}")
                            success, error = self.robot.Straight_line_Motion(_plv, dig_speed, 30)
                            if success:
                                success, error = self._wait_at_target(_plv, "倒垛放置识别点")
                            time.sleep(2)
                            placement_result = self.control_visual("bufferPlacement", {
                                'dev': 'DC1',
                                'task': {"length": 1600, "width": 1100, "height": 400, "diameter": 250}
                            })
                            if placement_result and 'data' in placement_result:
                                _pd2 = placement_result['data']
                                _pc = _pd2.get('code', 0)
                                if _pd2.get('result') == 'pass' and _pc == 0 and 'point' in _pd2:
                                    _pt = _pd2['point']
                                    place_point = resolve_target_point(
                                        photo_pos=_plv, cam_x=_pt[0], cam_y=_pt[1], cam_z=_pt[2], cam_w=_pt[3],
                                        target_u=0, target_v=180, target_w_base=88, force_z=580,
                                        tune_x=0.0, tune_y=0.0)
                                    _dest_used = dest
                                    break
                                if _pc in [4002]:
                                    self.log.logger.warning(f"[倒垛] 槽位{dest}视觉上报已满，寻找其它槽位")
                                    continue
                                self.log.logger.warning(f"[倒垛] 槽位{dest} 放置识别失败 code={_pc}")
                            else:
                                self.log.logger.warning(f"[倒垛] 槽位{dest} 放置识别失败")
                        if not place_point or _dest_used is None:
                            self.log.logger.error("❌ [倒垛] 其它槽位无可用周转空间或放置识别失败，任务失败")
                            self.ret_code = 1006
                            self.task_error_msg = "No buffer slot for relocation"
                            self._add_alarm("error", "1006", "Placement position full",
                                describe="倒垛失败：缓存托盘其它槽位无可用周转空间或放置识别失败",
                                method="清理缓存托盘槽位后重新下发任务",
                                reason="目标物料上方胚布无法搬到其它槽位")
                            return False
                        # 启动机械臂并执行搬运（与主流程相同的门字+直线序列）
                        self.log.logger.info("启动机械臂")
                        links = []
                        links.append({'State': True, 'typeID': "startButton"})
                        self.robot.links = links
                        self.robot.timeoutDetection(10)

                        self.log.logger.info(f"[倒垛] 门字前往抓取点: {pickup_point}")
                        success, error = self.robot.senCoordinates11(pickup_point, dig_transition, dig_speed, 60)
                        if success:
                            success, error = self._wait_at_target(pickup_point, "倒垛抓取点")
                        if not success:
                            self.log.logger.error(f"[倒垛] 前往抓取点失败: {error}")
                            self.ret_code = 1030
                            self.task_error_msg = "Dig relocation move failed"
                            return False
                        self.log.logger.info("[倒垛] 直线移动到抓取点")
                        success, error = self.robot.Straight_line_Motion(pickup_point, dig_speed, 60)
                        if success:
                            success, error = self._wait_at_target(pickup_point, "倒垛抓取点")
                        if not success:
                            self.log.logger.error(f"[倒垛] 直线移动到抓取点失败: {error}")
                            self.ret_code = 1030
                            self.task_error_msg = "Dig relocation move failed"
                            return False
                        self.log.logger.info("[倒垛] 夹爪闭合")
                        success, error = self.robot.gripperControl(9, 0, 10)  # 0表示闭合
                        time.sleep(1)
                        if not success:
                            self.log.logger.error(f"[倒垛] 夹爪闭合失败: {error}")
                            self.ret_code = 1030
                            self.task_error_msg = "Dig relocation gripper failed"
                            return False
                        self.log.logger.info(f"[倒垛] 门字前往放置点（槽位{_dest_used}）: {place_point}")
                        success, error = self.robot.senCoordinates(place_point, dig_transition, dig_speed, 60)
                        if success:
                            success, error = self._wait_at_target(place_point, "倒垛放置点")
                        if not success:
                            self.log.logger.error(f"[倒垛] 前往放置点失败: {error}")
                            self.ret_code = 1030
                            self.task_error_msg = "Dig relocation move failed"
                            return False
                        self.log.logger.info("[倒垛] 直线移动到放置点")
                        success, error = self.robot.Straight_line_Motion(place_point, dig_speed, 30)
                        if success:
                            success, error = self._wait_at_target(place_point, "倒垛放置点")
                        if not success:
                            self.log.logger.error(f"[倒垛] 直线移动到放置点失败: {error}")
                            self.ret_code = 1030
                            self.task_error_msg = "Dig relocation move failed"
                            return False
                        self.log.logger.info("[倒垛] 夹爪打开")
                        success, error = self.robot.gripperControl(9, 1, 10)  # 1表示打开
                        time.sleep(1)
                        if not success:
                            self.log.logger.error(f"[倒垛] 夹爪打开失败: {error}")
                            self.ret_code = 1030
                            self.task_error_msg = "Dig relocation gripper failed"
                            return False
                        time.sleep(2)
                        # 管理更新：源槽出库、目标槽入库（物料ID沿用被搬运那根的记录）
                        self._buffer_material_remove(sbd, self.H_date)
                        self._buffer_material_add(_dest_used, _dig_dia, self.H_date, material_id=_top.get('物料ID', ''))
                        self.log.logger.info(f"✅ [倒垛] 已将物料[{_top.get('物料ID', '')}]从槽位{sbd}搬到槽位{_dest_used}，继续检查下一根")

            # 定义3个槽位的视觉识别点位
            # pickup_vpoints = {
            #     1: {'x': -1452, 'y': 1820, 'z': 1701, 'u': 0, 'v': 180, 'w': -181},  # 1号槽位识别点
            #     2: {'x': -1452, 'y': 1488, 'z': 1701, 'u': 0, 'v': 180, 'w': -181},  # 2号槽位识别点（X偏移100）
            #     3: {'x': -1452, 'y': 1154, 'z': 1701, 'u': 0, 'v': 180, 'w': -181},  # 3号槽位识别点（X偏移200）
            #     4: {'x': -1452, 'y': 801, 'z': 1701, 'u': 0, 'v': 180, 'w': -181},  # 4号槽位识别点（X偏移300）
            # }
            # 根据sbd选择对应的识别点位
            # pickup_vpoint = pickup_vpoints.get(sbd, pickup_vpoints[1])
            # self.log.logger.info(f"抓取识别点位: {pickup_vpoint}")
            # self.log.logger.info(f"放置识别点位: {place_vpoint}")
            number_grab = 0
            # for i in range(self.count):
            while number_grab < self.count:
                # 速度
                speed = config.get('SCARAServer', {}).get('speed', 30)

                # 过渡高度
                transition_height = 1600
                transit_point = buffer_pallet_vpoints.copy()
                transit_point['w'] = -270

                # 先前往中转点
                self.log.logger.info(f"前往中转点: {transit_point}")
                success, error = self.robot.senCoordinates(
                    buffer_pallet_vpoints,  # 中转点
                    transition_height,  # 过渡高度
                    speed,  # 速度
                    120  # 超时
                )
                if success:
                    success, error = self._wait_at_target(buffer_pallet_vpoints, "缓存托盘中转点")
                
                if success:
                    # 再前往视觉识别取料位置（使用直线运动）
                    self.log.logger.info(f"前往视觉识别取料位置: {buffer_pallet_vpoints}")
                    success, error = self.robot.Straight_line_Motion(
                        buffer_pallet_vpoints,  # 目标点
                        speed,  # 速度
                        30   # 超时
                    )
                    if success:
                        success, error = self._wait_at_target(buffer_pallet_vpoints, "缓存托盘中转点")
                time.sleep(2)
                # 步骤 1：识别缓存托盘位置
                self.log.logger.info("识别缓存托盘位置")
                buffer_pallet_result = None
                buffer_pallet_vpoints1 = buffer_pallet_vpoints.copy()
                # buffer_pallet_center = {"x": -1452, "y": 1321, "z": 0, "w": 0}  # 默认缓存托盘中心位置
                max_attempts = 100
                visual_result = None
                for attempt in range(max_attempts):
                    self.log.logger.info(f"第 {attempt+1} 次调用视觉模块识别缓存托盘的胚布位置")
                    buffer_pallet_result = self.control_visual("bufferPallet", {
                        "dev": "DC1",
                        "task": {}
                    })
                    
                    # 检查缓存托盘识别结果
                    if buffer_pallet_result and "data" in buffer_pallet_result:
                        buffer_pallet_data = buffer_pallet_result["data"]
                        buffer_pallet_code = buffer_pallet_data.get("code", 0)
                        
                        if buffer_pallet_data.get("result") == "pass" and buffer_pallet_code == 0:
                            self.log.logger.info("缓存托盘识别成功")
                            if "point" in buffer_pallet_data:
                                buffer_pallet_center = {
                                    "x": buffer_pallet_data["point"][0],
                                    "y": buffer_pallet_data["point"][1],
                                    "z": buffer_pallet_data["point"][2],
                                    "w": buffer_pallet_data["point"][3] 
                                }
                                self.log.logger.info(f"缓存托盘中心位置：{buffer_pallet_center}")
                                break
                        elif buffer_pallet_code in [1001, 2001]:
                            self.log.logger.error("缓存托盘识别超时")
                        elif buffer_pallet_code == 2002:
                            self.log.logger.error("缓存托盘偏移过大")
                        else:
                            self.log.logger.warning(f"缓存托盘识别异常，code={buffer_pallet_code}，使用默认位置")
                    else:
                        self.log.logger.warning("缓存托盘识别失败，使用默认位置")
                    
                    # 步骤 2：根据缓存托盘位置调整放置点识别位置
                    # 使用识别到的托盘中心位置调整 place_vpoint
                if buffer_pallet_result and "data" in buffer_pallet_result and buffer_pallet_data.get("result") == "pass":
                    # 根据托盘识别结果调整放置点识别位置
                    buffer_pallet_vpoints1['y'] = buffer_pallet_vpoints['y'] - buffer_pallet_data["point"][1]
                    buffer_pallet_vpoints1['x'] = buffer_pallet_vpoints['x'] + buffer_pallet_data["point"][0]
                    # buffer_pallet_vpoints['z'] = 1701
                    # print(f"buffer_pallet_vpoints w: {buffer_pallet_vpoints['w']} - buffer_pallet_data w: {buffer_pallet_data['point'][3]}")
                    buffer_pallet_vpoints1['w'] = buffer_pallet_vpoints['w'] - buffer_pallet_data["point"][3]
                    
                    pickup_vpoints ={
                    1: {'x': buffer_pallet_vpoints1['x'], 'y': buffer_pallet_vpoints1['y'] + 3*170, 'z': 1701, 'u': buffer_pallet_vpoints1['u'], 'v': buffer_pallet_vpoints1['v'], 'w': buffer_pallet_vpoints1['w']},  # 1号槽位识别点
                    2: {'x': buffer_pallet_vpoints1['x'], 'y': buffer_pallet_vpoints1['y'] + 170, 'z': 1701, 'u': buffer_pallet_vpoints1['u'], 'v': buffer_pallet_vpoints1['v'], 'w': buffer_pallet_vpoints1['w']},  # 2号槽位
                    3: {'x': buffer_pallet_vpoints1['x'], 'y': buffer_pallet_vpoints1['y'] - 170, 'z': 1701, 'u': buffer_pallet_vpoints1['u'], 'v': buffer_pallet_vpoints1['v'], 'w': buffer_pallet_vpoints1['w']},  # 3号槽位识别点（X偏移200）
                    4: {'x': buffer_pallet_vpoints1['x'], 'y': buffer_pallet_vpoints1['y'] - 3*170, 'z': 1701, 'u': buffer_pallet_vpoints1['u'], 'v': buffer_pallet_vpoints1['v'], 'w': buffer_pallet_vpoints1['w']},  # 4号槽位识别点（X偏移300）
                    }
                    self.log.logger.info(f"调整后的抓取识别点位置：{pickup_vpoints}")
                    # 添加中转点，避免w轴角度问题
                    # 中转点使用与目标点相同的x、y、z坐标，但w轴角度设为08
                # transit_point = pickup_vpoint.copy()
                # transit_point['w'] = -270

                # # 先前往中转点
                # self.log.logger.info(f"前往中转点: {transit_point}")
                # success, error = self.robot.senCoordinates(
                #     transit_point,  # 中转点
                #     transition_height,  # 过渡高度
                #     speed,  # 速度
                #     120   # 超时
                # )
                
                # if success:
                # 再前往视觉识别取料位置（使用直线运动）
                # 根据sbd选择对应的识别点位

                
                # 调用视觉模块识别缓存托盘的胚布位置，最多尝试3次
                max_attempts = 3
                visual_result = None
                slot_empty_detected = False  # 标记是否检测到槽位为空
                
                for attempt in range(max_attempts):
                    pickup_vpoint = pickup_vpoints.get(sbd, pickup_vpoints[1])
                    self.log.logger.info(f"前往视觉识别取料位置: {pickup_vpoint}")
                    success, error = self.robot.Straight_line_Motion(
                        pickup_vpoint,  # 目标点
                        speed,  # 速度
                        30   # 超时
                    )
                    if success:
                        success, error = self._wait_at_target(pickup_vpoint, "取料识别点")
                    time.sleep(2)
                    self.log.logger.info(f"第 {attempt+1} 次调用视觉模块识别缓存托盘的胚布位置")
                    visual_result = self.control_visual("bufferGrab", {
                        'dev': 'DC1',
                        'task': {
                            "length": 1600,
                            "width": 1100,
                            "height": 400
                        }
                    })

                    # 检查视觉识别结果
                    if visual_result and 'data' in visual_result:
                        visual_data = visual_result['data']
                        visual_code = visual_data.get('code', 0)
                        
                        # 检查是否识别成功
                        if visual_data.get('result') == 'pass' and visual_code == 0:
                            self.log.logger.info("视觉识别成功")
                            if 'point' in visual_data:
                                point_data = visual_data['point']
                                # 使用 resolve_target_point 函数进行坐标转换
                                pickup_point = resolve_target_point(
                                    photo_pos=pickup_vpoint,
                                    cam_x=point_data[0] ,
                                    cam_y=point_data[1] ,
                                    cam_z=point_data[2] ,
                                    cam_w=point_data[3] ,
                                    target_u=0,
                                    target_v=180,
                                    target_w_base=pickup_vpoint['w']+270, #88,
                                    force_z=602,
                                    tune_x=0.0,
                                    tune_y=0.0
                                )
                                if point_data[4] > 28:
                                    dif_point = point_data[4] - 28
                                elif point_data[4] < -28:
                                    dif_point = point_data[4] + 28
                                else:
                                    dif_point = 0
                                self.log.logger.info(f"使用视觉识别点与视觉偏移后的取料位置：{pickup_point}")
                            break
                        elif visual_code in [5002]:  # 槽位已空
                            self.log.logger.warning(f"检测到槽位已空 (code={visual_code})")
                            slot_empty_detected = True
                            break
                        elif visual_code in [1001, 5001]:  # 识别超时
                            self.log.logger.warning(f"第 {attempt+1} 次视觉识别超时")
                        else:
                            self.log.logger.warning(f"第 {attempt+1} 次视觉识别失败，code={visual_code}")
                    else:
                        self.log.logger.warning(f"第 {attempt+1} 次视觉识别失败")
                    
                    if attempt < max_attempts - 1:
                        self.log.logger.info("准备进行下一次识别...")
                        time.sleep(1)  # 等待 1 秒后重试
                
                # 如果检测到槽位为空，自动切换到下一个槽位
                if slot_empty_detected:
                    self.log.logger.info(f"槽位 {sbd} 已空，尝试切换到下一个槽位")
                    # 定义最大槽位数
                    max_slots = 4
                    # 切换到下一个槽位
                    next_slot = sbd + 1
                    if next_slot <= max_slots:
                        sbd = next_slot
                        self.log.logger.info(f"已切换到槽位 {sbd}")
                        # 更新识别点位
                        pickup_vpoint = pickup_vpoints.get(sbd, pickup_vpoints[1])
                        self.log.logger.info(f"新槽位的识别点位：{pickup_vpoint}")
                        # 重置标志
                        slot_empty_detected = False
                        # 不执行 number_grab += 1，直接 continue 到 while 循环开始
                        continue  # 重新执行 while 循环（number_grab 不变）
                    else:
                        self.log.logger.error(f"所有槽位 (1-{max_slots}) 都已空，任务失败")
                        return False
                pickup_point['x'] = pickup_point['x'] #- 36
                self.log.logger.info(f"HC放置位置x值: {pickup_point['x']}")
                
                # 缓存位限位：X 轴在 -1463.5 到 -1526.7 之间，Y 轴在 1541.8 到 1710.2 之间
                if 'pickup_point' in locals():
                    pickup_point['x'] = max(-1560, min(pickup_point['x'], -1477))
                    
                    # pickup_point['y'] = max(1541.8, min(pickup_point['y'], 1710.2))
                    # pickup_point['x'] = pickup_point['x'] - 40
                    pickup_point['z'] = pickup_point['z'] - 160
                    pickup_point['z'] = max(363.015, pickup_point['z'])

                else:
                    self.log.logger.warning("视觉识别失败，使用默认位置")
                self.log.logger.info(f"HC放置位置值: {pickup_point}")
                # # 先前往托盘中心位置识别点
                # self.log.logger.info(f"前往托盘中心位置识别点: {pallet_vpoint}")
                # success, error = self.robot.senCoordinates(
                #     pallet_vpoint,  # 目标点
                #     transition_height,  # 过渡高度
                #     speed,  # 速度
                #     60   # 超时
                # )
                # time.sleep(2)
                
                # 先前往托盘中心位置识别点
                self.log.logger.info(f"前往托盘中心位置识别点: {pallet_vpoint}")
                success, error = self.robot.senCoordinates(
                    pallet_vpoint,  # 目标点
                    transition_height,  # 过渡高度
                    speed,  # 速度
                    60   # 超时
                )
                if success:
                    success, error = self._wait_at_target(pallet_vpoint, "托盘识别点")
                time.sleep(2)
                
                # 步骤 1：识别成品托盘位置
                self.log.logger.info("识别成品托盘位置")
                pallet_result = None
                place_vpoint = pallet_vpoint.copy()
                # pallet_center = {"x": 1590, "y": 1290, "z": 0, "w": 0}  # 默认托盘中心位置
                max_attempts = 100
                placement_result = None
                无托盘次数 = 0  # pallet_code==1003 累计次数，超过5次判定为无可用放置托盘
                for attempt in range(max_attempts):
                    self.log.logger.info(f"第 {attempt+1} 次调用视觉模块识别放置位置")
                    pallet_result = self.control_visual("finishedPallet", {
                        "dev": "DC1",
                        "task": {}
                    })
                
                    # 检查托盘识别结果
                    if pallet_result and "data" in pallet_result:
                        pallet_data = pallet_result["data"]
                        pallet_code = pallet_data.get("code", 0)
                        
                        if pallet_data.get("result") == "pass" and pallet_code == 0:
                            self.log.logger.info("托盘识别成功")
                            if "point" in pallet_data:
                                pallet_center = {
                                    "x": pallet_data["point"][0],
                                    "y": pallet_data["point"][1],
                                    "z": pallet_data["point"][2],
                                    "w": pallet_data["point"][3] if len(pallet_data["point"]) > 3 else 0
                                }
                                self.log.logger.info(f"托盘中心位置：{pallet_center}")
                                break
                        elif pallet_code == 1001:
                            self.log.logger.error("托盘识别超时")
                        elif pallet_code == 1002:
                            self.log.logger.error("托盘偏移过大")
                        elif pallet_code == 1003:
                            无托盘次数 += 1
                            self.log.logger.error(f"无托盘，累计第 {无托盘次数} 次（pallet_code=1003）")
                            if 无托盘次数 > 5:
                                # 超过5次识别到无托盘：直接任务失败并报警1003（无可用放置托盘）
                                self.log.logger.error("❌ 超过5次识别到无托盘，任务失败")
                                self.ret_code = 1003
                                self.task_error_msg = "No placement pallet"
                                self._add_alarm("error", "1003", "No placement pallet",
                                    describe="无可用放置托盘",
                                    method="检查放置托盘状态，确认是否有空闲托盘",
                                    reason="托盘已被占用、托盘未配置或托盘故障")
                                return False
                        else:
                            self.log.logger.warning(f"托盘识别异常，code={pallet_code}，使用默认位置")
                    else:
                        self.log.logger.warning("托盘识别失败，使用默认位置")
                place_vpoint['y'] = place_vpoint['y'] -pallet_data["point"][0]
                place_vpoint['x'] = place_vpoint['x'] -pallet_data["point"][1]+30
                # 放置识别高度：R14 用 1790，其余（R15 等）用 1870
                place_vpoint['z'] = 1790 if endlocation == "R14" else 1870
                place_vpoint['w'] = place_vpoint['w'] -pallet_data["point"][3]
                
                
                # 先前往放置位置识别点
                self.log.logger.info(f"前往放置位置识别点: {place_vpoint}")
                success, error = self.robot.senCoordinates(
                    place_vpoint,  # 放置点
                    transition_height,  # 过渡高度
                    speed,  # 速度
                    60   # 超时
                )
                if success:
                    success, error = self._wait_at_target(place_vpoint, "放置识别点")
                time.sleep(2)
                
                # 调用视觉模块识别放置位置，最多尝试3次
                max_attempts = 3
                placement_result = None
                for attempt in range(max_attempts):
                    self.log.logger.info(f"第 {attempt+1} 次调用视觉模块识别放置位置")
                    placement_result = self.control_visual("finishedPlacement", {
                        'dev': 'DC1',
                        'task': {
                            "length": 1600,
                            "width": 1100,
                            "height": 400,
                            "diameter": 250  # 布捆直径，单位：mm
                        }
                    })

                    # 检查视觉识别结果（result / point / status / code）
                    #   result: pass/fail 识别成功失败
                    #   point:  放置位置的 x y z w（单位 mm / °）
                    #   status: 0 空托盘 / 1 半满 / 2 满托盘
                    #   code:   0 正常；1001、3001 识别超时；3002 托盘已满
                    placement_data = placement_result.get('data', {}) if placement_result else {}
                    placement_code = placement_data.get('code', 0)
                    placement_status = placement_data.get('status', 0)
                    if placement_code == 3002 or placement_status == 2:
                        # 托盘已满，无法继续放置：任务失败并报警1006（放置位置已满）
                        self.log.logger.error(f"❌ 放置托盘已满（code={placement_code}, status={placement_status}），任务失败")
                        self.ret_code = 1006
                        self.task_error_msg = "Placement position full"
                        self._add_alarm("error", "1006", "Placement position full",
                            describe="放置位置已满",
                            method="检查放置位置状态，确认是否需要清理",
                            reason="放置位置已满、物料堆积或位置故障")
                        return False
                    if placement_data.get('result') == 'pass':
                        self.log.logger.info(f"放置位置识别成功，status={placement_status}(0空托盘/1半满/2满托盘)")
                        if 'point' in placement_data:
                            point_data = placement_data['point']
                            # 使用 resolve_target_point 函数进行坐标转换
                            place_point = resolve_target_point(
                                photo_pos=place_vpoint,
                                cam_x=point_data[0] ,
                                cam_y=point_data[1] ,
                                cam_z=point_data[2] ,
                                cam_w=point_data[3] ,
                                target_u=0,
                                target_v=180,
                                target_w_base=place_vpoint['w']+270, #0
                                force_z=350,
                                tune_x=0.0,
                                tune_y=0.0
                            )
                            
                            self.log.logger.info(f"使用视觉识别点与视觉偏移后的放置位置: {place_point}")
                        break
                    elif placement_code in (1001, 3001):
                        self.log.logger.error(f"第 {attempt+1} 次放置位置识别超时，code={placement_code}")
                    else:
                        self.log.logger.warning(f"第 {attempt+1} 次放置位置识别失败，result={placement_data.get('result')}, code={placement_code}, status={placement_status}")
                    if attempt < max_attempts - 1:
                        self.log.logger.info("准备进行下一次识别...")
                        time.sleep(1)  # 等待1秒后重试
                place_point['y'] = place_point['y']  + dif_point
                place_point['z'] = place_point['z'] + 110
                place_point['z'] = max(376.396, place_point['z'])
                place_point1 = place_point.copy()
                # 根据成品托盘位置选择阈值
                threshold = 1772 if endlocation == "R14" else 1772
                self.log.logger.info(f"成品托盘 {endlocation} 对应的放置点 X 轴阈值: {threshold}, 当前 place_point['x']: {place_point['x']}")
                if place_point['x'] > threshold:
                    place_point['x'] = place_point['x'] -70
                    place_point['z'] = place_point['z'] +200
                else :
                    place_point['x'] = place_point['x'] +70
                    place_point['z'] = place_point['z'] +200
                
                # 如果所有尝试都失败，使用默认位置
                if not (placement_result and 'data' in placement_result and 'result' in placement_result['data'] and placement_result['data']['result'] == 'pass'):
                    self.log.logger.warning("放置位置识别失败，使用默认位置")

                # 夹取位置限位
                # pickup_point['z'] = max(pickup_min_height, min(pickup_point['z'], pickup_max_height))
                # pickup_point['x'] = max(pickup_min_xx, min(pickup_point['x'], pickup_max_xx))
                # pickup_point['y'] = max(pickup_min_yy, min(pickup_point['y'], pickup_max_yy))
                # # y值取1281、1616、1951、2292四个值，就近取值，避免胚布撞击挡板，导致移动失败
                # # 取值后续可以根据bufferpallet修改
                # valid_y_values = [1281, 1616, 1951, 2292]
                # current_y = pickup_point['y']
                # # 找到最接近的y值
                # closest_y = min(valid_y_values, key=lambda x: abs(x - current_y))
                # pickup_point['y'] = closest_y
                # self.log.logger.info(f"夹取点位的y坐标值为: {closest_y}")

                # # 夹取位置限位
                # place_point['z'] = max(place_min_height, min(place_point['z'], place_max_height))
                # place_point['x'] = max(place_min_xx, min(place_point['x'], place_max_xx))
                # place_point['y'] = max(place_min_yy, min(place_point['y'], place_max_yy))
                
                self.log.logger.info("执行胚布移动：从缓存托盘到产品托盘")
                
                # 启动机械臂，确保上一步的stopbutton不会影响当前动作
                self.log.logger.info("启动机械臂")
                links = []
                links.append({'State':True, 'typeID': "startButton"})
                self.robot.links = links
                self.robot.timeoutDetection(10)
                
            # 执行门字形移动，次数由count决定
                # self.log.logger.info(f"执行第 {i+1} 次胚布移动")

                # 步骤1：门字前往抓取点（先到z=1280的位置）
                pickup_point_z1280 = pickup_point.copy()
                pickup_point_z1280['z'] = 1280
                self.log.logger.info(f"前往抓取点（缓存托盘，z=1280）: {pickup_point_z1280}")
                success, error = self.robot.senCoordinates11(
                    # pickup_point_z1280,  # 抓取点（z=1280）
                    pickup_point,  # 抓取点（z=1280）
                    transition_height,  # 过渡高度
                    speed,  # 速度
                    60   # 超时
                )
                if success:
                    success, error = self._wait_at_target(pickup_point, "抓取点（z=1280）")
                if not success:
                    self.log.logger.error(f"前往抓取点（缓存托盘，z=1280）失败: {error}")
                    break
                # 步骤2：门字前往抓取点
                self.log.logger.info("直线移动到抓取点（缓存托盘）")
                success, error = self.robot.Straight_line_Motion(
                    pickup_point,  # 抓取点
                    speed,  # 速度
                    60   # 超时
                )
                if success:
                    success, error = self._wait_at_target(pickup_point, "抓取点（缓存托盘）")
            
                if not success:
                    self.log.logger.error(f"前往抓取点（缓存托盘）失败: {error}")
                    break

                # 步骤3：夹爪闭合
                self.log.logger.info("夹爪闭合")
                success, error = self.robot.gripperControl(9, 0, 10)  # 9是夹爪控制点，0表示闭合
                time.sleep(1)
                if not success:
                    self.log.logger.error(f"夹爪闭合失败: {error}")
                    break
                self.log.logger.info("夹取成功")
                # 物料管理：本卷已从缓存托盘槽位出库
                self._buffer_material_remove(sbd, self.H_date)

                # # 步骤4：先前往安全点
                # self.log.logger.info("直线移动到安全点（缓存托盘）")
                # success, error = self.robot.Straight_line_Motion(
                #     pickup_point_z1280,  # 抓取点（z=1280）
                #     speed,  # 速度
                #     60   # 超时
                # )
            
                # 步骤5：门字前往放置点
                self.log.logger.info("前往放置点（产品托盘）")
                success, error = self.robot.senCoordinates(
                    place_point,  # 放置点
                    transition_height,  # 过渡高度
                    speed,  # 速度
                    60   # 超时
                )
                if success:
                    success, error = self._wait_at_target(place_point, "放置点")
                success, error = self.robot.senCoordinates(
                    place_point1,  # 放置点
                    place_point['z'],
                    speed,  # 速度
                    60   # 超时
                )
                if success:
                    success, error = self._wait_at_target(place_point1, "放置点1")
                number_grab += 1
                if not success:
                    self.log.logger.error(f"前往放置点（产品托盘）失败: {error}")
                    break
            
                # 步骤6：夹爪打开
                self.log.logger.info("夹爪打开")
                success, error = self.robot.gripperControl(9, 1, 10)  # 9是夹爪控制点，1表示打开
                time.sleep(1)
                if not success:
                    self.log.logger.error(f"夹爪打开失败: {error}")
                    break
                # self.log.logger.info(f"放置成功，结束第{i+1}次胚布移动")
                # 等待移动完成
                time.sleep(2)  # 等待2秒，确保移动完全完成
                self.log.logger.info(f"前往中转点: {transit_point}")
                success, error = self.robot.senCoordinates(
                    transit_point,  # 中转点
                    transition_height,  # 过渡高度
                    speed,  # 速度
                    120   # 超时
                )
                if success:
                    success, error = self._wait_at_target(transit_point, "中转点")
        except Exception as e:
            self.log.logger.error(f"执行H_C任务时发生异常: {e}")
        finally:
            self.task_status += 1
            if getattr(self.single_action, 'soft_limit_abort', False) or self.ret_code != 0:
                # 软限位已终止任务 或 任务已标记失败(如1003无放置托盘/1006放置位置已满)：保持失败状态，不覆盖为成功
                self.act_status = 5
                self.arm_status = 2
            else:
                self.act_status = 4
                self.arm_status = 0
            self.CurrentStatus = "Idle"

            # 同步状态到peer服务器，确保23310和23311服务器的数据一致
            if self.peer:
                self.log.logger.info("同步任务状态到peer服务器")
                self.peer.task_status = self.task_status
                self.peer.act_status = self.act_status
                self.peer.arm_status = self.arm_status
                self.peer.CurrentStatus = self.CurrentStatus
                self.peer.ret_code = self.ret_code
                self.peer.task_error_msg = self.task_error_msg

            return True

    def H_H(self):
        # 缓存托盘槽位到缓存托盘槽位（同一缓存托盘内胚布换槽）
        self.executor.film.write_cmd('blocker_up', False)
        self.executor.film.write_cmd('blocker_down', False)
        time.sleep(2)
        self.executor.film.write_cmd('blocker_up', True) #降
        self.log.logger.info("夹爪打开")
        success, error = self.robot.gripperControl(9, 1, 10)  # 9是夹爪控制点，1表示打开
        time.sleep(1)
        if not success:
            self.log.logger.error(f"夹爪打开失败: {error}")
            return False
        self.over_task_status += 1
        self.act_status = 2
        self.arm_status = 1
        self.materialID = self.act_paremeter.get('materialID')
        self.count = self.act_paremeter.get('count')
        self.H_date = self.act_paremeter.get('startAddress', {})   # 取料侧地址（源槽位）
        self.HH_date = self.act_paremeter.get('endAddress', {})    # 放料侧地址（目标槽位）

        # 同步到peer服务器
        if self.peer:
            self.peer.over_task_status = self.over_task_status
            self.peer.act_status = self.act_status
            self.peer.arm_status = self.arm_status
            self.peer.materialID = self.materialID
            self.peer.count = self.count
            self.peer.H_date = self.H_date
            self.peer.HH_date = self.HH_date

        # 实际机械臂移动动作
        try:
            speed = config.get('SCARAServer', {}).get('speed', 30)
            transition_height = 1600
            buffer_pallet_vpoints = {'x': -1479, 'y': 1253, 'z': 1549.5, 'u': 0, 'v': 180, 'w': -181}
            transit_point = buffer_pallet_vpoints.copy()
            transit_point['w'] = -270

            # 槽位编号：取料=startAddress.buff，放料=endAddress.buff
            start_address = self.act_paremeter.get('startAddress', [])
            sbd_pickup = start_address[0].get('buff', 1) if start_address else 1
            end_address = self.act_paremeter.get('endAddress', [])
            sbd_place = end_address[0].get('buff', 1) if end_address else 1
            self.log.logger.info(f"H_H 取料槽位: {sbd_pickup}, 放料槽位: {sbd_place}")

            # 先前往中转点
            self.log.logger.info(f"前往中转点: {transit_point}")
            success, error = self.robot.senCoordinates(
                buffer_pallet_vpoints,  # 中转点
                transition_height,  # 过渡高度
                speed,  # 速度
                120  # 超时
            )
            if success:
                success, error = self._wait_at_target(buffer_pallet_vpoints, "缓存托盘中转点")

            if success:
                # 再前往视觉识别位置（使用直线运动）
                self.log.logger.info(f"前往视觉识别位置: {buffer_pallet_vpoints}")
                success, error = self.robot.Straight_line_Motion(
                    buffer_pallet_vpoints,  # 目标点
                    speed,  # 速度
                    30   # 超时
                )
                if success:
                    success, error = self._wait_at_target(buffer_pallet_vpoints, "缓存托盘识别点")
            time.sleep(2)

            # 步骤 1：识别缓存托盘位置（H_H 整个任务只识别一次，放料侧共用本次结果，不重复识别托盘）
            self.log.logger.info("识别缓存托盘位置")
            buffer_pallet_result = None
            buffer_pallet_vpoints1 = buffer_pallet_vpoints.copy()
            max_attempts = 100
            for attempt in range(max_attempts):
                self.log.logger.info(f"第 {attempt+1} 次调用视觉模块识别缓存托盘的位置")
                buffer_pallet_result = self.control_visual("bufferPallet", {
                    "dev": "DC1",
                    "task": {}
                })

                # 检查缓存托盘识别结果
                if buffer_pallet_result and "data" in buffer_pallet_result:
                    buffer_pallet_data = buffer_pallet_result["data"]
                    buffer_pallet_code = buffer_pallet_data.get("code", 0)

                    if buffer_pallet_data.get("result") == "pass" and buffer_pallet_code == 0:
                        self.log.logger.info("缓存托盘识别成功")
                        if "point" in buffer_pallet_data:
                            buffer_pallet_center = {
                                "x": buffer_pallet_data["point"][0],
                                "y": buffer_pallet_data["point"][1],
                                "z": buffer_pallet_data["point"][2],
                                "w": buffer_pallet_data["point"][3]
                            }
                            self.log.logger.info(f"缓存托盘中心位置：{buffer_pallet_center}")
                            break
                    elif buffer_pallet_code in [1001, 2001]:
                        self.log.logger.error("缓存托盘识别超时")
                    elif buffer_pallet_code == 2002:
                        self.log.logger.error("缓存托盘偏移过大")
                    else:
                        self.log.logger.warning(f"缓存托盘识别异常，code={buffer_pallet_code}，使用默认位置")
                else:
                    self.log.logger.warning("缓存托盘识别失败，使用默认位置")

            # 根据托盘识别结果调整槽位识别点（识别失败时保持默认位置，与H_C一致）
            if buffer_pallet_result and "data" in buffer_pallet_result and buffer_pallet_data.get("result") == "pass":
                buffer_pallet_vpoints1['y'] = buffer_pallet_vpoints['y'] - buffer_pallet_data["point"][1]
                buffer_pallet_vpoints1['x'] = buffer_pallet_vpoints['x'] + buffer_pallet_data["point"][0]
                buffer_pallet_vpoints1['w'] = buffer_pallet_vpoints['w'] - buffer_pallet_data["point"][3]

            # 同一托盘 → 取料/放料槽位网格共用本次识别结果（±170，与H_C抓取网格一致）
            pickup_vpoints = {
                1: {'x': buffer_pallet_vpoints1['x'], 'y': buffer_pallet_vpoints1['y'] + 3*170, 'z': 1701, 'u': buffer_pallet_vpoints1['u'], 'v': buffer_pallet_vpoints1['v'], 'w': buffer_pallet_vpoints1['w']},  # 1号槽位取料识别点
                2: {'x': buffer_pallet_vpoints1['x'], 'y': buffer_pallet_vpoints1['y'] + 170, 'z': 1701, 'u': buffer_pallet_vpoints1['u'], 'v': buffer_pallet_vpoints1['v'], 'w': buffer_pallet_vpoints1['w']},  # 2号槽位
                3: {'x': buffer_pallet_vpoints1['x'], 'y': buffer_pallet_vpoints1['y'] - 170, 'z': 1701, 'u': buffer_pallet_vpoints1['u'], 'v': buffer_pallet_vpoints1['v'], 'w': buffer_pallet_vpoints1['w']},  # 3号槽位取料识别点
                4: {'x': buffer_pallet_vpoints1['x'], 'y': buffer_pallet_vpoints1['y'] - 3*170, 'z': 1701, 'u': buffer_pallet_vpoints1['u'], 'v': buffer_pallet_vpoints1['v'], 'w': buffer_pallet_vpoints1['w']},  # 4号槽位取料识别点
            }
            place_vpoints = {
                1: {'x': buffer_pallet_vpoints1['x'], 'y': buffer_pallet_vpoints1['y'] + 3*170, 'z': 1701, 'u': buffer_pallet_vpoints1['u'], 'v': buffer_pallet_vpoints1['v'], 'w': buffer_pallet_vpoints1['w']},  # 1号槽位放置识别点
                2: {'x': buffer_pallet_vpoints1['x'], 'y': buffer_pallet_vpoints1['y'] + 170, 'z': 1701, 'u': buffer_pallet_vpoints1['u'], 'v': buffer_pallet_vpoints1['v'], 'w': buffer_pallet_vpoints1['w']},  # 2号槽位
                3: {'x': buffer_pallet_vpoints1['x'], 'y': buffer_pallet_vpoints1['y'] - 170, 'z': 1701, 'u': buffer_pallet_vpoints1['u'], 'v': buffer_pallet_vpoints1['v'], 'w': buffer_pallet_vpoints1['w']},  # 3号槽位放置识别点
                4: {'x': buffer_pallet_vpoints1['x'], 'y': buffer_pallet_vpoints1['y'] - 3*170, 'z': 1701, 'u': buffer_pallet_vpoints1['u'], 'v': buffer_pallet_vpoints1['v'], 'w': buffer_pallet_vpoints1['w']},  # 4号槽位放置识别点
            }
            self.log.logger.info(f"调整后的取料识别点位置：{pickup_vpoints}")
            self.log.logger.info(f"调整后的放置识别点位置：{place_vpoints}")

            number_grab = 0
            dif_point = 0
            grab_diameter = 0  # 本卷布卷直径（视觉识别，用于缓存托盘物料管理）
            while number_grab < self.count:
                # —— 取料侧：识别取料槽位胚布位置（bufferGrab，3次）——
                max_attempts = 3
                slot_empty_detected = False
                pickup_point = None
                for attempt in range(max_attempts):
                    pickup_vpoint = pickup_vpoints.get(sbd_pickup, pickup_vpoints[1])
                    self.log.logger.info(f"前往取料识别位置（槽位{sbd_pickup}）: {pickup_vpoint}")
                    success, error = self.robot.Straight_line_Motion(
                        pickup_vpoint,  # 目标点
                        speed,  # 速度
                        30   # 超时
                    )
                    if success:
                        success, error = self._wait_at_target(pickup_vpoint, "取料识别点")
                    time.sleep(2)
                    self.log.logger.info(f"第 {attempt+1} 次调用视觉模块识别取料槽位胚布位置")
                    visual_result = self.control_visual("bufferGrab", {
                        'dev': 'DC1',
                        'task': {
                            "length": 1600,
                            "width": 1100,
                            "height": 400
                        }
                    })

                    # 检查视觉识别结果
                    if visual_result and 'data' in visual_result:
                        visual_data = visual_result['data']
                        visual_code = visual_data.get('code', 0)

                        # 检查是否识别成功
                        if visual_data.get('result') == 'pass' and visual_code == 0:
                            self.log.logger.info("取料位置视觉识别成功")
                            if 'point' in visual_data:
                                point_data = visual_data['point']
                                # 使用 resolve_target_point 函数进行坐标转换
                                pickup_point = resolve_target_point(
                                    photo_pos=pickup_vpoint,
                                    cam_x=point_data[0],
                                    cam_y=point_data[1],
                                    cam_z=point_data[2],
                                    cam_w=point_data[3],
                                    target_u=0,
                                    target_v=180,
                                    target_w_base=pickup_vpoint['w']+270,
                                    force_z=602,
                                    tune_x=0.0,
                                    tune_y=0.0
                                )
                                if point_data[4] > 28:
                                    dif_point = point_data[4] - 28
                                elif point_data[4] < -28:
                                    dif_point = point_data[4] + 28
                                else:
                                    dif_point = 0
                                self.log.logger.info(f"使用视觉识别点与视觉偏移后的取料位置：{pickup_point}")
                            # 记录本卷布卷直径（用于缓存托盘物料管理）
                            grab_diameter = visual_data.get('diameter', 0)
                            break
                        elif visual_code in [5002]:  # 槽位已空
                            self.log.logger.warning(f"检测到槽位 {sbd_pickup} 已空 (code={visual_code})")
                            slot_empty_detected = True
                            break
                        elif visual_code in [1001, 5001]:  # 识别超时
                            self.log.logger.warning(f"第 {attempt+1} 次取料位置识别超时")
                        else:
                            self.log.logger.warning(f"第 {attempt+1} 次取料位置识别失败，code={visual_code}")
                    else:
                        self.log.logger.warning(f"第 {attempt+1} 次取料位置识别失败")

                    if attempt < max_attempts - 1:
                        self.log.logger.info("准备进行下一次识别...")
                        time.sleep(1)  # 等待 1 秒后重试

                # 检测到槽位为空，自动切换到下一个取料槽位
                if slot_empty_detected:
                    next_slot = sbd_pickup + 1
                    if next_slot <= 4:
                        sbd_pickup = next_slot
                        self.log.logger.info(f"已切换到取料槽位 {sbd_pickup}")
                        continue  # 重新执行 while 循环（number_grab 不变）
                    else:
                        self.log.logger.error(f"所有取料槽位 (1-4) 都已空，任务失败")
                        return False

                if pickup_point:
                    # 取料限位（H_C 同款）
                    pickup_point['x'] = max(-1560, min(pickup_point['x'], -1477))
                    pickup_point['z'] = pickup_point['z'] - 160
                    pickup_point['z'] = max(363.015, pickup_point['z'])
                    self.log.logger.info(f"应用限位后的取料位置: {pickup_point}")
                else:
                    self.log.logger.warning("取料位置识别失败，使用默认位置")

                # —— 放料侧：识别放料槽位放置位置（bufferPlacement，3次）——
                max_attempts = 3
                slot_full_detected = False
                place_point = None
                for attempt in range(max_attempts):
                    place_vpoint = place_vpoints.get(sbd_place, place_vpoints[1])
                    self.log.logger.info(f"前往放置识别位置（槽位{sbd_place}）: {place_vpoint}")
                    success, error = self.robot.Straight_line_Motion(
                        place_vpoint,  # 目标点
                        speed,  # 速度
                        30   # 超时
                    )
                    if success:
                        success, error = self._wait_at_target(place_vpoint, "放置识别点")
                    time.sleep(2)
                    self.log.logger.info(f"第 {attempt+1} 次调用视觉模块识别放料槽位放置位置")
                    placement_result = self.control_visual("bufferPlacement", {
                        'dev': 'DC1',
                        'task': {
                            "length": 1600,
                            "width": 1100,
                            "height": 400,
                            "diameter": 250  # 布捆直径，单位：mm
                        }
                    })

                    # 检查视觉识别结果
                    if placement_result and 'data' in placement_result:
                        placement_data = placement_result['data']
                        placement_code = placement_data.get('code', 0)

                        # 检查是否识别成功
                        if placement_data.get('result') == 'pass' and placement_code == 0:
                            self.log.logger.info("放置位置识别成功")
                            if 'point' in placement_data:
                                point_data = placement_data['point']
                                # 使用 resolve_target_point 函数进行坐标转换
                                place_point = resolve_target_point(
                                    photo_pos=place_vpoint,
                                    cam_x=point_data[0],
                                    cam_y=point_data[1],
                                    cam_z=point_data[2],
                                    cam_w=point_data[3],
                                    target_u=0,
                                    target_v=180,
                                    target_w_base=88,
                                    force_z=580,
                                    tune_x=0.0,
                                    tune_y=0.0
                                )
                            break
                        elif placement_code in [4002]:  # 槽位已满
                            self.log.logger.warning(f"检测到槽位 {sbd_place} 已满 (code={placement_code})")
                            slot_full_detected = True
                            break
                        elif placement_code in [1001, 4001]:  # 识别超时
                            self.log.logger.warning(f"第 {attempt+1} 次放置位置识别超时")
                        else:
                            self.log.logger.warning(f"第 {attempt+1} 次放置位置识别失败，code={placement_code}")
                    else:
                        self.log.logger.warning(f"第 {attempt+1} 次放置位置识别失败")

                    if attempt < max_attempts - 1:
                        self.log.logger.info("准备进行下一次识别...")
                        time.sleep(1)  # 等待 1 秒后重试

                # 检测到槽位已满，自动切换到下一个放料槽位（尚未夹取，切换安全）
                if slot_full_detected:
                    next_slot = sbd_place + 1
                    if next_slot <= 4:
                        sbd_place = next_slot
                        self.log.logger.info(f"已切换到放料槽位 {sbd_place}")
                        continue  # 重新执行 while 循环（number_grab 不变）
                    else:
                        self.log.logger.error(f"所有放料槽位 (1-4) 都已满，任务失败")
                        return False

                if place_point:
                    # 放置限位（L_H 同款）
                    place_point['z'] = place_point['z'] + 110
                    place_point['x'] = max(-1560, min(place_point['x'], -1477))
                    place_point['z'] = max(363.015, place_point['z'])
                    self.log.logger.info(f"使用视觉识别点与视觉偏移后的放置位置: {place_point}")
                else:
                    self.log.logger.warning("放置位置识别失败，使用默认位置")

                # —— 移动序列（H_C 同款）——
                # 启动机械臂，确保上一步的stopbutton不会影响当前动作
                self.log.logger.info("启动机械臂")
                links = []
                links.append({'State':True, 'typeID': "startButton"})
                self.robot.links = links
                self.robot.timeoutDetection(10)

                # 步骤1：门字前往抓取点
                self.log.logger.info(f"门字前往抓取点（缓存托盘）: {pickup_point}")
                success, error = self.robot.senCoordinates11(
                    pickup_point,  # 抓取点
                    transition_height,  # 过渡高度
                    speed,  # 速度
                    60   # 超时
                )
                if success:
                    success, error = self._wait_at_target(pickup_point, "抓取点（缓存托盘）")
                if not success:
                    self.log.logger.error(f"前往抓取点（缓存托盘）失败: {error}")
                    break

                # 步骤2：直线移动到抓取点
                self.log.logger.info("直线移动到抓取点（缓存托盘）")
                success, error = self.robot.Straight_line_Motion(
                    pickup_point,  # 抓取点
                    speed,  # 速度
                    60   # 超时
                )
                if success:
                    success, error = self._wait_at_target(pickup_point, "抓取点（缓存托盘）")
                if not success:
                    self.log.logger.error(f"直线移动到抓取点（缓存托盘）失败: {error}")
                    break

                # 步骤3：夹爪闭合
                self.log.logger.info("夹爪闭合")
                success, error = self.robot.gripperControl(9, 0, 10)  # 9是夹爪控制点，0表示闭合
                time.sleep(1)
                if not success:
                    self.log.logger.error(f"夹爪闭合失败: {error}")
                    break
                self.log.logger.info("夹取成功")
                # 物料管理：本卷已从取料槽位出库
                self._buffer_material_remove(sbd_pickup, self.H_date)

                # 步骤4：门字前往放置点
                self.log.logger.info(f"门字前往放置点（缓存托盘槽位{sbd_place}）: {place_point}")
                success, error = self.robot.senCoordinates(
                    place_point,  # 放置点
                    transition_height,  # 过渡高度
                    speed,  # 速度
                    60   # 超时
                )
                if success:
                    success, error = self._wait_at_target(place_point, "放置点")
                if not success:
                    self.log.logger.error(f"前往放置点（缓存托盘）失败: {error}")
                    break

                # 步骤5：直线移动到放置点
                self.log.logger.info("直线移动到放置点（缓存托盘）")
                success, error = self.robot.Straight_line_Motion(
                    place_point,  # 放置点
                    speed,  # 速度
                    30   # 超时
                )
                if success:
                    success, error = self._wait_at_target(place_point, "放置点（缓存托盘）")
                if not success:
                    self.log.logger.error(f"直线移动到放置点（缓存托盘）失败: {error}")
                    break

                # 步骤6：夹爪打开
                self.log.logger.info("夹爪打开")
                success, error = self.robot.gripperControl(9, 1, 10)  # 9是夹爪控制点，1表示打开
                time.sleep(1)
                if not success:
                    self.log.logger.error(f"夹爪打开失败: {error}")
                    break

                # 物料管理：本卷已放入放料槽位，记录物料ID与直径
                self._buffer_material_add(sbd_place, grab_diameter, self.HH_date)

                # 等待移动完成
                time.sleep(2)  # 等待2秒，确保移动完全完成
                self.log.logger.info(f"前往中转点: {transit_point}")
                success, error = self.robot.senCoordinates(
                    transit_point,  # 中转点
                    transition_height,  # 过渡高度
                    speed,  # 速度
                    120   # 超时
                )
                if success:
                    success, error = self._wait_at_target(transit_point, "中转点")
                number_grab += 1
                self.log.logger.info(f"H_H 第 {number_grab}/{self.count} 卷搬运完成")
        except Exception as e:
            self.log.logger.error(f"执行H_H任务时发生异常: {e}")
        finally:
            self.task_status += 1
            if getattr(self.single_action, 'soft_limit_abort', False) or self.ret_code != 0:
                # 软限位已终止任务 或 任务已标记失败：保持失败状态，不覆盖为成功
                self.act_status = 5
                self.arm_status = 2
            else:
                self.act_status = 4
                self.arm_status = 0
            self.CurrentStatus = "Idle"

            # 同步状态到peer服务器，确保23310和23311服务器的数据一致
            if self.peer:
                self.log.logger.info("同步任务状态到peer服务器")
                self.peer.task_status = self.task_status
                self.peer.act_status = self.act_status
                self.peer.arm_status = self.arm_status
                self.peer.CurrentStatus = self.CurrentStatus
                self.peer.ret_code = self.ret_code
                self.peer.task_error_msg = self.task_error_msg

            return True

    def bundle(self, pvc_length,roll_dia):
        """测试BUNDLE流程中的机械臂移动和翻转部分"""
        try:
            return self._bundle_impl(pvc_length, roll_dia)
        except Exception as e:
            self.log.logger.error(f"❌ bundle 异常: {e}", exc_info=True)
            self.task_error_msg = f"Bundle exception: {str(e)}"
            self._add_alarm("error", "1032", "Task exception",
                describe=f"Bundle exception: {str(e)[:200]}",
                method="Check logs for detailed error",
                reason="Exception during bundle execution")
            return False

    def _bundle_impl(self, pvc_length, roll_dia):
        """bundle 实际实现（由 bundle 包装，提供异常捕获）"""
        self.log.logger.info("开始测试BUNDLE流程中的机械臂移动和翻转部分")

        # 捆扎动作开始前检查捆扎机故障状态 D81 (0:正常 1:故障)
        try:
            if self.plc and self.plc.get_signal('strapping_fault') == 1:
                self.log.logger.warning("⚠️ 捆扎动作开始前检测到捆扎机故障 D81=1，自动执行清除告警")
                self._auto_clear_plc_alarm(reason="捆扎前检测到捆扎机故障D81=1")
                time.sleep(0.5)
                if self.plc.get_signal('strapping_fault') == 1:
                    self.log.logger.error("❌ 清除告警后捆扎机故障 D81 仍为1，捆扎可能无法动作，请现场检查捆扎机")
                else:
                    self.log.logger.info("✅ 捆扎机故障已清除 (D81=0)，继续捆扎流程")
        except Exception as e:
            self.log.logger.error(f"❌ 捆扎前 D81 故障检查异常: {e}")

        self.log.logger.info("夹爪打开")
        success, error = self.robot.gripperControl(9, 1, 10)  # 9是夹爪控制点，1表示打开
        if not success:
            self.log.logger.error(f"夹爪打开失败: {error}")
            self.task_error_msg = f"Gripper open failed: {error}"
            return False
        # 从卷膜机抓取布卷
        self.log.logger.info("从卷膜机抓取布卷")
        self.executor.film.write_cmd('blocker_up', False) 
        self.executor.film.write_cmd('blocker_down', False) 
        time.sleep(2)
        self.executor.film.write_cmd('blocker_up', True) #降
        time.sleep(0.5) # 等待阻挡器完全下降 (重要防撞)
        
        # 捆扎机扎带状态检测
        strap_empty = self.executor.plc.get_signal('strap_empty_alarm')
        # if strap_empty == 1:
        # if self.executor.plc.get_signal('strap_empty_alarm') == 1:
        #     self.log.logger.error("❌ 缺捆扎带，无法执行捆扎动作")
        #     # time.sleep(99999999)
        #     return False
        
        # 夹取位置限位
        length = int(pvc_length)
        #kzlength =2/3length
        kzlength = length*2/3
        tray_bottom_height = 560  # 无物料的托盘底板最高点（单位：mm）
        film_winder_min_height = tray_bottom_height + 50  # 最低限位：托盘底板最高点+5CM
        film_winder_max_height = 1700  # 最高限位：离地高度+170CM(1700)
        film_winder_min_xx = -500  # 最低限位：托盘中心-330MM
        film_winder_max_xx = 310  # 最高限位：托盘中心+480MM
        film_winder_min_yy = -2740  # 最低限位：托盘中心-140MM
        film_winder_max_yy = -2170  # 最高限位：托盘中心+430MM

        # 默认位置，当视觉识别失败时使用
        # film_winder_point = {'x': 275, 'y': -2650, 'z': 602, 'u': 0, 'v': 180, 'w': 0}
        
        # 捆扎机位置
        # bundling_machine_point = {'x': 264, 'y': -2650, 'z': 870, 'u': 0, 'v': 180, 'w': 0}
        bundling_machine_point = {'x': 264-50, 'y': -2650, 'z': 950, 'u': 0, 'v': 180, 'w': -180}
        bundling_machine_pointl = bundling_machine_point.copy() 
        bundling_machine_pointr = bundling_machine_pointl.copy()
        # bundling_machine_pointl['y'] = bundling_machine_pointl['y'] + 644
        # bundling_machine_pointr['y'] = bundling_machine_pointr['y'] + 644
        #捆扎机总距离
        bundling_distance = 1450#1365
        
        # 视觉识别点位
        
        # film_winder_vpoint = {'x': -202, 'y': -2728, 'z': 1650, 'u': 0, 'v': 180, 'w': -267}
        film_winder_vpoint = {'x': -202, 'y': -1678, 'z': 1650, 'u': 0, 'v': 180, 'w': -270}
        # film_winder_vpoint = {'x': -252, 'y': -2728, 'z': 1650, 'u': 0, 'v': 180, 'w': -267}
        kunzha_vpoint_L = {'x': 260, 'y': -2382, 'z': 843+50, 'u': 0, 'v': 180, 'w': -178}
        kunzha_vpoint_R = {'x': 260, 'y': -2958, 'z': 843+50, 'u': 0, 'v': 180, 'w': 0}
        # 速度
        speed = config.get('SCARAServer', {}).get('speed', 30)
        
        # 布卷长度
        film_length = 0
        film_diameter = 0
        diameter = 0
            
        # 过渡高度
        transition_height = 1650

        # 前往视觉识别取料位置
        self.log.logger.info(f"前往视觉识别取料位置: {film_winder_vpoint}")
        success, error = self.robot.senCoordinates11(
            film_winder_vpoint,  # 目标点
            transition_height,  # 过渡高度
            speed,  # 速度
            120  # 超时
        )
        if success:
            success, error = self._wait_at_target(film_winder_vpoint, "布卷识别点")
        time.sleep(1)
        # 调用视觉模块识别流水线胚布位置，最多尝试3次
        max_attempts = 3
        visual_result = None
        for attempt in range(max_attempts):
            self.log.logger.info(f"第 {attempt+1} 次调用视觉模块识别流水线胚布位置")
            visual_result = self.control_visual("conveyorGrab", {
                'dev': 'DC1',
                'task': {
                    "length": 1600,
                    "width": 1100,
                    "height": 400
                }
            })

            # 检查视觉识别是否成功
            if visual_result and 'data' in visual_result and 'result' in visual_result['data'] and visual_result['data']['result'] == 'pass':
                self.log.logger.info("视觉识别成功")
                if 'point' in visual_result['data']:
                    point_data = visual_result['data']['point']
                    # 使用 resolve_target_point 函数进行坐标转换
                    film_winder_point = resolve_target_point(
                        photo_pos=film_winder_vpoint,
                        cam_x=point_data[0] ,
                        cam_y=point_data[1] ,
                        cam_z=point_data[2] ,
                        cam_w=point_data[3] ,
                        target_u=0,
                        target_v=180,
                        target_w_base=film_winder_vpoint['w'] +270 - 180,
                        force_z=1000,
                        tune_x=0.0,
                        tune_y=0.0
                    )
                    self.log.logger.info(f"使用坐标转换后的取料位置：{film_winder_point}")
                if 'diameter' in visual_result['data']:
                    film_diameter = visual_result['data']['diameter']
                    diameter = film_diameter/2
                film_winder_point['z']  = 536 + diameter
                film_winder_point['z'] = max(590.089, film_winder_point['z'])
                break
            else:
                self.log.logger.warning(f"第 {attempt+1} 次视觉识别失败")
                if attempt < max_attempts - 1:
                    self.log.logger.info("准备进行下一次识别...")
            time.sleep(0.2)  # 等待 0.2 秒后重试
        film_winder_point['x'] = 194  # 流水线抓取线固定x：同站点1/2，消除视觉x波动     
        self.log.logger.info(f"视觉识别到的半径：{diameter}")
        # 如果所有尝试都失败，使用默认位置
        if not (visual_result and 'data' in visual_result and 'result' in visual_result['data'] and visual_result['data']['result'] == 'pass'):
            self.log.logger.error("❌ 3次视觉识别均失败，bundle 流程终止")
            self.task_error_msg = "Vision recognition failed 3 times in bundle"
            self._add_alarm("error", "1009", "Vision recognition failed",
                describe="Vision recognition failed 3 times in bundle",
                method="Check camera and vision software",
                reason="Camera offline or vision algorithm error")
            return False
        # 前往视觉识别取料位置
        self.log.logger.info(f"前往视觉识别捆扎右位置: {kunzha_vpoint_R}")
        success, error = self.robot.senCoordinates(
            kunzha_vpoint_R,  # 目标点
            1300,  # 过渡高度
            speed,  # 速度
            120  # 超时
        )
        if success:
            success, error = self._wait_at_target(kunzha_vpoint_R, "捆扎识别点R")
        time.sleep(1)
        # 调用视觉模块识别 PVC 管端面和捆扎点，最多尝试 3 次
        max_attempts_pvc = 3
        pvc_visual_result = None
        for attempt_pvc in range(max_attempts_pvc):
            self.log.logger.info(f"第 {attempt_pvc+1} 次调用视觉模块识别 PVC 管端面和捆扎点")
            pvc_visual_result = self.control_visual("bundlingPVC", {
                'dev': 'DC1',
                'task': {
                    "diameter": roll_dia  # PVC 管直径，单位：mm
                }
            })
            
            # 检查视觉识别是否成功
            if pvc_visual_result and 'data' in pvc_visual_result:
                pvc_data_R = pvc_visual_result['data']
                pvc_code_R = pvc_data_R.get('code', 0)
                
                # 检查是否识别成功
                if pvc_data_R.get('result') == 'pass' and pvc_code_R == 0:
                    self.log.logger.info("PVC 管端面识别成功")
                    
                    # 获取 PVC 管端面坐标（上边缘中心点）
                    if 'endPoint' in pvc_data_R:
                        end_point_data_R = pvc_data_R['endPoint']
                        self.log.logger.info(f"PVC 管端面坐标：{end_point_data_R}")
                    
                    # 获取布捆接触点坐标（下边缘中心点）
                    if 'contactPoint' in pvc_data_R:
                        contact_point_data_R = pvc_data_R['contactPoint']
                        self.log.logger.info(f"布捆接触点坐标：{contact_point_data_R}")
                    
                    # 识别成功，跳出循环
                    break
                elif pvc_code_R in [1001, 1002]:
                    self.log.logger.warning(f"第 {attempt_pvc+1} 次 PVC 管识别失败，code={pvc_code_R}")
                else:
                    self.log.logger.warning(f"第 {attempt_pvc+1} 次 PVC 管识别异常，code={pvc_code_R}")
            else:
                self.log.logger.warning(f"第 {attempt_pvc+1} 次 PVC 管识别失败")

            if attempt_pvc < max_attempts_pvc - 1:
                self.log.logger.info("准备进行下一次识别...")
                time.sleep(1)
        # 检查PVC右侧识别是否成功
        if not (pvc_visual_result and 'data' in pvc_visual_result and pvc_visual_result['data'].get('result') == 'pass'):
            self.log.logger.error("❌ PVC右侧3次识别均失败，bundle 流程终止")
            self.task_error_msg = "PVC right side vision recognition failed 3 times"
            self._add_alarm("error", "1009", "Vision recognition failed",
                describe="PVC right side vision recognition failed 3 times",
                method="Check camera and PVC tube position",
                reason="Camera offline or PVC tube not in view")
            return False
        #前往视觉识别取料位置
        self.log.logger.info(f"前往视觉识别捆扎左位置: {kunzha_vpoint_L}")
        success, error = self.robot.senCoordinates11(
            kunzha_vpoint_L,  # 目标点
            1300,  # 过渡高度
            speed,  # 速度
            120  # 超时
        )
        if success:
            success, error = self._wait_at_target(kunzha_vpoint_L, "捆扎识别点L")
        time.sleep(1)
        # 调用视觉模块识别 PVC 管端面和捆扎点，最多尝试 3 次
        max_attempts_pvc = 3
        pvc_visual_result = None
        for attempt_pvc in range(max_attempts_pvc):
            self.log.logger.info(f"第 {attempt_pvc+1} 次调用视觉模块识别 PVC 管端面和捆扎点")
            pvc_visual_result = self.control_visual("bundlingPVC", {
                'dev': 'DC1',
                'task': {
                    "diameter": roll_dia  # PVC 管直径，单位：mm
                }
            })
            
            # 检查视觉识别是否成功
            if pvc_visual_result and 'data' in pvc_visual_result:
                pvc_data_L = pvc_visual_result['data']
                pvc_code_L = pvc_data_L.get('code', 0)
                
                # 检查是否识别成功
                if pvc_data_L.get('result') == 'pass' and pvc_code_L == 0:
                    self.log.logger.info("PVC 管端面识别成功")
                    
                    # 获取 PVC 管端面坐标（上边缘中心点）
                    if 'endPoint' in pvc_data_L:
                        end_point_data_L = pvc_data_L['endPoint']
                        self.log.logger.info(f"PVC 管端面坐标：{end_point_data_L}")
                    
                    # 获取布捆接触点坐标（下边缘中心点）
                    if 'contactPoint' in pvc_data_L:
                        contact_point_data_L = pvc_data_L['contactPoint']
                        self.log.logger.info(f"布捆接触点坐标：{contact_point_data_L}")
                    
                    # 识别成功，跳出循环
                    break
                elif pvc_code_L in [1001, 1002]:
                    self.log.logger.warning(f"第 {attempt_pvc+1} 次 PVC 管识别失败，code={pvc_code_L}")
                else:
                    self.log.logger.warning(f"第 {attempt_pvc+1} 次 PVC 管识别异常，code={pvc_code_L}")
            else:
                self.log.logger.warning(f"第 {attempt_pvc+1} 次 PVC 管识别失败")
            
            if attempt_pvc < max_attempts_pvc - 1:
                self.log.logger.info("准备进行下一次识别...")
                time.sleep(1)

        # 检查PVC左侧识别是否成功
        if not (pvc_visual_result and 'data' in pvc_visual_result and pvc_visual_result['data'].get('result') == 'pass'):
            self.log.logger.error("❌ PVC左侧3次识别均失败，bundle 流程终止")
            self.task_error_msg = "PVC left side vision recognition failed 3 times"
            self._add_alarm("error", "1009", "Vision recognition failed",
                describe="PVC left side vision recognition failed 3 times",
                method="Check camera and PVC tube position",
                reason="Camera offline or PVC tube not in view")
            return False

        # strappointl_data = visual_result['data']['StrapPointL']
        # bundling_machine_pointl['z'] = film_winder_vpoint['z'] - strappointl_data[2] + tray_bottom_height +100 if len(strappointl_data) > 2 else bundling_machine_pointl['z']  #870左右
        # bundling_machine_pointl['x'] = bundling_machine_point['x'] - strappointl_data[1] if len(strappointl_data) > 1 else bundling_machine_pointl['x']  #270左右
        self.log.logger.info(f"视觉识别到的捆扎左位置：bundling_machine_pointl['y']= {bundling_machine_pointl['y']} + {film_winder_point['y']} - {kunzha_vpoint_L['y']} + {end_point_data_L['y']} - {550} + {bundling_distance}")
        bundling_machine_pointl['y'] = bundling_machine_pointl['y'] -(-film_winder_point['y']+ kunzha_vpoint_L['y'] - end_point_data_L['y'] +550) + bundling_distance  +((contact_point_data_L['y'] -end_point_data_L['y'] )*1.04)*2/3
        tb_200 = (-film_winder_point['y']+ kunzha_vpoint_L['y'] - contact_point_data_L['y'] +550) - 500
        if tb_200 > 420:
            self.log.logger.warning(f"tb_200={tb_200} 超过上限420，按420取值")
            tb_200 = 420
        self.tb_200 = tb_200  # 保存到实例，供LH任务pickup_vpoint使用
        self.log.logger.info(f"视觉识别到的捆扎左位置：tb_200={tb_200}")
        HC_xq = (-film_winder_point['y']+ kunzha_vpoint_L['y'] - end_point_data_L['y'] +550)

        # bundling_machine_pointl['y'] = bundling_machine_pointl['y'] +bundling_distance+ strappointl_data[0]*1.04 +kzlength
        self.log.logger.info(f"使用视觉识别点与视觉偏移后的捆扎位置: {bundling_machine_pointl}")
        # strappointr_data = visual_result['data']['StrapPointR']
        # bundling_machine_pointr['z'] = film_winder_vpoint['z'] - strappointr_data[2] + tray_bottom_height +100 if len(strappointr_data) > 2 else bundling_machine_pointr['z']  #870左右
        # bundling_machine_pointr['x'] = bundling_machine_point['x'] - strappointr_data[1] if len(strappointr_data) > 1 else bundling_machine_pointr['x']  #270左右
        # bundling_machine_pointr['y'] = bundling_machine_pointr['y'] +bundling_distance- strappointr_data[0]*1.04+50 +kzlength
        self.log.logger.info(f"视觉识别到的捆扎右位置：bundling_machine_pointr['y']= {bundling_machine_pointr['y']} - {film_winder_point['y']} + {kunzha_vpoint_R['y']} + {end_point_data_R['y']} - {550} + {bundling_distance}")
        bundling_machine_pointr['y'] = bundling_machine_pointr['y'] -(film_winder_point['y']- kunzha_vpoint_R['y'] - end_point_data_R['y'] +550) + bundling_distance  +((contact_point_data_R['y'] - end_point_data_R['y'] )*1.04 )*2/3
        self.log.logger.info(f"使用视觉识别点与视觉偏移后的捆扎位置: {bundling_machine_pointr}")
        self.log.logger.info(f"移动到布卷位置: {film_winder_point}")
        success, error = self.robot.senCoordinates11(
            film_winder_point,  # 目标点
            1300,
            speed,  # 速度
            60   # 超时
        )
        if success:
            success, error = self._wait_at_target(film_winder_point, "布卷位置")
        if success:
            self.log.logger.info("到达布卷位置")
        else:
            self.log.logger.error(f"移动到布卷位置失败: {error}")
            self.task_error_msg = f"Move to fabric roll position failed: {error}"
            return False
        # 夹爪闭合
        self.log.logger.info("夹爪闭合")
        success, error = self.robot.gripperControl(9, 0, 10)  # 9是夹爪控制点，0表示闭合
        time.sleep(1.5)
        if success:
            self.log.logger.info("夹取成功")
            # # 执行门字移动：从布卷位置到捆扎机预置位置
            # self.log.logger.info(f"移动到捆扎机预置位置: {bundling_machine_point}")
            # success, error = self.robot.Straight_line_Motion(
            #     bundling_machine_point,  # 目标点
            #     speed,  # 速度
            #     60   # 超时
            # )
            # if success:
            #     success, error = self._wait_at_target(bundling_machine_point, "捆扎机预置位置")
            # if success:
            #     self.log.logger.info("到达捆扎机预置位置")
            # else:
            #     self.log.logger.error(f"移动到捆扎机预置位置失败: {error}")
            #     self.task_error_msg = f"Move to bundling machine preset position failed: {error}"
            #     return False
            speedlow = 30    
            # 试机执行是要考虑挡板的位置，不能直接移动到捆扎机位置，要先移动到过渡高度
            bundling_machine_pointl2 = bundling_machine_pointl.copy()
            bundling_machine_pointl2['x'] = 177
            # bundling_machine_pointl2['z'] = 888
            bundling_machine_pointl2['z'] = 780 + diameter
            self.log.logger.info(f"移动到过渡高度: {bundling_machine_pointl2['z']}")
            bundling_machine_pointl2['y'] = bundling_machine_pointl['y'] + 200
            
            # film_diameter大于260时跳过布卷进深动作
            if film_diameter <= 260:
                self.log.logger.info(f"布卷进深")
                success, error = self.robot.senCoordinates(
                    bundling_machine_pointl2,  # 目标点
                    bundling_machine_pointl2['z'],
                    speedlow,  # 速度
                    30   # 超时
                )
                if success:
                    success, error = self._wait_at_target(bundling_machine_pointl2, "捆扎机进深位置")
            
            
                bundling_machine_pointl1 = bundling_machine_pointl.copy()
                # bundling_machine_pointl1['z'] = bundling_machine_pointl['z'] -  95 - diameter #195
                bundling_machine_pointl1['z']  = 775 -10
                bundling_machine_pointl1['x'] = 295
                success, error = self.robot.senCoordinates(
                    bundling_machine_pointl1,  # 目标点
                    bundling_machine_pointl2['z'],
                    speedlow,  # 速度
                    60   # 超时
                )
                if success:
                    success, error = self._wait_at_target(bundling_machine_pointl1, "捆扎机左侧位置")
            else:
                self.log.logger.info(f"film_diameter={film_diameter} > 270，跳过布卷进深动作") 
                bundling_machine_pointl1 = bundling_machine_pointl.copy()
                bundling_machine_pointl1['z']  = bundling_machine_pointl2['z'] + 30 +20 + 20 +20
                bundling_machine_pointl1['x'] = 177
                success, error = self.robot.senCoordinates(
                    bundling_machine_pointl1,  # 目标点
                    bundling_machine_pointl1['z'],
                    speedlow,  # 速度
                    60   # 超时
                )
                if success:
                    success, error = self._wait_at_target(bundling_machine_pointl1, "捆扎机左侧位置")
                    bundling_machine_pointl1['x'] = 295
                    bundling_machine_pointl1['z']  = 775 -10 
            # 左侧 2 次捆扎循环（集成 PLC 控制）
            for i in range(2):
                self.log.logger.info(f"🔄 [左侧 Bundling] 第 {i+1}/2 次...")
                
                # 1. 移动到捆扎位置
                self.log.logger.info(f"移动到左侧捆扎位置 {i+1}")
                success, error = self.robot.Straight_line_Motion(
                    bundling_machine_pointl1,  # 目标点
                    speedlow,  # 速度
                    30   # 超时
                )
                if success:
                    success, error = self._wait_at_target(bundling_machine_pointl1, "捆扎机左侧捆扎位置")
                if not success:
                    self.log.logger.error(f"移动到捆扎位置失败：{error}")
                    self.task_error_msg = f"Move to left bundling position failed: {error}"
                    return False
                
                # 2. PLC 捆扎控制
                self.log.logger.info(f"触发 PLC 捆扎信号...")
                if self.executor and self.executor.plc:
                    # 预检：残留1先写2复位，避免小概率不动作
                    self._plc_precheck_stale_trigger('strapping_ctrl', "左侧捆扎")
                    # 触发捆扎信号 (strapping_ctrl = 1)
                    self.executor.plc.write_cmd('strapping_ctrl', 1)
                    time.sleep(2)  # 保持 2 秒
                    self.executor.plc.write_cmd('strapping_ctrl', 2)
                    self.log.logger.info("✅ 捆扎动作完成")
                    time.sleep(2) 
                else:
                    self.log.logger.warning("PLC 未连接，跳过捆扎和进带动作")
                    time.sleep(17.0)  # 模拟延时
                
                # 4. 回位等待
                
                self.log.logger.info(f"布卷回位等待进带")
                success, error = self.robot.Straight_line_Motion(
                    bundling_machine_pointl,  # 目标点
                    speedlow,  # 速度
                    30   # 超时
                )
                if success:
                    success, error = self._wait_at_target(bundling_machine_pointl, "捆扎机左侧捆扎位置")
                if self.executor and self.executor.plc:
                    # 3. PLC 进带控制
                    self.log.logger.info(f"   -> 触发 PLC 进带信号...")
                    # 预检：残留1先写2复位，避免小概率不动作
                    self._plc_precheck_stale_trigger('feeding_strap_ctrl', "左侧进带")
                    self.executor.plc.write_cmd('feeding_strap_ctrl', 1)
                    time.sleep(2.0)  # 进带 2 秒
                    self.executor.plc.write_cmd('feeding_strap_ctrl', 2)
                    self.log.logger.info("✅ 进带动作完成")
                    # time.sleep(2.0)
                if not success:
                    self.log.logger.error(f"回位失败：{error}")
                    self.task_error_msg = f"Left bundling return position failed: {error}"
                    return False
                time.sleep(0.1)

            self.log.logger.info(f"布卷回位，准备回退")
            success, error = self.robot.Straight_line_Motion(
                bundling_machine_pointl,  # 目标点
                speedlow,  # 速度
                30   # 超时
            )
            if success:
                success, error = self._wait_at_target(bundling_machine_pointl, "捆扎机左侧捆扎位置")


            if success:
                self.log.logger.info("将布卷移动到捆扎机成功")
            else:
                self.log.logger.error(f"将布卷移动到捆扎机失败: {error}")
                self.task_error_msg = f"Move roll to bundling machine failed: {error}"
                return False
        else:
            self.log.logger.error(f"夹取失败: {error}")
            self.task_error_msg = f"Gripper close failed: {error}"
            return False

        time.sleep(1)

        # 跳过PLC相关代码，直接测试机械臂翻转部分
        self.log.logger.info(f"捆扎结束，布卷回退")
        success, error = self.robot.Straight_line_Motion(
            bundling_machine_point,  # 目标点
            speed,  # 速度
            30   # 超时
        )
        if success:
            success, error = self._wait_at_target(bundling_machine_point, "布卷回退位置")
        if success:
            self.log.logger.info("布卷回退成功")
        else:
            self.log.logger.error(f"布卷回退失败: {error}")
            self.task_error_msg = f"Roll retreat failed: {error}"
            return False
        # 把布卷夹起来，抬高后旋转180度
        # 先抬高到过渡高度
        elevated_point = {'x': bundling_machine_point['x'], 'y': bundling_machine_point['y'], 'z': transition_height, 'u': 0, 'v': 180, 'w': bundling_machine_point['w']}
        self.log.logger.info(f"抬高布卷到过渡高度: {elevated_point}")
        success, error = self.robot.Straight_line_Motion(
            elevated_point,  # 目标点
            speed,  # 速度
            30   # 超时
        )
        if success:
            success, error = self._wait_at_target(elevated_point, "布卷抬高位置")
        
        if success:
            self.log.logger.info("布卷抬高成功")
            # 旋转180度后的位置
            rotated_point = {'x': bundling_machine_point['x'], 'y': bundling_machine_point['y'], 'z': transition_height, 'u': 0, 'v': 180, 'w': bundling_machine_point['w'] + 180}
            # 确保旋转角度在180°以内
            if rotated_point['w'] > 180:
                rotated_point['w'] -= 360
            elif rotated_point['w'] < -180:
                rotated_point['w'] += 360
            
            # 执行旋转动作 - 使用Straight_line_Motion方法
            self.log.logger.info(f"旋转布卷180度到位置: {rotated_point}")
            success, error = self.robot.Straight_line_Motion(
                rotated_point,  # 目标点
                speed,  # 速度
                30   # 超时
            )
            if success:
                success, error = self._wait_at_target(rotated_point, "布卷旋转位置")
            if success:
                self.log.logger.info("布卷旋转180度成功")
            else:
                self.log.logger.error(f"布卷旋转失败: {error}")
                self.task_error_msg = f"Roll rotate 180 failed: {error}"
                return False
        else:
            self.log.logger.error(f"布卷抬高失败: {error}")
            self.task_error_msg = f"Roll lift failed: {error}"
            return False
        # time.sleep(1)

        # 进带完成后放回去
        self.log.logger.info("进带完成，将布卷放回捆扎机")
        # 创建带有旋转后w值的目标点
        return_point = {'x': bundling_machine_point['x'], 'y': bundling_machine_point['y'], 'z': bundling_machine_point['z'], 'u': 0, 'v': 180, 'w': rotated_point['w']}
        return_point1 = {'x': bundling_machine_pointr['x'], 'y': bundling_machine_pointr['y'], 'z': bundling_machine_pointr['z'], 'u': 0, 'v': 180, 'w': rotated_point['w']}
        # # 执行两段直线移动：从当前位置到捆扎位置
        # self.log.logger.info(f"将布卷放回捆扎机预置位置: {return_point}")
        # success, error = self.robot.Straight_line_Motion(
        #     return_point,  # 目标点
        #     speed,  # 速度
        #     60   # 超时
        # )
        # if success:
        #     success, error = self._wait_at_target(return_point, "捆扎机预置位置")
        # if success:
        #     self.log.logger.info("到达捆扎机预置位置")
        # else:
        #     self.log.logger.error(f"移动到捆扎机预置位置失败: {error}")
        #     self.task_error_msg = f"Move to bundling machine preset position failed: {error}"
        #     return False
        # 布卷进深目标点（无论是否跳过动作都需要定义）
        return_point2 = return_point1.copy()
        return_point2['x'] = 177
        # return_point2['z'] = 888
        return_point2['z'] = 780 + diameter
        self.log.logger.info(f"移动到过渡高度: {return_point2['z']}")
        return_point2['y'] = return_point1['y']+200
        
        # film_diameter大于260时跳过布卷进深动作
        if film_diameter <= 260:
            self.log.logger.info(f"布卷进深")
            success, error = self.robot.senCoordinates(
                return_point2,  # 目标点
                return_point2['z'],
                speedlow,  # 速度
                60   # 超时
            )
            if success:
                success, error = self._wait_at_target(return_point2, "布卷进深位置")

            bundling_machine_pointr1 = return_point1.copy()
            # bundling_machine_pointr1['z'] = bundling_machine_pointr['z'] - 105 - diameter #200
            bundling_machine_pointr1['z']  = 775-5
            bundling_machine_pointr1['x'] = 300
            success, error = self.robot.senCoordinates(
                bundling_machine_pointr1,  # 目标点
                return_point2['z'],
                speedlow,  # 速度
                60   # 超时
            )
            if success:
                success, error = self._wait_at_target(bundling_machine_pointr1, "捆扎机右侧位置")
        else:
            self.log.logger.info(f"film_diameter={film_diameter} > 270，跳过布卷进深动作")
            bundling_machine_pointr1 = return_point1.copy()
            bundling_machine_pointr1['z']  = return_point2['z'] + 30 + 20 + 20 +10
            bundling_machine_pointr1['x'] = 177
            success, error = self.robot.senCoordinates(
                bundling_machine_pointr1,  # 目标点
                bundling_machine_pointr1['z'],
                speedlow,  # 速度
                60   # 超时
            )
            if success:
                success, error = self._wait_at_target(bundling_machine_pointr1, "捆扎机右侧位置")
                bundling_machine_pointr1['x'] = 300
                bundling_machine_pointr1['z']  = 775-5
        # 右侧 2 次捆扎循环（集成 PLC 控制）
        for i in range(2):
            self.log.logger.info(f"🔄 [右侧 Bundling] 第 {i+1}/2 次...")
            
            # 1. 移动到捆扎位置
            self.log.logger.info(f"移动到右侧捆扎位置 {i+1}")
            success, error = self.robot.Straight_line_Motion(
                bundling_machine_pointr1,  # 目标点
                speedlow,  # 速度
                30   # 超时
            )
            if success:
                success, error = self._wait_at_target(bundling_machine_pointr1, "捆扎机右侧捆扎位置")
            if not success:
                self.log.logger.error(f"移动到捆扎位置失败：{error}")
                self.task_error_msg = f"Move to right bundling position failed: {error}"
                return False
            
            # 2. PLC 捆扎控制
            self.log.logger.info(f"触发 PLC 捆扎信号...")
            if self.executor and self.executor.plc:
                # 预检：残留1先写2复位，避免小概率不动作
                self._plc_precheck_stale_trigger('strapping_ctrl', "右侧捆扎")
                # 触发捆扎信号 (strapping_ctrl = 1)
                self.executor.plc.write_cmd('strapping_ctrl', 1)
                time.sleep(2)  # 保持 2 秒
                self.executor.plc.write_cmd('strapping_ctrl', 2)
                self.log.logger.info("✅ 捆扎动作完成")
                time.sleep(2)
                # time.sleep(5)
                
            else:
                self.log.logger.warning("PLC 未连接，跳过捆扎和进带动作")
                time.sleep(17.0)  # 模拟延时
            
            # 4. 回位等待
            
            self.log.logger.info(f"布卷回位等待进带")
            success, error = self.robot.Straight_line_Motion(
                return_point1,  # 目标点
                speedlow,  # 速度
                30   # 超时
            )
            if success:
                success, error = self._wait_at_target(return_point1, "布卷进深位置")
            if self.executor and self.executor.plc:
                # 3. PLC 进带控制
                self.log.logger.info(f"   -> 触发 PLC 进带信号...")
                # 预检：残留1先写2复位，避免小概率不动作
                self._plc_precheck_stale_trigger('feeding_strap_ctrl', "右侧进带")
                self.executor.plc.write_cmd('feeding_strap_ctrl', 1)
                time.sleep(2.0)  # 进带 2 秒
                self.executor.plc.write_cmd('feeding_strap_ctrl', 2)
                self.log.logger.info("✅ 进带动作完成")
            if not success:
                self.log.logger.error(f"回位失败：{error}")
                self.task_error_msg = f"Right bundling return position failed: {error}"
                return False
            # time.sleep(2)
        self.log.logger.info(f"布卷回位，准备回退")
        success, error = self.robot.Straight_line_Motion(
            return_point1,  # 目标点
            speedlow,  # 速度
            30   # 超时
        )
        if success:
            success, error = self._wait_at_target(return_point1, "布卷进深位置")

        if success:
            self.log.logger.info("布卷进深成功")
        else:
            self.log.logger.error(f"布卷进深失败: {error}")
            self.task_error_msg = f"Roll advance failed: {error}"
            return False
        
        # time.sleep(2)
        self.log.logger.info(f"捆扎结束，布卷回退")
        success, error = self.robot.Straight_line_Motion(
            return_point,  # 目标点
            speed,  # 速度
            60   # 超时
        )
        if success:
            success, error = self._wait_at_target(return_point, "布卷回退位置")
        if success:
            self.log.logger.info("布卷回退成功")
        else:
            self.log.logger.error(f"布卷回退失败: {error}")
            self.task_error_msg = f"Roll retreat after bundling failed: {error}"
            return False

        film_winder_point1 = film_winder_point.copy()
        film_winder_point1['x'] = film_winder_point['x'] -50-70
        film_winder_point1['y'] = film_winder_point['y'] +tb_200
        film_winder_point1['w'] = return_point1['w'] -2
        # 执行门字移动：从捆扎机到贴标机
        self.log.logger.info(f"移动至贴标位: {film_winder_point1}")
        success, error = self.robot.senCoordinates11(
            film_winder_point1,  # 目标点
            return_point['z'],
            speedlow,  # 速度
            60  # 超时
        )
        if success:
            success, error = self._wait_at_target(film_winder_point1, "贴标位")
        if success:
            self.log.logger.info("移动至贴标位成功")
        else:
            self.log.logger.error(f"移动至贴标位失败: {error}")
            self.task_error_msg = f"Move to labeling position failed: {error}"
            return False

        self.log.logger.info("夹爪打开")
        success, error = self.robot.gripperControl(9, 1, 10)  # 9是夹爪控制点，1表示打开
        time.sleep(2)
        if not success:
            self.log.logger.error(f"夹爪打开失败: {error}")
            self.task_error_msg = f"Gripper open failed at labeling position: {error}"
            return False
        film_winder_point2 = film_winder_point1.copy()
        film_winder_point2['z'] = transition_height
        self.log.logger.info("BUNDLE流程中的机械臂移动和翻转部分测试完成")
        self.log.logger.info(f"移动至原位: {film_winder_point2}")
        success, error = self.robot.Straight_line_Motion(
            film_winder_point2,  # 目标点
            speed,  # 速度
            60  # 超时
        )
        if success:
            success, error = self._wait_at_target(film_winder_point2, "原位")
        if success:
            self.log.logger.info("移动至原位成功")
        else:
            self.log.logger.error(f"移动至原位失败: {error}")
            self.task_error_msg = f"Move to home position failed: {error}"
            return False
        # self.film_machine.write_cmd('blocker_up', False) 
        # self.film_machine.write_cmd('blocker_down', False) 
        # time.sleep(2)
        # self.film_machine.write_cmd('blocker_down', True) #升
        self.executor.film.write_cmd('blocker_up', False) 
        self.executor.film.write_cmd('blocker_down', False) 
        time.sleep(1)
        self.executor.film.write_cmd('blocker_down', True) #降
        # pickup_point_z1280 = {'x': -527, 'y': -2628, 'z': 611, 'u': -180, 'v': 0, 'w': 0}
        pickup_point_z1280 = {'x': -400, 'y': -2628, 'z': 611, 'u': -180, 'v': 0, 'w': -180}
        success, error = self.robot.senCoordinates11(
            pickup_point_z1280,  # 抓取点（z=1280）
            1547,  # 过渡高度
            speed,  # 速度
            60   # 超时
        )
        if success:
            success, error = self._wait_at_target(pickup_point_z1280, "抓取点（z=1280）")
        pickup_point_z12801 = {'x': -527, 'y': -2628, 'z': 611, 'u': -180, 'v': 0, 'w': -180}
        pickup_point_z12801['x'] = 90 - film_diameter  #194 - film_diameter 
        self.robot.Straight_line_Motion(
            pickup_point_z12801,  # 抓取点（z=1280）
            speed,  # 速度
            60   # 超时
        )
        self._wait_at_target(pickup_point_z12801, "抓取点（z=1280）")
        self.log.logger.info("BUNDLE流程全部执行完成")
        return True

def main():

    hardware = initialize_hardware()
    class DummyConfigLoaderMain:
        def __init__(self): self._config_data = {}
        def get(self, key, default=None): return default
            
    drivers = {
        'plc': hardware['plc'], 'film': hardware['film'],
        'scara': hardware['scara'], 'robot': hardware['scara'],
        'printer': hardware['printer'],
        'single_action': hardware['single_action'], 'set_link': hardware['set_link']
    }
    executor = ProcessExecutor(drivers, DummyConfigLoaderMain(), status_callback)
    executor.start()
    
    # 从配置文件加载PLC配置
    # PLC_HOST = config['plc']['host']
    # PLC_PORT = config['plc']['port']
    
    # # 创建两个独立的PLC连接实例，plc可能是单通道通信，后续根据需要调整，可以依据视觉模块建立单服务器独立连接
    # s_plc = PLCConnect(PLC_HOST, PLC_PORT)
    #s_plc.start()
    #s_plc.writeSingleRegister(address=0x106B,value=1)
    
    # c_plc = PLCConnect(PLC_HOST, PLC_PORT)
    #c_plc.start()    
    #c_plc.writeSingleRegister(address=0x106B,value=1)
    
    # 从配置文件加载服务器配置
    STATUS_HOST = config['servers']['status']['host']
    STATUS_PORT = config['servers']['status']['port']
    
    CONTROL_HOST = config['servers']['control']['host']
    CONTROL_PORT = config['servers']['control']['port']

    # 创建服务器实例，每个使用自己的 PLC 连接
    # 只在一个服务器实例中初始化视觉模块，避免端口冲突
    sserver = FabricPackagingBusinessServer(STATUS_HOST, STATUS_PORT, executor=executor, init_visual=True)
    cserver = FabricPackagingBusinessServer(CONTROL_HOST, CONTROL_PORT, executor=executor, init_visual=False)
    
    # 相互引用，实现数据共享
    sserver.peer = cserver
    cserver.peer = sserver
    
    # 共享视觉模块实例
    cserver.visual_connect = sserver.visual_connect
    
    # 启动服务器
    sserver.start()
    cserver.start()
    input(1)
    # 保持主线程运行
    while True:
        time.sleep(1)

if __name__ == "__main__":
    try:
        main()
    except Exception as e:
        print("Main Error:" + str(e.args))
