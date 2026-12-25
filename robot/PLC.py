import threading
import time
import logging
from logging import handlers
import os
import queue
import struct
import socket
import sys
import traceback
from datetime import datetime
try:
    from pymodbus.client import ModbusTcpClient
    import pymodbus
    LIB_VERSION = pymodbus.__version__
except ImportError:
    print("Warning: pymodbus not installed. Install with: pip install pymodbus")
    ModbusTcpClient = None
    LIB_VERSION = "Unknown"

# =================================================================================
# 1. modbus地址映射
# =================================================================================
EMBRYO_SIGNAL_MAP = {
    # -----------------------------------------------------------------------------
    # 1. 系统状态 (D0 - D9)
    # -----------------------------------------------------------------------------
    'system_work_status': {'addr': 4096, 'd_reg': 'D0', 'type': 'R',  'desc': '工作状态 0:待机 1:工作 2:急停 3:故障'},
    'version_major':      {'addr': 4097, 'd_reg': 'D1', 'type': 'R',  'desc': '主版本号 (破坏性变更)'},
    'version_minor':      {'addr': 4098, 'd_reg': 'D2', 'type': 'R',  'desc': '次版本号 (功能新增)'},
    'version_revision':   {'addr': 4099, 'd_reg': 'D3', 'type': 'R',  'desc': '修订号 (Bug修复)'},

    'heartbeat_sec':      {'addr': 4100, 'd_reg': 'D4', 'type': 'RW', 'desc': '上位机心跳(秒)'},
    'comm_time_sec':      {'addr': 4100, 'd_reg': 'D4', 'type': 'R',  'desc': '通信时间：秒 (0~59)'},
    'comm_time_min':      {'addr': 4101, 'd_reg': 'D5', 'type': 'R',  'desc': '通信时间：分 (0~59)'},
    'comm_time_hour':     {'addr': 4102, 'd_reg': 'D6', 'type': 'R',  'desc': '通信时间：时 (0~23)'},
    'comm_time_day':      {'addr': 4103, 'd_reg': 'D7', 'type': 'R',  'desc': '通信时间：日 (1~31)'},
    'comm_time_month':    {'addr': 4104, 'd_reg': 'D8', 'type': 'R',  'desc': '通信时间：月 (1~12)'},
    'comm_time_year':     {'addr': 4105, 'd_reg': 'D9', 'type': 'R',  'desc': '通信时间：年 (2000~2099)'},

    # -----------------------------------------------------------------------------
    # 2. 历史故障 (D10 - D19)
    # -----------------------------------------------------------------------------
    'history_fault_1':    {'addr': 4106, 'd_reg': 'D10', 'type': 'R', 'desc': '历史故障代码1 (最新)'},
    'history_fault_2':    {'addr': 4107, 'd_reg': 'D11', 'type': 'R', 'desc': '历史故障代码2'},
    'history_fault_3':    {'addr': 4108, 'd_reg': 'D12', 'type': 'R', 'desc': '历史故障代码3'},
    'history_fault_4':    {'addr': 4109, 'd_reg': 'D13', 'type': 'R', 'desc': '历史故障代码4'},
    'history_fault_5':    {'addr': 4110, 'd_reg': 'D14', 'type': 'R', 'desc': '历史故障代码5'},
    'history_fault_6':    {'addr': 4111, 'd_reg': 'D15', 'type': 'R', 'desc': '历史故障代码6'},
    'history_fault_7':    {'addr': 4112, 'd_reg': 'D16', 'type': 'R', 'desc': '历史故障代码7'},
    'history_fault_8':    {'addr': 4113, 'd_reg': 'D17', 'type': 'R', 'desc': '历史故障代码8'},
    'history_fault_9':    {'addr': 4114, 'd_reg': 'D18', 'type': 'R', 'desc': '历史故障代码9'},
    'history_fault_10':   {'addr': 4115, 'd_reg': 'D19', 'type': 'R', 'desc': '历史故障代码10 (最早)'},

    # -----------------------------------------------------------------------------
    # 3. 安全逻辑 (D30 - D34) & 三色灯 (D35 - D38) & 补光灯 (D39 - D43)
    # -----------------------------------------------------------------------------
    # D20-D29 保留D28布卷在位屏蔽D25贴标屏蔽
    'estop_trigger':      {'addr': 4126, 'd_reg': 'D30', 'type': 'R',  'desc': '急停按钮触发状态 0:未触发 1:触发'},
    'estop_status':       {'addr': 4127, 'd_reg': 'D31', 'type': 'R',  'desc': '急停状态 0:正常 1:急停中(需上位机复位)'},
    'radar_trigger':      {'addr': 4128, 'd_reg': 'D32', 'type': 'R',  'desc': '闯入雷达触发状态 0:未触发 1:触发'},
    'intrusion_status':   {'addr': 4129, 'd_reg': 'D33', 'type': 'R',  'desc': '闯入状态 0:正常 1:闯入中(需上位机复位)'},
    'clear_alarm_cmd':    {'addr': 4130, 'd_reg': 'D34', 'type': 'RW', 'desc': '清除告警 1:清除 2:PLC清除完成'},
    
    'light_green_ctrl':   {'addr': 4131, 'd_reg': 'D35', 'type': 'RW', 'desc': '绿灯控制 0:灭 1:常亮 2:闪烁'},
    'light_yellow_ctrl':  {'addr': 4132, 'd_reg': 'D36', 'type': 'RW', 'desc': '黄灯控制 0:灭 1:常亮 2:闪烁'},
    'light_red_ctrl':     {'addr': 4133, 'd_reg': 'D37', 'type': 'RW', 'desc': '红灯控制 0:灭 1:常亮 2:闪烁'},
    'light_buzzer_ctrl':  {'addr': 4134, 'd_reg': 'D38', 'type': 'RW', 'desc': '蜂鸣器控制 0:不响 1:快响 2:慢响'},
    
    'fill_light_1':       {'addr': 4135, 'd_reg': 'D39', 'type': 'RW', 'desc': '补光灯1 0:不亮 1:常亮'},
    'fill_light_2':       {'addr': 4136, 'd_reg': 'D40', 'type': 'RW', 'desc': '补光灯2 0:不亮 1:常亮'},
    'fill_light_3':       {'addr': 4137, 'd_reg': 'D41', 'type': 'RW', 'desc': '补光灯3 0:不亮 1:常亮'},
    'fill_light_4':       {'addr': 4138, 'd_reg': 'D42', 'type': 'RW', 'desc': '补光灯4 0:不亮 1:常亮'},
    'fill_light_5':       {'addr': 4139, 'd_reg': 'D43', 'type': 'RW', 'desc': '补光灯5 0:不亮 1:常亮'},
    
    'area1_entry_ctrl':   {'addr': 4140, 'd_reg': 'D44', 'type': 'RW', 'desc': '区域1进入控制 1:设备进入(屏蔽围栏检测)'},

    # -----------------------------------------------------------------------------
    # 4. 上料升降台 (D55 - D67)
    # -----------------------------------------------------------------------------
    # D45-D54 保留
    'loading_machine_status': {'addr': 4151, 'd_reg': 'D55', 'type': 'R',  'desc': '上料机状态 0:正常 1:告警'},
    'roll_in_pos_sensor':     {'addr': 4152, 'd_reg': 'D56', 'type': 'R',  'desc': '布卷在位光电 0:不在位 1:在位'},
    'roll_out_pos_sensor':    {'addr': 4153, 'd_reg': 'D57', 'type': 'R',  'desc': '布卷出料光电 0:不在位 1:在位'},
    'roll_exist_status':      {'addr': 4154, 'd_reg': 'D58', 'type': 'R',  'desc': '布卷在位状态 0:不在位 1:在位'},
    
    'lift_loading_ctrl':      {'addr': 4155, 'd_reg': 'D59', 'type': 'RW', 'desc': '举升上料控制 1:举升到上料位 2:完成'},
    'start_loading_ctrl':     {'addr': 4156, 'd_reg': 'D60', 'type': 'RW', 'desc': '启动进料 1:启动 2:进料完成(自动回原点)'},
    'loading_height_set':     {'addr': 4157, 'd_reg': 'D61', 'type': 'RW', 'desc': '上料高度设置(mm)'},
    
    'loading_err_code':       {'addr': 4158, 'd_reg': 'D62', 'type': 'R',  'desc': '上料机异常代码 1:进料超时 2:升降限位 3:升降超时 4:驱动异常'},
    'loading_driver_err_1':   {'addr': 4159, 'd_reg': 'D63', 'type': 'R',  'desc': '上料机驱动故障1'},
    'loading_driver_err_2':   {'addr': 4160, 'd_reg': 'D64', 'type': 'R',  'desc': '上料机驱动故障2'},
    'loading_driver_err_3':   {'addr': 4161, 'd_reg': 'D65', 'type': 'R',  'desc': '上料机驱动故障3'},
    'loading_driver_err_4':   {'addr': 4162, 'd_reg': 'D66', 'type': 'R',  'desc': '上料机驱动故障4'},
    'loading_driver_err_5':   {'addr': 4163, 'd_reg': 'D67', 'type': 'R',  'desc': '上料机驱动故障5'},

    # -----------------------------------------------------------------------------
    # 5. 捆扎机 (D77 - D81)
    # -----------------------------------------------------------------------------
    # D68-D76 保留
    'strapping_status':   {'addr': 4173, 'd_reg': 'D77', 'type': 'R',  'desc': '捆扎机状态 0:正常 1:告警'},
    'strapping_ctrl':     {'addr': 4174, 'd_reg': 'D78', 'type': 'RW', 'desc': '捆扎控制 1:捆扎 2:完成(自动复位)'},
    'feeding_strap_ctrl': {'addr': 4175, 'd_reg': 'D79', 'type': 'RW', 'desc': '进带控制 1:进带 2:完成(自动复位)'},
    'strap_empty_alarm':  {'addr': 4176, 'd_reg': 'D80', 'type': 'R',  'desc': '缺捆扎带 0:正常 1:缺料'},
    'strapping_fault':    {'addr': 4177, 'd_reg': 'D81', 'type': 'R',  'desc': '捆扎机故障 0:正常 1:故障'},

    # -----------------------------------------------------------------------------
    # 6. 贴标机 (D87 - D96)
    # -----------------------------------------------------------------------------
    # D82-D86 保留
    'labeling_status':    {'addr': 4183, 'd_reg': 'D87', 'type': 'R',  'desc': '贴标机状态 0:正常 1:告警'},
    'labeling_receive_ctrl':{'addr': 4184, 'd_reg': 'D88', 'type': 'RW', 'desc': '接标台接标 1:准备接标'},
    'labeling_apply_ctrl':  {'addr': 4185, 'd_reg': 'D89', 'type': 'RW', 'desc': '贴标控制 1:控制贴标 (PLC控制后自动复位，未复位=贴标失败)'},
    'labeling_height_set':  {'addr': 4186, 'd_reg': 'D90', 'type': 'RW', 'desc': '贴标高度(mm) 0~200'},
    'labeling_err_code':    {'addr': 4187, 'd_reg': 'D91', 'type': 'R',  'desc': '贴标机故障 1:标签检测失败 2:驱动器异常 3:贴标气缸控制超时'},
    
    'labeling_driver_err_1':{'addr': 4188, 'd_reg': 'D92', 'type': 'R',  'desc': '贴标驱动故障1'},
    'labeling_driver_err_2':{'addr': 4189, 'd_reg': 'D93', 'type': 'R',  'desc': '贴标驱动故障2'},
    'labeling_driver_err_3':{'addr': 4190, 'd_reg': 'D94', 'type': 'R',  'desc': '贴标驱动故障3'},
    'labeling_driver_err_4':{'addr': 4191, 'd_reg': 'D95', 'type': 'R',  'desc': '贴标驱动故障4'},
    'labeling_driver_err_5':{'addr': 4192, 'd_reg': 'D96', 'type': 'R',  'desc': '贴标驱动故障5'},

    # -----------------------------------------------------------------------------
    # 7. 系统设置 (D107 - D113)
    # -----------------------------------------------------------------------------
    # D97-D106 保留
    'time_calib_ctrl':    {'addr': 4203, 'd_reg': 'D107', 'type': 'RW', 'desc': '时间校准 1:校准 (完成后自动复位)'},
    'calib_time_year':    {'addr': 4204, 'd_reg': 'D108', 'type': 'RW', 'desc': '校准时间：年'},
    'calib_time_month':   {'addr': 4205, 'd_reg': 'D109', 'type': 'RW', 'desc': '校准时间：月'},
    'calib_time_day':     {'addr': 4206, 'd_reg': 'D110', 'type': 'RW', 'desc': '校准时间：日'},
    'calib_time_hour':    {'addr': 4207, 'd_reg': 'D111', 'type': 'RW', 'desc': '校准时间：时'},
    'calib_time_min':     {'addr': 4208, 'd_reg': 'D112', 'type': 'RW', 'desc': '校准时间：分'},
    'calib_time_sec':     {'addr': 4209, 'd_reg': 'D113', 'type': 'RW', 'desc': '校准时间：秒'},

    # -----------------------------------------------------------------------------
    # 8. 棒芯上料架 (D124 - D129)
    # -----------------------------------------------------------------------------
    # D114-D123 保留
    'rod_comp_status':    {'addr': 4220, 'd_reg': 'D124', 'type': 'R',   'desc': '抽棒芯组件状态 0:正常 1:告警'},
    'rod_sensor_1':       {'addr': 4221, 'd_reg': 'D125', 'type': 'R',   'desc': '管料架1号光电 0:在位 1:不在位'},
    'rod_sensor_2':       {'addr': 4222, 'd_reg': 'D126', 'type': 'R',   'desc': '管料架2号光电 0:在位 1:不在位'},
    'rod_sensor_3':       {'addr': 4223, 'd_reg': 'D127', 'type': 'R',   'desc': '管料架3号光电 0:在位 1:不在位'},
    'rod_gripper_1':      {'addr': 4224, 'd_reg': 'D128', 'type': 'RW',  'desc': '管料架1号夹爪 1:闭合'},
    'rod_gripper_3':      {'addr': 4225, 'd_reg': 'D129', 'type': 'RW',  'desc': '管料架3号夹爪 1:闭合'},

    # -----------------------------------------------------------------------------
    # 9. 胚布上料架与抽棒芯控制 (D130 - D141)
    # -----------------------------------------------------------------------------
    'rack_sensor_1':      {'addr': 4226, 'd_reg': 'D130', 'type': 'R',   'desc': '胚布架1号光电 0:在位 1:不在位'},
    'rack_sensor_3':      {'addr': 4227, 'd_reg': 'D131', 'type': 'R',   'desc': '胚布架3号光电 0:在位 1:不在位'},
    'rack_gripper_3':     {'addr': 4228, 'd_reg': 'D132', 'type': 'RW',  'desc': '胚布架3号夹爪 1:闭合'},
    'rack_gripper_1':     {'addr': 4229, 'd_reg': 'D133', 'type': 'RW',  'desc': '胚布架1号夹爪 1:闭合'},
    'pvc_gripper_ctrl':   {'addr': 4230, 'd_reg': 'D134', 'type': 'RW',  'desc': 'PVC压紧夹爪 1:闭合压紧'},
    'rack_lift_ctrl':     {'addr': 4231, 'd_reg': 'D135', 'type': 'RW',  'desc': '胚布架顶布控制 1:顶升'},
    'air_deflate_ctrl':   {'addr': 4232, 'd_reg': 'D136', 'type': 'RW',  'desc': '气涨棒放气(胚布架) 1:放气'},
    'air_inflate_ctrl':   {'addr': 4233, 'd_reg': 'D137', 'type': 'RW',  'desc': '气涨棒充气(管料架) 1:充气'},
    'weighing_ctrl':      {'addr': 4234, 'd_reg': 'D138', 'type': 'RW',  'desc': '称重控制 1:开始称重 2:完成'},
    'weighing_value':     {'addr': 4235, 'd_reg': 'D139', 'type': 'R',   'desc': '称重数值(kg)'},
    'tare_ctrl':          {'addr': 4236, 'd_reg': 'D140', 'type': 'RW',  'desc': '去皮控制 1:去皮'},
    
    'rod_fault_code':     {'addr': 4237, 'd_reg': 'D141', 'type': 'R',   'desc': '抽棒芯故障代码 1:通信异常 3:称重超限'},

    # -----------------------------------------------------------------------------
    # 保留位 (D142 - D151)
    # -----------------------------------------------------------------------------
    # 'reserved_142' ... 'reserved_151'
}

# 配置常量
LOG_DIR = 'logs'
PLC_IP_DEFAULT = "127.0.0.1"
PLC_PORT_DEFAULT = 502

# =================================================================================
# 日志封装类 
# =================================================================================
class Logger(object):
    # 级别映射字典
    level_relations = {
        'debug': logging.DEBUG,
        'info': logging.INFO,
        'warning': logging.WARNING,
        'error': logging.ERROR,
        'crit': logging.CRITICAL
    }

    def __init__(self, filename, level='info', when='D', backCount=7, fmt='【%(asctime)s】[%(levelname)s] %(message)s'):
        self.logger = logging.getLogger(filename)
        
        # 设置格式
        format_str = logging.Formatter(fmt)
        # 根据字典映射设置级别
        self.logger.setLevel(self.level_relations.get(level))
        
        
        if not self.logger.handlers:
            # 1. 屏幕输出
            sh = logging.StreamHandler()
            sh.setFormatter(format_str)
            
            # 2. 文件写入 (按天分割，保留7天)
            th = handlers.TimedRotatingFileHandler(
                filename=filename,
                when=when,
                backupCount=backCount,
                encoding='utf-8'
            )
            th.setFormatter(format_str)
            
            self.logger.addHandler(sh)
            self.logger.addHandler(th)
def loginit():
    """
    初始化日志系统 (适配 Logger 类)
    """
    # 1. 确定日志目录 
    basedir = os.path.abspath(os.path.dirname(__file__))
    log_path = os.path.join(basedir, 'PLCLogs')
    
    if not os.path.exists(log_path):
        os.makedirs(log_path)
    
    # 2. 生成带时间戳的文件名

    timestamp = datetime.now().strftime('%Y-%m-%d') 
    log_filename = f'PLC_{timestamp}.log'
    log_filepath = os.path.join(log_path, log_filename)
    
    # 3. 实例化 Logger 类并返回

    return Logger(log_filepath, level='info')
# =================================================================================
# 2. PLC 连接驱动类 (Driver Class)
# =================================================================================
class PLCConnect(threading.Thread):
    def __init__(self, st_host="127.0.0.1", n_port=502):
        threading.Thread.__init__(self, name="PLCConnect")
        self.lock = threading.Lock()
        
        # 初始化自定义 Logger 类
        _log_instance = loginit()
        self.log = _log_instance.logger 
        self.log.info(f"PLC驱动模块启动 - 目标IP: {st_host}:{n_port}")
        
        self.st_host = st_host
        self.n_port = n_port
        self.slave_id = 1
        
        self.slave_arg_name = 'slave' 
        
        self.client = None
        self.connected = False
        self.keep_running = True
        
        # 数据缓存
        self.holding_registers = {} 
        self.write_queue = queue.Queue() 

        # 启动独立的发送线程
        self.sendthread = threading.Thread(target=self.Sender, name='PLCSender', daemon=True)
        self.sendthread.start()
        
        # 心跳相关
        self.last_heartbeat_time = time.time()
        self.heartbeat_val = 0

        addrs = [v['addr'] for v in EMBRYO_SIGNAL_MAP.values()]
        if addrs:
            self.start_addr = min(addrs) # 4096 (D0)
            self.end_addr = max(addrs)   # 4237 (D141)
            # 计算总跨度，比如 142 个
            self.total_read_count = self.end_addr - self.start_addr + 1
            self.log.info(f"地址空间规划: D0(4096) -> D{self.total_read_count-1}({self.end_addr}) | 总计: {self.total_read_count} 寄存器")
        else:
            self.start_addr = 4096
            self.end_addr = 4106
            self.total_read_count = 10

    def connect(self):
        """
        建立 Modbus TCP 连接
        特点：包含底层 Socket 异常捕捉与 Traceback 记录
        """
        try:
            # 如果已有旧连接，先安全关闭
            if self.client:
                try:
                    self.client.close()
                except:
                    pass
            
            self.log.info(f"正在连接 PLC ({self.st_host}:{self.n_port})...")
            
            # 初始化 Client (设置超时时间，防止网络卡死)

            self.client = ModbusTcpClient(self.st_host, port=self.n_port, timeout=3.0)
            
            # 尝试连接
            self.connected = self.client.connect()
            
            if self.connected:
                self.log.info("PLC 连接成功")
            else:
                self.log.error("PLC 连接失败 (连接被拒绝)")
                
        except socket.error as se:

            self.log.error(f"Socket 网络错误: {se}")
            self.connected = False
            
        except Exception as e:
            # 捕捉其他所有异常
            self.log.error(f"连接初始化发生未知异常: {e}")
            # 【关键】打印详细堆栈到日志
            self.log.error(traceback.format_exc())
            self.connected = False
    
    def is_connected(self):
        """检查PLC是否连接"""
        return self.connected and self.client and self.client.is_socket_open()
    
    def _to_unsigned_16(self, val):
        """
        将有符号整数(-32768 ~ 32767) 转换为 Modbus 需要的无符号整数(0 ~ 65535)
        """
        try:
            val = int(val)
            if val < 0:
                # 负数转补码，例如 -1 -> 65535
                val = (val + 65536) % 65536
            return val & 0xFFFF
        except:
            return 0

    def _split_32_to_16(self, val):
        """
        将32位大整数拆分为两个16位整数 [Low, High] (根据PLC的大小端设置调整)
        """
        val = int(val)
        low_word = val & 0xFFFF
        high_word = (val >> 16) & 0xFFFF
        return [low_word, high_word]
    def Sender(self):
        """独立发送线程：带重试机制 (Robust Retry)"""
        self.log.info("PLC 发送线程已启动 (Retry Mode)...")
        while self.keep_running:
            try:
                cmd = self.write_queue.get(timeout=0.1)
            except queue.Empty:
                continue

            # [解析]
            signal_name = cmd.get('name')
            raw_value = cmd.get('value')
            if signal_name not in EMBRYO_SIGNAL_MAP: continue
            
            info = EMBRYO_SIGNAL_MAP[signal_name]
            addr = info['addr']
            val_to_send = self._to_unsigned_16(raw_value)
            
            # [核心修复] 增加重试循环
            MAX_RETRIES = 3
            success = False
            
            for attempt in range(MAX_RETRIES):
                # 如果连接断开，尝试重连
                if not self.connected or not self.client:
                    self.connect()
                    if not self.connected:
                        time.sleep(1.0) # 连不上就等多一点时间
                        continue

                try:
                    with self.lock:
                        # 兼容性写入尝试
                        try:
                            kwargs = {self.slave_arg_name: self.slave_id} if self.slave_arg_name else {}
                            resp = self.client.write_register(addr, val_to_send, **kwargs)
                        except TypeError:
                            # 降级重试 (Unit/Slave/None)
                            self.slave_arg_name = 'unit' if self.slave_arg_name == 'slave' else 'slave'
                            kwargs = {self.slave_arg_name: self.slave_id}
                            resp = self.client.write_register(addr, val_to_send, **kwargs)
                    
                    if not resp.isError():
                        self.log.info(f"Write OK: {signal_name}({addr})={raw_value}")
                        success = True
                        break # 成功退出循环
                    else:
                        self.log.warning(f"Write Fail (Attempt {attempt+1}/{MAX_RETRIES}): {resp}")
                        time.sleep(0.2) # 失败短暂退避

                except Exception as e:
                    self.log.warning(f"Write Exception (Attempt {attempt+1}): {e}")
                    self.connected = False # 标记断连，下次循环触发重连
                    time.sleep(0.5)

            if not success:
                self.log.error(f"!!! 指令最终丢失 (Dropped) !!! Signal: {signal_name} Value: {raw_value}")
    
    def _read_cycle(self):
        # 定义单次最大读取数量 
        MAX_BATCH_SIZE = 100
        
        try:
            with self.lock:
                # 游标：当前要读的起始地址
                cursor_addr = self.start_addr
                
                # 循环读取，直到读完所有范围
                while cursor_addr <= self.end_addr:
                    remaining = self.end_addr - cursor_addr + 1
                    batch_count = min(MAX_BATCH_SIZE, remaining)
                    
                    try:
                        # [尝试 1]
                        kwargs = {self.slave_arg_name: self.slave_id} if self.slave_arg_name else {}
                        rr = self.client.read_holding_registers(
                            cursor_addr, 
                            count=batch_count, 
                            **kwargs
                        )
                    except TypeError as te:
                        if "unexpected keyword argument" not in str(te):
                            raise te
                        
                        # [尝试 2] 切换参数
                        old_arg = self.slave_arg_name
                        try_arg = 'unit' if old_arg == 'slave' else 'slave'
                        
                        try:
                            self.log.warning(f"读取兼容尝试 2 (Addr {cursor_addr}): 切换 '{try_arg}'")
                            kwargs = {try_arg: self.slave_id}
                            rr = self.client.read_holding_registers(
                                cursor_addr, 
                                count=batch_count, 
                                **kwargs
                            )
                            self.slave_arg_name = try_arg
                            
                        except TypeError as te2:
                            if "unexpected keyword argument" not in str(te2):
                                raise te2
                                
                            # [尝试 3] 无参数模式
                            self.log.warning(f"读取兼容尝试 3 (Addr {cursor_addr}): 切换 [无参数模式]")
                            rr = self.client.read_holding_registers(
                                cursor_addr, 
                                count=batch_count
                            )
                            self.slave_arg_name = None

                    # 处理本次读取结果
                    if not rr.isError():
                        regs = rr.registers
                        # 将读到的这一批数据存入缓存
                        for i, val in enumerate(regs):
                            # 计算该值的真实绝对地址
                            abs_addr = cursor_addr + i
                            self.holding_registers[abs_addr] = val
                    else:
                        self.log.error(f"读取分块失败 (Addr {cursor_addr}, Count {batch_count}): {rr}")
                        # 如果某一块读失败，可能导致连接断开，这里可以直接 break
                        break 
                        
                    # 移动游标，准备读下一块
                    cursor_addr += batch_count
                
        except Exception as e:
            self.log.error(f"读取IO异常: {e}")
            self.connected = False

    def run(self):
        """主读取线程：负责维持连接、读取数据、发送心跳"""
        while self.keep_running:
            if not self.connected:
                # 1. 保持连接与重连
                with self.lock:
                    self.connect()
                time.sleep(2)
                continue

            try:
                # 2. 批量读取
                self._read_cycle()
                
                # 每隔 1.0 秒向 D4 (4100) 写入递增数值
                current_time = time.time()
                if current_time - self.last_heartbeat_time > 1.0:
                    self.heartbeat_val = (self.heartbeat_val + 1) % 60
                    

                    self.write_cmd('heartbeat_sec', self.heartbeat_val)
                    
                    self.last_heartbeat_time = current_time

                # 4. 循环节拍 (50ms)
                time.sleep(0.05)
                
            except Exception as e:
                # 5. 异常处理
                self.log.error(f"PLC 主循环异常: {e}")
                traceback.print_exc()
                self.connected = False
                time.sleep(1)
    # =================================================================================
    # 3. 业务接口 (API) - 适配 Sender/Queue 模式
    # =================================================================================
    def get_signal(self, name):
        
        if name not in EMBRYO_SIGNAL_MAP:
            return 0
        addr = EMBRYO_SIGNAL_MAP[name]['addr']
        # 从缓存字典里按地址取值
        return self.holding_registers.get(addr, 0)

    def write_cmd(self, name, value):
        if name not in EMBRYO_SIGNAL_MAP:
            self.log.error(f"未知信号名称: {name}")
            return False
            
        cfg = EMBRYO_SIGNAL_MAP[name]
        
        # 安全检查: 禁止写入只读信号
        if 'W' not in cfg['type']:
            self.log.error(f"禁止写入只读信号: {name}")
            return False

        addr = cfg['addr']
        
        val_int = 1 if value is True else (0 if value is False else int(value))
        
        try:

            cmd_dict = {'name': name, 'value': val_int} 
            
            self.write_queue.put(cmd_dict)
            self.log.info(f"指令入队: {name} -> {val_int}")
            return True
        except Exception as e:
            self.log.error(f"指令入队失败: {e}")
            return False

    def execute_handshake(self, trigger_name, feedback_name=None, expect_val=1, timeout=3.0):

        # 1. 发送触发指令 (入队)
        if not self.write_cmd(trigger_name, expect_val):
            return False
        
        # 如果没有反馈信号，发送入队即视为成功
        if not feedback_name:
            return True

        self.log.info(f"等待反馈: {feedback_name} -> {expect_val} (超时 {timeout}s)...")
        start_time = time.time()
        
        # 2. 轮询本地缓存等待反馈
        while time.time() - start_time < timeout:
            current_val = self.get_signal(feedback_name)
            
            # 比较值 (注意 Modbus 读回来的通常是 int)
            if current_val == expect_val:
                self.log.info(f"动作完成: {trigger_name} ")
                return True
                
            time.sleep(0.1)
            
        self.log.error(f"动作超时: {trigger_name}  (未收到 {feedback_name}={expect_val})")
        # 可选：超时后复位触发信号 (视具体工艺要求而定)
        # self.write_cmd(trigger_name, 0)
        return False

    def stop(self):
        """停止驱动与线程"""
        self.keep_running = False
        if self.client:
            try:
                self.client.close()
            except:
                pass
        self.log.info("PLC 驱动已停止")
    def close(self):
        self.keep_running = False
        if self.client:
            try:
                self.client.close()
            except:
                pass
        # [修复] 之前写成了 self.log.logger.info，多了一个 .logger
        self.log.info("PLC 驱动已停止")

# =================================================================================
# 5. 单元测试入口
# 该模块可独立运行测试。
# =================================================================================
if __name__ == "__main__":
    print("=== 启动 PLC 驱动测试 (Sender Queue Mode) ===")
    
    # 1. 实例化并启动
    # 请确保你的 Modbus Slave 仿真器监听 502 端口，且拥有 4096 (D0) 开始的寄存器
    plc = PLCConnect(st_host="192.168.10.8", n_port=502)
    plc.start()
    
    # 等待连接建立
    print("等待连接...")
    time.sleep(2)
    
    if plc.connected:
        print("\n--- 测试 1: 读取系统状态 ---")
        # 假设仿真器中 D0 = 1
        status = plc.get_signal('system_work_status')
        print(f"系统状态 (D0): {status}")
        
        print("\n--- 测试 2: 写入动作 (开/合夹爪) ---")
        # 测试指令入队 -> Sender -> PLC
        # 闭合胚布架1号夹爪 (D133)
        plc.write_cmd('rack_gripper_1', True)
        print("指令已发送: 胚布架1号夹爪 -> 闭合 (1)")
        
        time.sleep(2)
        
        # 打开胚布架1号夹爪
        plc.write_cmd('rack_gripper_1', False)
        print("指令已发送: 胚布架1号夹爪 -> 打开 (0)")
        time.sleep(1)

        print("\n--- 测试 3: 高级握手 (模拟) ---")
        # 注意: 在 Modbus Slave 仿真器中手动修改反馈寄存器的值，否则这里会超时
        print("触发顶布并等待光电反馈...")
        result = plc.execute_handshake('rack_lift_ctrl', 'rack_sensor_1', expect_val=0, timeout=3.0)
        print(f"握手结果: {result}")

        print("\n测试结束，停止驱动...")
        plc.stop()
    else:
        print("连接失败")
        print("请检查: 1. Modbus Slave 是否运行 2. 端口是否为 502 3. 防火墙设置")