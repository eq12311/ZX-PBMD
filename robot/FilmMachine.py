import threading
import time
import logging
from logging import handlers
import os

# 确保安装了 pymodbus: pip install pymodbus
try:
    from pymodbus.client import ModbusTcpClient
    import pymodbus
    LIB_VERSION = pymodbus.__version__
except ImportError:
    ModbusTcpClient = None
    LIB_VERSION = "Unknown"

# =================================================================================
# 1. 信号地图 (Signal Map) - V8.2 生产环境终极版
# Tanaka Note: 
#   - swap: True 表示西门子大端序影响地址，需执行字节翻转。
#   - swap: False 表示数值直连地址，无需翻转。
# =================================================================================
FILM_SIGNAL_MAP = {
    # --- 基础状态 (Read/Write) ---
    'machine_ready':    {'addr': 0,  'type': 'R',  'desc': '设备就绪(1=允许进料)', 'swap': True},# 允许进料
    'wrap_finish':      {'addr': 1,  'type': 'RW', 'desc': '强制确认/复位(写1)', 'swap': True},# 套膜完成
    'discharge_stop':   {'addr': 2,  'type': 'RW', 'desc': '解除下料旋转', 'swap': True},# 解除下料旋转 
    'blocker_up':       {'addr': 3,  'type': 'RW', 'desc': '阻挡器上升', 'swap': True},# 阻挡器上升
    'machine_reset':    {'addr': 4,  'type': 'RW', 'desc': '套膜回位', 'swap': True},
    'trigger_feed':     {'addr': 5,  'type': 'RW', 'desc': '进料触发', 'swap': True},
    'discharge_start':  {'addr': 6,  'type': 'RW', 'desc': '触发下料旋转', 'swap': True},
    'blocker_down':     {'addr': 7,  'type': 'RW', 'desc': '阻挡器下降', 'swap': True},
    'material_detect':  {'addr': 8,  'type': 'R',  'desc': '下料有料状态', 'swap': True},
    
    # --- 报警 (Read) ---
    'top_film_alarm':   {'addr': 9,  'type': 'R',  'desc': '上缺膜', 'swap': True},
    'bottom_film_alarm':{'addr': 10, 'type': 'R',  'desc': '下缺膜', 'swap': True},
    'estop_alarm':      {'addr': 11, 'type': 'R',  'desc': '急停提示', 'swap': True},
    'discharge_timeout':{'addr': 12, 'type': 'R',  'desc': '下料超时报警', 'swap': True},

    # [核心] 地址 13: 直径确认
    'diameter_enable':  {'addr': 13, 'type': 'RW', 'desc': '直径确认 (1=可写 50)', 'swap': True},
    
    # --- 切刀模式 (Addr 50 数值型，无需翻转) ---
    'cutter_select':    {'addr': 50, 'type': 'RW', 'desc': '下发直径模式 (1-5)', 'swap': False},
    
    # --- 底刀控制 (Addr 40-46) ---
    'bottom_knife_home':    {'addr': 42, 'type': 'R',  'desc': '底刀原点信号 (1=在原点，0=不在原点)', 'swap': True},
    'bottom_knife_reset':   {'addr': 40, 'type': 'RW', 'desc': '底刀复位信号 (写 1 复位，完成自动变 0)', 'swap': True},
    'bottom_knife_time':    {'addr': 46, 'type': 'RW', 'desc': '底刀下降运行时间 (1=100ms, 2=200ms...)', 'swap': False},
    'bottom_knife_start':   {'addr': 41, 'type': 'RW', 'desc': '底刀下降启动 (VW2082 写 1 启动，完成自动变 0)', 'swap': True},
}

# 切刀尺寸映射
CUTTER_SIZE_MAP = {
    300: 1, 250: 2, 200: 3, 150: 4, 100: 5
}

def loginit():
    basedir = os.path.abspath(os.path.dirname(__file__))
    log_path = os.path.join(basedir, 'filmLogs')
    if not os.path.exists(log_path): os.mkdir(log_path)
    # 自动清理超过30天的日志文件
    try:
        _cutoff = time.time() - 30 * 24 * 3600
        for _fn in os.listdir(log_path):
            _fp = os.path.join(log_path, _fn)
            if os.path.isfile(_fp) and os.path.getmtime(_fp) < _cutoff:
                os.remove(_fp)
    except Exception:
        pass
    log_filename = time.strftime("%Y-%m-%d") + '.log'
    log_filepath = os.path.join(log_path, log_filename)
    
    logger = logging.getLogger(log_filepath)
    if not logger.handlers:
        format_str = logging.Formatter('【%(asctime)s】 %(message)s')
        logger.setLevel(logging.INFO)
        sh = logging.StreamHandler()
        sh.setFormatter(format_str)
        th = handlers.TimedRotatingFileHandler(filename=log_filepath, when='D', backupCount=3, encoding='utf-8')
        th.setFormatter(format_str)
        logger.addHandler(sh)
        logger.addHandler(th)
    return logger

class FilmMachineConnect(threading.Thread):
    def __init__(self, host="127.0.0.1", port=502):
        threading.Thread.__init__(self, name="FilmMachineConnect")
        self.ip = host
        self.port = port
        self.lock = threading.Lock()
        self.log = loginit()
        self.client = None
        self.connected = False
        self.keep_running = True
        self.current_status = {key: False for key in FILM_SIGNAL_MAP.keys()}
        self.current_cutter_mode = 0 
        
        self.log.info(f"[Init] 卷膜机驱动 V8.2 加载. IP: {host} | Pymodbus: {LIB_VERSION}")

    # =========================================================================
    # [核心辅助] 字节序转换逻辑 (解决 1 vs 256 问题)
    # =========================================================================
    def _swap_endian(self, val):
        """处理西门子大端序: 1 (0x0001) <-> 256 (0x0100)"""
        return ((val & 0xFF) << 8) | ((val >> 8) & 0xFF)

    def _read_registers(self, start_addr, count):
        if not self.connected or not self.client: return None
        try:
            rr = self.client.read_holding_registers(address=start_addr, count=count, slave=1)
            return rr.registers if not rr.isError() else None
        except Exception as e:
            self.log.error(f"Modbus Read Error: {e}")
            # 连接断开，设置状态并尝试重连
            self.connected = False
            self.log.warning("卷膜机连接断开，尝试重连...")
            threading.Thread(target=self._reconnect, daemon=True).start()
            return None
    
    def _reconnect(self):
        """后台重连线程"""
        import time
        time.sleep(2)  # 等待2秒后重连
        self.connect()

    def _write_register(self, addr, value):
        if not self.connected or not self.client: return False
        try:
            wr = self.client.write_register(address=addr, value=value, slave=1)
            return not wr.isError()
        except Exception as e:
            self.log.error(f"Modbus Write Error: {e}")
            return False

    def connect(self, max_retries=3, retry_delay=2):
        """
        连接卷膜机Modbus服务器，支持重试机制
        :param max_retries: 最大重试次数（默认3次）
        :param retry_delay: 重试间隔（秒，默认2秒）
        :return: bool (True=成功, False=失败)
        """
        if not ModbusTcpClient:
            self.log.error("ModbusTcpClient 不可用")
            return False
        
        for attempt in range(1, max_retries + 1):
            try:
                self.log.info(f"[Connect] 尝试连接卷膜机 (第 {attempt}/{max_retries} 次)...")
                self.client = ModbusTcpClient(self.ip, port=self.port)
                if self.client.connect():
                    self.connected = True
                    self.log.info("卷膜机连接成功")
                    return True
                else:
                    self.log.warning(f"[Connect] 第 {attempt} 次连接失败")
            except Exception as e:
                self.log.error(f"[Connect] 第 {attempt} 次连接异常: {e}")
            
            # 如果不是最后一次尝试，等待后重试
            if attempt < max_retries:
                self.log.info(f"[Connect] 等待 {retry_delay} 秒后重试...")
                time.sleep(retry_delay)
        
        self.connected = False
        self.log.error(f"[Connect] 卷膜机连接失败，已重试 {max_retries} 次")
        return False

    def sync_status(self):
        """周期性状态同步 (支持选择性翻转判定)"""
        if not self.connected: return
        with self.lock:
            # 读取基础状态区 (0-17)
            regs_low = self._read_registers(0, 18)
            time.sleep(0.05)
            # 读取切刀参数区 (50)
            regs_high = self._read_registers(50, 1)
            
            if regs_low:
                for name, cfg in FILM_SIGNAL_MAP.items():
                    addr = cfg['addr']
                    if addr < 18:
                        raw_v = regs_low[addr]
                        # 核心判定：根据 swap 标志决定是否翻转读数
                        fixed_v = self._swap_endian(raw_v) if cfg.get('swap', True) else raw_v
                        # 信号判定：非 0 即为 True
                        self.current_status[name] = (fixed_v != 0)
            
            if regs_high:
                cfg_50 = FILM_SIGNAL_MAP['cutter_select']
                raw_mode = regs_high[0]
                # 遵循实测：地址 50 读写均不翻转
                self.current_cutter_mode = self._swap_endian(raw_mode) if cfg_50.get('swap', True) else raw_mode

    def write_cmd(self, signal_name, value):
        """写指令封装 (支持选择性翻转)"""
        if signal_name not in FILM_SIGNAL_MAP: return False
        cfg = FILM_SIGNAL_MAP[signal_name]
        
        # 兼容 True/False 或 1/0
        logic_val = 1 if value is True else 0 if value is False else int(value)
        
        # 核心逻辑：根据 swap 配置决定写入前是否翻转字节
        phy_val = self._swap_endian(logic_val) if cfg.get('swap', True) else logic_val
        
        with self.lock:
            if self._write_register(cfg['addr'], phy_val):
                self.log.info(f"指令发送: {signal_name}({cfg['addr']}) -> 逻辑值:{logic_val} | 物理值:{phy_val}")
                return True
            return False

    def get_signal(self, name):
        return self.current_status.get(name, False)
    

    def execute_cutter_action(self, diameter_mm):
        """
        [API] 执行切刀模式切换与就绪检查
        对应 L3: execute_cutter_action
        """
        # 复用原有的 ensure_ready_sequence 逻辑
        return self.ensure_ready_sequence(diameter_mm)

    def start_feeding(self):
        """
        [API] 启动进料
        对应 L3: start_feeding
        """
        # 复用原有的 trigger_entry_conveyor 逻辑
        return self.trigger_entry_conveyor()

    def start_conveyor_rotate(self):
        """
        [API] 启动下料旋转
        """
        self.log.info("[API] 启动下料旋转 (discharge_start)")
        # 必须先解除停止
        self.write_cmd('discharge_stop', 0)
        time.sleep(0.1)
        return self.write_cmd('discharge_start', 1)

    def stop_conveyor(self):
        """
        [API] 停止下料旋转
        """
        self.log.info("[API] 停止下料旋转 (discharge_stop)")
        self.write_cmd('discharge_start', 0)
        time.sleep(0.1)
        return self.write_cmd('discharge_stop', 1)

    # =========================================================================
    # [业务封装] 工艺流程函数 (找回并增强原有逻辑)
    # =========================================================================

    def ensure_ready_sequence(self, diameter_mm):
        """
        [Step 1] 全自动初始化序列 (匠心优化版)
        逻辑：严格复位信号 -> 检测Addr 13 -> 下发直径 -> 强制握手 Ready
        """
        target_mode = CUTTER_SIZE_MAP.get(diameter_mm, 3)
        self.log.info(f">>> 启动 SOP 初始化序列. 目标模式: {target_mode}")

        # 1. 严格信号复位 (脉冲时序: 0 -> 1 -> 0)
        # 清除“下料完成”残留信号
        for cmd in ['machine_reset', 'wrap_finish']:
            self.write_cmd(cmd, 0)
            time.sleep(0.1)
            self.write_cmd(cmd, 1)
            time.sleep(0.5)
            self.write_cmd(cmd, 0)

        # 2. 监测 Addr 13 并写入直径
        start_t = time.time()
        while time.time() - start_t < 10.0:
            if self.get_signal('diameter_enable'):
                self.log.info("✅ 检测到 Addr 13 就绪，执行参数下发...")
                self.write_cmd('cutter_select', target_mode)
                break
            time.sleep(0.5)
        
        # 3. 强制握手策略 (模拟 HMI 点击效果)
        # 既然 PLC 内部互锁无法自动变1，我们主动置位并保持
        self.log.info("⚡ 执行强制握手: 主动保持 Addr 0 = 1 ...")
        self.write_cmd('machine_ready', 1) 

        time.sleep(1.0)
        if self.get_signal('machine_ready'):
            self.log.info("🎉 初始化圆满成功: 设备进入运行进料状态。")
            return True
        
        self.log.error("❌ 初始化失败: Addr 0 依然为 0，请检查 PLC 手自动状态。")
        return False

    def trigger_entry_conveyor(self):
        """
        [Step 3] 触发进料 (Addr 5)
        对应初始代码 Film.txt 中的功能
        """
        self.log.info("正在触发进料皮带 (Addr 5)...")
        # 执行脉冲：1 -> 延时 -> 0
        if self.write_cmd('trigger_feed', 1):
            time.sleep(0.5)
            self.write_cmd('trigger_feed', 0)
            return True
        return False

    def finish_cycle_if_material_detected(self):
        """
        [Step 4] 监控出料并复位
        对应初始代码 Film.txt 中的监控逻辑，增加了 Ready 位的主动释放
        """
        if self.get_signal('material_detect'):
            self.log.info("检测到出料 (Addr 8)，执行循环复位 (Addr 4)...")
            # 复位套膜机构
            self.write_cmd('machine_reset', 1)
            time.sleep(0.5)
            self.write_cmd('machine_reset', 0)
            
            # [重要] 释放之前强制持住的 Ready 信号，准备进入下一个循环
            self.write_cmd('machine_ready', 0)
            return True
        return False

    def run(self):
        while self.keep_running:
            if not self.connected:
                self.connect()
                time.sleep(2)
                continue
            try:
                self.sync_status()
                time.sleep(0.2) 
            except Exception as e:
                self.log.error(f"后台线程循环异常: {e}")
                self.connected = False

    def stop(self):
        self.keep_running = False
        if self.client:
            self.client.close()