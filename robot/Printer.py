# -*- coding: utf-8 -*-
# ==============================================================================
# Module: Printer.py
# Layer: L1 Driver Layer
# Author: Shinsuke Tanaka
# Description: 霍尼韦尔/Intermec 打印机驱动 (Direct Protocol)
#          [Fix] 像素级复刻 printer_control.py，修复字段映射断裂问题
# ==============================================================================

import socket
import logging
import time
import threading
from datetime import datetime

# =================================================================================
# 配置区域 (Configuration)
# =================================================================================
CONFIG = {
    "printer_ip": "192.168.8.30",  # 默认 IP
    "printer_port": 9100,          # DP 协议默认端口
    "timeout": 5                   # Socket 超时时间
}

# 初始化日志
logger = logging.getLogger("PrinterDriver")
if not logger.handlers:
    logger.setLevel(logging.INFO)
    # 控制台输出
    console_handler = logging.StreamHandler()
    console_handler.setFormatter(logging.Formatter('%(asctime)s - [PrinterDriver] - %(levelname)s - %(message)s'))
    logger.addHandler(console_handler)
    # 文件输出
    import os
    log_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "PrinterLogs")
    os.makedirs(log_dir, exist_ok=True)
    from logging.handlers import TimedRotatingFileHandler
    file_handler = TimedRotatingFileHandler(
        os.path.join(log_dir, "printer.log"),
        when="midnight", backupCount=3, encoding="utf-8"
    )
    file_handler.setFormatter(logging.Formatter('%(asctime)s - [PrinterDriver] - %(levelname)s - %(message)s'))
    logger.addHandler(file_handler)

class HoneywellPrinterDriver:
    """
    [L1 Driver] 霍尼韦尔打印机驱动
    使用 Direct Protocol (DP) 协议直接通讯
    """
    def __init__(self, host=None, port=None):
        self.ip = host if host else CONFIG["printer_ip"]
        self.port = port if port else CONFIG["printer_port"]
        
        # 连接状态
        self.connected = False
        self.offline_time = None
        
        # 后台检测线程控制
        self._keep_checking = True
        self._check_interval = 5  # 每5秒检测一次
        
        logger.info(f"[Init] 打印机驱动初始化 Target: {self.ip}:{self.port}")
        
        # 初始化时检查连接
        self._check_printer_connection()
        
        # 启动后台检测线程
        self._start_background_check()
    
    def _start_background_check(self):
        """启动后台连接检测线程"""
        def _background_check_loop():
            import time
            while self._keep_checking:
                time.sleep(self._check_interval)
                self._check_printer_connection()
        
        self._check_thread = threading.Thread(target=_background_check_loop, daemon=True, name="PrinterConnectionCheck")
        self._check_thread.start()
        logger.info("打印机后台连接检测线程已启动")
    
    def _check_printer_connection(self):
        """检查打印机连接状态（网络 + Windows脱机状态）"""
        try:
            # 1. 网络连接检查
            import socket
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            sock.settimeout(2)
            result = sock.connect_ex((self.ip, self.port))
            sock.close()
            
            if result != 0:
                if self.connected:
                    logger.warning(f"打印机网络断开: {self.ip}:{self.port}")
                    self.offline_time = datetime.now()
                elif self.offline_time is None:
                    logger.warning(f"打印机掉线检测: {self.ip}:{self.port}")
                    self.offline_time = datetime.now()
                self.connected = False
                return False
            
            # 2. Windows打印机脱机状态检查
            try:
                import win32print
                PRINTER_STATUS_OFFLINE = 0x00000400
                for p in win32print.EnumPrinters(win32print.PRINTER_ENUM_LOCAL | win32print.PRINTER_ENUM_CONNECTIONS, None, 2):
                    port = str(p.get("pPortName", ""))
                    name = str(p.get("pPrinterName", ""))
                    if self.ip in port or self.ip in name:
                        handle = win32print.OpenPrinter(name)
                        info = win32print.GetPrinter(handle, 2)
                        win32print.ClosePrinter(handle)
                        status = info.get("Status", 0)
                        if status & PRINTER_STATUS_OFFLINE:
                            if self.connected:
                                logger.warning(f"Windows打印机脱机: {name}")
                                self.offline_time = datetime.now()
                            self.connected = False
                            return False
                        break
            except Exception:
                pass  # win32print不可用时跳过
            
            # 3. 网络正常且未脱机
            if not self.connected:
                logger.info(f"打印机连接恢复正常: {self.ip}:{self.port}")
            self.connected = True
            self.offline_time = None
            return True
        except Exception as e:
            if self.connected:
                logger.error(f"打印机连接检查异常: {e}")
                self.offline_time = datetime.now()
            self.connected = False
            return False
    
    def is_connected(self):
        """检查打印机是否连接"""
        return self.connected
    
    def stop_background_check(self):
        """停止后台检测线程"""
        self._keep_checking = False

    # =========================================================================
    # [Adapter Interface] 适配 ProcessExecutor 的接口
    # =========================================================================

    def send_print_cmd(self, payload):
        """
        [Adapter] 兼容 ProcessExecutor 的调用接口
        别名映射到 print_label
        """
        return self.print_label(payload)

    def print_label(self, data):
        """
        [Core] 执行标签打印
        :param data: 包含业务数据的字典
        """
        try:
            # 1. 生成 DP 指令 (数据清洗与格式化)
            cmd_str = self._generate_dp_command(data)
            
            # 2. 发送指令
            return self._send_raw(cmd_str, data.get('po_no', 'Unknown'))
            
        except Exception as e:
            logger.error(f"打印流程异常: {e}")
            return False

    # =========================================================================
    # [Internal Logic] 内部逻辑实现
    # =========================================================================

    def _generate_dp_command(self, data):
        """
        [内部核心] 根据业务数据，生成 DP 打印指令字符串
        模板源：printer_control.py (Strict Clone)
        修复：宽容字段提取，解决数据流断裂
        """
        # --- 1. 宽容数据提取 (Data Extraction Strategy) ---
        # 策略: 优先取 printer_control.py 定义的字段名，其次取 RCS 原始名，最后取 ProcessExecutor 清洗名
        
        # [PO]
        po_no = data.get('po_no', '')
        
        # [Grade]
        grade = data.get('grade', 'A')
        
        # [Machine] 兼容 machine_no / machine
        machine = data.get('machine_no') or data.get('machine') or 'W007'
        
        # [Shift]
        shift = data.get('shift', 'Morn')
        
        # [Weaver]
        weaver = data.get('weaver', '159')
        
        # [Art No / Material No]
        art_no = data.get('art_no') or data.get('material_no') or ''
        
        # [Item Name / Material Name]
        item_name = data.get('item_name') or data.get('material_name') or ''
        
        # [Roll No / Barcode]
        roll_no = data.get('roll_no') or data.get('barcode') or ''
        
        # [Net Weight] 兼容 net_weight / weight
        net_weight = str(data.get('net_weight') or data.get('weight') or '0.0')
        if 'KG' not in net_weight.upper(): net_weight += " KG"
        
        # [Rough Weight]
        rough_weight = str(data.get('rough_weight') or '0.0')
        if 'KG' not in rough_weight.upper(): rough_weight += " KG"
        
        # [Date] 兼容 prod_date / timestamp
        date_str = data.get('prod_date') or data.get('timestamp') or datetime.now().strftime("%Y-%m-%d")
        
        # [Batch]
        batch_no = data.get('batch_no', '1')

        # --- 2. 布局常数 (复刻 printer_control.py) ---
        X_OFFSET = 17  # 整体向右偏移 17mm
        X_START, X_END = 10 + X_OFFSET, 780 + X_OFFSET
        ROW_H = 65
        Y_LINE_TOP = 560
        
        # Y 坐标计算
        Y_L1 = Y_LINE_TOP - ROW_H
        Y_L2 = Y_L1 - ROW_H
        Y_L3 = Y_L2 - ROW_H
        Y_L4 = Y_L3 - ROW_H
        Y_L5 = Y_L4 - ROW_H
        Y_L_BTM = Y_L5 - ROW_H
        
        # 文本基准线
        Y_T_R1 = Y_L1
        Y_T_R2 = Y_L2
        Y_T_R3 = Y_L3
        Y_T_R4 = Y_L4
        Y_T_R5 = Y_L5
        Y_T_R6 = Y_L_BTM
        
        Y_T_TITLE = Y_LINE_TOP + 30
        Y_BAR = 50
        X_BARCODE_TEXT = 80 + X_OFFSET
        X_BARCODE_IMG = 200 + X_OFFSET

        # --- [关键] 字体配置 (严格对齐) ---
        font_eng = "Univers" 
        font_chn = "MHeiGB18030C-Medium" 

        # --- 3. 构造指令 ---
        cmd = f"""
        INPUT ON
        SYSVAR(48) = 0
        NASC 8               ; 启用 UTF-8
        OPTIMIZE "BATCH" ON
        
        SETUP "MEDIA,MEDIA SIZE,WIDTH,812"
        SETUP "MEDIA,MEDIA SIZE,LENGTH,1200"
        SETUP "MEDIA,MEDIA TYPE,LABEL (w GAPS)"
        SETUP "MEDIA,CONTRAST,+10"
        SETUP "PRINT DEF,PRINT SPEED,50"
        
        LL 812
        PP 10, 20

        ; --- 标题 ---
        FT "{font_eng}", 12
        PP 260, {Y_T_TITLE}
        PT "ZHONG XIN WEAVING"

        ; --- 表格线 ---
        PP {X_START}, {Y_LINE_TOP}: PX 2, {X_END-X_START}, 2
        PP {X_START}, {Y_L1}: PX 2, {X_END-X_START}, 2
        PP {X_START}, {Y_L2}: PX 2, {X_END-X_START}, 2
        PP {X_START}, {Y_L3}: PX 2, {X_END-X_START}, 2
        PP {X_START}, {Y_L4}: PX 2, {X_END-X_START}, 2
        PP {X_START}, {Y_L5}: PX 2, {X_END-X_START}, 2
        PP {X_START}, {Y_L_BTM}: PX 2, {X_END-X_START}, 2
        
        PP {X_START}, {Y_L_BTM}: PX {Y_LINE_TOP-Y_L_BTM}, 2, 2
        PP {X_END}, {Y_L_BTM}: PX {Y_LINE_TOP-Y_L_BTM}, 2, 2
        
        ; 竖线
        PP 167, {Y_L1}: PX {ROW_H}, 2, 2
        PP 667, {Y_L1}: PX {ROW_H}, 2, 2
        PP 747, {Y_L1}: PX {ROW_H}, 2, 2
        
        PP 167, {Y_L2}: PX {ROW_H}, 2, 2
        PP 297, {Y_L2}: PX {ROW_H}, 2, 2
        PP 427, {Y_L2}: PX {ROW_H}, 2, 2
        PP 557, {Y_L2}: PX {ROW_H}, 2, 2
        PP 687, {Y_L2}: PX {ROW_H}, 2, 2
        
        PP 167, {Y_L3}: PX {ROW_H}, 2, 2
        PP 367, {Y_L3}: PX {ROW_H}, 2, 2
        PP 497, {Y_L3}: PX {ROW_H}, 2, 2
        
        PP 167, {Y_L4}: PX {ROW_H}, 2, 2
        PP 317, {Y_L4}: PX {ROW_H}, 2, 2
        PP 447, {Y_L4}: PX {ROW_H}, 2, 2
        PP 597, {Y_L4}: PX {ROW_H}, 2, 2
        PP 727, {Y_L4}: PX {ROW_H}, 2, 2
        
        PP 217, {Y_L5}: PX {ROW_H}, 2, 2
        PP 667, {Y_L5}: PX {ROW_H}, 2, 2
        PP 747, {Y_L5}: PX {ROW_H}, 2, 2
        
        PP 167, {Y_L_BTM}: PX {ROW_H}, 2, 2

        ; --- 内容填充 ---
        
        ; Row 1: 订单号 / 等级
        FT "{font_chn}", 8: PP 37, {Y_T_R1 + 20}: PT "订单号"
        FT "{font_eng}", 6: PP 37, {Y_T_R1}: PT "PO No."
        FT "{font_eng}", 10: PP 177, {Y_T_R1 + 15}: PT "{po_no}"
        
        FT "{font_chn}", 8: PP 677, {Y_T_R1 + 20}: PT "等级"
        FT "{font_eng}", 6: PP 677, {Y_T_R1}: PT "Grade"
        FT "{font_chn}", 10: PP 762, {Y_T_R1 + 15}: PT "{grade}"

        ; Row 2: 机台 / 班次 / 织工
        FT "{font_eng}", 8: PP 37, {Y_T_R2 + 15}: PT "Machine"
        FT "{font_chn}", 10: PP 177, {Y_T_R2 + 15}: PT "{machine}"
        
        FT "{font_eng}", 8: PP 307, {Y_T_R2 + 15}: PT "Shift"
        FT "{font_chn}", 10: PP 437, {Y_T_R2 + 15}: PT "{shift}"
        
        FT "{font_eng}", 8: PP 567, {Y_T_R2 + 15}: PT "Weaver"
        FT "{font_chn}", 10: PP 697, {Y_T_R2 + 15}: PT "{weaver}"

        ; Row 3: 货号 / 品名
        FT "{font_chn}", 8: PP 37, {Y_T_R3 + 20}: PT "货号"
        FT "{font_eng}", 6: PP 37, {Y_T_R3}: PT "Art No"
        FT "{font_eng}", 10: PP 177, {Y_T_R3 + 15}: PT "{art_no}"
        
        FT "{font_chn}", 8: PP 377, {Y_T_R3 + 20}: PT "品名"
        FT "{font_eng}", 6: PP 377, {Y_T_R3}: PT "Name"
        FT "{font_chn}", 10: PP 517, {Y_T_R3 + 15}: PT "{item_name}"

        ; Row 4: 流水号 / 净重 / 毛重
        FT "{font_chn}", 8: PP 37, {Y_T_R4 + 20}: PT "流水号"
        FT "{font_eng}", 6: PP 37, {Y_T_R4}: PT "Serial"
        FT "{font_eng}", 10: PP 177, {Y_T_R4 + 15}: PT "1002"
        
        FT "{font_chn}", 8: PP 327, {Y_T_R4 + 20}: PT "净重"
        FT "{font_eng}", 6: PP 327, {Y_T_R4}: PT "Net Wt"
        FT "{font_eng}", 12: PP 457, {Y_T_R4 + 15}: PT "{net_weight}"
        
        FT "{font_chn}", 8: PP 607, {Y_T_R4 + 20}: PT "毛重"
        FT "{font_eng}", 6: PP 607, {Y_T_R4}: PT "Rough Wt"
        FT "{font_eng}", 8: PP 737, {Y_T_R4 + 15}: PT "{rough_weight}"

        ; Row 5: 日期 / 批号
        FT "{font_chn}", 8: PP 37, {Y_T_R5 + 20}: PT "日期"
        FT "{font_eng}", 6: PP 37, {Y_T_R5}: PT "Prod Date"
        FT "{font_eng}", 10: PP 267, {Y_T_R5 + 15}: PT "{date_str}"
        
        FT "{font_chn}", 8: PP 677, {Y_T_R5 + 20}: PT "批号"
        FT "{font_eng}", 6: PP 677, {Y_T_R5}: PT "Batch"
        FT "{font_eng}", 10: PP 762, {Y_T_R5 + 15}: PT "{batch_no}"

        ; Row 6: 备注
        FT "{font_chn}", 8: PP 37, {Y_T_R6 + 20}: PT "备注"
        FT "{font_eng}", 6: PP 37, {Y_T_R6}: PT "Remark"

        ; --- 条码 ---
        FT "{font_eng}", 8
        PP {X_BARCODE_TEXT}, {Y_BAR + 20}
        PT "{roll_no}"
        
        PP {X_BARCODE_IMG}, {Y_BAR}
        BW 1
        RATIO 2,1
        BT "CODE128"
        PB "{roll_no}"
        
        PF
        """
        return cmd

    def _send_raw(self, cmd_str, trace_id):
        """底层 Socket 发送"""
        s = None
        try:
            logger.info(f"正在连接打印机 {self.ip}:{self.port} ...")
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            s.settimeout(CONFIG["timeout"])
            s.connect((self.ip, self.port))
            
            # [核心] UTF-8 编码发送
            s.sendall(cmd_str.encode('utf-8'))
            
            logger.info(f"✅ [Print] 标签已发送 (ID: {trace_id})")
            return True
        except Exception as e:
            logger.error(f"❌ [Error] 打印通信失败: {e}")
            return False
        finally:
            if s: s.close()

# =================================================================================
# 辅助工厂 (兼容旧接口)
# =================================================================================

def create_standard_payload(po_no, material_no, material_name, net_weight, barcode, **kwargs):
    """
    [Factory] 通用数据包工厂
    ProcessExecutor 可能会调用此函数，将清洗后的数据传入。
    为了防止字段再次丢失，这里做“透传”处理。
    """
    data = {
        "po_no": po_no,
        "art_no": material_no,       # 映射回 Printer 内部使用的 key
        "item_name": material_name,  # 映射回 Printer 内部使用的 key
        "net_weight": str(net_weight),
        "roll_no": barcode,          # 映射回 Printer 内部使用的 key
        "timestamp": datetime.now().strftime("%Y-%m-%d"),
    }
    # 合并扩展字段 (machine, shift, weaver, grade, batch_no 等)
    data.update(kwargs)
    return data

# [Alias]
create_payload = create_standard_payload
PrinterClient = HoneywellPrinterDriver

if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO)
    print(">>> 启动 Printer.py 独立测试 (模拟 RCS 数据结构)...")
    
    # 模拟经过 ProcessExecutor 清洗后的数据
    test_data = {
        "po_no": "TEST-2026",
        "grade": "合格品",
        "machine": "56号机",
        "shift": "早班",
        "weaver": "002",
        "art_no": "A-999",
        "item_name": "高级锦纶胚布",
        "roll_no": "R888888",
        "net_weight": "25.5 KG",
        "rough_weight": "26.0 KG",
        "prod_date": "2026-02-07",
        "batch_no": "1"
    }
    
    driver = HoneywellPrinterDriver("192.168.8.30", 9100)
    print(f"生成的指令预览:\n{'-'*20}")
    # print(driver._generate_dp_command(test_data)) 
    print(f"{'-'*20}")
    driver.print_label(test_data)