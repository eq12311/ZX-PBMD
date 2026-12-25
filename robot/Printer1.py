import win32print
import win32gui
import win32ui
from PIL import Image, ImageDraw, ImageFont
import logging
import time
from datetime import datetime
import os

# 尝试获取系统默认打印机
try:
    DEFAULT_PRINTER = win32print.GetDefaultPrinter()
except:
    DEFAULT_PRINTER = None

# =================================================================================
# 配置区域 (Configuration)
# =================================================================================
CONFIG = {
    "printer_ip": "192.168.8.30",  # 网络打印机 IP 地址
    "printer_port": 9100,          # 打印机端口（通常为 9100）
    "printer_name": DEFAULT_PRINTER if DEFAULT_PRINTER else "192.168.8.30",  # 打印机名称或 IP
    "label_width_mm": 80,      # 标签宽度 (mm)
    "label_height_mm": 120,    # 标签高度 (mm)
    "dpi": 203,                # 打印机分辨率 (dots per inch)
    "use_network": True,       # 是否使用网络直连（True=网口打印机，False=Windows 打印系统）
}

# 尝试查找系统中可用的中文字体
def _find_chinese_font():
    """查找可用的中文字体"""
    candidates = [
        r"C:\Windows\Fonts\msyh.ttc",      # 微软雅黑
        r"C:\Windows\Fonts\msyh.ttf",
        r"C:\Windows\Fonts\simsun.ttc",    # 宋体
        r"C:\Windows\Fonts\simhei.ttf",    # 黑体
        r"C:\Windows\Fonts\simkai.ttf",    # 楷体
        r"C:\Windows\Fonts\simfang.ttf",   # 仿宋
    ]
    for path in candidates:
        if os.path.exists(path):
            return path
    return None

CHN_FONT_PATH = _find_chinese_font()
ENG_FONT_PATH = r"C:\Windows\Fonts\arial.ttf"

# 初始化日志
logger = logging.getLogger("PrinterDriver")

def load_font(font_path, size):
    """加载字体"""
    if font_path and os.path.exists(font_path):
        try:
            return ImageFont.truetype(font_path, size)
        except Exception as e:
            logger.warning(f"字体 {font_path} 加载失败: {e}")
    return ImageFont.load_default()

class HoneywellPrinterDriver:
    """
    [L1 Driver] PX240S 打印机驱动
    使用 Pillow 生成标签图片，win32print 直接打印
    """
    def __init__(self, host=None, port=None):
        # host 可以是打印机名称或 IP 地址
        if host:
            self.printer_name = host
            CONFIG["printer_name"] = host
        else:
            self.printer_name = CONFIG["printer_name"]
        logger.info(f"[Init] 打印机驱动初始化 Target: {self.printer_name}")
        
        # 连接状态
        self.connected = False
        self.offline_time = None
        
        if CHN_FONT_PATH:
            logger.info(f"使用中文: {CHN_FONT_PATH}")
        else:
            logger.error("未找到中文字体，中文将无法正确显示")
            
        if os.path.exists(ENG_FONT_PATH):
            logger.info(f"使用英文: {ENG_FONT_PATH}")
        else:
            logger.error(f"未找到英文字体: {ENG_FONT_PATH}")
        
        # 像素换算
        self.width_px = int(CONFIG["label_width_mm"] / 25.4 * CONFIG["dpi"])
        self.height_px = int(CONFIG["label_height_mm"] / 25.4 * CONFIG["dpi"])
        
        # 加载字体
        self.font_eng = load_font(ENG_FONT_PATH, 10)
        self.font_eng_small = load_font(ENG_FONT_PATH, 8)
        self.font_eng_large = load_font(ENG_FONT_PATH, 12)
        self.font_chn = load_font(CHN_FONT_PATH, 10)
        self.font_chn_small = load_font(CHN_FONT_PATH, 8)
        self.font_chn_title = load_font(CHN_FONT_PATH, 12)
        
        # 初始化时检查连接
        self._check_printer_connection()
    
    def _check_printer_connection(self):
        """检查打印机连接状态"""
        try:
            # 尝试获取打印机信息
            printers = win32print.EnumPrinters(win32print.PRINTER_ENUM_LOCAL | win32print.PRINTER_ENUM_CONNECTIONS)
            for printer in printers:
                if printer[2] == self.printer_name:
                    self.connected = True
                    self.offline_time = None
                    logger.info(f"打印机连接正常: {self.printer_name}")
                    return True
            
            # 如果没找到打印机，设置为断开状态
            self.connected = False
            self.offline_time = datetime.now()
            logger.warning(f"打印机未找到: {self.printer_name}")
            return False
        except Exception as e:
            self.connected = False
            self.offline_time = datetime.now()
            logger.error(f"打印机连接检查失败: {e}")
            return False
    
    def is_connected(self):
        """检查打印机是否连接"""
        return self.connected

    # =========================================================================
    # [Adapter Interface] 适配 ProcessExecutor 的接口
    # =========================================================================

    def send_print_cmd(self, payload):
        return self.print_label(payload)

    def print_label(self, data):
        try:
            label_image = self._generate_label_image(data)
            return self._print_image(label_image, data.get('po_no', 'Unknown'))
        except Exception as e:
            logger.error(f"打印流程异常: {e}")
            return False

    # =========================================================================
    # [Internal Logic] 内部逻辑实现
    # =========================================================================

    def _generate_label_image(self, data):
        # --- 1. 宽容数据提取 ---
        po_no = data.get('po_no', '')
        grade = data.get('grade', 'A')
        machine = data.get('machine_no') or data.get('machine') or 'W007'
        shift = data.get('shift', 'Morn')
        weaver = data.get('weaver', '159')
        art_no = data.get('art_no') or data.get('material_no') or ''
        item_name = data.get('item_name') or data.get('material_name') or ''
        roll_no = data.get('roll_no') or data.get('barcode') or ''
        
        net_weight = str(data.get('net_weight') or data.get('weight') or '0.0')
        if 'KG' not in net_weight.upper(): net_weight += " KG"
        
        rough_weight = str(data.get('rough_weight') or '0.0')
        if 'KG' not in rough_weight.upper(): rough_weight += " KG"
        
        date_str = data.get('prod_date') or data.get('timestamp') or datetime.now().strftime("%Y-%m-%d")
        batch_no = data.get('batch_no', '1')

        # --- 2. 创建画布 ---
        margin = 20
        line_color = (0, 0, 0)
        bg_color = (255, 255, 255)
        text_color = (0, 0, 0)
        
        img = Image.new('RGB', (self.width_px, self.height_px), bg_color)
        draw = ImageDraw.Draw(img)
        
        # --- 3. 绘制标题 ---
        # title_text = "ZHONG XIN WEAVING"
        title_text = "众鑫织造"
        title_y = 40
        draw.text((self.width_px//4, title_y), title_text, fill=text_color, font=self.font_chn_title)
        
        # --- 4. 绘制表格布局 ---
        row_height = 80
        y_start = 80
        x_start = margin
        x_end = self.width_px - margin
        
        # 横线
        for i in range(7):
            y = y_start + i * row_height
            draw.line([(x_start, y), (x_end, y)], fill=line_color, width=2)
        
        # 外框竖线
        draw.line([(x_start, y_start), (x_start, y_start + 6*row_height)], fill=line_color, width=2)
        draw.line([(x_end, y_start), (x_end, y_start + 6*row_height)], fill=line_color, width=2)
        
        # Row 1 竖线 (3 列)
        x_div1 = x_start + int((x_end - x_start) * 0.2)
        x_div2 = x_start + int((x_end - x_start) * 0.85)
        draw.line([(x_div1, y_start), (x_div1, y_start + row_height)], fill=line_color, width=2)
        draw.line([(x_div2, y_start), (x_div2, y_start + row_height)], fill=line_color, width=2)
        
        # Row 2 竖线 (4 列)
        x_div3 = x_start + int((x_end - x_start) * 0.2)
        x_div4 = x_start + int((x_end - x_start) * 0.4)
        x_div5 = x_start + int((x_end - x_start) * 0.6)
        x_div6 = x_start + int((x_end - x_start) * 0.8)
        y_r2 = y_start + row_height
        draw.line([(x_div3, y_r2), (x_div3, y_r2 + row_height)], fill=line_color, width=2)
        draw.line([(x_div4, y_r2), (x_div4, y_r2 + row_height)], fill=line_color, width=2)
        draw.line([(x_div5, y_r2), (x_div5, y_r2 + row_height)], fill=line_color, width=2)
        draw.line([(x_div6, y_r2), (x_div6, y_r2 + row_height)], fill=line_color, width=2)
        
        # Row 3 竖线 (3 列)
        x_div7 = x_start + int((x_end - x_start) * 0.2)
        x_div8 = x_start + int((x_end - x_start) * 0.5)
        y_r3 = y_start + 2*row_height
        draw.line([(x_div7, y_r3), (x_div7, y_r3 + row_height)], fill=line_color, width=2)
        draw.line([(x_div8, y_r3), (x_div8, y_r3 + row_height)], fill=line_color, width=2)
        
        # Row 4 竖线 (4 列)
        x_div9 = x_start + int((x_end - x_start) * 0.2)
        x_div10 = x_start + int((x_end - x_start) * 0.4)
        x_div11 = x_start + int((x_end - x_start) * 0.65)
        x_div12 = x_start + int((x_end - x_start) * 0.9)
        y_r4 = y_start + 3*row_height
        draw.line([(x_div9, y_r4), (x_div9, y_r4 + row_height)], fill=line_color, width=2)
        draw.line([(x_div10, y_r4), (x_div10, y_r4 + row_height)], fill=line_color, width=2)
        draw.line([(x_div11, y_r4), (x_div11, y_r4 + row_height)], fill=line_color, width=2)
        draw.line([(x_div12, y_r4), (x_div12, y_r4 + row_height)], fill=line_color, width=2)
        
        # Row 5 竖线 (3 列)
        x_div13 = x_start + int((x_end - x_start) * 0.2)
        x_div14 = x_start + int((x_end - x_start) * 0.85)
        y_r5 = y_start + 4*row_height
        draw.line([(x_div13, y_r5), (x_div13, y_r5 + row_height)], fill=line_color, width=2)
        draw.line([(x_div14, y_r5), (x_div14, y_r5 + row_height)], fill=line_color, width=2)
        
        # Row 6 竖线 (2 列)
        x_div15 = x_start + int((x_end - x_start) * 0.2)
        y_r6 = y_start + 5*row_height
        draw.line([(x_div15, y_r6), (x_div15, y_r6 + row_height)], fill=line_color, width=2)
        
        # --- 5. 填充内容 ---
        padding = 5
        y_r1 = y_start + padding
        
        # Row 1: 订单号 / 等级
        draw.text((x_start + padding, y_r1 + 20), "订单号", fill=text_color, font=self.font_chn_small)
        draw.text((x_start + padding, y_r1), "PO No.", fill=text_color, font=self.font_eng_small)
        draw.text((x_div1 + padding, y_r1 + 10), po_no, fill=text_color, font=self.font_eng)
        
        draw.text((x_div2 + padding, y_r1 + 20), "等级", fill=text_color, font=self.font_chn_small)
        draw.text((x_div2 + padding, y_r1), "Grade", fill=text_color, font=self.font_eng_small)
        draw.text((x_div2 + int((x_end-x_div2)*0.1), y_r1 + 10), grade, fill=text_color, font=self.font_chn)
        
        # Row 2: 机台 / 班次 / 织工
        y_r2 = y_start + row_height + padding
        draw.text((x_start + padding, y_r2 + 10), "Machine", fill=text_color, font=self.font_eng_small)
        draw.text((x_div3 + padding, y_r2 + 10), machine, fill=text_color, font=self.font_chn)
        
        draw.text((x_div4 + padding, y_r2 + 10), "Shift", fill=text_color, font=self.font_eng_small)
        draw.text((x_div5 + padding, y_r2 + 10), shift, fill=text_color, font=self.font_chn)
        
        draw.text((x_div6 + padding, y_r2 + 10), "Weaver", fill=text_color, font=self.font_eng_small)
        draw.text((x_start + int((x_end-x_start)*0.8), y_r2 + 10), weaver, fill=text_color, font=self.font_chn)
        
        # Row 3: 货号 / 品名
        y_r3 = y_start + 2*row_height + padding
        draw.text((x_start + padding, y_r3 + 20), "货号", fill=text_color, font=self.font_chn_small)
        draw.text((x_start + padding, y_r3), "Art No", fill=text_color, font=self.font_eng_small)
        draw.text((x_div7 + padding, y_r3 + 10), art_no, fill=text_color, font=self.font_eng)
        
        draw.text((x_div8 + padding, y_r3 + 20), "品名", fill=text_color, font=self.font_chn_small)
        draw.text((x_div8 + padding, y_r3), "Name", fill=text_color, font=self.font_eng_small)
        draw.text((x_start + int((x_end-x_start)*0.5), y_r3 + 10), item_name, fill=text_color, font=self.font_chn)
        
        # Row 4: 流水号 / 净重 / 毛重
        y_r4 = y_start + 3*row_height + padding
        draw.text((x_start + padding, y_r4 + 20), "流水号", fill=text_color, font=self.font_chn_small)
        draw.text((x_start + padding, y_r4), "Serial", fill=text_color, font=self.font_eng_small)
        draw.text((x_div9 + padding, y_r4 + 10), "1002", fill=text_color, font=self.font_eng)
        
        draw.text((x_div10 + padding, y_r4 + 20), "净重", fill=text_color, font=self.font_chn_small)
        draw.text((x_div10 + padding, y_r4), "Net Wt", fill=text_color, font=self.font_eng_small)
        draw.text((x_div10 + int((x_div11-x_div10)*0.2), y_r4 + 10), net_weight, fill=text_color, font=self.font_eng_large)
        
        draw.text((x_div11 + padding, y_r4 + 20), "毛重", fill=text_color, font=self.font_chn_small)
        draw.text((x_div11 + padding, y_r4), "Rough Wt", fill=text_color, font=self.font_eng_small)
        draw.text((x_div11 + int((x_div12-x_div11)*0.2), y_r4 + 10), rough_weight, fill=text_color, font=self.font_eng)
        
        # Row 5: 日期 / 批号
        y_r5 = y_start + 4*row_height + padding
        draw.text((x_start + padding, y_r5 + 20), "日期", fill=text_color, font=self.font_chn_small)
        draw.text((x_start + padding, y_r5), "Prod Date", fill=text_color, font=self.font_eng_small)
        draw.text((x_div13 + padding, y_r5 + 10), date_str, fill=text_color, font=self.font_eng)
        
        draw.text((x_div14 + padding, y_r5 + 20), "批号", fill=text_color, font=self.font_chn_small)
        draw.text((x_div14 + padding, y_r5), "Batch", fill=text_color, font=self.font_eng_small)
        draw.text((x_div14 + int((x_end-x_div14)*0.1), y_r5 + 10), batch_no, fill=text_color, font=self.font_eng)
        
        # Row 6: 备注
        y_r6 = y_start + 5*row_height + padding
        draw.text((x_start + padding, y_r6 + 20), "备注", fill=text_color, font=self.font_chn_small)
        draw.text((x_start + padding, y_r6), "Remark", fill=text_color, font=self.font_eng_small)
        
        # --- 6. 条码区域 ---
        barcode_y = y_start + 6*row_height + 10
        draw.text((x_start + padding, barcode_y + 20), roll_no, fill=text_color, font=self.font_eng)
        
        return img

    def _print_image(self, img, trace_id):
        """打印图片"""
        if CONFIG.get("use_network", False):
            return self._print_network(img, trace_id)
        else:
            return self._print_windows(img, trace_id)
    
    def _print_network(self, img, trace_id):
        """通过网络发送 ZPL 指令（适用于支持 ZPL 的网口打印机）"""
        try:
            import socket
            import struct
            from io import BytesIO
            
            printer_ip = CONFIG["printer_ip"]
            printer_port = CONFIG["printer_port"]
            logger.info(f"正在连接网络打印机: {printer_ip}:{printer_port}")
            
            # 将图片转换为 ZPL 格式
            zpl_data = self._image_to_zpl(img)
            
            # 创建 Socket 连接
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            s.settimeout(10)
            s.connect((printer_ip, printer_port))
            
            # 发送 ZPL 指令
            s.sendall(zpl_data.encode('utf-8'))
            s.close()
            
            logger.info(f" [Print] ZPL 标签已发送到网络打印机 {printer_ip} (ID: {trace_id})")
            return True
            
        except Exception as e:
            logger.error(f" [Error] 网络打印失败: {e}")
            return False
    
    def _image_to_zpl(self, img):
        """将 Pillow 图片转换为完整的 ZPL 打印指令"""
        try:
            import zlib
            
            # 转换为 1-bit 黑白
            img = img.convert('1')
            width, height = img.size
            
            # 计算字节数和十六进制数据
            bytes_per_row = (width + 7) // 8
            img_bytes = img.tobytes()
            total_bytes = len(img_bytes)
            
            # 转换为十六进制字符串
            hex_data = "".join(f"{byte:02X}" for byte in img_bytes)
            
            # 压缩数据（可选，提高传输效率）
            binary_data = bytes.fromhex(hex_data)
            compressed = zlib.compress(binary_data)
            compressed_hex = "".join(f"{byte:02X}" for byte in compressed)
            
            # 生成完整 ZPL 指令
            zpl = (
                "^XA"                                    # 开始标签
                "^PON"                                   # 纵向打印
                "^LH0,0"                                 # 标签首页
                f"^PW{width}"                            # 打印宽度
                f"^LL{height}"                           # 标签长度
                f"^FO0,0^GFA,{total_bytes},{total_bytes},{bytes_per_row},{hex_data}"  # 打印图片
                "^PQ1,0,1,Y"                             # 打印数量
                "^XZ"                                    # 结束标签
            )
            
            logger.info(f"ZPL 数据已生成: 图片 {width}x{height}，数据量 {total_bytes} 字节")
            return zpl
            
        except Exception as e:
            logger.error(f"图片转 ZPL 失败: {e}")
            import traceback
            logger.error(traceback.format_exc())
            return ""
    
    def _print_windows(self, img, trace_id):
        """使用 win32print 打印到 Windows 打印机"""
        try:
            # 临时保存为 BMP 文件
            temp_file = os.path.join(os.path.dirname(__file__), "temp_label.bmp")
            img = img.convert('RGB')
            img.save(temp_file, 'BMP')
            
            printer_name = self.printer_name
            logger.info(f"正在打开 Windows 打印机: {printer_name}")
            
            # 打开打印机
            hprinter = win32print.OpenPrinter(printer_name)
            
            try:
                # 准备打印数据
                with open(temp_file, 'rb') as f:
                    bmp_data = f.read()
                
                # 创建打印作业
                win32print.StartDocPrinter(hprinter, 1, (f"Label_{trace_id}", None, "RAW"))
                
                try:
                    win32print.StartPagePrinter(hprinter)
                    win32print.WritePrinter(hprinter, bmp_data)
                    win32print.EndPagePrinter(hprinter)
                finally:
                    win32print.EndDocPrinter(hprinter)
                
            finally:
                win32print.ClosePrinter(hprinter)
            
            # 清理临时文件
            if os.path.exists(temp_file):
                os.remove(temp_file)
            
            logger.info(f" [Print] 标签已打印 (ID: {trace_id})")
            return True
            
        except Exception as e:
            logger.error(f" [Error] 打印失败: {e}")
            # 清理临时文件
            temp_file = os.path.join(os.path.dirname(__file__), "temp_label.bmp")
            if os.path.exists(temp_file):
                try:
                    os.remove(temp_file)
                except:
                    pass
            return False

# =================================================================================
# 辅助工厂 (兼容旧接口)
# =================================================================================

def create_standard_payload(po_no, material_no, material_name, net_weight, barcode, **kwargs):
    data = {
        "po_no": po_no,
        "art_no": material_no,
        "item_name": material_name,
        "net_weight": str(net_weight),
        "roll_no": barcode,
        "timestamp": datetime.now().strftime("%Y-%m-%d"),
    }
    data.update(kwargs)
    return data

create_payload = create_standard_payload
PrinterClient = HoneywellPrinterDriver

def list_printers():
    """列出系统中所有可用打印机"""
    try:
        printers = win32print.EnumPrinters(win32print.PRINTER_ENUM_LOCAL | win32print.PRINTER_ENUM_CONNECTIONS)
        print("\n系统可用打印机列表：")
        print("-" * 60)
        for i, printer in enumerate(printers):
            name = printer[2]  # 打印机名称
            desc = printer[4]  # 打印机描述
            is_default = "(默认)" if i == 0 else ""
            print(f"  {i+1}. {name} {is_default}")
            print(f"     描述: {desc}")
        print("-" * 60)
        return printers
    except Exception as e:
        print(f"获取打印机列表失败: {e}")
        return []

if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO)
    print(">>> 启动 Printer1.py 独立测试 (Pillow + win32print)...")
    
    # 列出所有打印机
    printers = list_printers()
    
    test_data = {
        "po_no": "TEST-2026",
        "grade": "合格品",
        "machine": "56 号机",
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
    
    # 获取系统默认打印机
    try:
        default_printer = win32print.GetDefaultPrinter()
        print(f"\n系统默认打印机: {default_printer}\n")
    except:
        default_printer = None
        print("\n无法获取默认打印机\n")
    
    # 使用默认打印机（如果存在）
    printer_to_use = default_printer if default_printer else CONFIG["printer_name"]
    print(f"使用打印机: {printer_to_use}\n")
    
    driver = HoneywellPrinterDriver(host=printer_to_use)
    print(f"生成标签图片并打印到 {driver.printer_name}...")
    
    img = driver._generate_label_image(test_data)
    img.save("test_label.png")
    print("测试标签已保存为 test_label.png")
    
    # 取消注释以实际打印
    driver.print_label(test_data)
