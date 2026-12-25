"""基于 RCS 数据结构生成并打印 100mm 标签。"""

from __future__ import annotations

import json
import logging
from dataclasses import dataclass
from io import BytesIO
from pathlib import Path
from typing import Any, Mapping, Optional, Sequence, Tuple

from PIL import Image, ImageDraw, ImageFont, ImageWin

try:
    from config.log import logger  # type: ignore
except Exception:  # pragma: no cover - 独立运行时项目可能没有统一日志模块
    logger = logging.getLogger("LabelPrinter")


LABEL_MM = 100
LABEL_DPI = 203
DEFAULT_PRINTER_IP = "192.168.8.30"
DEFAULT_PRINTER_PORT = 9100


@dataclass(frozen=True)
class LabelData:
    """RCS 打印数据的标准化结构。"""

    po: str = ""
    grade: str = ""
    machine_no: str = ""
    shift: str = ""
    weaver: str = ""
    art_no: str = ""
    name: str = ""
    serial_no: str = ""
    net_weight: str = ""
    rough_weight: str = ""
    production_code: str = ""
    batchno: str = ""
    remark: str = ""
    numberno: str = ""
    po_num: str = ""


def parse_rcs_payload(payload: Any) -> LabelData:
    """解析 RCS 打印数据，并校验一维码字段。

    :param payload: RCS JSON 字符串、字节或字典。
    :return: 标准化后的标签数据。
    :raises ValueError: 数据结构非法或 `PO_NUM` 不是纯数字。
    """

    raw = _load_mapping(payload)
    po_num = _read_text(raw, "PO_NUM", "po_num", "barcode", "roll_no")
    if not po_num:
        raise ValueError("PO_NUM 不能为空")
    if not po_num.isdigit():
        raise ValueError("PO_NUM 只允许为数字")

    numberno = _read_text(raw, "NUMBERNO", "numberno") or po_num

    return LabelData(
        po=_read_text(raw, "PO", "po", "po_no"),
        grade=_read_text(raw, "GRADE", "grade"),
        machine_no=_read_text(raw, "MACHINE_NO", "machine_no", "machine"),
        shift=_read_text(raw, "SHIFT", "shift"),
        weaver=_read_text(raw, "WEAVER", "weaver"),
        art_no=_read_text(raw, "ART_NO", "art_no", "material_no"),
        name=_read_text(raw, "NAME", "name", "item_name", "material_name"),
        serial_no=_read_text(raw, "SERIAL_NO", "serial_no"),
        net_weight=_format_weight(_read_text(raw, "NET_WEIGHT", "net_weight", "weight")),
        rough_weight=_format_weight(_read_text(raw, "ROUGH_WEIGHT", "rough_weight")),
        production_code=_read_text(raw, "PRODUCTION_CODE", "production_code", "prod_date", "timestamp"),
        batchno=_read_text(raw, "BATCHNO", "batchno", "batch_no"),
        remark=_read_text(raw, "REMARK", "remark"),
        numberno=numberno,
        po_num=po_num,
    )


def render_label_image(payload: Any, dpi: int = LABEL_DPI) -> Image.Image:
    """将 RCS 数据渲染成 100mm x 100mm 标签图片。"""

    data = payload if isinstance(payload, LabelData) else parse_rcs_payload(payload)
    px = round(LABEL_MM / 25.4 * dpi)
    image = Image.new("RGB", (px, px), "white")
    draw = ImageDraw.Draw(image)
    scale = dpi / 25.4

    def mm(value: float) -> int:
        return round(value * scale)

    def box(values: Tuple[float, float, float, float]) -> Tuple[int, int, int, int]:
        return tuple(mm(item) for item in values)  # type: ignore[return-value]

    fonts = FontSet()
    line_width = max(1, mm(0.24))
    line_color = (30, 30, 30)

    draw_logo(image, scale)

    x = [2.2, 17.2, 35.0, 50.0, 65.0, 80.0, 97.8]
    y = [10.2, 22.8, 35.8, 49.2, 63.2, 75.6, 84.8]

    rows = [
        [
            cell(x[0], y[0], x[1], y[1], "订单编号", "PO#", None),
            cell(x[1], y[0], x[4], y[1], None, None, data.po),
            cell(x[4], y[0], x[5], y[1], "等级", "Grade", None),
            cell(x[5], y[0], x[6], y[1], None, None, data.grade),
        ],
        [
            cell(x[0], y[1], x[1], y[2], "机号", "Machine\nNo.", None),
            cell(x[1], y[1], x[2], y[2], None, None, data.machine_no),
            cell(x[2], y[1], x[3], y[2], "班次", "Shift", None),
            cell(x[3], y[1], x[4], y[2], None, None, data.shift),
            cell(x[4], y[1], x[5], y[2], "值织工", "Weaver", None),
            cell(x[5], y[1], x[6], y[2], None, None, data.weaver),
        ],
        [
            cell(x[0], y[2], x[1], y[3], "货号", "Art.No.", None),
            cell(x[1], y[2], x[3], y[3], None, None, data.art_no),
            cell(x[3], y[2], x[4], y[3], "货名", "Name", None),
            cell(x[4], y[2], x[6], y[3], None, None, data.name),
        ],
        [
            cell(x[0], y[3], x[1], y[4], "卷号", "Serial\nno", None),
            cell(x[1], y[3], x[2], y[4], None, None, data.serial_no),
            cell(x[2], y[3], x[3], y[4], "净重", "Net\nweight", None),
            cell(x[3], y[3], x[4], y[4], None, None, data.net_weight),
            cell(x[4], y[3], x[5], y[4], "毛重", "Rough\nweight", None),
            cell(x[5], y[3], x[6], y[4], None, None, data.rough_weight),
        ],
        [
            cell(x[0], y[4], x[2], y[5], "生产日期", "Production code", None),
            cell(x[2], y[4], x[4], y[5], None, None, data.production_code),
            cell(x[4], y[4], x[5], y[5], "批号", "BatchNO", None),
            cell(x[5], y[4], x[6], y[5], None, None, data.batchno),
        ],
        [
            cell(x[0], y[5], x[1], y[6], "备注", "Remark", None),
            cell(x[1], y[5], x[6], y[6], None, None, data.remark, align="left"),
        ],
    ]

    for row in rows:
        for item in row:
            draw_cell(draw, box(item.bounds), item, fonts, line_color, line_width, scale)

    draw_text_in_box(
        draw,
        box((10.0, 89.2, 38.0, 96.7)),
        data.numberno,
        fonts.mono(mm(2.9), bold=True),
        max_size=mm(2.9),
        min_size=mm(2.2),
        align="left",
    )
    draw_code128_barcode(draw, data.po_num, box(barcode_bounds_mm()))

    return image


def image_to_png_bytes(image: Image.Image) -> bytes:
    """将标签图片转换为 PNG 字节，供预览接口返回。"""

    buffer = BytesIO()
    image.save(buffer, format="PNG", dpi=(LABEL_DPI, LABEL_DPI))
    return buffer.getvalue()


def draw_logo(image: Image.Image, scale: float, logo_path: Path = Path("logo.png")) -> None:
    """在标签顶部居中绘制高 6mm 的 logo。"""

    if not logo_path.exists():
        logger.warning("未找到 logo 文件: %s", logo_path)
        return

    logo = Image.open(logo_path).convert("RGBA")
    box = logo_box_px(logo.size, scale)
    logo = logo.resize((box[2] - box[0], box[3] - box[1]), Image.Resampling.LANCZOS)
    image.paste(logo, box[:2], logo)


def logo_box_px(logo_size: Tuple[int, int], scale: float) -> Tuple[int, int, int, int]:
    """计算 logo 居中绘制区域，固定高度 6mm。"""

    width, height = logo_size
    target_height = round(6.0 * scale)
    target_width = round(target_height * width / height)
    left = round((LABEL_MM * scale - target_width) / 2)
    top = round(1.5 * scale)
    return left, top, left + target_width, top + target_height


def barcode_bounds_mm() -> Tuple[float, float, float, float]:
    """返回底部条码区域，单位为毫米。"""

    return 52.0, 86.2, 96.0, 95.2


def print_label_image(
    image: Image.Image,
    printer_name: Optional[str] = None,
    printer_ip: str = DEFAULT_PRINTER_IP,
    printer_port: int = DEFAULT_PRINTER_PORT,
    label_mm: int = LABEL_MM,
) -> str:
    """通过 Windows 打印驱动打印标签图片。

    :return: 实际使用的 Windows 打印队列名称。
    """

    import win32con
    import win32print
    import win32ui

    target_printer = resolve_windows_printer(printer_name, printer_ip, printer_port)
    hdc = win32ui.CreateDC()
    hdc.CreatePrinterDC(target_printer)
    try:
        width_px = round(label_mm / 25.4 * hdc.GetDeviceCaps(win32con.LOGPIXELSX))
        height_px = round(label_mm / 25.4 * hdc.GetDeviceCaps(win32con.LOGPIXELSY))
        dib = ImageWin.Dib(image.convert("RGB"))

        hdc.StartDoc("PX240S Label")
        hdc.StartPage()
        dib.draw(hdc.GetHandleOutput(), (0, 0, width_px, height_px))
        hdc.EndPage()
        hdc.EndDoc()
    finally:
        hdc.DeleteDC()

    logger.info("标签已发送到打印队列: %s", target_printer)
    return target_printer


def print_rcs_label(
    payload: Any,
    printer_name: Optional[str] = None,
    printer_ip: str = DEFAULT_PRINTER_IP,
    printer_port: int = DEFAULT_PRINTER_PORT,
) -> str:
    """解析 RCS 数据并打印标签。"""

    dpi = get_printer_dpi(printer_name, printer_ip, printer_port)
    image = render_label_image(payload, dpi=dpi)
    return print_label_image(image, printer_name, printer_ip, printer_port)


def get_printer_dpi(
    printer_name: Optional[str] = None,
    printer_ip: str = DEFAULT_PRINTER_IP,
    printer_port: int = DEFAULT_PRINTER_PORT,
) -> int:
    """读取 Windows 打印队列的实际 DPI，避免打印时二次缩放。"""

    import win32con
    import win32ui

    target_printer = resolve_windows_printer(printer_name, printer_ip, printer_port)
    hdc = win32ui.CreateDC()
    hdc.CreatePrinterDC(target_printer)
    try:
        dpi_x = int(hdc.GetDeviceCaps(win32con.LOGPIXELSX))
        dpi_y = int(hdc.GetDeviceCaps(win32con.LOGPIXELSY))
    finally:
        hdc.DeleteDC()

    dpi = min(dpi_x, dpi_y)
    return dpi if dpi > 0 else LABEL_DPI


def resolve_windows_printer(printer_name: Optional[str], printer_ip: str, printer_port: int = DEFAULT_PRINTER_PORT) -> str:
    """按显式名称、IP 端口、默认打印机的顺序选择 Windows 打印队列。"""

    import win32print

    if printer_name:
        return printer_name

    flags = win32print.PRINTER_ENUM_LOCAL | win32print.PRINTER_ENUM_CONNECTIONS
    port_markers = [printer_ip, f"{printer_ip}:{printer_port}", f"IP_{printer_ip}"]
    for printer in win32print.EnumPrinters(flags, None, 2):
        name = str(printer.get("pPrinterName", ""))
        port = str(printer.get("pPortName", ""))
        if printer_ip and any(marker and (marker in name or marker in port) for marker in port_markers):
            return name

    if printer_ip:
        raise ValueError(f"未找到 IP 为 {printer_ip} 的 Windows 打印队列，请传入 printer_name")

    return win32print.GetDefaultPrinter()


class LabelPrinter:
    """打印机客户端，负责把 RCS 数据渲染成图像并交给 Windows 打印队列。"""

    def __init__(
        self,
        printer_name: Optional[str] = None,
        printer_ip: str = DEFAULT_PRINTER_IP,
        printer_port: int = DEFAULT_PRINTER_PORT,
    ) -> None:
        self.printer_name = printer_name
        self.printer_ip = printer_ip
        self.printer_port = printer_port

    def print_label(self, payload: Any) -> bool:
        """打印一张标签。"""

        try:
            data = parse_rcs_payload(payload)
            dpi = get_printer_dpi(self.printer_name, self.printer_ip, self.printer_port)
            image = render_label_image(data, dpi=dpi)
            print_label_image(image, self.printer_name, self.printer_ip, self.printer_port)
            return True
        except Exception as exc:
            logger.error("标签打印失败: %s", exc)
            return False

    def send_print_cmd(self, payload: Any) -> bool:
        """兼容旧调用名，内部仍走图像打印方案。"""

        return self.print_label(payload)


@dataclass(frozen=True)
class Cell:
    """标签表格单元格定义。"""

    bounds: Tuple[float, float, float, float]
    title: Optional[str]
    subtitle: Optional[str]
    value: Optional[str]
    align: str = "center"


def cell(
    left: float,
    top: float,
    right: float,
    bottom: float,
    title: Optional[str],
    subtitle: Optional[str],
    value: Optional[str],
    align: str = "center",
) -> Cell:
    """创建表格单元格。"""

    return Cell((left, top, right, bottom), title, subtitle, value, align)


class FontSet:
    """集中管理字体，保证中文和英文都能正常渲染。"""

    def __init__(self) -> None:
        self.regular_path = choose_font(["msyh.ttc", "simhei.ttf", "arial.ttf"])
        self.bold_path = choose_font(["msyhbd.ttc", "simhei.ttf", "arialbd.ttf"])
        self.mono_path = choose_font(["consolab.ttf", "consola.ttf", "arial.ttf"])

    def regular(self, size: int, bold: bool = False) -> ImageFont.FreeTypeFont:
        """获取普通字体。"""

        return ImageFont.truetype(str(self.bold_path if bold else self.regular_path), size)

    def mono(self, size: int, bold: bool = False) -> ImageFont.FreeTypeFont:
        """获取等宽字体。"""

        path = self.bold_path if bold and self.bold_path.exists() else self.mono_path
        return ImageFont.truetype(str(path), size)


def choose_font(candidates: Sequence[str]) -> Path:
    """从 Windows 字体目录选择第一个存在的字体。"""

    font_dir = Path("C:/Windows/Fonts")
    for name in candidates:
        path = font_dir / name
        if path.exists():
            return path
    return Path("C:/Windows/Fonts/arial.ttf")


def draw_cell(
    draw: ImageDraw.ImageDraw,
    bounds: Tuple[int, int, int, int],
    item: Cell,
    fonts: FontSet,
    line_color: Tuple[int, int, int],
    line_width: int,
    scale: float,
) -> None:
    """绘制一个表格单元格。"""

    def px(mm_value: float) -> int:
        return max(1, round(mm_value * scale))

    draw.rectangle(bounds, outline=line_color, width=line_width)
    if item.value is not None:
        max_mm, min_mm, bold = text_style_mm("value")
        draw_text_in_box(
            draw,
            _inner(bounds, px(0.4), px(0.25)),
            item.value,
            fonts.regular(px(max_mm), bold=bold),
            max_size=px(max_mm),
            min_size=px(min_mm),
            align=item.align,
        )
        return

    title_box, subtitle_box = split_header_text_boxes(bounds)
    title_max_mm, title_min_mm, title_bold = text_style_mm("title")
    subtitle_max_mm, subtitle_min_mm, subtitle_bold = text_style_mm("subtitle")
    draw_text_in_box(
        draw,
        title_box,
        item.title or "",
        fonts.regular(px(title_max_mm), bold=title_bold),
        px(title_max_mm),
        px(title_min_mm),
    )
    draw_text_in_box(
        draw,
        subtitle_box,
        item.subtitle or "",
        fonts.regular(px(subtitle_max_mm), bold=subtitle_bold),
        px(subtitle_max_mm),
        px(subtitle_min_mm),
    )


def split_header_text_boxes(bounds: Tuple[int, int, int, int]) -> Tuple[Tuple[int, int, int, int], Tuple[int, int, int, int]]:
    """拆分中文标题和英文副标题的文本区域，压缩上下间距。"""

    left, top, right, bottom = bounds
    height = bottom - top
    center = top + height // 2
    title_box = (left + 2, center - round(height * 0.30), right - 2, center + round(height * 0.02))
    subtitle_box = (left + 2, center - round(height * 0.04), right - 2, center + round(height * 0.28))
    return title_box, subtitle_box


def text_style_mm(role: str) -> Tuple[float, float, bool]:
    """返回文本最大字号、最小字号和粗体配置，单位为毫米。"""

    styles = {
        "value": (3.15, 2.05, True),
        "title": (2.8, 1.9, True),
        "subtitle": (2.8, 1.9, True),
    }
    return styles[role]


def draw_text_in_box(
    draw: ImageDraw.ImageDraw,
    bounds: Tuple[int, int, int, int],
    text: str,
    font: ImageFont.FreeTypeFont,
    max_size: int,
    min_size: int,
    align: str = "center",
) -> None:
    """在指定区域内自动缩小字号并绘制文本。"""

    if not text:
        return

    path = Path(font.path) if hasattr(font, "path") else choose_font(["msyh.ttc", "simhei.ttf", "arial.ttf"])
    selected = font
    lines = str(text).splitlines() or [str(text)]
    for size in range(max_size, min_size - 1, -1):
        selected = ImageFont.truetype(str(path), size)
        text_width, text_height = measure_lines(draw, lines, selected)
        if text_width <= bounds[2] - bounds[0] and text_height <= bounds[3] - bounds[1]:
            break

    text_width, text_height = measure_lines(draw, lines, selected)
    y = bounds[1] + ((bounds[3] - bounds[1]) - text_height) / 2
    for line in lines:
        bbox = draw.textbbox((0, 0), line, font=selected)
        width = bbox[2] - bbox[0]
        if align == "left":
            x = bounds[0]
        else:
            x = bounds[0] + ((bounds[2] - bounds[0]) - width) / 2
        draw.text((x, y), line, font=selected, fill=(20, 20, 20))
        y += bbox[3] - bbox[1] + 2


def measure_lines(draw: ImageDraw.ImageDraw, lines: Sequence[str], font: ImageFont.FreeTypeFont) -> Tuple[int, int]:
    """测量多行文本尺寸。"""

    widths = []
    heights = []
    for line in lines:
        bbox = draw.textbbox((0, 0), line, font=font)
        widths.append(bbox[2] - bbox[0])
        heights.append(bbox[3] - bbox[1])
    return max(widths or [0]), sum(heights) + max(0, len(lines) - 1) * 2


def draw_code128_barcode(draw: ImageDraw.ImageDraw, value: str, bounds: Tuple[int, int, int, int]) -> None:
    """绘制 Code128 一维码。"""

    patterns = code128_patterns(value)
    total_modules = sum(sum(int(item) for item in pattern) for pattern in patterns)
    quiet = max(6, round((bounds[2] - bounds[0]) * 0.04))
    available_width = bounds[2] - bounds[0] - quiet * 2
    module = available_width / total_modules
    x = bounds[0] + quiet

    for pattern in patterns:
        black = True
        for width_text in pattern:
            width = int(width_text) * module
            if black:
                draw.rectangle((round(x), bounds[1], round(x + width), bounds[3]), fill=(0, 0, 0))
            x += width
            black = not black


def code128_patterns(value: str) -> Sequence[str]:
    """生成 Code128 条码模式。

    偶数位数字使用 Code128-C 压缩宽度；奇数位数字整条使用 Code128-B，
    避免补 0 改变扫码值。
    """

    if not value.isdigit():
        raise ValueError("PO_NUM 只允许为数字")
    if len(value) % 2 != 0:
        return _code128_b_patterns(value)

    codes = [int(value[index : index + 2]) for index in range(0, len(value), 2)]
    start = 105
    checksum = start
    for index, code in enumerate(codes, start=1):
        checksum += index * code
    checksum %= 103
    return [CODE128_PATTERNS[start], *[CODE128_PATTERNS[code] for code in codes], CODE128_PATTERNS[checksum], CODE128_PATTERNS[106]]


def _code128_b_patterns(value: str) -> Sequence[str]:
    """生成 Code128-B 条码模式。"""

    codes = [ord(char) - 32 for char in value]
    start = 104
    checksum = start
    for index, code in enumerate(codes, start=1):
        checksum += index * code
    checksum %= 103
    return [CODE128_PATTERNS[start], *[CODE128_PATTERNS[code] for code in codes], CODE128_PATTERNS[checksum], CODE128_PATTERNS[106]]


def _load_mapping(payload: Any) -> Mapping[str, Any]:
    if isinstance(payload, LabelData):
        return payload.__dict__
    if isinstance(payload, bytes):
        payload = payload.decode("utf-8")
    if isinstance(payload, str):
        payload = json.loads(payload)
    if not isinstance(payload, Mapping):
        raise ValueError("打印数据必须是 JSON 对象或字典")
    return payload


def _read_text(raw: Mapping[str, Any], *keys: str) -> str:
    for key in keys:
        if key in raw and raw[key] is not None:
            return str(raw[key]).strip()
    return ""


def _format_weight(value: str) -> str:
    if not value:
        return ""
    if value.upper().endswith("KG"):
        return value
    try:
        float(value)
    except ValueError:
        return value
    return f"{value}KG"


def _inner(bounds: Tuple[int, int, int, int], x_pad: int, y_pad: int) -> Tuple[int, int, int, int]:
    return bounds[0] + x_pad, bounds[1] + y_pad, bounds[2] - x_pad, bounds[3] - y_pad


CODE128_PATTERNS = [
    "212222",
    "222122",
    "222221",
    "121223",
    "121322",
    "131222",
    "122213",
    "122312",
    "132212",
    "221213",
    "221312",
    "231212",
    "112232",
    "122132",
    "122231",
    "113222",
    "123122",
    "123221",
    "223211",
    "221132",
    "221231",
    "213212",
    "223112",
    "312131",
    "311222",
    "321122",
    "321221",
    "312212",
    "322112",
    "322211",
    "212123",
    "212321",
    "232121",
    "111323",
    "131123",
    "131321",
    "112313",
    "132113",
    "132311",
    "211313",
    "231113",
    "231311",
    "112133",
    "112331",
    "132131",
    "113123",
    "113321",
    "133121",
    "313121",
    "211331",
    "231131",
    "213113",
    "213311",
    "213131",
    "311123",
    "311321",
    "331121",
    "312113",
    "312311",
    "332111",
    "314111",
    "221411",
    "431111",
    "111224",
    "111422",
    "121124",
    "121421",
    "141122",
    "141221",
    "112214",
    "112412",
    "122114",
    "122411",
    "142112",
    "142211",
    "241211",
    "221114",
    "413111",
    "241112",
    "134111",
    "111242",
    "121142",
    "121241",
    "114212",
    "124112",
    "124211",
    "411212",
    "421112",
    "421211",
    "212141",
    "214121",
    "412121",
    "111143",
    "111341",
    "131141",
    "114113",
    "114311",
    "411113",
    "411311",
    "113141",
    "114131",
    "311141",
    "411131",
    "211412",
    "211214",
    "211232",
    "2331112",
]
