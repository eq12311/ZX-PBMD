# -*- coding: utf-8 -*-
"""
众鑫抽棒芯视觉软件SRS功能表生成脚本
根据ABR项目格式和通信协议文档生成SRS功能表
"""

import openpyxl
from openpyxl.styles import Font, Alignment, Border, Side, PatternFill
from openpyxl.utils import get_column_letter

# 创建工作簿
wb = openpyxl.Workbook()
# 删除默认工作表
if 'Sheet' in wb.sheetnames:
    del wb['Sheet']

# ==================== Sheet1: 众鑫抽棒芯视觉系统SRS ====================
ws1 = wb.create_sheet('众鑫抽棒芯视觉系统SRS')

# 设置列宽
ws1.column_dimensions['A'].width = 6
ws1.column_dimensions['B'].width = 12
ws1.column_dimensions['C'].width = 18
ws1.column_dimensions['D'].width = 18
ws1.column_dimensions['E'].width = 40
ws1.column_dimensions['F'].width = 15
ws1.column_dimensions['G'].width = 30
ws1.column_dimensions['H'].width = 30
ws1.column_dimensions['I'].width = 12

# 表头
headers = ['序号', '功能模块', '一级指标', '二级指标', '功能说明', '功能模型', '功能指标', '测试结论', '备注']
ws1.append(headers)

# 设置表头样式
header_font = Font(bold=True, size=11)
header_alignment = Alignment(horizontal='center', vertical='center', wrap_text=True)
header_fill = PatternFill(start_color='D9E1F2', end_color='D9E1F2', fill_type='solid')

for col in range(1, 10):
    cell = ws1.cell(1, col)
    cell.font = header_font
    cell.alignment = header_alignment
    cell.fill = header_fill

# 设置边框样式
thin_border = Border(
    left=Side(style='thin'),
    right=Side(style='thin'),
    top=Side(style='thin'),
    bottom=Side(style='thin')
)

# 功能数据
functions = [
    # 1. PVC管抓取识别
    {
        'module': '视觉定位',
        'level1': 'PVC管抓取识别',
        'level2': '抓取点识别',
        'desc': '识别托盘上PVC管抓取槽位中心的3D坐标和角度，用于机械臂精确抓取。系统通过YOLOv8-Seg实例分割模型检测PVC管区域，结合深度图计算抓取点的空间坐标（X, Y, Z）和PVC管宽度，输出到机械臂坐标系。',
        'model': 'YOLOv8-Seg实例分割 + 深度图3D投影',
        'metrics': 'Z精度误差≤±10mm\nXY精度误差≤±10mm\n角度误差≤±1°\n识别时间≤2s\n识别失败率<0.01%\n重复精度≤5mm',
        'test': '对托盘上不同位置的PVC管进行识别测试，验证抓取点坐标精度和重复性。使用标准尺寸PVC管，在不同光照条件下测试，检测识别成功率和精度稳定性。',
        'note': ''
    },
    {
        'module': '',
        'level1': '',
        'level2': 'PVC管宽度测量',
        'desc': '检测PVC管的宽度尺寸，用于判断PVC管规格是否正确，以及辅助机械臂抓取姿态调整。',
        'model': 'YOLOv8-Seg分割边界 + 像素宽度计算',
        'metrics': '宽度精度误差≤±5mm\n测量重复性≤3mm',
        'test': '使用不同规格PVC管进行测试，验证宽度测量精度。',
        'note': ''
    },
    # 2. PVC管托盘识别
    {
        'module': '容器识别',
        'level1': 'PVC管托盘识别',
        'level2': '立柱端面识别',
        'desc': '识别托盘两立柱的端面3D坐标，用于确定托盘位置和姿态。通过深度图切片提取立柱端面区域，识别黑色色块并计算中心坐标。',
        'model': '深度切片 + 黑色色块识别 + 3D投影',
        'metrics': 'Z精度误差≤±15mm\nXY精度误差≤±10mm\n识别时间≤1.5s',
        'test': '在不同位置和角度放置托盘，测试立柱识别精度和稳定性。',
        'note': ''
    },
    {
        'module': '',
        'level1': '',
        'level2': '托盘角度识别',
        'desc': '计算托盘相对于相机坐标系的旋转角度，用于机械臂坐标系转换。基于两立柱连线计算角度。',
        'model': '霍夫直线检测 + 角度计算',
        'metrics': '角度误差≤±1°\n角度重复性≤0.5°',
        'test': '在不同角度放置托盘，测试角度识别精度。',
        'note': ''
    },
    {
        'module': '',
        'level1': '',
        'level2': '底板边界识别',
        'desc': '识别托盘底板的边界区域，用于判断托盘是否为空（非空托盘无法放置PVC管）。通过边缘检测识别底板轮廓。',
        'model': 'Canny边缘检测 + 霍夫直线检测',
        'metrics': '边界识别准确率≥99%\n识别时间≤0.5s',
        'test': '测试空托盘和非空托盘的识别准确性。',
        'note': '非空托盘返回错误码2004'
    },
    # 3. 棒芯位置识别
    {
        'module': '视觉定位',
        'level1': '棒芯位置识别',
        'level2': '左侧棒芯识别',
        'desc': '识别左侧棒芯的3D坐标、宽度和角度。通过圆柱体检测算法识别棒芯位置，输出抓取点坐标和棒芯姿态参数。',
        'model': '圆柱体检测 + 两阶段深度滤波',
        'metrics': 'Z精度误差≤±20mm\nXY精度误差≤±10mm\n角度误差≤±1°\n识别时间≤2s\n识别失败率<0.01%',
        'test': '在不同位置放置棒芯，测试识别精度和成功率。',
        'note': '输入参数lr=0表示左侧'
    },
    {
        'module': '',
        'level1': '',
        'level2': '右侧棒芯识别',
        'desc': '识别右侧棒芯的3D坐标、宽度和角度。算法与左侧棒芯识别相同。',
        'model': '圆柱体检测 + 两阶段深度滤波',
        'metrics': 'Z精度误差≤±20mm\nXY精度误差≤±10mm\n角度误差≤±1°\n识别时间≤2s\n识别失败率<0.01%',
        'test': '在不同位置放置棒芯，测试识别精度和成功率。',
        'note': '输入参数lr=1表示右侧'
    },
    {
        'module': '',
        'level1': '',
        'level2': '棒芯宽度测量',
        'desc': '测量棒芯的宽度尺寸，用于判断棒芯规格是否符合要求。',
        'model': '圆柱体拟合 + 宽度计算',
        'metrics': '宽度精度误差≤±5mm\n测量重复性≤3mm',
        'test': '使用不同规格棒芯测试宽度测量精度。',
        'note': ''
    },
    # 4. 布卷暂存位棒芯识别
    {
        'module': '视觉定位',
        'level1': '布卷暂存位棒芯识别',
        'level2': '棒芯端点识别',
        'desc': '识别布卷暂存位棒芯端点的3D坐标，用于机械臂定位。算法与棒芯位置识别相同。',
        'model': '圆柱体检测 + 两阶段深度滤波',
        'metrics': 'Z精度误差≤±10mm\nXY精度误差≤±10mm\n识别时间≤1.5s\n识别失败率<0.01%',
        'test': '在暂存位放置棒芯，测试端点识别精度。',
        'note': '使用locateCore任务类型'
    },
    # 5. 二维码识别
    {
        'module': '视觉定位',
        'level1': '二维码识别',
        'level2': '二维码ID读取',
        'desc': '识别指定位置二维码标签，获取二维码ID和3D坐标。支持多个二维码同时识别，返回每个二维码的ID和空间位置。',
        'model': '二维码识别算法',
        'metrics': 'Z精度误差≤±20mm\nXY精度误差≤±10mm\n识别时间≤1s\n识别失败率<0.01%',
        'test': '在不同位置和角度放置二维码，测试识别成功率和精度。',
        'note': '输入参数qrID指定要识别的二维码ID'
    },
    {
        'module': '',
        'level1': '',
        'level2': '二维码坐标计算',
        'desc': '计算二维码在相机坐标系下的3D坐标（X, Y, Z）和像素坐标（px, py），用于精确定位。',
        'model': '深度图投影 + 坐标变换',
        'metrics': '坐标精度误差≤±10mm',
        'test': '验证二维码坐标计算精度。',
        'note': '返回格式：[id, x, y, z, px, py]'
    },
    # 6. 布捆直径识别
    {
        'module': '尺寸测量',
        'level1': '布捆直径识别',
        'level2': '直径测量',
        'desc': '识别布捆的3D中心坐标和直径尺寸。通过多ROI深度统计滤波算法计算布捆直径。',
        'model': '多ROI深度统计滤波',
        'metrics': 'Z精度误差≤±15mm\nXY精度误差≤±10mm\n直径精度误差≤±15mm\n识别时间≤1.5s\n识别失败率<0.01%',
        'test': '使用不同直径布捆测试测量精度。',
        'note': '输出：中心坐标(x,y,z)和直径diameter'
    },
    {
        'module': '',
        'level1': '',
        'level2': '布捆中心定位',
        'desc': '计算布捆在相机坐标系下的中心位置，用于机械臂定位。',
        'model': '深度图质心计算',
        'metrics': '中心定位精度≤±10mm',
        'test': '验证布捆中心定位精度。',
        'note': ''
    },
    # 7. 系统管理
    {
        'module': '系统管理',
        'level1': '自检功能',
        'level2': '相机状态检测',
        'desc': '检测相机连接状态，包括相机是否在线、是否正常工作。',
        'model': '设备状态检测',
        'metrics': '检测时间≤1s',
        'test': '测试相机在线/离线状态的正确检测。',
        'note': '相机离线返回错误码9002'
    },
    {
        'module': '',
        'level1': '',
        'level2': '模型状态检测',
        'desc': '检测YOLO模型是否正常加载，确保视觉识别功能可用。',
        'model': '模型加载状态检查',
        'metrics': '检测时间≤1s',
        'test': '测试模型加载状态的正确检测。',
        'note': ''
    },
]

# 填充数据
row_num = 2
for func in functions:
    ws1.append([
        f'=ROW()-1',
        func['module'],
        func['level1'],
        func['level2'],
        func['desc'],
        func['model'],
        func['metrics'],
        func['test'],
        func['note']
    ])
    row_num += 1

# 设置所有单元格样式
for row in ws1.iter_rows(min_row=1, max_row=row_num, min_col=1, max_col=9):
    for cell in row:
        cell.border = thin_border
        cell.alignment = Alignment(vertical='top', wrap_text=True)
        if cell.row == 1:
            continue

# ==================== Sheet2: 系统错误码定义 ====================
ws2 = wb.create_sheet('系统错误码定义')

# 设置列宽
ws2.column_dimensions['A'].width = 12
ws2.column_dimensions['B'].width = 30
ws2.column_dimensions['C'].width = 12
ws2.column_dimensions['D'].width = 15
ws2.column_dimensions['E'].width = 12
ws2.column_dimensions['F'].width = 40
ws2.column_dimensions['G'].width = 15
ws2.column_dimensions['H'].width = 30
ws2.column_dimensions['I'].width = 12

# 表头
ws2.append(['序号', '功能模块', '错误码', '错误说明', '严重程度', '处理方式', '测试结论', '备注', ''])

# 设置表头样式
for col in range(1, 10):
    cell = ws2.cell(1, col)
    cell.font = header_font
    cell.alignment = header_alignment
    cell.fill = header_fill
    cell.border = thin_border

# 错误码数据
error_codes = [
    {
        'module': '系统',
        'code': 0,
        'desc': '成功',
        'severity': '-',
        'handle': '正常返回',
        'test': '验证正常任务执行后返回0',
        'note': ''
    },
    {
        'module': '系统',
        'code': 9001,
        'desc': '相机忙',
        'severity': '警告',
        'handle': '等待后重试',
        'test': '在相机执行任务期间发送新任务，验证返回9001',
        'note': '相机isbusy=1时返回'
    },
    {
        'module': '系统',
        'code': 9002,
        'desc': '相机离线',
        'severity': '严重',
        'handle': '检查相机连接，重新初始化',
        'test': '断开相机连接后发送任务，验证返回9002',
        'note': '相机offline=1时返回'
    },
    {
        'module': '系统',
        'code': 9003,
        'desc': '无设备',
        'severity': '严重',
        'handle': '检查设备序列号配置',
        'test': '使用不存在的设备号发送任务，验证返回9003',
        'note': '设备ID不在配置列表中'
    },
    {
        'module': 'PVC管抓取识别',
        'code': 1001,
        'desc': '识别失败',
        'severity': '严重',
        'handle': '检查PVC管是否在视野内，调整光照',
        'test': '移除PVC管后执行任务，验证返回1001',
        'note': 'grabPVC任务失败'
    },
    {
        'module': 'PVC管抓取识别',
        'code': 1002,
        'desc': '无PVC管',
        'severity': '严重',
        'handle': '检查托盘上是否有PVC管',
        'test': '空托盘执行任务，验证返回1002',
        'note': ''
    },
    {
        'module': 'PVC管托盘识别',
        'code': 2001,
        'desc': '识别失败',
        'severity': '严重',
        'handle': '检查托盘是否在视野内',
        'test': '移除托盘后执行任务，验证返回2001',
        'note': 'pvcPallet任务失败'
    },
    {
        'module': 'PVC管托盘识别',
        'code': 2002,
        'desc': '托盘角度偏移过大',
        'severity': '警告',
        'handle': '调整托盘位置',
        'test': '旋转托盘超过阈值，验证返回2002',
        'note': ''
    },
    {
        'module': 'PVC管托盘识别',
        'code': 2004,
        'desc': '非空托盘',
        'severity': '警告',
        'handle': '清理托盘后重试',
        'test': '非空托盘执行任务，验证返回2004',
        'note': '托盘上已有PVC管'
    },
    {
        'module': '棒芯位置识别',
        'code': 3001,
        'desc': '识别失败',
        'severity': '严重',
        'handle': '检查棒芯是否在视野内',
        'test': '移除棒芯后执行任务，验证返回3001',
        'note': 'locateCore任务失败'
    },
    {
        'module': '棒芯位置识别',
        'code': 3002,
        'desc': '无棒芯',
        'severity': '严重',
        'handle': '检查指定位置是否有棒芯',
        'test': '无棒芯执行任务，验证返回3002',
        'note': ''
    },
    {
        'module': '布捆直径识别',
        'code': 4001,
        'desc': '识别失败',
        'severity': '严重',
        'handle': '检查布捆是否在视野内',
        'test': '移除布捆后执行任务，验证返回4001',
        'note': 'rollDiameter任务失败'
    },
    {
        'module': '布捆直径识别',
        'code': 4002,
        'desc': '无布捆',
        'severity': '严重',
        'handle': '检查是否有布捆',
        'test': '无布捆执行任务，验证返回4002',
        'note': ''
    },
    {
        'module': '二维码识别',
        'code': 5001,
        'desc': '识别失败',
        'severity': '严重',
        'handle': '检查二维码是否清晰可见',
        'test': '移除二维码后执行任务，验证返回5001',
        'note': 'qrCode任务失败'
    },
    {
        'module': '二维码识别',
        'code': 5002,
        'desc': '二维码不存在',
        'severity': '严重',
        'handle': '检查二维码ID是否正确',
        'test': '使用不存在的qrID，验证返回5002',
        'note': ''
    },
]

# 填充错误码数据
row_num = 2
for idx, error in enumerate(error_codes, start=1):
    ws2.append([
        f'=ROW()-1',
        error['module'],
        error['code'],
        error['desc'],
        error['severity'],
        error['handle'],
        error['test'],
        error['note'],
        ''
    ])
    row_num += 1

# 设置所有单元格样式
for row in ws2.iter_rows(min_row=1, max_row=row_num, min_col=1, max_col=9):
    for cell in row:
        cell.border = thin_border
        cell.alignment = Alignment(vertical='top', wrap_text=True)
        if cell.row == 1:
            continue

# 保存文件
output_file = r'D:\project\ZX_CBX_Visul\众鑫抽棒芯视觉软件SRS功能表V1.0B(陈伟20260128).xlsx'
wb.save(output_file)
print(f'SRS功能表已生成: {output_file}')
