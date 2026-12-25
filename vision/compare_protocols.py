#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""对比两个协议Excel文件"""

from openpyxl import load_workbook
import json

def read_excel_protocol(file_path):
    """读取Excel协议文件"""
    wb = load_workbook(file_path, data_only=True)
    result = {}

    for sheet_name in wb.sheetnames:
        ws = wb[sheet_name]
        sheet_data = []
        for row in ws.iter_rows(values_only=True):
            # 过滤空行
            if any(cell is not None for cell in row):
                sheet_data.append([str(cell) if cell is not None else "" for cell in row])
        result[sheet_name] = sheet_data

    return result

def format_protocol_output(protocol_data):
    """格式化输出协议内容"""
    output = []
    for sheet_name, data in protocol_data.items():
        output.append(f"\n{'='*60}")
        output.append(f"工作表: {sheet_name}")
        output.append('='*60)
        for row in data:
            output.append(' | '.join(row))
    return '\n'.join(output)

# 读取两个协议文件
print("正在读取原协议（众鑫抽棒芯）...")
old_protocol = read_excel_protocol("众鑫抽棒芯上位机与视觉通信协议json版本V0.1B(陈伟20260128).xlsx")

print("\n正在读取新协议（胚布码垛）...")
new_protocol = read_excel_protocol("胚布码垛上位机与视觉通信协议json版本V0.1A(陈伟20260204).xlsx")

print("\n" + "="*80)
print("原协议内容（众鑫抽棒芯）")
print("="*80)
print(format_protocol_output(old_protocol))

print("\n\n" + "="*80)
print("新协议内容（胚布码垛）")
print("="*80)
print(format_protocol_output(new_protocol))

# 保存到文件
with open("protocol_comparison.txt", "w", encoding="utf-8") as f:
    f.write("="*80 + "\n")
    f.write("原协议内容（众鑫抽棒芯 V0.1B）\n")
    f.write("="*80 + "\n")
    f.write(format_protocol_output(old_protocol))
    f.write("\n\n" + "="*80 + "\n")
    f.write("新协议内容（胚布码垛 V0.1A）\n")
    f.write("="*80 + "\n")
    f.write(format_protocol_output(new_protocol))

print("\n\n协议对比已保存到 protocol_comparison.txt")
