#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
RCS客户端模块

用于给两个上位机发送指令
"""

import socket
import json
import time
import logging
from logging import handlers
import os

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
        th = handlers.TimedRotatingFileHandler(filename=filename, when=when, backupCount=backCount, encoding='utf-8')
        th.setFormatter(format_str)
        self.logger.addHandler(sh)
        self.logger.addHandler(th)

def loginit():
    basedir = os.path.abspath(os.path.dirname(__file__))
    log_path = os.path.join(basedir, 'rcsLogs')
    if not os.path.exists(log_path):
        os.mkdir(log_path)
    log_filename = time.strftime("%F") + '.log'
    log_name = os.path.join(log_path, log_filename)
    return Logger(log_name, level='debug')

class RCSClient:
    """RCS客户端类"""
    def __init__(self):
        self.log = loginit()
        self.seq_num = 0
    
    def connect(self, host, port):
        """连接到服务器"""
        try:
            socket_obj = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            socket_obj.connect((host, port))
            self.log.logger.info(f"成功连接到服务器: {host}:{port}")
            return socket_obj
        except Exception as e:
            self.log.logger.error(f"连接服务器失败: {e}")
            return None
    
    def disconnect(self, socket_obj):
        """断开连接"""
        if socket_obj:
            try:
                socket_obj.close()
                self.log.logger.info("已断开连接")
            except Exception as e:
                self.log.logger.error(f"断开连接失败: {e}")
    
    def build_packet(self, msg_type, json_dict):
        """构造符合协议的二进制包"""
        json_bytes = json.dumps(json_dict, ensure_ascii=False).encode('utf-8')
        header = bytearray(10)
        header[0] = 0xAC               # 同步字节
        header[1] = 0x01               # 协议版本
        header[2:4] = self.seq_num.to_bytes(2, 'big')      # 序号
        header[4:6] = msg_type.to_bytes(2, 'big')     # 报文类型
        header[6:10] = len(json_bytes).to_bytes(4, 'big')  # 数据长度
        self.seq_num = (self.seq_num + 1) % 65536
        return header + json_bytes
    
    def recv_all(self, socket_obj, n):
        """可靠接收 n 字节"""
        data = bytearray()
        while len(data) < n:
            packet = socket_obj.recv(n - len(data))
            if not packet:
                return None
            data.extend(packet)
        return data
    
    def send_message(self, host, port, msg_type, data):
        """发送消息到服务器"""
        socket_obj = self.connect(host, port)
        if not socket_obj:
            return None
        
        try:
            packet = self.build_packet(msg_type, data)
            socket_obj.sendall(packet)
            
            # 接收响应
            header = self.recv_all(socket_obj, 10)
            if not header:
                self.log.logger.error("接收响应失败: 无数据")
                return None
            
            # 解析头部
            sync_byte = header[0]
            version = header[1]
            seq_num = int.from_bytes(header[2:4], 'big')
            resp_msg_type = int.from_bytes(header[4:6], 'big')
            data_len = int.from_bytes(header[6:10], 'big')
            
            # 验证同步字节和版本
            if sync_byte != 0xAC or version != 0x01:
                self.log.logger.warning(f"无效包头: sync={hex(sync_byte)}, ver={version}")
                return None
            
            # 接收JSON数据
            json_data = b''
            if data_len > 0:
                json_data = self.recv_all(socket_obj, data_len)
                if not json_data:
                    self.log.logger.error("接收响应数据失败")
                    return None
            
            # 解析JSON
            if json_data:
                try:
                    resp = json.loads(json_data.decode('utf-8'))
                    self.log.logger.info(f"收到响应 [seq={seq_num}, type={resp_msg_type}]: {resp}")
                    return resp
                except Exception as e:
                    self.log.logger.error(f"JSON解析失败: {e}")
                    return None
            
        except Exception as e:
            self.log.logger.error(f"发送消息失败: {e}")
            return None
        finally:
            self.disconnect(socket_obj)
    

    

    
    def send_lc_task(self):
        """发送LC任务到0.0.0.0:23311"""
        data = {
            "act_name": "LC",
            "act_id": "PBMD_1772436615856",
            "act_parameter": {
                "materialID": "test_wl",
                "count": 2,
                "startAddress": [
                    {
                        "location": "ssj",
                        "number": "tp1",
                        "count": 1,
                        "stateList": "full"
                    }
                ],
                "endAddress": [
                    {
                        "location": "cptp",
                        "number": "tp2",
                        "count": 0,
                        "stateList": "empty"
                    }
                ]
            }
        }
        return self.send_message("127.0.0.1", 23311, 2200, data)

if __name__ == "__main__":
    # 测试RCS客户端
    client = RCSClient()
    
    # 发送LC任务
    lc_response = client.send_lc_task()
    print(f"LC任务响应: {lc_response}")
