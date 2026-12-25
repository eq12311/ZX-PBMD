from array import typecodes
import socket
from struct import pack
import threading
from tkinter import Button
from typing import Counter, Type
import time
import traceback
import queue
import json
import re
import sys
from datetime import datetime
#from StateManager import *
import struct
import logging
from logging import handlers
import os
from unittest import result
from pymodbus.client import ModbusTcpClient

class PLCConnect(threading.Thread):
    def __init__(self,st_host,n_port):
        threading.Thread.__init__(self, name="PLCConnect")
        self.lock = threading.Lock()
        self.log = loginit()
        self.client = None
        self.st_host = st_host
        self.n_port = n_port
        self.links = []
        self.sendthread = threading.Thread(target=self.Sender, name='PLCSender', daemon=True)
        self.readCoils = None
        self.readDiscrete = None
        self.readHoldingRegisters = None
        self.readInputRegisters = None
        
        # 连接状态和重连机制
        self.connected = False
        self.offline_time = None
        self.heartbeat_thread = None

    def getStep(self):
        try:
            if len(self.links) == 0:
                return False
            for link in self.links:
                if link['State'] == True:
                   return link
            return False
        except Exception as e:
            self.log.logger.info('PLC Error:' + str(e.args))

    def Sender(self):
        while True:
            #link = self.getStep()
            #if link != False:
            #    self.executionStep(link)
            time.sleep(0.01)

    
    def executionStep(self,link):  # 执行步骤   函数处理是否连接完成
        if link == None:
            return False
        max_retries = 3  # 设置最大重试次数
        retries = 0
    
        while retries < max_retries:
            try:
                # 检查客户端是否连接
                if not self.client or not self.client.is_socket_open():
                    print("PLC client not connected, reconnecting...")
                    self.doConnect()
                    if not self.client:
                        retries += 1
                        continue
                
                # (1) 读单个或者多个线圈寄存器|0x01|
                if link['typeID'] == "readCoils":
                    self.readCoils = self.client.read_coils(link['address'])
                    if not self.readCoils.isError():  # 检查是否为错误响应
                        print("readCoils successfully")
                        link['State'] = False
                        print(self.readCoils.bits)
                        return True

                # (2) 读离散量输入寄存器|0x02|
                elif link['typeID'] == "readDiscrete":
                    self.readDiscrete = self.client.read_discrete_inputs(link['address'])
                    if not self.readDiscrete.isError():  # 检查是否为错误响应
                        print("readDiscrete successfully")
                        link['State'] = False
                        print(self.readDiscrete.bits)
                        return True
                    

                # (3) 读保持寄存器 |0x03|
                elif link['typeID'] == "readHoldingRegisters":
                    self.readHoldingRegisters = self.client.read_holding_registers(link['address'])
                    if not self.readHoldingRegisters.isError():  # 检查是否为错误响应
                        print("readHoldingRegisters successfully")
                        link['State'] = False
                        print(self.readHoldingRegisters.registers)
                        return True
                    

                # (4) 读输入寄存器|0x04|
                elif link['typeID'] == "readInputRegisters":
                    self.readInputRegisters = self.client.read_input_registers(link['address'])
                    if not self.readInputRegisters.isError():  # 检查是否为错误响应
                        print("readInputRegisters successfully")
                        link['State'] = False
                        print(self.readInputRegisters.registers)
                        return True

                # (5) 写单个线圈寄存器|0x05|
                elif link['typeID'] == "writeSingleCoil":
                    response = self.client.write_coil(link['address'], link['values'])
                    if not response.isError():  # 检查是否为错误响应
                        print("writeSingleCoil successfully")
                        link['State'] = False
                        return True

                # (6) 写单个保持寄存器|0x06|
                elif link['typeID'] == "writeSingleRegister":
                    response = self.client.write_register(link['address'], link['values'])
                    if not response.isError():  # 检查是否为错误响应
                        print("writeSingleRegister successfully")
                        link['State'] = False
                        return True

                # (7) 写多个保持寄存器|0x10|
                elif link['typeID'] == "writeMultipleRegisters":
                        response = self.client.write_registers(link['address'], link['values'])
                        if not response.isError():  # 检查是否为错误响应
                            print("writeMultipleRegisters successfully")
                            link['State'] = False
                            return True

                # (8) 写多个线圈寄存器|0x0F|
                elif link['typeID'] == "writeMultipleCoils":
                    response = self.client.write_coils(link['address'], link['values'])
                    if not response.isError():  # 检查是否为错误响应
                        print("writeMultipleCoils successfully")
                        link['State'] = False
                        return True

                # 如果没有匹配的操作类型，返回失败
                print(f"Unknown operation type: {link['typeID']}")
                return False

            except Exception as e:
                print(f"Modbus operation failed due to: {e}")
                retries += 1            
                # 尝试重新连接
                self.doConnect()
    
        # 如果达到最大重试次数，返回False表示操作失败
        print("Maximum retries reached, operation failed.")
        return False

    def doConnect(self):
        while True:
            try:
                self.client = ModbusTcpClient(self.st_host, port=self.n_port)
                if self.client.connect():
                    print("connect to " +self.st_host+","+str(self.n_port))
                    self.connected = True
                    self.offline_time = None
                    return self.client
            except Exception as e:
                print(f"Connection failed: {e}. Retrying...")
                self.connected = False
                self.offline_time = datetime.now()
                time.sleep(3)  # 等待3秒后重试
    
    def is_connected(self):
        """检查PLC是否连接"""
        return self.connected and self.client and self.client.is_socket_open()
    
    def heartbeat_check(self):
        """心跳检测线程"""
        while True:
            try:
                time.sleep(5)  # 每5秒检测一次
                if not self.is_connected():
                    if self.connected:  # 之前是连接状态
                        self.log.logger.error(f"PLC掉线! IP: {self.st_host}")
                        self.connected = False
                        self.offline_time = datetime.now()
                    # 尝试重连
                    try:
                        self.doConnect()
                        if self.connected:
                            self.log.logger.info(f"PLC重连成功! IP: {self.st_host}")
                    except Exception as e:
                        self.log.logger.error(f"PLC重连失败: {e}")
            except Exception as e:
                self.log.logger.error(f"心跳检测异常: {e}")
   
   # 疑惑 ？ 
    def run(self):
        self.doConnect()
        self.sendthread.start()
        
        # 启动心跳检测线程
        self.heartbeat_thread = threading.Thread(target=self.heartbeat_check, daemon=True)
        self.heartbeat_thread.start()
        
        while True:
            try:
                #限位急停
                while True:
                    time.sleep(0.1)#暂时无法使用
                #此处可添加状态管理
            except Exception as e:
                self.doConnect()
                
    #开合左:0x206 开合右:0x208 
    #伸缩左:0x202 伸缩右:0x204
    #升降左:0x200 升降右:0x1FE
    def upperReadHoldingRegisters(self,address,quantity): # 读      
        link ={'State': True, 'typeID': "readHoldingRegisters", 'address': address, 'quantity': quantity, 'unit': 1}
        if self.executionStep(link):
            return self.readHoldingRegisters.registers
        else:
            return None
        #    self.links = links
        #    print("读取数据中...")
        #while self.getStep() != False:
        #    time.sleep(0.1)
        #if self.readHoldingRegisters.registers:
        #    reg0 = self.readHoldingRegisters.registers[0]
        #    reg1 = self.readHoldingRegisters.registers[1]
        #    combined_value = (reg1 << 16) | reg0
        #    return combined_value
        #else:
        #    return None          
                
    def writeSingleRegister(self,address,value):#单发参数 
        link = {'State':True, 'typeID': "writeSingleRegister",'address':address,'values':value,'unit':1}
        return self.executionStep(link)
                
    def writeMultipleRegisters(self,address,data):#多发参数
        link = {'State':True, 'typeID': "writeMultipleRegisters",'address':address,'values':data,'unit':1}#写多个
        return self.executionStep(link)
    def writeMultipleRegisters_int(self,address,data):#多发参数
        link = {'State':True, 'typeID': "writeMultipleRegisters",'address':address,'values':data,'unit':0}#写多个
        return self.executionStep(link)      
    def writeSingleCoil0110(self,address,data):#多发参数
        link = {'State':True, 'typeID': "writeSingleCoil",'address':address,'values':data,'unit':1}#写多个
        return self.executionStep(link)

    def pack(self,value): #负数打包
        if not (-32768 <= value <= 32767):
            raise ValueError("Value out of range for 16-bit signed integer")
        return struct.unpack('h', struct.pack('h', value))[0]
    
    def change(self,value): #高低位转换
        low_register = value & 0xFFFF        # 取低 16 位
        high_register = (value >> 16) & 0xFFFF  # 取高 16 位
        return low_register,high_register
    
    def value_handling1(self, speed, distance):
        # 判断速度和距离是否为负数，并进行相应的处理
        fspeed = self.pack(speed) if speed < 0 else speed
        fdistance = self.pack(distance) if distance < 0 else distance
        
        # 对处理后的速度和距离进行转换
        speed1 = self.change(fspeed)
        distance1 = self.change(fdistance)
        
        # 将转换后的数据合并并返回
        data = speed1 + distance1
        return data
    
class Logger(object):
    level_relations = {
        'debug':logging.DEBUG,
        'info':logging.INFO,
        'warning':logging.WARNING,
        'error':logging.ERROR,
        'crit':logging.CRITICAL
    }#日志级别关系映射

    def __init__(self,filename,level='info',when='D',backCount=3,fmt='【%(asctime)s】  %(message)s'):#- %(pathname)s[line:%(lineno)d] - %(levelname)s:
        self.logger = logging.getLogger(filename)
        format_str = logging.Formatter(fmt)#设置日志格式
        self.logger.setLevel(self.level_relations.get(level))#设置日志级别
        sh = logging.StreamHandler()#往屏幕上输出
        sh.setFormatter(format_str) #设置屏幕上显示的格式
        th = handlers.TimedRotatingFileHandler(filename=filename,when=when,backupCount=backCount,encoding='utf-8')#往文件里写入#指定间隔时间自动生成文件的处理器
        #实例化TimedRotatingFileHandler
        #interval是时间间隔，backupCount是备份文件的个数，如果超过这个个数，就会自动删除，when是间隔的时间单位，单位有以下几种：
        # S 秒
        # M 分
        # H 小时、
        # D 天、
        # W 每星期（interval==0时代表星期一）
        # midnight 每天凌晨
        th.setFormatter(format_str)#设置文件里写入的格式
        self.logger.addHandler(sh) #把对象加到logger里
        self.logger.addHandler(th)

def loginit():
    basedir = os.path.abspath(os.path.dirname(__file__))
    log_path = os.path.join(basedir, 'PLCLogs' )  # 日志根目录 ../logs/
    if not os.path.exists(log_path):
        os.mkdir(log_path)
    log_filename = time.strftime("%F") + '.log'
    log_name = os.path.join(log_path,log_filename)
    return Logger(log_name,level='debug')

