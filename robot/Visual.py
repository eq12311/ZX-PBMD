#视觉通讯
#from gettext import npgettext
#from nis import match
import socket
import threading
import time
import traceback
import math
import queue
from struct import pack , unpack
from unittest import result
import numpy as np
from datetime import datetime
import json
import logging
from logging import handlers
import os
import re
class VisualConnect(threading.Thread):
    def __init__(self,st_host,n_port):
        threading.Thread.__init__(self, name="ManagementConnect")
        self.lock = threading.Lock()
        self.st_host = st_host
        self.n_port = n_port
        # 队列
        self.selfCheckFeedbackQueue = queue.Queue()#自检反馈
        self.boxFeedbackQueue = queue.Queue()#纸箱抓取点识别反馈
        self.palletCenterFeedbackQueue = queue.Queue()#托盘中心识别反馈
        self.placementLocationFeedbackQueue = queue.Queue()#放置位置识别反馈
        self.beltBoxFeedbackQueue = queue.Queue()#托盘中心识别反馈
        self.QRCodeFeedbackQueue = queue.Queue()#放置位置识别反馈
        self.boxHeightFeedbackQueue = queue.Queue()#识别纸箱高度识别反馈

        #self.recv = queue.Queue()
        self.squeue = queue.Queue()
        self.sck = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        # 线程
        self.sck.bind((self.st_host, self.n_port))
        self.sck.listen(5)
        self.connection = None
        self.address = None
        self.sendthread = threading.Thread(target=self.Sender, name='ManagementSender', daemon=True)
        self.state = threading.Condition()
        self.sendPaused = True
        self.lastbuff = ""
        self.Number = 0
        self.log = loginit()
        self.log.logger.info("连接视觉程序模块初始化")
    def run(self):

        # 启动
        self.sendthread.start() 
        self.connection,self.address = self.sck.accept()
        self.threadResume()              
        while True:
            try:
                self.connection.settimeout(300)
                data = self.connection.recv(1024)
                
                if len(data) :
                    packages = self.ParsePackage(data)#数据包解析
                    self.log.logger.info("recv:{}".format(data))
                    #self.recv.put(packages)
                       # self.rqueue.put(msg)#将消息存入接收队列
            except OSError:
                traceback.print_exc()
                self.threadPause()
                self.connection.close()
                time.sleep(1)
                self.connection,self.address = self.sck.accept()  
                self.threadResume()
            except Exception as e:
                self.log.logger.info('other error occur:{}'.format(str(e)))
                traceback.print_exc()
                self.threadPause()
                self.connection.close()
                time.sleep(1)
                self.connection,self.address = self.sck.accept()  
                self.threadResume()
    # 挂起线程
    def threadPause(self):
        with self.state:
            self.sendPaused = True
    # 恢复线程运行
    def threadResume(self):
        with self.state:
            self.sendPaused = False
            self.state.notify()

    def Sender(self):
        while True:
            try:
                with self.state:
                    if self.sendPaused:
                        self.state.wait()
                msg = self.squeue.get()
                self.connection.send(msg)
                self.log.logger.info("send:{}".format(msg))
            except OSError:
                traceback.print_exc()
                self.threadPause()
            except Exception as e:
                self.log.logger.info('other error occur:{}'.format(str(e)))
                traceback.print_exc()
                self.threadPause()

    def extract_jsons(self,data):
        """
        从字节流中提取所有的 JSON 数据。

        :param data: 接收到的字节流
        :return: 提取的 JSON 数据列表和剩余的缓冲区数据
        """
        jsons = []
        buffer0 = data.decode('utf-8', errors='ignore')
        buffer = data.decode('utf-8', errors='ignore')  # 将字节流解码为字符串，忽略解码错误
        decoder = json.JSONDecoder()
        buffer = self.lastbuff+buffer
        last_start_pos = 0
        find_pos = 0
        while buffer:
            try:
                # 尝试解析 JSON 数据
                json_obj, end_pos = decoder.raw_decode(buffer)
                
                # 移除已解析的部分
                buffer = buffer[end_pos:].lstrip()
                if ('eid' in json.dumps(json_obj, indent=4))or(('result' in json.dumps(json_obj, indent=4))):
                    jsons.append(json_obj)
                    find_pos = find_pos+end_pos
            except json.JSONDecodeError as e:
                # 如果解析失败，可能是数据不完整或格式不正确
                print(f"JSON decode error: {e}")
                # 尝试找到下一个可能的 JSON 开始位置                
                start_pos = buffer.find('{')
                if last_start_pos == start_pos:
                    start_pos += 1
                if start_pos != -1 and start_pos < len(buffer):
                    buffer = buffer[start_pos:]
                else:
                    # 如果找不到下一个可能的 JSON 开始位置，退出循环
                    break
                last_start_pos = start_pos

        return jsons, buffer0[find_pos:]



    # 接收数据解析
    def ParsePackage(self, data):
        jsons, buffer = self.extract_jsons(data)
        current_time = datetime.now()
        formatted_time = current_time.strftime('%Y-%m-%d %H:%M:%S')
        for item in jsons:
            json_str = json.dumps(item, indent=4)
            self.log.logger.info(json_str)
            if ('eid' in item) and ('type' in item) and ('data' in item) and ('taskNum' in item):
                message = {
                "result": "true",
                "taskNum": item['taskNum'], 
                "time": formatted_time,
                } 
                json_data =  json.dumps(message)
                self.squeue.put(bytes(json_data, encoding='utf8'))
                if item['type'] == 'selfCheckFeedback':
                    self.selfCheckFeedbackQueue.put(item)
                if item['type'] == 'boxFeedback':
                    self.boxFeedbackQueue.put(item)
                if item['type'] == 'palletCenterFeedback':
                    self.palletCenterFeedbackQueue.put(item)
                if item['type'] == 'placementLocationFeedback':
                    self.placementLocationFeedbackQueue.put(item)
                if item['type'] == 'beltBoxFeedback':
                    self.beltBoxFeedbackQueue.put(item)
                if item['type'] == 'QRCodeFeedback':
                    self.QRCodeFeedbackQueue.put(item)
                if item['type'] == 'boxHeightFeedback':
                    self.boxHeightFeedbackQueue.put(item)
            if 'result' in item:
                self.log.logger.info("收到视觉提交成功响应")

        if  len(buffer)>5000:
            self.lastbuff = ""
        else:
            self.lastbuff = buffer
        return data

    def Identification_box(self,dev,task,SN):
        current_time = datetime.now()
        formatted_time = current_time.strftime('%Y-%m-%d %H:%M:%S')
        self.Number += 1
        number = "box"+"_"+str(SN)+"_"+ str(self.Number)
        message = {
        "eid": "VISUAL",
        "dev": dev, 
        "type": "box",
        "taskNum":  number,
        "task":task,
        "sendTime":formatted_time
        } 
        json_data =  json.dumps(message)
        self.boxFeedbackQueue.queue.clear()
        self.squeue.put(bytes(json_data, encoding='utf8'))
        try:
            recvMessage = self.boxFeedbackQueue.get(timeout=5)
            return json.loads(recvMessage)
        except Exception as e:
            return None      

    def Identification(self,dev,task,SN,Type):
        current_time = datetime.now()
        formatted_time = current_time.strftime('%Y-%m-%d %H:%M:%S')
        self.Number += 1
        number = "VISUAL"+"_"+str(Type)+"_"+str(SN)+"_"+ str(self.Number)
        message = {
        "eid": "VISUAL",
        "dev": dev, 
        "type": Type,
        "taskNum":  number,
        "task":task,
        "sendTime":formatted_time
        } 
        print(message)
        json_data =  json.dumps(message)
        json_str = json.dumps(message, indent=4)
        self.log.logger.info(json_str)
        if Type == 'selfCheck':
            feedbackQueue = self.selfCheckFeedbackQueue
        elif Type == 'box':
            feedbackQueue = self.boxFeedbackQueue
        elif Type == 'palletCenter':
            feedbackQueue = self.palletCenterFeedbackQueue
        elif Type == 'placementLocation':
            feedbackQueue = self.placementLocationFeedbackQueue
        elif Type == 'beltBox':
            feedbackQueue = self.beltBoxFeedbackQueue
        elif Type == 'QRCode':
            feedbackQueue = self.QRCodeFeedbackQueue
        elif Type == 'boxHeight':
            feedbackQueue = self.boxHeightFeedbackQueue
        else:
            return None

        feedbackQueue.queue.clear()
        self.squeue.put(bytes(json_data, encoding='utf8'))
        try:
            recvMessage = feedbackQueue.get(timeout=10)
            if recvMessage['taskNum'] == number:
                return recvMessage
            else:
                return None
        except Exception as e:
            return None 


      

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
    log_path = os.path.join(basedir, 'visualLogs' )  # 日志根目录 ../logs/
    if not os.path.exists(log_path):
        os.mkdir(log_path)
    log_filename = time.strftime("%F") + '.log'
    log_name = os.path.join(log_path,log_filename)
    return Logger(log_name,level='debug')

def main():

    vis = VisualConnect("127.0.0.1",3001)  #这里写视觉的IP地址和端口号
    vis.start()
    while True:

        dev = 'DC1'                     #这里根据实际的视觉通讯填写数值
        task = {                        #这里根据实际的视觉通讯填写数值
                "length":1600,
                "width":1100,
                "height":400
                }
        SN = "0510G0007"               #这里根据实际的视觉通讯填写数值
        Type = 'box'                   #这里代表你要执行哪一个数据额任务，比如识别托盘，比如识别纸箱之类的
        recvMessage = vis.Identification(dev,task,SN,Type)#识别纸箱例程
        if recvMessage is not None:     #等待收到回复
            result  = recvMessage['data']['result']   #回复报文拆解
            code  = recvMessage['data']['code']
            point = recvMessage['data']['points']


        dev = 'DC1'
        task = {
                 "pallet":1,
                }
        SN = "0510G0007"
        Type = 'palletCenter'
        recvMessage = vis.Identification(dev,task,SN,Type)#识别托盘中心例程
        if recvMessage is not None:
            result  = recvMessage['data']['result']
            code  = recvMessage['data']['code']
            center = recvMessage['data']['center']
            angle = recvMessage['data']['angle']

        dev = 'DC1'
        task = {
                "length":1600,
                "width":1100,
                "height":400
                }
        SN = "0510G0007"
        Type = 'placementLocation'
        recvMessage = vis.Identification(dev,task,SN,Type)#放置位置识别例程
        if recvMessage is not None:
            result  = recvMessage['data']['result']
            code  = recvMessage['data']['code']
            points = recvMessage['data']['points']



        dev = 'DC1'
        task = {
                "length":1600,
                "width":1100,
                "height":400
                }
        SN = "0510G0007"
        Type = 'beltBox'
        recvMessage = vis.Identification(dev,task,SN,Type)#识别流水线纸箱例程
        if recvMessage is not None:
            result  = recvMessage['data']['result']
            code  = recvMessage['data']['code']
            box = recvMessage['data']['box']
            point = recvMessage['data']['point']

        dev = 'DC1'
        task = {
                  "Number":6
                }
        SN = "0510G0007"
        Type = 'QRCode'
        recvMessage = vis.Identification(dev,task,SN,Type)#识别二维码例程
        if recvMessage is not None:
            result  = recvMessage['data']['result']
            code  = recvMessage['data']['code']
            pixel = recvMessage['data']['pixel']
            coordinates = recvMessage['data']['coordinates']

        #msg = vis.Identification("0510G0007",0x81, 1)
        #if msg is not None:
        #    print(msg)
        #    time.sleep(0.5)
        #else:
        time.sleep(3)
if __name__ == "__main__":
    try:
        main()
    except Exception as e:
        print("Main Error:" + str(e.args))  