from unittest import result
import numpy as np
import configparser
import math
import yaml
import random
from Management import ManagementConnect
import logging
from logging import handlers
import os
import time
from YoloOnnx import YOLOv8Seg
"""
函数名：get_yaml_load()
功能  加载yaml文件
"""
def get_yaml_load(filename):
    with open(filename,'r', encoding='utf-8') as fp:
        file_data = fp.read()
        fp.close()
        data = yaml.load(file_data, Loader=yaml.FullLoader)
        log.logger.debug(f"Loaded YAML data: {data}")
        return data

"""
函数名：reparam()
功能  获取参数列表
"""
def reparam():
    global ServerHost, ServerPort
    global HeartbeatCycle, DEBUG, CameraIds,HeartTime
    global box_model, pvc_model, TaskParams, params
    global CameraLaserPower, CameraColorAutoExposure, CameraDepthAutoExposure
    global CameraDepthPostProcess

    try:
        params = get_yaml_load('params.yaml')
        DEBUG = params['DEBUG']

        ServerHost = params['tcpServer']['host']#上位机IP
        ServerPort = params['tcpServer']['port']#上位机端口
        HeartbeatCycle = params['tcpServer']['heartbeat']
        CameraIds = params['camera']['id']
        CameraLaserPower = params.get('camera', {}).get('laser_power', 360)
        auto_exposure = params.get('camera', {}).get('auto_exposure', {})
        CameraColorAutoExposure = auto_exposure.get('color', True)
        CameraDepthAutoExposure = auto_exposure.get('depth', True)
        CameraDepthPostProcess = params.get('camera', {}).get('depth_post_process', {})
        HeartTime = time.time()
        TaskParams = params.get('taskParams', {})
        # 实例化模型
        box_model = YOLOv8Seg("best_D435.onnx")
        pvc_model = YOLOv8Seg("pvc0508.onnx")
    except  Exception as e:
        log.logger.error(f"读取参数失败，请检查配置文件: {str(e.args)}")

class Logger(object):
    level_relations = {
        'debug':logging.DEBUG,
        'info':logging.INFO,
        'warning':logging.WARNING,
        'error':logging.ERROR,
        'crit':logging.CRITICAL
    }#日志级别关系映射

    def __init__(self,filename,level='info',when='D',backCount=3):
        # 使用唯一的logger名称，避免继承父logger的处理器
        logger_name = f"d435vision_{os.getpid()}"
        self.logger = logging.getLogger(logger_name)

        # 禁用传播，避免日志重复打印
        self.logger.propagate = False

        # 清除所有处理器，确保不会重复
        if self.logger.handlers:
            self.logger.handlers.clear()

        # 设置日志级别
        self.logger.setLevel(self.level_relations.get(level))

        # 文件处理器
        file_fmt = '%(asctime)s - %(levelname)s - %(message)s'
        file_formatter = logging.Formatter(file_fmt)
        th = handlers.TimedRotatingFileHandler(filename=filename,when=when,backupCount=backCount,encoding='utf-8')
        th.setFormatter(file_formatter)
        self.logger.addHandler(th)

        # 控制台处理器
        console_fmt = '%(asctime)s - %(levelname)s - %(message)s'
        console_formatter = logging.Formatter(console_fmt)
        sh = logging.StreamHandler()
        sh.setFormatter(console_formatter)
        self.logger.addHandler(sh)

        # 用于存储GUI日志处理器
        self.gui_handler = None

def loginit():
    global log
    basedir = os.path.abspath(os.path.dirname(__file__))
    log_path = os.path.join(basedir, 'logs' )  # 日志根目录 ../logs/
    if not os.path.exists(log_path):
        os.mkdir(log_path)
    log_filename = time.strftime("%F") + '.log'
    log_name = os.path.join(log_path,log_filename)
    log = Logger(log_name,level='debug')


def recv_msg(dev, type, taskNum, task):
    msg = {}
    msg['eid'] = 'VISUAL'
    msg['dev'] = dev
    msg['type'] = type
    msg['taskNum'] = taskNum
    
    return msg
