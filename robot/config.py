import numpy as np
import configparser
import math
import yaml
import random
from ScaraDriver import *
from SetLink import *
import logging
from logging import handlers
import os
import time
from PLC import PLCConnect


"""
函数名：sys_stats()  
系统运行状态机
"""
def sys_state():

    # 报文参数
    global number
    global RecvSendFlag
    global Heartbeat
    global HeartTime
    global ReportId
    global SelfCheck, PalletizExec,ReplacePalletExec,GripperExec,ReplacePalletEnd
    global StartID, EndID, PalletizID,CacheStartID,AnchorID
    global PalletsDiscern  
    global PalletsLayers
    global PalletsState
    global PalletsCnt
    global HalfLength,PalletsDiameter,PalletsX,PalletsY,PalletsZ,PalletsD
    global ReplacePalletizID,ReplaceScaraAction,ScaraTo1850,ReplaceList
    global ErrReportExec
    global ErrFlag
    global CompenLength
    global IsPut,SelfCheckAddZ
    global BundleLength,BatchNumber,PerLayerNumber

    AnchorID = 0
    CompenLength = 0                #推挤量补偿值
    ErrReportExec = False
    ErrFlag = False
    ReplacePalletizID = 0           #更换托盘ID
    CacheStartID = 0
    BundleLength = [-20,-20,-20,-20,-20]        #皮革捆米数
    BatchNumber = [-1,-1,-1,-1,-1]         #批次号
    PerLayerNumber = [5,5,5,5]      #每层根数
    HalfLength = [0,0,0,0]          #计算居中摆放的范围
    PalletsDiameter = [0,0,0,0]     #托盘相应的皮革捆直径
    PalletsX = [0,0,0,0]            #当前层的X坐标
    PalletsY = [0,0,0,0]            #当前层的Y坐标
    PalletsZ = [0,0,0,0]            #当前层的Z坐标
    PalletsD = [0,0,0,0]            #当前层的高度
    PalletsDiscern = [0,0,0,0]      #托盘的识别标志
    PalletsLayers = [0,0,0,0]       #托盘的摆放层数
    PalletsCnt = [0,0,0,0]          #当前层的摆放根数
    PalletsState = [0,0,0,0]        #当前托盘的码垛状态
    ReplaceList = [1,2,2,2,2,0,0,0,0]
    SelfCheck = False
    IsPut = False
    PalletizExec = False
    ReplacePalletExec = False
    ReplacePalletEnd = False
    ReplaceScaraAction = False
    GripperExec = False
    number = random.randint(0,65535)       # 包号
    RecvSendFlag = False   # 收到状态标志位
    Heartbeat = True      # 发送心跳
    HeartTime = 0          # 心跳计数器
    ReportId = 0
    StartID = 0
    EndID = 0
    PalletizID = 0
    SelfCheckAddZ = 0
    ScaraTo1850 = False
"""
函数名：get_yaml_load()
功能  加载yaml文件
"""
def get_yaml_load(filename):
    with open(filename,'r', encoding='utf-8') as fp:
        file_data = fp.read()
        fp.close()
        data = yaml.load(file_data, Loader=yaml.FullLoader)
        print(data)
        return data

"""
函数名：reparam()
功能  获取参数列表
"""
def reparam():
    global RCSServerHost, RCSServerPort
    global ServerHost, ServerPort
    global ScaraHost, ScaraPort
    global RobotStatus#机器人状态
    global HeartbeatCycle, DEBUG
    global speed#全局速度

    try:
        params = get_yaml_load('params.yaml')
        DEBUG = params['DEBUG']

        RCSServerHost = params['RcstcpServer']['host']#RCSIP
        RCSServerPort = params['RcstcpServer']['port']#RCS端口

        ServerHost = params['tcpServer']['host']#上位机IP
        ServerPort = params['tcpServer']['port']#上位机端口
        HeartbeatCycle = params['tcpServer']['heartbeat']

        ScaraHost = params['SCARAServer']['host']#机械臂IP
        ScaraPort = params['SCARAServer']['port']#机械臂端口
        speed = params['SCARAServer']['speed']#全局速度
        Palletiz = [0,0,0,0,0,0,0,0,0]
        RobotStatus = [params['Information']['softwareversion']]#软件版本
        RobotStatus.append(0)
        RobotStatus.append(0)
        RobotStatus.append(0)
        RobotStatus.append(0)
        RobotStatus.append(Palletiz)
        RobotStatus.append(0)
        print(RobotStatus)
        print(speed)
    except  Exception as e:
        print("读取参数失败，请检查配置文件" + str(e.args))

"""
函数名：scaraStart()
功能  启动机械臂线程
"""
def scaraStart():
    global grabState#夹取状态：false无动作；true夹取完成
    global stackState#码垛状态：false无动作；true码垛完成
    global moveState#移动状态：false无动作；true移动完成
    global gripState#机械臂夹爪状态：false松夹爪；true夹取
    global tranh #过渡点的默认高度
    
    global rTime#接收消息延时
    global currentPos#当前坐标
    global scaraState#机械臂状态：0无动作；1工作中；2停止
    global links#指令集
    global setLinks#指令集操作
    global scara#机械臂通信
    global rTimeErr#超时计数
    global recvTag#接收标志
    global manageConn
    global action#机械臂动作
    global POS_barcode
    global POS_vis
    global plc
    global POS_vis_t
    global POS_vis_cx #超限标志位
    global rcs

    grabState = False
    stackState = False
    moveState = False
    gripState = False
    tranh=1650
    rTime = 5
    rTimeErr = 0
    currentPos = {'x':0,'y':0,'z':0,'u':0,'v':0,'w':0,'ID':0}   #问题：当前坐标？
    scaraState = 0
    links = list()
    setLinks=SetLinks()
    print('ScaraHost,ScaraPort',ScaraHost,ScaraPort)
    scara = SCARAConnect(ScaraHost,ScaraPort)

    #plc = PLCConnect(config.ServerHost, config.ServerPort)
    recvTag = 0
    action = 0#99999
    POS_barcode = {'x':0,'y':0,'z':0,'u':0,'v':0,'w':0}
    POS_vis_cx = 1
    POS_vis = {'x':0,'y':0,'z':0,'w':0}
    POS_vis_t = {'x': 0, 'y': 0, 'z': 0, 'w': 0}
"""
函数名：realsenseStart()
功能  启动视觉线程
"""
def realsenseStart():
    global realsenseExec#识别状态：false无动作；true开始识别
    global realsenseExecEnd#识别结果状态：false无动作；true识别完成
    global realsenseMode#识别结果状态：false无动作；true识别完成
    global dx,dy,da,diameter,testD,realsenseCount,realsenseErrCount
    global bundleState
    global offset
    realsenseCount = 0
    realsenseErrCount = 0
    realsenseExec = False 
    realsenseExecEnd = False
    offset = 0
    bundleState = 0
    ReportId = 0
    dx,dy,da = 0,0,0
    diameter = 0
    realsenseMode = 0
    testD = 230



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
    global log
    basedir = os.path.abspath(os.path.dirname(__file__))
    log_path = os.path.join(basedir, 'logs' )  # 日志根目录 ../logs/
    if not os.path.exists(log_path):
        os.mkdir(log_path)
    # 自动清理超过30天的日志文件
    try:
        _cutoff = time.time() - 30 * 24 * 3600
        for _fn in os.listdir(log_path):
            _fp = os.path.join(log_path, _fn)
            if os.path.isfile(_fp) and os.path.getmtime(_fp) < _cutoff:
                os.remove(_fp)
    except Exception:
        pass
    log_filename = time.strftime("%F") + '.log'
    log_name = os.path.join(log_path,log_filename)
    log = Logger(log_name,level='debug')






