import copy
from sys import byteorder
import numpy as np
import math
from _socket import *
import configparser
from struct import pack , unpack
from threading import Thread ,Timer
import queue
import datetime
import time
import inspect
import traceback
import threading
import logging
from logging import handlers
import os
from ScaraDriver import *


class SoftLimitError(Exception):
    """软限位触发异常：终止当前任务"""
    pass


class SingleAction(threading.Thread):
    def __init__(self,scara):
        threading.Thread.__init__(self, name="SingleAction")
        self.lock = threading.Lock()
        self.scara = scara
        self.links = []
        self.stepEnble = True
        self.soft_limit_abort = False  # 软限位中止标志：触发后停止一切运动，直到下一个任务下发时复位
        self.log = loginit()
        self.log.logger.info("单动作程序模块初始化")
        self.currentPos = {'x':460,'y':0,'z':500,'u':0,'v':0,'w':180,'ID':0}
        self.currentaxle = {'J1':0,'J2':0,'J3':0,'J4':0,'J5':0,'J6':0,'ID':0}
        #self.RotationMatrix = np.array([[0,0,1],[0,1,0],[1,0,0]])#旋转矩阵
        #self.cal = calculation(self.RotationMatrix)
        self.flag = 1
        self.RCS = None  # 由FabricPackagingBusiness创建服务器后注入，用于软限位报警1007上报
    def run(self):
        while True:
            if self.soft_limit_abort:  # 软限位中止：不消费任何步骤，禁止一切物理运动
                time.sleep(0.01)
                continue
            if self.stepEnble:
                link = self.getStep()
                if link != False:
                    self.executionStep(link)
            time.sleep(0.01)
    """
        获取机械臂动作步骤
        函数名：getStep()  
    """

    def getStep(self):
        try:
            if len(self.links) == 0:
                return False
            for link in self.links:
                if link['State'] == True:
                   return link
            return False
        except Exception as e:
            self.log.logger.info('SCARA Error:' + str(e.args))

    """
        函数名：executionStep()  
        将列表中的单条信息转换成报文发送出去
    """
    def executionStep(self,link):
        if link == None:
            return

        #0计数器确认位置；1中间变量M0；2下发坐标；3下发速度；4获取当前坐标让机械臂到n托盘或n缓存区识别点；5开始；6结束；7PLC机械臂夹爪
        #0 确认位置
        if link['typeID'] == "getPostion":
            result = self.scara.GetPostion()
            if result[0] == True:
                self.currentPos = result[1]
                if self.currentPos['ID'] >= link['minID'] and self.currentPos["ID"] <= link['maxID'] or self.flag == 1:
                    link['State'] = False

        if link['typeID'] == "Postionaxle":
            result = self.scara.Postionaxle()
            if result[0] == True:
                self.currentaxle = result[1]
                if self.currentaxle['ID'] >= link['minID'] and self.currentaxle["ID"] <= link['maxID'] or self.flag == 1:
                    link['State'] = False
                    self.flag = 0
        #1中间变量M010、M011等
        if link['typeID'] == "modifyOutput":
            if self.scara.modifyOutput(link):
                link['State'] = False
        #2下发单个坐标
        if link['typeID'] == "rewriteDataList":
            if self.scara.rewriteDataList(link):
                link['State'] = False
        #3下发速度
        if link['typeID'] == "setSpeed":
            if self.scara.setSpeed(link):
                link['State'] = False
        #4获取当前关节角度
        if link['typeID'] == "getAngle":
            if self.scara.Postionaxle():
                link['State'] = False
        #5开始
        if link['typeID'] == "startButton":
            if self.scara.startButton():
                link['State'] = False
        #6结束
        if link['typeID'] == "stopButton":
            if self.scara.stopButton():
                link['State'] = False
        #暂停
        if link['typeID'] == "actionStop":
            if self.scara.actionStop():
                link['State'] = False

        #7设置计数器
        if link['typeID'] == "modifyCounter":
            if self.scara.modifyCounter(link):
                link['State'] = False
        #8下发多个坐标 
        if link['typeID'] == "setOfCoordinates":
            #self.log.logger.info("typeID = 8")
            if self.scara.rewriteDataListStr(link):
                link['State'] = False

        #9下发多个坐标
        if link['typeID'] == "delay":
            time.sleep(link['time'])
            link['State'] = False
    """
        函数名：timeoutDetection
        超时检测
    """

    def timeoutDetection(self,timeout):
        if self.soft_limit_abort:  # 软限位已中止任务：立即返回失败，不再等待执行
            return False, "soft limit abort: 软限位已触发，当前任务已终止"
        timeCount = 0
        singleTime = 0.01
        errorCode = ""
        while self.getStep() != False:
            time.sleep(singleTime)
            timeCount += singleTime
            if timeCount> timeout:
                errorCode = "timed out"
                self.links = []
                return False,errorCode
        return True,errorCode

    """
        函数名：robotInit()  
        初始化，停止当前动作，发送启动
    """
    def robotInit(self,speed,timeout):
        
        links = []         
        links.append({'State':True, 'typeID': "stopButton"}) 
        links.append({'State':True, 'typeID': "stopButton"})
        links.append({'State':True, 'typeID': "delay",'time':1})
        links.append({'State':True, 'typeID': "modifyCounter",'number': 0, 'value': 0})
        links.append({'State':True, 'typeID': "getPostion",'minID': 0, 'maxID': 0})
        links.append({'State':True, 'typeID': "Postionaxle",'minID': 0, 'maxID': 0})
        links.append({'State':True, 'typeID': "setSpeed",'speed': min(int(speed*10),1000)})
        links.append({'State':True, 'typeID': "modifyOutput",'borad': 4, 'point': 0,'funtion':0})#M010 OFF
        links.append({'State':True, 'typeID': "modifyOutput",'borad': 4, 'point': 1,'funtion':0})#M011 OFF
        links.append({'State':True, 'typeID': "modifyOutput",'borad': 4, 'point': 2,'funtion':0})#M012 OFF
        links.append({'State':True, 'typeID': "modifyOutput",'borad': 4, 'point': 3,'funtion':0})#M013 OFF
        links.append({'State':True, 'typeID': "modifyOutput",'borad': 4, 'point': 4,'funtion':0})#M014 OFF
        links.append({'State':True, 'typeID': "modifyOutput",'borad': 4, 'point': 5,'funtion':0})#M015 OFF
        links.append({'State':True, 'typeID': "modifyOutput",'borad': 4, 'point': 6,'funtion':0})#M016 OFF
        links.append({'State':True, 'typeID': "modifyOutput",'borad': 4, 'point': 7,'funtion':0})#M017 OFF
        links.append({'State':True, 'typeID': "modifyOutput",'borad': 4, 'point': 8,'funtion':0})#M018 OFF
        links.append({'State':True, 'typeID': "modifyOutput",'borad': 4, 'point': 10,'funtion':0})#M022 OFF
        links.append({'State':True, 'typeID': "modifyOutput",'borad': 4, 'point': 11,'funtion':0})#M023 OFF
        links.append({'State':True, 'typeID': "startButton"})
        self.links = links

        return self.timeoutDetection(timeout)

    def robotInit50(self,timeout):  #获得当前位置
        
        links = []         
        links.append({'State':True, 'typeID': "getPostion",'minID': 0, 'maxID': 30})
        links.append({'State':True, 'typeID': "Postionaxle",'minID': 0, 'maxID': 30})
        self.links = links

        return self.timeoutDetection(timeout),self.currentPos

    """
        函数名：robotInit55()  
        暂停程序
    """
    def robotInit55(self,timeout):  #停止当前动作，并且停止计算
        
        links = []         
        links.append({'State':True, 'typeID': "actionStop"}) 
        self.links = links

        return self.timeoutDetection(timeout),self.currentPos

    """
        函数名：Straight_line_Motion()  
        从当前位置直线移动到目标位置
    """
    def Straight_line_Motion(self,targetPoint,speed,timeout):
        # 目标点软限位检测
        ok, err = self.soft_limit_check([targetPoint], "Straight_line_Motion")
        if not ok:
            return False, err
        poss1 = ""
        p=targetPoint
        poss1+= "\""+","+"\""+str(int(p['x'])*1000)
        poss1+= "\""+","+"\""+str(int(p['y'])*1000)
        poss1+= "\""+","+"\""+str(int(p['z'])*1000) 
        poss1+= "\""+","+"\""+str(int(p['u'])*1000) 
        poss1+= "\""+","+"\""+str(int(p['v'])*1000)
        poss1+= "\""+","+"\""+str(int(p['w'])*1000)
        links = [] 
        links.append({'State':True, 'typeID': "setSpeed",'speed': min(int(speed*10),1000)})
        if self.currentPos['ID'] !=1 and self.currentPos['ID'] !=2:
            links.append({'State':True, 'typeID': "setOfCoordinates", 'addr': 800 ,'poslen':6,'pos':poss1})
            links.append({'State':True, 'typeID': "modifyOutput",'borad': 4, 'point': 0,'funtion':1})
            links.append({'State':True, 'typeID': "getPostion",'minID': 2, 'maxID': 2})
            links.append({'State':True, 'typeID': "Postionaxle",'minID': 2, 'maxID': 2})
        else:
            links.append({'State':True, 'typeID': "setOfCoordinates", 'addr': 806 ,'poslen':6,'pos':poss1})
            links.append({'State':True, 'typeID': "modifyOutput",'borad': 4, 'point': 1,'funtion':1})
            links.append({'State':True, 'typeID': "getPostion",'minID': 4, 'maxID': 4})
            links.append({'State':True, 'typeID': "Postionaxle",'minID': 4, 'maxID': 4})
        self.links = links

        return self.timeoutDetection(timeout)

    """
        函数名：senCoordinates()
        发送6个坐标
    """
    def senCoordinates(self,targetPoint,HEIGHT,speed,timeout):#机械臂获取当前坐标门字型移动
        ss = self.route_planning(targetPoint, HEIGHT)
        poss = ss[1]
        print(poss)
        line = len(poss)
        errorCode = ""
        if line !=6 :
            errorCode = "坐标长度不等于6"
            return False,errorCode
        # 全路径软限位检测 (6个中间点)
        ok, err = self.soft_limit_check(poss, "senCoordinates")
        if not ok:
            return False, err
        poss1 = ""
        try:
            for p in poss:
                poss1+= "\""+","+"\""+str(int(p['x'])*1000)
                poss1+= "\""+","+"\""+str(int(p['y'])*1000)
                poss1+= "\""+","+"\""+str(int(p['z'])*1000)
                poss1+= "\""+","+"\""+str(int(p['u'])*1000)
                poss1+= "\""+","+"\""+str(int(p['v'])*1000)
                poss1+= "\""+","+"\""+str(int(p['w'])*1000)
            links = []
            links.append({'State':True, 'typeID': "setSpeed",'speed': min(int(speed*10),1000)})
            links.append({'State':True, 'typeID': "setOfCoordinates", 'addr': 848 ,'poslen':line*6,'pos':poss1})
            links.append({'State':True, 'typeID': "modifyOutput",'borad': 4, 'point': 3,'funtion':1})
            links.append({'State':True, 'typeID': "getPostion",'minID': 8, 'maxID': 8})
            links.append({'State':True, 'typeID': "Postionaxle",'minID': 8, 'maxID': 8})
            self.links = links
        except Exception as e:
            errorCode = "坐标格式错误"
            return False,errorCode
        return self.timeoutDetection(timeout)

    def senCoordinates11(self,targetPoint,HEIGHT,speed,timeout):
        ss = self.ladder_planning13(targetPoint, HEIGHT)
        poss = ss
        print(poss)
        line = len(poss)
        errorCode = ""
        if line !=3 :
            errorCode = "坐标长度不等于6"
            return False,errorCode
        # 全路径软限位检测 (3个路径点，中间点为关节坐标)
        ok, err = self.soft_limit_check(poss, "senCoordinates11", joint_indices=(1,))
        if not ok:
            return False, err
        poss1 = ""
        try:
            for p in poss:
                poss1+= "\""+","+"\""+str(int(p['x'])*1000)
                poss1+= "\""+","+"\""+str(int(p['y'])*1000)
                poss1+= "\""+","+"\""+str(int(p['z'])*1000)
                poss1+= "\""+","+"\""+str(int(p['u'])*1000)
                poss1+= "\""+","+"\""+str(int(p['v'])*1000)
                poss1+= "\""+","+"\""+str(int(p['w'])*1000)
            links = []
            links.append({'State':True, 'typeID': "setSpeed",'speed': min(int(speed*10),1000)})
            links.append({'State':True, 'typeID': "setOfCoordinates", 'addr': 800 ,'poslen':line*6,'pos':poss1})
            links.append({'State':True, 'typeID': "modifyOutput",'borad': 4, 'point': 10,'funtion':1})
            links.append({'State':True, 'typeID': "getPostion",'minID': 22, 'maxID': 22})
            links.append({'State':True, 'typeID': "Postionaxle",'minID': 22, 'maxID': 22})
            self.links = links
        except Exception as e:
            errorCode = "坐标格式错误"
            return False,errorCode
        return self.timeoutDetection(timeout)

    """
    函数名：senCoordinates1()
    发送6个坐标
    """
    def senCoordinates1(self,startPos,targetPoint,HEIGHT,speed,timeout):
        ss = self.route_planning1(startPos,targetPoint, HEIGHT)
        poss = ss[1]
        print(poss)
        line = len(poss)
        errorCode = ""
        if line !=6 :
            errorCode = "坐标长度不等于6"
            return False,errorCode
        poss1 = ""
        try:
            for p in poss:
                poss1+= "\""+","+"\""+str(int(p['x'])*1000)
                poss1+= "\""+","+"\""+str(int(p['y'])*1000)
                poss1+= "\""+","+"\""+str(int(p['z'])*1000) 
                poss1+= "\""+","+"\""+str(int(p['u'])*1000) 
                poss1+= "\""+","+"\""+str(int(p['v'])*1000)
                poss1+= "\""+","+"\""+str(int(p['w'])*1000)
            links = [] 
            links.append({'State':True, 'typeID': "setSpeed",'speed': min(int(speed*10),1000)})
            links.append({'State':True, 'typeID': "setOfCoordinates", 'addr': 848 ,'poslen':line*6,'pos':poss1})
            links.append({'State':True, 'typeID': "modifyOutput",'borad': 4, 'point': 3,'funtion':1})
            links.append({'State':True, 'typeID': "getPostion",'minID': 8, 'maxID': 8})
            links.append({'State':True, 'typeID': "Postionaxle",'minID': 8, 'maxID': 8})
            self.links = links
        except Exception as e:
            errorCode = "坐标格式错误"
            return False,errorCode
        return self.timeoutDetection(timeout)

    def senCoordinates1_11(self,startPos,targetPoint,HEIGHT,speed,timeout): #用这个世界坐标系的门字型移动
        ss = self.ladder_planning14(startPos,targetPoint, HEIGHT)
        poss = ss
        print(poss)
        line = len(poss)
        errorCode = ""
        if line !=3 :
            errorCode = "坐标长度不等于6"
            return False,errorCode
        poss1 = ""
        try:
            for p in poss:
                poss1+= "\""+","+"\""+str(int(p['x'])*1000)
                poss1+= "\""+","+"\""+str(int(p['y'])*1000)
                poss1+= "\""+","+"\""+str(int(p['z'])*1000) 
                poss1+= "\""+","+"\""+str(int(p['u'])*1000) 
                poss1+= "\""+","+"\""+str(int(p['v'])*1000)
                poss1+= "\""+","+"\""+str(int(p['w'])*1000)
            links = [] 
            links.append({'State':True, 'typeID': "setSpeed",'speed': min(int(speed*10),1000)})
            links.append({'State':True, 'typeID': "setOfCoordinates", 'addr': 800 ,'poslen':line*6,'pos':poss1})
            links.append({'State':True, 'typeID': "modifyOutput",'borad': 4, 'point': 10,'funtion':1})
            links.append({'State':True, 'typeID': "getPostion",'minID': 22, 'maxID': 22})
            links.append({'State':True, 'typeID': "Postionaxle",'minID': 22, 'maxID': 22})
            self.links = links
        except Exception as e:
            errorCode = "坐标格式错误"
            return False,errorCode
        return self.timeoutDetection(timeout)

    def senCoordinates3(self,targetPoint,EndPos1,EndPos2,EndPos3,HEIGHT,speed,timeout):
        ss = self.route_planning(targetPoint, HEIGHT)
        poss = ss[1]
        poss.append(EndPos1)
        poss.append(EndPos2)
        poss.append(EndPos3)
        print(poss)
        line = len(poss)
        errorCode = ""
        if line !=9 :
            errorCode = "坐标长度不等于6"
            return False,errorCode
        poss1 = ""
        try:
            for p in poss:
                poss1+= "\""+","+"\""+str(int(p['x'])*1000)
                poss1+= "\""+","+"\""+str(int(p['y'])*1000)
                poss1+= "\""+","+"\""+str(int(p['z'])*1000) 
                poss1+= "\""+","+"\""+str(int(p['u'])*1000) 
                poss1+= "\""+","+"\""+str(int(p['v'])*1000)
                poss1+= "\""+","+"\""+str(int(p['w'])*1000)
            links = [] 
            links.append({'State':True, 'typeID': "setSpeed",'speed': min(int(speed*10),1000)})
            links.append({'State':True, 'typeID': "setOfCoordinates", 'addr': 812 ,'poslen':line*6,'pos':poss1})
            links.append({'State':True, 'typeID': "modifyOutput",'borad': 4, 'point': 2,'funtion':1})
            links.append({'State':True, 'typeID': "getPostion",'minID': 6, 'maxID': 6})
            links.append({'State':True, 'typeID': "Postionaxle",'minID': 6, 'maxID': 6})

            self.links = links
        except Exception as e:
            errorCode = "坐标格式错误"
            return False,errorCode
        return self.timeoutDetection(timeout)

    def senCoordinates3_11(self,targetPoint,EndPos1,EndPos2,EndPos3,HEIGHT,speed,timeout):
        ss = self.ladder_planning13(targetPoint, HEIGHT)
        poss = ss
        poss.append(EndPos1)
        poss.append(EndPos2)
        poss.append(EndPos3)
        print(poss)
        line = len(poss)
        errorCode = ""
        if line !=6 :
            errorCode = "坐标长度不等于6"
            return False,errorCode
        poss1 = ""
        try:
            for p in poss:
                poss1+= "\""+","+"\""+str(int(p['x'])*1000)
                poss1+= "\""+","+"\""+str(int(p['y'])*1000)
                poss1+= "\""+","+"\""+str(int(p['z'])*1000) 
                poss1+= "\""+","+"\""+str(int(p['u'])*1000) 
                poss1+= "\""+","+"\""+str(int(p['v'])*1000)
                poss1+= "\""+","+"\""+str(int(p['w'])*1000)
            links = [] 
            links.append({'State':True, 'typeID': "setSpeed",'speed': min(int(speed*10),1000)})
            links.append({'State':True, 'typeID': "setOfCoordinates", 'addr': 800 ,'poslen':line*6,'pos':poss1})
            links.append({'State':True, 'typeID': "modifyOutput",'borad': 4, 'point': 11,'funtion':1})
            links.append({'State':True, 'typeID': "getPostion",'minID': 24, 'maxID': 24})
            links.append({'State':True, 'typeID': "Postionaxle",'minID': 24, 'maxID': 24})

            self.links = links
        except Exception as e:
            errorCode = "坐标格式错误"
            return False,errorCode
        return self.timeoutDetection(timeout)
    
    """
    函数名：ladder_planning_Motion()  
    从当前位置阶梯移动到目标位置
    """
    def ladder_planning_Motion(self,targetPoint,targetPoint1,HEIGHT,speed,timeout):
        ss = self.route_planning(targetPoint, HEIGHT)
        poss = ss[1]
        poss.append(targetPoint1)
        print(poss)
        line = len(poss)
        errorCode = ""
        if line !=7 :
            errorCode = "坐标长度不等于7,无法执行阶梯型动作"
            return False,errorCode
        poss1 = ""
        try:
            for p in poss:
                poss1+= "\""+","+"\""+str(int(p['x'])*1000)
                poss1+= "\""+","+"\""+str(int(p['y'])*1000)
                poss1+= "\""+","+"\""+str(int(p['z'])*1000)
                poss1+= "\""+","+"\""+str(int(p['u'])*1000)
                poss1+= "\""+","+"\""+str(int(p['v'])*1000)
                poss1+= "\""+","+"\""+str(int(p['w'])*1000)
            links = [] 
            links.append({'State':True, 'typeID': "setSpeed",'speed': min(int(speed*10),1000)})
            if self.currentPos['ID'] !=9 and self.currentPos['ID'] !=10:
                links.append({'State':True, 'typeID': "setOfCoordinates", 'addr': 800,'poslen':line*6,'pos':poss1})
                links.append({'State':True, 'typeID': "modifyOutput",'borad': 4, 'point': 4,'funtion':1})
                links.append({'State':True, 'typeID': "getPostion",'minID': 10, 'maxID': 10})
                links.append({'State':True, 'typeID': "Postionaxle",'minID': 10, 'maxID': 10})
            else:
                links.append({'State':True, 'typeID': "setOfCoordinates", 'addr': 800 ,'poslen':line*6,'pos':poss1})
                links.append({'State':True, 'typeID': "modifyOutput",'borad': 4, 'point': 5,'funtion':1})
                links.append({'State':True, 'typeID': "getPostion",'minID': 12, 'maxID': 12})
                links.append({'State':True, 'typeID': "Postionaxle",'minID': 12, 'maxID': 12})
            self.links = links
        except Exception as e:
            errorCode = "坐标格式错误"
            return False,errorCode
        return self.timeoutDetection(timeout)

    def ladder_planning_Motion11(self,targetPoint,targetPoint1,HEIGHT,speed,timeout):
        ss = self.ladder_planning13(targetPoint,HEIGHT)
        poss = ss
        poss.append(targetPoint1)
        print(poss)
        line = len(poss)
        errorCode = ""
        if line !=4 :
            errorCode = "坐标长度不等于7,无法执行阶梯型动作"
            return False,errorCode
        poss1 = ""
        try:
            for p in poss:
                poss1+= "\""+","+"\""+str(int(p['x'])*1000)
                poss1+= "\""+","+"\""+str(int(p['y'])*1000)
                poss1+= "\""+","+"\""+str(int(p['z'])*1000)
                poss1+= "\""+","+"\""+str(int(p['u'])*1000)
                poss1+= "\""+","+"\""+str(int(p['v'])*1000)
                poss1+= "\""+","+"\""+str(int(p['w'])*1000)
            links = [] 
            links.append({'State':True, 'typeID': "setSpeed",'speed': min(int(speed*10),1000)})
            links.append({'State':True, 'typeID': "setOfCoordinates", 'addr': 800,'poslen':line*6,'pos':poss1})
            links.append({'State':True, 'typeID': "modifyOutput",'borad': 4, 'point': 9,'funtion':1})
            links.append({'State':True, 'typeID': "getPostion",'minID': 20, 'maxID': 20})
            links.append({'State':True, 'typeID': "Postionaxle",'minID': 20, 'maxID': 20})
            self.links = links
        except Exception as e:
            errorCode = "坐标格式错误"
            return False,errorCode
        return self.timeoutDetection(timeout)

    """
    EndPos 目标点
    EndPos1 挤靠点
    handoff 动作切换点
    hight 移动高度
    hight1 阶梯过渡点高度
    函数名：door_ladder_planning_Motion()  
    从当前位置门字移动+阶梯放置
    """
    def door_ladder_planning_Motion(self,handoff,EndPos,EndPos1,hight,hight1,speed,timeout):
        poss = self.door_ladder_planning(handoff,EndPos,EndPos1,hight,hight1)
        print(poss)
        line = len(poss)
        errorCode = ""
        if line !=12 :
            errorCode = "坐标长度不等于13,无法执行门字移动+阶梯放置动作"
            return False,errorCode
        poss1 = ""
        try:
            for p in poss:
                poss1+= "\""+","+"\""+str(int(p['x'])*1000)
                poss1+= "\""+","+"\""+str(int(p['y'])*1000)
                poss1+= "\""+","+"\""+str(int(p['z'])*1000) 
                poss1+= "\""+","+"\""+str(int(p['u'])*1000) 
                poss1+= "\""+","+"\""+str(int(p['v'])*1000)
                poss1+= "\""+","+"\""+str(int(p['w'])*1000)
            
            links = [] 
            links.append({'State':True, 'typeID': "setSpeed",'speed': min(int(speed*10),1000)})
            links.append({'State':True, 'typeID': "setOfCoordinates", 'addr': 800 ,'poslen':line*6,'pos':poss1})
            links.append({'State':True, 'typeID': "modifyOutput",'borad': 4, 'point': 7,'funtion':1})
            links.append({'State':True, 'typeID': "getPostion",'minID': 16, 'maxID': 16})
            links.append({'State':True, 'typeID': "getPostion",'minID': 16, 'maxID': 16})
            links.append({'State':True, 'typeID': "getPostion",'minID': 16, 'maxID': 16})
            links.append({'State':True, 'typeID': "Postionaxle",'minID': 16, 'maxID': 16})
            self.links = links
            
        except Exception as e:
            errorCode = "坐标格式错误"
            return False,errorCode
        return self.timeoutDetection(timeout)

    """
    EndPos 目标点
    EndPos1 挤靠点
    handoff 动作切换点
    hight 移动高度
    hight1 阶梯过渡点高度
    函数名：door_ladder_planning_Motion()  
    从当前位置门字移动+阶梯放置
    """
    def door_ladder_planning_Motion1(self,handoff,EndPos,EndPos1,EndPos2,EndPos3,hight,hight1,speed,timeout):
        poss = self.door_ladder_planning(handoff,EndPos,EndPos1,hight,hight1)
        poss.append(EndPos2)
        poss.append(EndPos3)
        print(poss)
        line = len(poss)
        errorCode = ""
        if line !=14 :
            errorCode = "坐标长度不等于14,无法执行门字移动+阶梯放置动作"
            return False,errorCode
        poss1 = ""
        try:
            for p in poss:
                poss1+= "\""+","+"\""+str(int(p['x'])*1000)
                poss1+= "\""+","+"\""+str(int(p['y'])*1000)
                poss1+= "\""+","+"\""+str(int(p['z'])*1000) 
                poss1+= "\""+","+"\""+str(int(p['u'])*1000) 
                poss1+= "\""+","+"\""+str(int(p['v'])*1000)
                poss1+= "\""+","+"\""+str(int(p['w'])*1000)
            links = [] 
            links.append({'State':True, 'typeID': "setSpeed",'speed': min(int(speed*10),1000)})
            links.append({'State':True, 'typeID': "setOfCoordinates", 'addr': 806 ,'poslen':line*6,'pos':poss1})
            links.append({'State':True, 'typeID': "modifyOutput",'borad': 4, 'point': 6,'funtion':1})
            links.append({'State':True, 'typeID': "getPostion",'minID': 14, 'maxID': 14})
            links.append({'State':True, 'typeID': "getPostion",'minID': 14, 'maxID': 14})
            links.append({'State':True, 'typeID': "getPostion",'minID': 14, 'maxID': 14})
            links.append({'State':True, 'typeID': "Postionaxle",'minID': 14, 'maxID': 14})
            self.links = links
        except Exception as e:
            errorCode = "坐标格式错误"
            return False,errorCode
        return self.timeoutDetection(timeout)

    def door_ladder_planning_Motion11(self,handoff,EndPos,EndPos1,EndPos2,EndPos3,hight,hight1,speed,timeout):  #关节坐标版本
        poss = self.door_ladder_planning11(handoff,EndPos,EndPos1,hight,hight1)
        poss.append(EndPos2)
        poss.append(EndPos3)
        print(poss)
        line = len(poss)
        errorCode = ""
        if line !=12 :
            errorCode = "坐标长度不等于14,无法执行门字移动+阶梯放置动作"
            return False,errorCode
        poss1 = ""
        try:
            for p in poss:
                poss1+= "\""+","+"\""+str(int(p['x'])*1000)
                poss1+= "\""+","+"\""+str(int(p['y'])*1000)
                poss1+= "\""+","+"\""+str(int(p['z'])*1000) 
                poss1+= "\""+","+"\""+str(int(p['u'])*1000) 
                poss1+= "\""+","+"\""+str(int(p['v'])*1000)
                poss1+= "\""+","+"\""+str(int(p['w'])*1000)
            links = [] 
            links.append({'State':True, 'typeID': "setSpeed",'speed': min(int(speed*10),1000)})
            links.append({'State':True, 'typeID': "setOfCoordinates", 'addr': 800 ,'poslen':line*6,'pos':poss1})
            links.append({'State':True, 'typeID': "modifyOutput",'borad': 4, 'point': 8,'funtion':1})
            links.append({'State':True, 'typeID': "getPostion",'minID': 18, 'maxID': 18})
            links.append({'State':True, 'typeID': "getPostion",'minID': 18, 'maxID': 18})
            links.append({'State':True, 'typeID': "getPostion",'minID': 18, 'maxID': 18})
            links.append({'State':True, 'typeID': "Postionaxle",'minID': 18, 'maxID': 18})
            self.links = links
        except Exception as e:
            errorCode = "坐标格式错误"
            return False,errorCode
        return self.timeoutDetection(timeout)

    """
    夹爪开合控制
    函数名：gripperControl
    timeout：超时时间，单位S
    state：夹爪开合状态0 
    point: 8：Y020，9：Y021，10：Y022，11：Y023，12：Y024
    """
    def gripperControl(self,point,state,timeout):
        links = []
        links.append({'State':True, 'typeID': "modifyOutput",'borad': 0, 'point': point,'funtion':state})
        self.links = links
        return self.timeoutDetection(timeout)

    """
    回起始点
    函数名：initialPosition
    """
    def initialPosition(self,timeout):
        links = []
        if self.currentPos['ID'] !=9 and self.currentPos['ID'] !=10:
            links.append({'State':True, 'typeID': "modifyOutput",'borad': 4, 'point': 4,'funtion':1})
            links.append({'State':True, 'typeID': "getPostion",'minID': 10, 'maxID': 10})
            links.append({'State':True, 'typeID': "Postionaxle",'minID': 10, 'maxID': 10})
        else:
            links.append({'State':True, 'typeID': "modifyOutput",'borad': 4, 'point': 5,'funtion':1})
            links.append({'State':True, 'typeID': "getPostion",'minID': 12, 'maxID': 12})
            links.append({'State':True, 'typeID': "Postionaxle",'minID': 12, 'maxID': 12})
        self.links = links
        return self.timeoutDetection(timeout)

    """
    函数名：rotate()  
    使用逆解到达指定的点位
    """
    def rotate(self,EndPos,hight,timeout):
        try:
            errorCode = ""
            result = self.scara.GetPostion()
            if result[0] == True:
                self.currentPos = result[1]
            else:
                errorCode = "get postion error"
                return False,errorCode

            p = self.currentPos
            poss1 = ""
            poss1+= "\""+","+"\""+str(int(p['x'])*1000)
            poss1+= "\""+","+"\""+str(int(p['y'])*1000)
            poss1+= "\""+","+"\""+str(int(hight)*1000) 
            poss1+= "\""+","+"\""+str(int(p['u'])*1000) 
            poss1+= "\""+","+"\""+str(int(p['v'])*1000)
            poss1+= "\""+","+"\""+str(int(p['w'])*1000)
            errorCode = ""

            euler_tar = {'u':EndPos['u'],'v':EndPos['v'],'w':EndPos['w']}
            vector_tar = np.array([EndPos['x'],EndPos['y'],EndPos['z']])
            result = self.inverse_solution(euler_tar,vector_tar)

            if result[0] == True:
                if len(result[1]) == 2:
                    angle1 = result[1][0]
                    angle2 = result[1][1]
                    if abs(angle1[3]) <= abs(angle2[3]):
                        J = angle1
                    else:
                        J = angle2
                else:
                    J = result[1][0]
            else:
                errorCode = "inverse solution error"
                return False,errorCode
        
            poss1+= "\""+","+"\""+str(int(J[0]*1000))
            poss1+= "\""+","+"\""+str(int(J[1]*1000))
            poss1+= "\""+","+"\""+str(int(J[2]*1000)) 
            poss1+= "\""+","+"\""+str(int(J[3]*1000)) 
            poss1+= "\""+","+"\""+str(int(J[4]*1000))
            poss1+= "\""+","+"\""+str(int(J[5]*1000))
        
            links = [] 
            if self.currentPos['ID'] !=13 and self.currentPos['ID'] !=14:
                links.append({'State':True, 'typeID': "setOfCoordinates", 'addr': 884 ,'poslen':2*6,'pos':poss1})
                links.append({'State':True, 'typeID': "modifyOutput",'borad': 4, 'point': 6,'funtion':1})
                links.append({'State':True, 'typeID': "getPostion",'minID': 14, 'maxID': 14})
            else:
                links.append({'State':True, 'typeID': "setOfCoordinates", 'addr': 884 ,'poslen':2*6,'pos':poss1})
                links.append({'State':True, 'typeID': "modifyOutput",'borad': 4, 'point': 7,'funtion':1})
                links.append({'State':True, 'typeID': "getPostion",'minID': 16, 'maxID': 16})
            self.links = links
        except Exception as e:
            errorCode = "坐标错误"
            return False,errorCode
        return self.timeoutDetection(timeout)

    """
    euler 欧拉角
    vector 坐标
    功能：根据欧拉角计算出带角度的坐标
    """
    def revolve(self,euler,vector):
        vector2 =vector.T
        u = euler['u'] / 180 * math.pi
        v = euler['v'] / 180 * math.pi
        w = euler['w'] / 180 * math.pi

        a = np.array([[1,0,0],[0,math.cos(u),-math.sin(u)],[0,math.sin(u),math.cos(u)]])
        b = np.array([[math.cos(v),0,math.sin(v)],[0,1,0],[-math.sin(v),0,math.cos(v)]])
        c = np.array([[math.cos(w),-math.sin(w),0],[math.sin(w),math.cos(w),0],[0,0,1]])

        d = np.dot(c, b)
        d = np.dot(d, a)
        e = d@vector2
     
        return e.T

    """
    startPos 起始点
    EndPos 目标点
    hight 过渡点高度
    hight1 过渡点高度
    函数功能：从当前位置到结束点加走阶梯状到目标位置
    """
    def ladder_planning(self, EndPos, hight):

        poss = []
        startPos = self.currentPos
        vector1 = copy.deepcopy(startPos)
        vector1['z'] = hight
        vector2 = copy.deepcopy(EndPos)
        vector2['z'] = hight
        ww = self.route_planning2(vector1,vector2,hight)
        poss += ww[1]
        poss.append(EndPos)

        return poss

    def ladder_planning1(self,startPos, EndPos, hight):

        poss = []

        vector1 = copy.deepcopy(startPos)
        vector1['z'] = hight
        vector2 = copy.deepcopy(EndPos)
        vector2['z'] = hight
        ww = self.route_planning1(vector1,vector2,hight)
        poss.append(ww[1][1]) 
        poss.append(ww[1][2]) 
        poss.append(ww[1][3]) 
        poss.append(ww[1][4]) 
        poss.append(ww[1][5]) 
        poss.append(EndPos)

        return poss

    def ladder_planning2(self,startPos, EndPos, hight):

        poss = []

        vector1 = copy.deepcopy(startPos)
        vector1['z'] = hight
        vector2 = copy.deepcopy(EndPos)
        vector2['z'] = hight
        ww = self.route_planning2(vector1,vector2,hight)
        poss.append(ww[1][1]) 
        poss.append(ww[1][2]) 
        poss.append(ww[1][3]) 
        poss.append(ww[1][4]) 
        poss.append(ww[1][5]) 
        poss.append(EndPos)

        return poss

    def ladder_planning3(self,EndPos):  #计算关节坐标位置

        euler_tar = {'u':EndPos['u'],'v':EndPos['v'],'w':EndPos['w']}
        vector_tar = np.array([EndPos['x'],EndPos['y'],EndPos['z']])
        result = self.inverse_solution(euler_tar,vector_tar)

        if result[0] == True:
            if len(result[1]) == 2:
                angle1 = result[1][0]
                angle2 = result[1][1]
                if abs(angle1[3]) <= abs(angle2[3]):
                    J = angle1
                else:
                    J = angle2
            else:
                J = result[1][0]
        else:
            errorCode = "inverse solution error"
            return False,errorCode

        return J

    def ladder_planning13(self,targetPoint,HEIGHT):
        poss1 = []
        ss = self.route_planning(targetPoint,HEIGHT)
        poss = ss[1]
        bb = self.ladder_planning3(poss[4])
        bb1 = {'x':bb[0],'y':bb[1],'z':bb[2],'u':bb[3],'v':bb[4],'w':bb[5]}
        poss1.append(poss[0])
        # poss1.append(poss[1])
        poss1.append(bb1)
        poss1.append(poss[5])
        return poss1

    def ladder_planning14(self,startPos,targetPoint,HEIGHT):
        poss1 = []
        ss = self.route_planning1(startPos,targetPoint, HEIGHT)
        poss = ss[1]
        bb = self.ladder_planning3(poss[4])
        bb1 = {'x':bb[0],'y':bb[1],'z':bb[2],'u':bb[3],'v':bb[4],'w':bb[5]}
        poss1.append(poss[0])
        # poss1.append(poss[1])
        poss1.append(bb1)
        poss1.append(poss[5])
        return poss1

    """
    startPos 起始点
    EndPos 目标点
    handoff 动作切换点
    hight 移动高度
    hight1 阶梯过渡点高度
    函数功能：从当前位置门字移动+阶梯放置到目标位置
    """

    def door_ladder_planning(self,handoff,EndPos,EndPos1,hight,hight1):
        poss = []
        ww = self.route_planning(handoff,hight)
        poss.append(ww[1][0]) 
        poss.append(ww[1][1]) 
        poss.append(ww[1][2]) 
        poss.append(ww[1][3]) 
        poss.append(ww[1][5]) 
        poss += self.ladder_planning1(handoff,EndPos,hight1)
        poss.append(EndPos1)

        return poss

    def door_ladder_planning11(self,handoff,EndPos,EndPos1,hight,hight1):
        poss = []
        ww = self.ladder_planning13(handoff,hight)
        poss += ww
        poss += self.ladder_planning1(handoff,EndPos,hight1)
        poss.append(EndPos1)

        return poss

    def door_ladder_planning2(self,startPos,handoff,EndPos,EndPos1,hight,hight1):
        poss = []
        ww = self.route_planning1(startPos,handoff,hight)
        poss.append(ww[1][0]) 
        poss.append(ww[1][1]) 
        poss.append(ww[1][2]) 
        poss.append(ww[1][3]) 
        poss.append(ww[1][5]) 
        poss += self.ladder_planning2(handoff,EndPos,hight1)
        poss.append(EndPos1)

        return poss

    """
    euler 欧拉角
    函数功能：求出旋转矩阵
    """
    def rotation_matrix(self,euler):
        u = euler['u'] / 180 * math.pi
        v = euler['v'] / 180 * math.pi
        w = euler['w'] / 180 * math.pi

        a = np.array([[1,0,0],[0,math.cos(u),-math.sin(u)],[0,math.sin(u),math.cos(u)]])
        b = np.array([[math.cos(v),0,math.sin(v)],[0,1,0],[-math.sin(v),0,math.cos(v)]])
        c = np.array([[math.cos(w),-math.sin(w),0],[math.sin(w),math.cos(w),0],[0,0,1]])

        d = np.dot(c, b)
        d = np.dot(d, a)

        return d


    def angle_J1(self,euler_tar,vector_tar):
        JS = []
        #a = np.array([170,0,494.6])
        #b = np.array([0,0,730])
        #c = np.array([825.5,0,100])
        #d = np.array([151.4,0,0])
        a = np.array([169.588,0.498,494.6])#(X1ecc,-Y1ecc,Z)
        b = np.array([0,0,730.870])        #(0,0,L23)
        c = np.array([826.042,0,99.301])   #(L34b,0,L34a)
        d = np.array([164.00,0,0])         #(L56,0,0)
        d2 = np.array([0,0,164.00])        #(0,0,L56)
        P2 = vector_tar - self.revolve(euler_tar,d2)

        J1 = math.atan2(vector_tar[1],vector_tar[0])/math.pi*180
        return J1


    """
    startPos 起始点(自动获取)
    EndPos 目标点
    hight 过渡点高度
    函数功能：从当前位置到结束点加5个中间过渡点位实现门字形动作，目标点位的U必须等于0，V必须等于180
    """
    def route_planning(self,EndPos,hight):
       
        poss = []
        startPos = self.currentPos
        J6 = self.currentaxle['J6']
        self.log.logger.info(f"[route_planning] 入口 目标点={EndPos} 高度={hight} 当前点={startPos} J6={J6}")

        vector_start = np.array([startPos['x'],startPos['y'],startPos['z']])
        euler_start = {'u':startPos['u'],'v':startPos['v'],'w':startPos['w']}
        JStart = self.angle_J1(euler_start,vector_start)

        vector_end = np.array([EndPos['x'],EndPos['y'],EndPos['z']])
        euler_end = {'u':EndPos['u'],'v':EndPos['v'],'w':EndPos['w']}
        JEnd = self.angle_J1(euler_end,vector_end)

        if euler_end['u'] != 0 or euler_end['v'] != 180:
            errorCode = "输入坐标格式错误"
            False,errorCode

        t_start = self.revolve(euler_start,np.array([-100,0,0]))
        t_end = self.revolve(euler_end,np.array([-100,0,0]))

        w_start = math.atan2(t_start[1],t_start[0])/math.pi*180
        w_end = math.atan2(t_end[1],t_end[0])/math.pi*180

        w_point_start = math.atan2(startPos['y'],startPos['x'])/math.pi*180
        w_point_end = math.atan2(EndPos['y'],EndPos['x'])/math.pi*180

        r_start = (startPos['x']**2+startPos['y']**2)**0.5
        r_end = (EndPos['x']**2+EndPos['y']**2)**0.5

        # 标准化角度到 [-180, 180) 范围
        def normalize_angle(angle):
            angle = angle % 360  # 将角度限制到 [0, 360)
            if angle > 180:
                angle -= 360
            return angle

        # 计算最短路径的角度差
        def shortest_angle_diff(start, end):
            diff = end - start
            if diff > 180:
                diff -= 360
            elif diff < -180:
                diff += 360
            return diff

        self.log.logger.info(f"[route_planning] 工具角(原始) w_start={w_start:.3f} w_end={w_end:.3f}")

        w_start = normalize_angle(w_start)
        w_end = normalize_angle(w_end)
        angle_diff = shortest_angle_diff(w_start, w_end)
        self.log.logger.info(f"[route_planning] 工具角(归一化) w_start={w_start:.3f} w_end={w_end:.3f} angle_diff={angle_diff:.3f}")

        # 按指定W角度差生成门字路径点：W从工具角w_start单调内插到w_start+diff（中间值不归一，保证跨±180时序列连续）
        def build_pts(diff):
            pts = []
            point = copy.deepcopy(startPos)
            point['z'] = hight
            pts.append(point)
            for i in range(0,3):
                point = {'x':0,'y':0,'z':0,'u':0,'v':180,'w':0}
                w_point = w_point_start + (w_point_end - w_point_start)/4*(i+1)
                r = r_start +(r_end -r_start)/4*(i+1)
                point['x'] = r*math.cos(w_point/180*math.pi)
                point['y'] = r*math.sin(w_point/180*math.pi)
                point['z'] = hight
                point['w'] = w_start + diff/4*(i+1)
                pts.append(point)
            # 终点W：保留目标点原始姿态(u,v,w所在坐标系不变)，仅在±360内平移至与最后一个
            # 中间点数值就近。注意不能用工具角w_start+diff直接覆盖——工具角是(0,180)帧的值，
            # 若目标点是(-180,0)帧(两帧W相差180°)会造成姿态差180°
            end_w = EndPos['w']
            last_interp_w = w_start + diff*3/4
            while end_w - last_interp_w > 180:
                end_w -= 360
            while end_w - last_interp_w < -180:
                end_w += 360
            hi = copy.deepcopy(EndPos)
            hi['z'] = hight
            hi['w'] = end_w
            pts.append(hi)
            fin = copy.deepcopy(EndPos)
            fin['w'] = end_w
            pts.append(fin)
            return pts

        # 逐点逆解校验（与soft_limit_check同口径，只查不报警）
        def pts_ok(pts):
            for p in pts:
                try:
                    ret, _ = self.inverse_solution({'u':p['u'],'v':p['v'],'w':p['w']}, np.array([p['x'],p['y'],p['z']]))
                except Exception:
                    ret = False
                if not ret:
                    return False
            return True

        # W始终走最短方向（原J6±170强制绕行分支已删除）；最短方向存在超限点则自动换向
        direction = "最短方向"
        poss = build_pts(angle_diff)
        if not pts_ok(poss) and abs(angle_diff) > 0.001:
            alt = angle_diff - 360 if angle_diff > 0 else angle_diff + 360
            poss_alt = build_pts(alt)
            if pts_ok(poss_alt):
                poss = poss_alt
                direction = f"换向({alt:.1f}°)"
                self.log.logger.info(f"[route_planning] 最短方向存在超限点，自动换向 angle_diff={alt:.3f}")
            else:
                self.log.logger.warning("[route_planning] 双向均存在超限点，保留最短方向，交由软限位检测兜底")

        self.log.logger.info(f"[route_planning] 完成（方向={direction}）共{len(poss)}点：")
        for idx, p in enumerate(poss):
            self.log.logger.info(f"[route_planning]   点{idx}: x={p['x']:.3f} y={p['y']:.3f} z={p['z']:.3f} u={p['u']} v={p['v']} w={p['w']:.3f}")
    
        return True,poss

    """
    startPos 起始点(传参获取)
    EndPos 目标点
    hight 过渡点高度
    函数功能：从当前位置到结束点加5个中间过渡点位实现门字形动作，目标点位的U必须等于0，V必须等于180
    """
    def route_planning1(self,startPos,EndPos,hight):
       
        poss = []
        J6 = self.currentaxle['J6']

        vector_start = np.array([startPos['x'],startPos['y'],startPos['z']])
        euler_start = {'u':startPos['u'],'v':startPos['v'],'w':startPos['w']}
        JStart = self.angle_J1(euler_start,vector_start)

        vector_end = np.array([EndPos['x'],EndPos['y'],EndPos['z']])
        euler_end = {'u':EndPos['u'],'v':EndPos['v'],'w':EndPos['w']}
        JEnd = self.angle_J1(euler_end,vector_end)

        if euler_end['u'] != 0 or euler_end['v'] != 180:
            errorCode = "输入坐标格式错误"
            False,errorCode

        t_start = self.revolve(euler_start,np.array([-100,0,0]))
        t_end = self.revolve(euler_end,np.array([-100,0,0]))

        w_start = math.atan2(t_start[1],t_start[0])/math.pi*180
        w_end = math.atan2(t_end[1],t_end[0])/math.pi*180

        w_point_start = math.atan2(startPos['y'],startPos['x'])/math.pi*180
        w_point_end = math.atan2(EndPos['y'],EndPos['x'])/math.pi*180

        r_start = (startPos['x']**2+startPos['y']**2)**0.5
        r_end = (EndPos['x']**2+EndPos['y']**2)**0.5

        point = copy.deepcopy(startPos)
        point['z'] = hight
        poss.append(point)

        # 标准化角度到 [-180, 180) 范围
        def normalize_angle(angle):
            angle = angle % 360  # 将角度限制到 [0, 360)
            if angle > 180:
                angle -= 360
            return angle

        # 计算最短路径的角度差
        def shortest_angle_diff(start, end):
            diff = end - start
            if diff > 180:
                diff -= 360
            elif diff < -180:
                diff += 360
            return diff


        w_start = normalize_angle(w_start)
        w_end = normalize_angle(w_end)
        angle_diff = shortest_angle_diff(w_start, w_end)

        if -10 <= angle_diff <= 10:
            for i in range(0,3):
                    point = {'x':0,'y':0,'z':0,'u':0,'v':180,'w':0} 
                    w_point = w_point_start + (w_point_end - w_point_start)/4*(i+1)
                    r = r_start +(r_end -r_start)/4*(i+1)
                    point['x'] = r*math.cos(w_point/180*math.pi)
                    point['y'] = r*math.sin(w_point/180*math.pi)
                    point['z'] = hight
                    point['w'] = w_start + angle_diff/4*(i+1)
                    poss.append(point)
        else :
            if J6 > 170:
                # 当 J6 大于 190 时，W 的值由小到大分布
                if angle_diff < 0:  # 如果是从负角度到正角度
                    angle_diff += 360  # 将 w_start 提升到正角度区域
                for i in range(0,3):
                    point = {'x':0,'y':0,'z':0,'u':0,'v':180,'w':0} 
                    w_point = w_point_start + (w_point_end - w_point_start)/4*(i+1)
                    
                    r = r_start +(r_end -r_start)/4*(i+1)
                    point['x'] = r*math.cos(w_point/180*math.pi)
                    point['y'] = r*math.sin(w_point/180*math.pi)
                    point['z'] = hight
                    point['w'] = normalize_angle(w_start + angle_diff/4*(i+1))
                    poss.append(point)
            elif J6 < -170:
                # 当 J6 小于 -190 时，W 的值由大到小分布
                if angle_diff > 0:  # 如果是从正角度到负角度
                    angle_diff -= 360
                for i in range(0,3):
                    point = {'x':0,'y':0,'z':0,'u':0,'v':180,'w':0} 
                    w_point = w_point_start + (w_point_end - w_point_start)/4*(i+1)
                    r = r_start +(r_end -r_start)/4*(i+1)
                    point['x'] = r*math.cos(w_point/180*math.pi)
                    point['y'] = r*math.sin(w_point/180*math.pi)
                    point['z'] = hight
                    point['w'] = normalize_angle(w_start + angle_diff/4*(i+1))
                    poss.append(point)
            else :

                w_start = normalize_angle(w_start)
                w_end = normalize_angle(w_end)
                angle_diff = shortest_angle_diff(w_start, w_end)
                for i in range(0,3):
                    point = {'x':0,'y':0,'z':0,'u':0,'v':180,'w':0} 
                    w_point = w_point_start + (w_point_end - w_point_start)/4*(i+1)
                    r = r_start +(r_end -r_start)/4*(i+1)
                    point['x'] = r*math.cos(w_point/180*math.pi)
                    point['y'] = r*math.sin(w_point/180*math.pi)
                    point['z'] = hight
                    point['w'] = w_start + angle_diff/4*(i+1)
                    poss.append(point)
        
        point = copy.deepcopy(EndPos)
        point['z'] = hight
        poss.append(point)
        poss.append(EndPos)
    
        return True,poss

    """
    startPos 起始点(传参获取)
    EndPos 目标点
    hight 过渡点高度
    函数功能：从当前位置到结束点加5个中间过渡点位实现门字形动作，目标点位的U必须等于0，V必须等于180
    """
    def route_planning2(self,startPos,EndPos,hight):
       
        poss = []
        J6 = self.currentaxle['J6']

        vector_start = np.array([startPos['x'],startPos['y'],startPos['z']])
        euler_start = {'u':startPos['u'],'v':startPos['v'],'w':startPos['w']}
        JStart = self.angle_J1(euler_start,vector_start)

        vector_end = np.array([EndPos['x'],EndPos['y'],EndPos['z']])
        euler_end = {'u':EndPos['u'],'v':EndPos['v'],'w':EndPos['w']}
        JEnd = self.angle_J1(euler_end,vector_end)

        if euler_end['u'] != 0 or euler_end['v'] != 180:
            errorCode = "输入坐标格式错误"
            False,errorCode

        t_start = self.revolve(euler_start,np.array([-100,0,0]))
        t_end = self.revolve(euler_end,np.array([-100,0,0]))

        w_start = math.atan2(t_start[1],t_start[0])/math.pi*180
        w_end = math.atan2(t_end[1],t_end[0])/math.pi*180

        w_point_start = math.atan2(startPos['y'],startPos['x'])/math.pi*180
        w_point_end = math.atan2(EndPos['y'],EndPos['x'])/math.pi*180

        r_start = (startPos['x']**2+startPos['y']**2)**0.5
        r_end = (EndPos['x']**2+EndPos['y']**2)**0.5

        point = copy.deepcopy(startPos)
        point['z'] = hight
        poss.append(point)

        # 标准化角度到 [-180, 180) 范围
        def normalize_angle(angle):
            angle = angle % 360  # 将角度限制到 [0, 360)
            if angle > 180:
                angle -= 360
            return angle

        # 计算最短路径的角度差
        def shortest_angle_diff(start, end):
            diff = end - start
            if diff > 180:
                diff -= 360
            elif diff < -180:
                diff += 360
            return diff

        w_start = normalize_angle(w_start)
        w_end = normalize_angle(w_end)
        angle_diff = shortest_angle_diff(w_start, w_end)

        if -10 <= angle_diff <= 10:
            for i in range(0,3):
                    point = {'x':0,'y':0,'z':0,'u':0,'v':180,'w':0} 
                    w_point = w_point_start + (w_point_end - w_point_start)/4*(i+1)
                    r = r_start +(r_end -r_start)/4*(i+1)
                    point['x'] = r*math.cos(w_point/180*math.pi)
                    point['y'] = r*math.sin(w_point/180*math.pi)
                    point['z'] = hight
                    point['w'] = w_start + angle_diff/4*(i+1)
                    poss.append(point)
        else :
            if J6 > 160:
                # 当 J6 大于 190 时，W 的值由小到大分布
                if angle_diff < 0:  # 如果是从负角度到正角度
                    angle_diff += 360  # 将 angle_diff 提升到正角度区域
                for i in range(0,3):
                    point = {'x':0,'y':0,'z':0,'u':0,'v':180,'w':0} 
                    w_point = w_point_start + (w_point_end - w_point_start)/4*(i+1)
                    
                    r = r_start +(r_end -r_start)/4*(i+1)
                    point['x'] = r*math.cos(w_point/180*math.pi)
                    point['y'] = r*math.sin(w_point/180*math.pi)
                    point['z'] = hight
                    point['w'] = normalize_angle(w_start + angle_diff/4*(i+1))
                    poss.append(point)
            elif J6 < -160:
                # 当 J6 小于 -190 时，W 的值由大到小分布
                # if angle_diff > 0:  # 如果是从正角度到负角度
                angle_diff -= 360
                for i in range(0,3):
                    point = {'x':0,'y':0,'z':0,'u':0,'v':180,'w':0} 
                    w_point = w_point_start + (w_point_end - w_point_start)/4*(i+1)
                    r = r_start +(r_end -r_start)/4*(i+1)
                    point['x'] = r*math.cos(w_point/180*math.pi)
                    point['y'] = r*math.sin(w_point/180*math.pi)
                    point['z'] = hight
                    point['w'] = normalize_angle(w_start + angle_diff/4*(i+1))
                    poss.append(point)
            else :
                # if w_start< -45:
                #     w_start += 360
                # if w_end< -45:
                #     w_end += 360

                w_start = normalize_angle(w_start)
                w_end = normalize_angle(w_end)
                angle_diff = shortest_angle_diff(w_start, w_end)
                for i in range(0,3):
                    point = {'x':0,'y':0,'z':0,'u':0,'v':180,'w':0} 
                    w_point = w_point_start + (w_point_end - w_point_start)/4*(i+1)
                    r = r_start +(r_end -r_start)/4*(i+1)
                    point['x'] = r*math.cos(w_point/180*math.pi)
                    point['y'] = r*math.sin(w_point/180*math.pi)
                    point['z'] = hight
                    point['w'] = w_start + angle_diff/4*(i+1)
                    poss.append(point)
        
        point = copy.deepcopy(EndPos)
        point['z'] = hight
        poss.append(point)
        poss.append(EndPos)
    
        return True,poss

    def _report_soft_limit_alarm(self, err):
        """软限位超限：上报报警码1007，终止当前任务并回到空闲等待下一个任务（RCS为业务服务器实例）"""
        # 终止当前任务：清空剩余运动步骤，停止一切后续运动
        self.links = []
        self.soft_limit_abort = True
        if not getattr(self, 'RCS', None):
            return
        rcs = self.RCS
        try:
            rcs._add_alarm("error", "1007", "Soft limit triggered",
                describe="关节角度超出软件限位，动作拒绝执行",
                method="检查机械臂当前关节角度，确认目标位置是否在安全范围内",
                reason=err.replace("\n", "; "))
            rcs.ret_code = 1007
            rcs.task_error_msg = err.replace("\n", "; ")[:200]
            rcs.act_status = 5   # 任务失败
            rcs.arm_status = 2
            rcs.CurrentStatus = "Idle"  # 任务已结束，等待下一个任务
            peer = getattr(rcs, 'peer', None)
            if peer:
                try:
                    peer._add_alarm("error", "1007", "Soft limit triggered",
                        describe="关节角度超出软件限位，动作拒绝执行",
                        method="检查机械臂当前关节角度，确认目标位置是否在安全范围内",
                        reason=err.replace("\n", "; "))
                except Exception:
                    pass
                peer.ret_code = 1007
                peer.task_error_msg = rcs.task_error_msg
                peer.act_status = 5
                peer.arm_status = 2
                peer.CurrentStatus = "Idle"
        except Exception as e:
            self.log.logger.error(f"软限位报警1007上报失败: {e}")

    def soft_limit_check(self, waypoints, action_name="", joint_indices=()):
        """
        检测路径中所有中间点的关节软限位
        极限范围以 inverse_solution 内的 J1~J6 极限判定为准：
        全部逆解超限时 inverse_solution 返回 False（J1±170 J2[-100,80] J3[-80,95] J4±180 J5±120 J6±360）
        waypoints: [{'x','y','z','u','v','w'}, ...]
        joint_indices: 关节坐标点的索引集合，这些点的 x/y/z/u/v/w 直接表示 J1~J6 关节值，
                       不经过逆解，直接按关节软限位判定
        返回: (True, '') 或 (False, error_info)
        """
        # 关节软限位（与 inverse_solution 内判定保持一致）
        joint_limits = [(-160, 160), (-75, 30), (-80, 85), (-180, 180), (-95, 95), (-360, 360)]
        for i, wp in enumerate(waypoints):
            if i in joint_indices:
                # 关节坐标点：直接按 J1~J6 判定软限位
                joints = [wp['x'], wp['y'], wp['z'], wp['u'], wp['v'], wp['w']]
                oob = [j for j, (lo, hi) in zip(joints, joint_limits) if j < lo or j > hi]
                if oob:
                    err = f"软限位报警 [{action_name}] 路径第{i+1}/{len(waypoints)}点(关节坐标): 关节值超限"
                    err += f"\n  关节: J1={joints[0]:.2f} J2={joints[1]:.2f} J3={joints[2]:.2f} J4={joints[3]:.2f} J5={joints[4]:.2f} J6={joints[5]:.2f}"
                    self.log.logger.error(err)
                    print(err)
                    self._report_soft_limit_alarm(err)
                    raise SoftLimitError(err)
            else:
                euler_tar = {'u': wp['u'], 'v': wp['v'], 'w': wp['w']}
                vector_tar = np.array([wp['x'], wp['y'], wp['z']])
                ret, js = self.inverse_solution(euler_tar, vector_tar)
                if not ret:
                    err = f"软限位报警 [{action_name}] 路径第{i+1}/{len(waypoints)}点: 所有逆解均超关节极限范围"
                    err += f"\n  目标: x={wp['x']:.2f} y={wp['y']:.2f} z={wp['z']:.2f} u={wp['u']} v={wp['v']} w={wp['w']:.1f}"
                    err += f"\n  逆解结果: {js}"
                    self.log.logger.error(err)
                    print(err)
                    self._report_soft_limit_alarm(err)
                    raise SoftLimitError(err)
        self.log.logger.info(f"软限位检测通过 [{action_name}]: {len(waypoints)}个路径点均正常")
        return True, ''

    def inverse_solution(self,euler_tar,vector_tar):#求逆解
        JS = []
        a = np.array([402.378,-128.002,616.5])#(X1ecc,-Y1ecc,Z)
        b = np.array([0,0,1200.036])        #(0,0,L23)
        c = np.array([1645.321,0,255.036])   #(L34b,0,L34a)
        d = np.array([277,0,0])         #(L56,0,0)
        d2 = np.array([0,0,277])        #(0,0,L56)
        #a = np.array([400,0,616.5])
        #b = np.array([0,0,1200])
        #c = np.array([1647.17,0,250.12])
        #d = np.array([277,0,0])
        #d2 = np.array([0,0,277])        #(0,0,L56)

        #a = np.array([170.012,2.812,494.6])#(X1ecc,-Y1ecc,Z)#1820
        #b = np.array([0,0,731.137])        #(0,0,L23)
        #c = np.array([826.267,0,99.249])   #(L34b,0,L34a)
        #d = np.array([164.00,0,0])         #(L56,0,0)
        #d2 = np.array([0,0,164.00])        #(0,0,L56)

        P2 = vector_tar - self.revolve(euler_tar,d2)

        P2_L = (P2[0]**2+P2[1]**2)**0.5
        P2_angle = math.atan2(P2[1],P2[0])/math.pi*180
        P2_der_angle = math.asin(a[1]/P2_L)/math.pi*180
        J1 = P2_angle - P2_der_angle

        #J1 = math.atan2(P2[1],P2[0])/math.pi*180 - math.asin(a[1]/((P2[0]**2+P2[1]**2)**0.5))/math.pi*180

        P1 = self.revolve({'u':0,'v':0,'w':J1},a)
        P3 = P2-P1

        h = P3[2]
        l = (P3[0]**2 + P3[1]**2)**0.5

        l1 = b[2]
        l2 = (c[0]**2+c[2]**2)**0.5
        l3 = (P3[0]**2+P3[1]**2+P3[2]**2)**0.5

        if (l1+l2<l3) or (l1+l3<l2) or (l2+l3<l1):
            return False,"Error1"

        angle1 = math.acos((l2**2 + l3**2 -l1**2)/(2*l2*l3))/math.pi*180
        angle2 = math.acos((l1**2 + l3**2 -l2**2)/(2*l1*l3))/math.pi*180
        angle3 = math.acos((l1**2 + l2**2 -l3**2)/(2*l1*l2))/math.pi*180
        J2 = math.asin(h/l3)/math.pi*180+angle2-90
        J3 = angle3 - (90+math.atan(c[2]/c[0])/math.pi*180)
        T1 = self.rotation_matrix({'u':0,'v':0,'w':J1})
        T2 = self.rotation_matrix({'u':0,'v':-J2,'w':0})
        T3 = self.rotation_matrix({'u':0,'v':-J3,'w':0})
        T0 = self.rotation_matrix({'u':0,'v':90,'w':0})
        T_tar = self.rotation_matrix(euler_tar)
        #print(T_tar)
        T12 = np.dot(T1, T2)
        T123 = np.dot(T12, T3)
        T123I = (np.mat(T123)).I
        T0I = (np.mat(T0)).I
        T456 = np.array(T123I@T_tar@T0I)

        J51 = math.acos(T456[0,0])/math.pi*180
        J52 = -math.acos(T456[0,0])/math.pi*180

        S51 = math.sin(J51/180*math.pi)
        S52 = math.sin(J52/180*math.pi)

        if(abs(T456[0,0] -1)>0.0001):
            J41 = math.atan2(-T456[1,0]/S51,T456[2,0]/S51)/math.pi*180
            J42 = math.atan2(-T456[1,0]/S52,T456[2,0]/S52)/math.pi*180

            J61 = math.atan2(-T456[0,1]/S51,-T456[0,2]/S51)/math.pi*180
            J62 = math.atan2(-T456[0,1]/S52,-T456[0,2]/S52)/math.pi*180

            JS.append([J1,J2,J3,J41,J51,J61])
            JS.append([J1,J2,J3,J42,J52,J62])

        else:
            J41 = 0
            J42 = 180
        
            if(T456[2,1] == 0):
                J61 = J41
                J62 = J42
            else:
                J61 = math.atan2(T456[2,1],T456[1,1])/math.pi*180       
                J62 = math.atan2(T456[2,1],T456[1,1])/math.pi*180 
    
            JS.append([J1,J2,J3,J41,J51,J61])
            JS.append([J1,J2,J3,J42,J52,J62])

        JS2 = []

        for i in JS:
            flag = 0
            if i[0]>=160 or i[0]<=-160: #J1极限
                flag = 1
            if i[1]>=30 or i[1]<=-75: #J2极限
                flag = 1
            if i[2]>=85 or i[2]<=-80: #J3极限
                flag = 1
            if i[3]>=180 or i[3]<=-180: #J4极限
                flag = 1
            if i[4]>=95 or i[4]<=-95: #J5极限
                flag = 1
            if i[5]>=360 or i[5]<=-360: #J6极限
                flag = 1
            if flag == 0:
                JS2.append(i)

        if len(JS2) != 0:
            return True,JS2
        else:
            return False,JS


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
    log_path = os.path.join(basedir, 'SingleActionLogs' )  # 日志根目录 ../logs/
    if not os.path.exists(log_path):
        os.mkdir(log_path)
    log_filename = time.strftime("%F") + '.log'
    log_name = os.path.join(log_path,log_filename)
    return Logger(log_name,level='debug')

#def main():
#    scara = SCARAConnect("127.0.0.1",9760)
#    scara.start()
#    singleAct = SingleAction(scara)
#    singleAct.start()


#if __name__ == "__main__":
#    try:
#        main()
#    except Exception as e:
#        print("SingleAction Error:" + str(e.args))

