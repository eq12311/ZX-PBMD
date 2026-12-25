# -*- coding: utf-8 -*-
from tkinter import Y
from turtle import pos
import config
import math 
import logging

logger = logging.getLogger("SetLink")
#设置机械臂动作指令集
class SetLinks:
    def __init__(self, queue_ref=None, config_loader=None):
        """
        初始化指令生成器
        :param queue_ref: SingleAction 的指令队列引用 (实现脱钩的关键)
        :param config_loader: ConfigLoader 实例，用于获取安全参数
        """
        self.instruction_queue = queue_ref
        self.cfg = config_loader
        
        # 从配置中获取臂展参数，不再硬编码
        if self.cfg:
            motion_cfg = self.cfg._config_data.get('motion_planning_config', {})
            self.avg_arm = motion_cfg.get('transition_radius', 1800)
        else:
            self.avg_arm = 1800

    # [新增] 辅助函数：生成延时指令
    def action_delay(self, seconds):
        return [{'typeID': 2, 'time': seconds, 'State': True}]

    # [新增] 辅助函数：生成IO指令
    def action_io(self, board_id, point_id, value):
        return [{'typeID': 1, 'borad': board_id, 'point': point_id, 'funtion': value, 'State': True}]

# =============================================================================
    def p_action0(self):
        # [修改] 改为局部变量 instructions
        instructions = []
        instructions.append({'State': True, 'typeID': 6})
        instructions.append({'State': True, 'typeID': 6})
        instructions.append({'State': True, 'typeID': 3, 'speed': config.speed})
        instructions.append({'State': True, 'typeID': 1, 'borad': 0, 'point': 9, 'funtion': 1})
        instructions.append({'State': True, 'typeID': 1, 'borad': 4, 'point': 0, 'funtion': 0})
        instructions.append({'State': True, 'typeID': 1, 'borad': 4, 'point': 1, 'funtion': 0})
        instructions.append({'State': True, 'typeID': 1, 'borad': 4, 'point': 2, 'funtion': 0})
        instructions.append({'State': True, 'typeID': 1, 'borad': 4, 'point': 3, 'funtion': 0})
        instructions.append({'State': True, 'typeID': 1, 'borad': 4, 'point': 4, 'funtion': 0})
        instructions.append({'State': True, 'typeID': 1, 'borad': 4, 'point': 5, 'funtion': 0})
        instructions.append({'State': True, 'typeID': 1, 'borad': 4, 'point': 6, 'funtion': 0})
        instructions.append({'State': True, 'typeID': 1, 'borad': 4, 'point': 7, 'funtion': 0})
        instructions.append({'State': True, 'typeID': 1, 'borad': 4, 'point': 21, 'funtion': 0})
        instructions.append({'State': True, 'typeID': 1, 'borad': 4, 'point': 22, 'funtion': 0})
        instructions.append({'State': True, 'typeID': 1, 'borad': 4, 'point': 8, 'funtion': 0})
        instructions.append({'State': True, 'typeID': 1, 'borad': 4, 'point': 9, 'funtion': 0})
        instructions.append({'State': True, 'typeID': 1, 'borad': 4, 'point': 10, 'funtion': 0})
        instructions.append({'State': True, 'typeID': 1, 'borad': 4, 'point': 11, 'funtion': 0})
        instructions.append({'State': True, 'typeID': 1, 'borad': 4, 'point': 12, 'funtion': 0})
        instructions.append({'State': True, 'typeID': 1, 'borad': 4, 'point': 13, 'funtion': 0})
        instructions.append({'State': True, 'typeID': 1, 'borad': 4, 'point': 14, 'funtion': 0})

        instructions.append({'State': True, 'typeID': 5})
        instructions.append({'State': True, 'typeID': 4})  # 读取当前坐标
        
        # [修改] 返回指令列表
        return instructions

    def action_tpsee(self,way,poss,gn,sx,number):
        line = len(poss)
        poss1 = ""
        for p in poss:
            poss1 += "\"" + "," + "\"" + str(int(p['J1']*1000))
            poss1 += "\"" + "," + "\"" + str(int(p['J2']*1000))
            poss1 += "\"" + "," + "\"" + str(int(p['J3']*1000))
            poss1 += "\"" + "," + "\"" + str(int(p['J4']*1000))
            poss1 += "\"" + "," + "\"" + str(int(p['J5']*1000))
            poss1 += "\"" + "," + "\"" + str(int(p['J6']*1000))
        
        # [修改] 改为局部变量
        instructions = []
        instructions.append({'State': True, 'typeID': 8, 'addr': 800, 'poslen': line*6, 'pos': poss1}) #自由路径引用地址
        instructions.append({'State': True, 'typeID': 1, 'borad': 4, 'point': 0, 'funtion': 1}) #开启m010 标签1
        instructions.append({'State': True, 'typeID': 0, 'minID': 2, 'maxID': 2})  # 等待到达检测位
        instructions.append({'State': True, 'typeID': 0, 'minID': 2, 'maxID': 2})  # 等待到达检测位 胚布托盘上方
        if way==14:
            instructions.append({'State': True, 'typeID': 14, 'gn': gn, 'sx': sx})  # 发送胚布托盘中心点视觉检测命令，等待回传结果
        if way==13:
            instructions.append({'State': True, 'typeID': 13, 'gn': gn,'bufferNumber': number})  # 发送缓存托盘中心点视觉检测命令，等待回传结果
        instructions.append({'State': True, 'typeID': 1, 'borad': 4, 'point': 21, 'funtion': 1}) #开启m035 等待专用
        
        # [修改] 返回指令列表
        return instructions


    def action_hsee(self, poss,gn,number):
        if number==3:
            number=2
        if number==4:
            number=1
        poss1 = ""
        p1=poss[0]
        poss1 += "\"" + "," + "\"" + str(int(p1['J1']*1000))
        poss1 += "\"" + "," + "\"" + str(int(p1['J2']*1000))
        poss1 += "\"" + "," + "\"" + str(int(p1['J3']*1000))
        poss1 += "\"" + "," + "\"" + str(int(p1['J4']*1000))
        poss1 += "\"" + "," + "\"" + str(int(p1['J5']*1000))
        poss1 += "\"" + "," + "\"" + str(int(p1['J6']*1000))

        poss2 = ""
        p2=poss[1]
        poss2 += "\"" + "," + "\"" + str(int(p2['x']*1000))
        poss2 += "\"" + "," + "\"" + str(int(p2['y']*1000))
        poss2 += "\"" + "," + "\"" + str(int(p2['z']*1000))
        poss2 += "\"" + "," + "\"" + str(int(p2['u']*1000))
        poss2 += "\"" + "," + "\"" + str(int(p2['v']*1000))
        poss2 += "\"" + "," + "\"" + str(int(p2['w']*1000))

        # [修改] 改为局部变量
        instructions = []
        instructions.append({'State': True, 'typeID': 8, 'addr': 812, 'poslen':  6, 'pos': poss1}) #自由路径引用地址
        instructions.append({'State': True, 'typeID': 8, 'addr': 818, 'poslen':  6, 'pos': poss2}) #姿势直线引用地址
        instructions.append({'State': True, 'typeID': 1, 'borad': 4, 'point': 1, 'funtion': 1}) #开启m011 标签2
        instructions.append({'State': True, 'typeID': 0, 'minID': 6, 'maxID': 6})  # 等待到达检测位
        instructions.append({'State': True, 'typeID': 0, 'minID': 6, 'maxID': 6})  # 等待到达检测位 胚布托盘上方
        instructions.append({'State': True, 'typeID': 13, 'gn': gn,'bufferNumber': number})  # 发送缓存托盘区域中心点视觉检测命令，等待回传结果
        
        # [修改] 返回指令列表
        return instructions

    def action_hsx(self,poss):
        line = len(poss)
        poss1 = ""
        for p in poss:
            poss1 += "\"" + "," + "\"" + str(int(p['x']*1000))
            poss1 += "\"" + "," + "\"" + str(int(p['y']*1000))
            poss1 += "\"" + "," + "\"" + str(int(p['z']*1000))
            poss1 += "\"" + "," + "\"" + str(int(p['u']*1000))
            poss1 += "\"" + "," + "\"" + str(int(p['v']*1000))
            poss1 += "\"" + "," + "\"" + str(int(p['w']*1000))
        
        # [修改] 改为局部变量
        instructions = []
        instructions.append({'State': True, 'typeID': 8, 'addr': 824, 'poslen': line * 6, 'pos': poss1}) #引用地址824 830 上下
        instructions.append({'State': True, 'typeID': 1, 'borad': 4, 'point': 21, 'funtion': 1}) #开启m035 等待专用
        instructions.append({'State': True, 'typeID': 0, 'minID': 8, 'maxID': 8})  # 
        instructions.append({'State': True, 'typeID': 0, 'minID': 8, 'maxID': 8})  # 等待上下抓取动作执行完毕
        
        # [修改] 返回指令列表
        return instructions

    def action_psx(self, poss):
    
        poss1 = ""
        p1=poss[0]
        poss1 += "\"" + "," + "\"" + str(int(p1['J1']*1000))
        poss1 += "\"" + "," + "\"" + str(int(p1['J2']*1000))
        poss1 += "\"" + "," + "\"" + str(int(p1['J3']*1000))
        poss1 += "\"" + "," + "\"" + str(int(p1['J4']*1000))
        poss1 += "\"" + "," + "\"" + str(int(p1['J5']*1000))
        poss1 += "\"" + "," + "\"" + str(int(p1['J6']*1000))

        poss2 = ""
        p2=poss[1]
        poss2 += "\"" + "," + "\"" + str(int(p2['x']*1000))
        poss2 += "\"" + "," + "\"" + str(int(p2['y']*1000))
        poss2 += "\"" + "," + "\"" + str(int(p2['z']*1000))
        poss2 += "\"" + "," + "\"" + str(int(p2['u']*1000))
        poss2 += "\"" + "," + "\"" + str(int(p2['v']*1000))
        poss2 += "\"" + "," + "\"" + str(int(p2['w']*1000))

        poss3 = ""
        p3=poss[2]
        poss3 += "\"" + "," + "\"" + str(int(p3['x']*1000))
        poss3 += "\"" + "," + "\"" + str(int(p3['y']*1000))
        poss3 += "\"" + "," + "\"" + str(int(p3['z']*1000))
        poss3 += "\"" + "," + "\"" + str(int(p3['u']*1000))
        poss3 += "\"" + "," + "\"" + str(int(p3['v']*1000))
        poss3 += "\"" + "," + "\"" + str(int(p3['w']*1000))
        
        # [修改] 改为局部变量
        instructions = []
        instructions.append({'State': True, 'typeID': 8, 'addr': 836, 'poslen':  6, 'pos': poss1}) #自由路径引用地址
        instructions.append({'State': True, 'typeID': 8, 'addr': 842, 'poslen':  6, 'pos': poss2}) #姿势直线引用地址s
        instructions.append({'State': True, 'typeID': 8, 'addr': 848, 'poslen':  6, 'pos': poss3}) #姿势直线引用地址x
        instructions.append({'State': True, 'typeID': 1, 'borad': 4, 'point': 22, 'funtion': 1}) #开启m036 等待专用
        instructions.append({'State': True, 'typeID': 0, 'minID': 10, 'maxID': 10})  # 
        instructions.append({'State': True, 'typeID': 0, 'minID': 10, 'maxID': 10})  # 
 
        # [修改] 返回指令列表
        return instructions

    def action_hsee2(self,poss,gn,number):

        poss1 = ""
        p1=poss[0]
        poss1 += "\"" + "," + "\"" + str(int(p1['J1']*1000))
        poss1 += "\"" + "," + "\"" + str(int(p1['J2']*1000))
        poss1 += "\"" + "," + "\"" + str(int(p1['J3']*1000))
        poss1 += "\"" + "," + "\"" + str(int(p1['J4']*1000))
        poss1 += "\"" + "," + "\"" + str(int(p1['J5']*1000))
        poss1 += "\"" + "," + "\"" + str(int(p1['J6']*1000))

        if number==3:
            number=2
        if number==4:
            number=1
            
        # [修改] 改为局部变量
        instructions = []
        instructions.append({'State': True, 'typeID': 8, 'addr': 812, 'poslen':  6, 'pos': poss1}) #自由路径引用地址
        instructions.append({'State': True, 'typeID': 1, 'borad': 4, 'point': 2, 'funtion': 1}) #开启m012  标签3
        instructions.append({'State': True, 'typeID': 0, 'minID': 12, 'maxID': 12})  # 等待到达检测位
        instructions.append({'State': True, 'typeID': 0, 'minID': 12, 'maxID': 12})  # 等待到达检测位 胚布托盘上方
        instructions.append({'State': True, 'typeID': 13, 'gn': gn,'bufferNumber': number})  # 发送缓存托盘区域中心点视觉检测命令，等待回传结果
        
        # [修改] 返回指令列表
        return instructions

    def action_hsee3(self,poss,gn,number):

        poss1 = ""
        p1=poss[0]
        poss1 += "\"" + "," + "\"" + str(int(p1['J1']*1000))
        poss1 += "\"" + "," + "\"" + str(int(p1['J2']*1000))
        poss1 += "\"" + "," + "\"" + str(int(p1['J3']*1000))
        poss1 += "\"" + "," + "\"" + str(int(p1['J4']*1000))
        poss1 += "\"" + "," + "\"" + str(int(p1['J5']*1000))
        poss1 += "\"" + "," + "\"" + str(int(p1['J6']*1000))

        if number==3:
            number=2
        if number==4:
            number=1
        
        # [修改] 改为局部变量
        instructions = []
        instructions.append({'State': True, 'typeID': 8, 'addr': 812, 'poslen':  6, 'pos': poss1}) #自由路径引用地址
        instructions.append({'State': True, 'typeID': 1, 'borad': 4, 'point': 2, 'funtion': 1}) #开启m012  标签3
        instructions.append({'State': True, 'typeID': 0, 'minID': 12, 'maxID': 12})  # 等待到达检测位
        instructions.append({'State': True, 'typeID': 0, 'minID': 12, 'maxID': 12})  # 等待到达检测位 胚布托盘上方
        instructions.append({'State': True, 'typeID': 14, 'gn': gn,'bufferNumber': number})  # 发送缓存托盘区域中心点视觉检测命令，等待回传结果
        
        # [修改] 返回指令列表
        return instructions
        
    def action_hsx2(self,poss):
        poss1 = ""
        p1=poss[0]
        poss1 += "\"" + "," + "\"" + str(int(p1['J1']*1000))
        poss1 += "\"" + "," + "\"" + str(int(p1['J2']*1000))
        poss1 += "\"" + "," + "\"" + str(int(p1['J3']*1000))
        poss1 += "\"" + "," + "\"" + str(int(p1['J4']*1000))
        poss1 += "\"" + "," + "\"" + str(int(p1['J5']*1000))
        poss1 += "\"" + "," + "\"" + str(int(p1['J6']*1000))

        poss2 = ""
        p2=poss[1]
        poss2 += "\"" + "," + "\"" + str(int(p2['x']*1000))
        poss2 += "\"" + "," + "\"" + str(int(p2['y']*1000))
        poss2 += "\"" + "," + "\"" + str(int(p2['z']*1000))
        poss2 += "\"" + "," + "\"" + str(int(p2['u']*1000))
        poss2 += "\"" + "," + "\"" + str(int(p2['v']*1000))
        poss2 += "\"" + "," + "\"" + str(int(p2['w']*1000))

        poss3 = ""
        p3=poss[2]
        poss3 += "\"" + "," + "\"" + str(int(p3['x']*1000))
        poss3 += "\"" + "," + "\"" + str(int(p3['y']*1000))
        poss3 += "\"" + "," + "\"" + str(int(p3['z']*1000))
        poss3 += "\"" + "," + "\"" + str(int(p3['u']*1000))
        poss3 += "\"" + "," + "\"" + str(int(p3['v']*1000))
        poss3 += "\"" + "," + "\"" + str(int(p3['w']*1000))
        
        # [修改] 改为局部变量
        instructions = []
        instructions.append({'State': True, 'typeID': 8, 'addr': 812, 'poslen':  6, 'pos': poss1}) #自由路径引用地址
        instructions.append({'State': True, 'typeID': 8, 'addr': 824, 'poslen':  6, 'pos': poss2}) #姿势直线引用地址s
        instructions.append({'State': True, 'typeID': 8, 'addr': 830, 'poslen':  6, 'pos': poss3}) #姿势直线引用地址x 

        # [修改] 返回指令列表
        return instructions

    def action_pjqsee(self,poss,trayNumber,pb_num):

        poss1 = ""
        p1=poss[0]
        poss1 += "\"" + "," + "\"" + str(int(p1['J1']*1000))
        poss1 += "\"" + "," + "\"" + str(int(p1['J2']*1000))
        poss1 += "\"" + "," + "\"" + str(int(p1['J3']*1000))
        poss1 += "\"" + "," + "\"" + str(int(p1['J4']*1000))
        poss1 += "\"" + "," + "\"" + str(int(p1['J5']*1000))
        poss1 += "\"" + "," + "\"" + str(int(p1['J6']*1000))

        poss2 = ""
        p2=poss[1]
        poss2 += "\"" + "," + "\"" + str(int(p2['x']*1000))
        poss2 += "\"" + "," + "\"" + str(int(p2['y']*1000))
        poss2 += "\"" + "," + "\"" + str(int(p2['z']*1000))
        poss2 += "\"" + "," + "\"" + str(int(p2['u']*1000))
        poss2 += "\"" + "," + "\"" + str(int(p2['v']*1000))
        poss2 += "\"" + "," + "\"" + str(int(p2['w']*1000))

        # [修改] 改为局部变量
        instructions = []
        instructions.append({'State': True, 'typeID': 8, 'addr': 836, 'poslen':  6, 'pos': poss1}) #自由路径引用地址
        instructions.append({'State': True, 'typeID': 8, 'addr': 854, 'poslen':  6, 'pos': poss2})
        instructions.append({'State': True, 'typeID': 1, 'borad': 4, 'point': 21, 'funtion': 1}) #开启m035 等待专用
        instructions.append({'State': True, 'typeID': 0, 'minID': 18, 'maxID': 18})  # 等待到达检测位
        instructions.append({'State': True, 'typeID': 0, 'minID': 18, 'maxID': 18})  # 等待到达检测位 胚布托盘上方
        instructions.append({'State': True, 'typeID': 12, 'trayNumber': trayNumber,'pb_num': pb_num})  # 发送缓存托盘区域中心点视觉检测命令，等待回传结果

        # [修改] 返回指令列表
        return instructions


    def action_psx2(self, poss):
        """
        [Logic] 将点位列表转换为 TypeID=8 的多点自由路径指令
        由 MotionSequencer 直接调用。
        """
        if not poss:
            return []

        line = len(poss)
        poss_str = ""
        
        # 协议打包逻辑 (保持原有的坐标缩放 1000 倍)
        for p in poss:
            # 确保即使缺少坐标轴也能安全处理
            x = int(p.get('x', 0) * 1000)
            y = int(p.get('y', 0) * 1000)
            z = int(p.get('z', 0) * 1000)
            u = int(p.get('u', 0) * 1000)
            v = int(p.get('v', 0) * 1000)
            w = int(p.get('w', 0) * 1000)
            poss_str += f"\"{x}\",\"{y}\",\"{z}\",\"{u}\",\"{v}\",\"{w}\""

        # 构建标准的底层指令格式
        instructions = []
        instructions.append({
            'State': True, 
            'typeID': 8,      # 自由路径指令
            'addr': 836,      # 对应的控制器寄存器基址
            'poslen': line,   # 点数
            'pos': poss_str
        })
        
        # [核心脱钩逻辑] 
        # 如果注入了队列，则直接将指令推入 SingleAction 的处理序列
        # 这样 MotionSequencer 不需要修改任何代码，动作就能执行
        if self.instruction_queue:
            for inst in instructions:
                self.instruction_queue.put(inst)
            # logger.debug(f"[SetLink] 轨迹已成功推入执行队列 (Points: {line})")
        else:
            logger.warning("[SetLink] 指令队列未绑定，指令将仅返回而不执行！")

        return instructions
    def get_vision_trigger_link(self, tray_number, pb_num=1):
        """
        生成触发视觉的混合指令包
        """
        instructions = [
            {'State': True, 'typeID': 1, 'borad': 4, 'point': 21, 'funtion': 1}, # 开启拍照同步位
            {'State': True, 'typeID': 0, 'minID': 18, 'maxID': 18},             # 等待到位信号
            {'State': True, 'typeID': 12, 'trayNumber': tray_number, 'pb_num': pb_num} # 视觉识别请求
        ]
        
        if self.instruction_queue:
            for inst in instructions:
                self.instruction_queue.put(inst)
        
        return instructions

