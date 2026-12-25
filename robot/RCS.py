import threading

import socket

import json

import queue

import time

import os

import traceback

import struct

import logging

from logging import handlers

from datetime import datetime
from collections import OrderedDict
import copy  # [Tanaka Fix] 引入 copy 模块



# ==============================================================================

# 日志模块 (Logging Infrastructure)

# ==============================================================================

class Logger(object):

    level_relations = {

        'debug': logging.DEBUG,

        'info': logging.INFO,

        'warning': logging.WARNING,

        'error': logging.ERROR,

        'crit': logging.CRITICAL

    }



    def __init__(self, filename, level='info', when='D', backCount=3, fmt='【%(asctime)s】%(message)s'):

        self.logger = logging.getLogger(filename)

        format_str = logging.Formatter(fmt)

        self.logger.setLevel(self.level_relations.get(level))

       

        # 防止重复添加 handler

        if not self.logger.handlers:

            sh = logging.StreamHandler()

            sh.setFormatter(format_str)

           

            th = handlers.TimedRotatingFileHandler(filename=filename, when=when, backupCount=backCount, encoding='utf-8')

            th.setFormatter(format_str)



            # 【田中极客修正】安全拦截底层的 emit 方法，实现绝对零延迟

            def build_flushed_emit(handler):

                original_emit = handler.emit

                def _emit(record):

                    original_emit(record) # 1. 正常执行原生格式化与写入

                    try:

                        handler.flush() # 2. 强制刷入 Python 缓冲

                        # 3. [可选极端模式] 如果是文件句柄，甚至可以强制 OS 落盘

                        if hasattr(handler, 'stream') and hasattr(handler.stream, 'fileno'):

                            import os

                            os.fsync(handler.stream.fileno())

                    except Exception:

                        pass

                return _emit



            # 将强化后的发射器挂载回 handler

            sh.emit = build_flushed_emit(sh)

            th.emit = build_flushed_emit(th)



            self.logger.addHandler(sh)

            self.logger.addHandler(th)



def loginit():

    basedir = os.path.abspath(os.path.dirname(__file__))

    log_path = os.path.join(basedir, 'rcsLogs')

    if not os.path.exists(log_path):

        os.mkdir(log_path)

    log_filename = time.strftime("%Y-%m-%d") + '.log'

    log_name = os.path.join(log_path, log_filename)

    return Logger(log_name, level='debug')



# ==============================================================================

# RCS 服务端核心类 (RCSServer Class Definition)

# ==============================================================================

class RCSServer(threading.Thread):

    def __init__(self, host='0.0.0.0', port=23311):

        """

        初始化 RCS 全双工服务

        """

        threading.Thread.__init__(self, name=f"RCSServer_{port}")

       

        try:

            self.log = loginit()

        except NameError:

            self.log = Logger('rcsLogs/rcs_server.log', level='info')

       

        self.host = host

        self.port = port

        self.server_sock = None

       

        # [核心修正]: 废弃 rx_clients，统一使用 clients 管理全双工连接

        self.clients = []

        self.clients_lock = threading.Lock()

       

        self.control_queue = queue.Queue()

        self.business_queue = queue.Queue()

        self.keep_running = True

       

        # [田中新增]: 主动广播自增序号 & 1024 跨端口状态池

        self.internal_seq = 1000

        self.state_lock = threading.Lock()

        self.task_state = {

            "act_id": "0",

            "act_name": "UNKNOWN",

            "status": 4,          # 【维持独特协议】 1: 执行中(Started), 4: 已完成(Finished), 3: 异常(Error)

            "arm_status": 0,      # 【状态修正】 1: 运行中(Running), 0: 空闲(Idle)

            "progress": "1.0",    # 【维持独特协议】保留字符串格式

            "err_msg": "ok",

           

 

            "current_count": 0,    # 纯数字，专用于底层计算库存加减

            "original_2200": {}    # 保存 2200 下发的原始参数，供提取起点终点库位使用

        }

    def run(self):

        """

        [主入口] 启动全双工监听

        """

        self.log.logger.info(f"RCS Server [全双工模式] 启动 | 绑定: {self.host}:{self.port}")

       

        try:

            self.server_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)

            self.server_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)

            self.server_sock.bind((self.host, self.port))

            self.server_sock.listen(20)

           

            while self.keep_running:

                try:

                    conn, addr = self.server_sock.accept()

                    self.log.logger.info(f"🔌 [端口 {self.port}] 上位机已接入: {addr}")

                   

                    # [核心修正]: 不再区分 RX/TX，统一交给全双工处理器

                    t = threading.Thread(

                        target=self._handle_full_duplex_client,

                        args=(conn, addr),

                        name=f"RCS_Duplex_{addr[1]}",

                        daemon=True

                    )

                    t.start()

                   

                except OSError:

                    break

                except Exception as e:

                    self.log.logger.error(f"[端口 {self.port}] Accept Error: {e}")

                    time.sleep(1)

                   

        except Exception as e:

            self.log.logger.critical(f"[端口 {self.port}] 启动失败: {e}")

        finally:

            if self.server_sock:

                try: self.server_sock.close()

                except: pass











   

    def recv_bytes(self, sock, n):

        """

        [新增辅助函数] 从指定 socket 接收 n 字节

        作用: 解决 TCP 粘包/半包问题，确保读取完整数据

        参数:

          sock: 当前线程持有的 socket 连接对象

          n: 需要读取的字节数

        """

        data = b''

        while len(data) < n:

            try:

                # 每次尝试读取剩余需要的字节数

                chunk = sock.recv(n - len(data))

                if not chunk:

                    return None # 对方断开连接

                data += chunk

            except:

                return None # 网络异常

        return data



    # --------------------------------------------------------------------------

    # 1. 协议底层封装 (Packet Builder & Transport)

    # --------------------------------------------------------------------------

    def build_packet(self, seq_num, msg_type, json_dict):

        """

        构建符合协议的二进制包

        结构: AC 01 [Seq:2] [Type:2] [Len:4] [Body]

        """

        json_bytes = json.dumps(json_dict).encode('utf-8')

        length = len(json_bytes)

        # Big-Endian format: > B B H H I

        header = struct.pack('>BBHHI', 0xAC, 0x01, seq_num, msg_type, length)

        return header + json_bytes



    def send_packet(self, mtype, data, target_conn=None, seq_num=None):

        """

        [全能发送路由]

        如果传入 target_conn 和 seq_num，则触发【镜像秒回】

        如果不传，则触发【全局广播】(自动生成递增 Seq)

        """

        try:

            json_str = json.dumps(data, separators=(',', ':'), ensure_ascii=False)

            json_bytes = json_str.encode('utf-8')

           

            header = bytearray(10)

            header[0] = 0xAC

            header[1] = 0x01

           

            # [致命 Bug 终结者]: 抛弃硬编码 (1).to_bytes

            if seq_num is not None:

                header[2:4] = seq_num.to_bytes(2, 'big')

            else:

                self.internal_seq = (self.internal_seq + 1) % 65535

                if self.internal_seq == 0: self.internal_seq = 1000

                header[2:4] = self.internal_seq.to_bytes(2, 'big')

               

            header[4:6] = mtype.to_bytes(2, 'big')

            header[6:10] = len(json_bytes).to_bytes(4, 'big')

           

            packet = header + json_bytes



            if target_conn:

                # 镜像单发 (原路返回)

                try:

                    target_conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

                    target_conn.sendall(packet)

                except Exception as e:

                    self.log.logger.error(f"❌ 单点镜像回复失败: {e}")

            else:

                # 全局广播 (给所有连进来的客户端)

                with self.clients_lock:

                    if not self.clients:

                        return

                    for sock in self.clients:

                        try:

                            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

                            sock.sendall(packet)

                        except Exception as e:

                            self.log.logger.error(f"❌ 广播发送失败: {e}")

                           

        except Exception as e:

            self.log.logger.error(f"构建包异常: {e}")

    def get_current_time_str(self):

        """

        获取协议要求的 create_time 格式 (带有6位小数的秒级时间戳字符串)

        【田中终极修正】：对齐挂纱AMR真实报文格式 (例: "1772262518.054505")

        """

        return f"{time.time():.6f}"



   



    # --------------------------------------------------------------------------

    # 2. 接收报文解析 (Parsers) - 业务逻辑核心

    # --------------------------------------------------------------------------

   

    def parse_task_2200(self, msg):

        """

        [核心修复] 解析 2200 任务报文

        之前的错误逻辑: msg['raw_params'] = msg.pop('act_parameter') -> 导致 act_parameter 消失

        现在的修复逻辑: 完整保留 act_parameter，并使用 copy.deepcopy 备份一份到 raw_params

        """

        # [Tanaka Robustness] 强制类型安检

        # 如果传入的是字符串(JSON String)，说明上游可能没解析或双重编码，这里强制转为字典

        if isinstance(msg, str):

            try:

                self.log.logger.warning("[Parser] 警告: 检测到输入为字符串，正在尝试自动反序列化...")

                msg = json.loads(msg)

            except Exception as e:

                self.log.logger.error(f"[Parser] 严重错误: JSON 反序列化失败: {e}")

                return {}

       

        # 二次确认：如果转完还不是字典，说明数据格式彻底错了

        if not isinstance(msg, dict):

             self.log.logger.error(f"[Parser] 输入格式错误: 期望 dict, 实际 {type(msg)}")

             return {}



        act_name = msg.get('act_name', 'Unknown')

       

        # [Tanaka Security] 自动生成 ID 逻辑 (防止 ID 缺失导致上报崩溃)

        # 如果上游发来的数据里没有 act_id，我们现场造一个，保证流程不断

        act_id = msg.get('act_id', f"AUTO_{int(time.time()*1000)}")

       

        self.log.logger.info(f"[Parser] 解析任务: {act_name} | ID: {act_id}")

       

        # ----------------------------------------------------------------------

        # [Tanaka Fix] 关键修正点

        # ----------------------------------------------------------------------

       

        # 1. 获取参数引用 (不要动它！)

        act_params = msg.get('act_parameter', {})

       

        # 2. 确保 act_parameter 键一定存在 (防御性编程)

        if 'act_parameter' not in msg:

             msg['act_parameter'] = {}

       

        # 3. [核心动作] 备份而不是剪切

        # 使用 deepcopy 制作一份完全独立的副本放入影子口袋 (raw_params)

        # 这样无论 MainController 怎么清洗 raw_params，都不会影响原始的 act_parameter

        try:

            msg['raw_params'] = copy.deepcopy(act_params)

        except Exception as e:

            # 如果数据里有特殊对象无法深拷贝，退化为浅拷贝 (Plan B)

            self.log.logger.warning(f"[Parser] 影子口袋备份降级 (Deepcopy失败): {e}")

            msg['raw_params'] = act_params.copy()

       

        # 4. 打印关键参数预览 (用于调试)

        # 此时读取 act_params 是安全的，因为我们没有 pop 它

        dia = act_params.get('roll_diameter', 'None')

        self.log.logger.info(f"[Parser] 数据审计 -> 直径: {dia}")

       

        # 5. 返回完整的消息包 (现在它同时拥有 act_parameter 和 raw_params)

        return msg



    # --------------------------------------------------------------------------

    # 3. 主动上报接口 (Reporters) - 核心状态反馈

    # --------------------------------------------------------------------------



    def report_status_1024(self, act_id, act_name, status, progress=None, err_msg="", start_addr=None, end_addr=None):

        """

        [纯被动模式修正] 仅更新全局状态池，绝不主动发包！

        等待上位机发送 1024 查岗时，由 _parse_and_dispatch 负责被动原路秒回。

        """

        with self.state_lock:

            self.task_state['act_id'] = str(act_id)

            self.task_state['act_name'] = act_name

            self.task_state['status'] = int(status)

           

            if progress is not None:

                self.task_state['progress'] = progress

            elif 'progress' not in self.task_state:

                self.task_state['progress'] = "0/1"

               

            self.task_state['err_msg'] = err_msg

           

            # 【核心联动】当状态为4时，机械臂自动置为闲置0；状态1或2时，置为运行1

            if status == 4:

                self.task_state['arm_status'] = 0

            elif status in [1, 2]:

                self.task_state['arm_status'] = 1



        self.log.logger.info(f"📝 [内存状态已刷新] 等待RCS查岗: {act_id} -> 状态:{status} 进度:{self.task_state['progress']}")

        # ✂️ 【核心变化】：以前这里的 payload 组装和 self.send_packet(...) 全部被删除了！



    def send_ack_0(self, act_id="0", ret_code=0, err_msg="ok", msg_type=2200, direct_conn=None, **kwargs):

        """

        [标准协议反馈] 针对 RCS 下发指令的通用响应回执 (支持 2200, 1007 等)

        【田中修正】：严格对齐 1.29 协议要求的 ACK 格式，将 timestamp 改为 create_time

        【田中修正】：严格对齐协议第5条，响应类型 = 请求类型 + 10000

        """

        if 'code' in kwargs: ret_code = kwargs['code']

        if 'message' in kwargs: err_msg = kwargs['message']



        payload = {

            "act_id": str(act_id),

            "ret_code": ret_code,

            "err_msg": err_msg,

            "create_time": self.get_current_time_str()  # <--- 修正 1：使用 create_time

        }

       

        # <--- 修正 2：响应类型必须 +10000

        m_type_int = int(msg_type) + 10000

        self.log.logger.info(f"[ACK] 发送标准响应 | Type: {m_type_int} (原{msg_type}) | JSON: {payload}")

       

        if direct_conn is not None:

            json_str = json.dumps(payload, separators=(',', ':'), ensure_ascii=False)

            json_bytes = json_str.encode('utf-8')

            header = bytearray(10)

            header[0] = 0xAC

            header[1] = 0x01

            header[2:4] = (1).to_bytes(2, 'big')

            header[4:6] = m_type_int.to_bytes(2, 'big')  # 注入 +10000 后的类型

            header[6:10] = len(json_bytes).to_bytes(4, 'big')

            packet = header + json_bytes

            try:

                direct_conn.sendall(packet)

                self.log.logger.info(f"[ACK] 直接发送成功")

            except Exception as e:

                self.log.logger.error(f"[ACK] 直接发送失败: {e}")

        else:

            self.send_packet(m_type_int, payload)









    def broadcast_success(self, act_id, message="Task Success"):

        """

        [纯被动模式修正] 彻底删除了 self.send_packet，屏蔽主动发送，仅做日志记录

        """

        self.log.logger.info(f"📝 [内存记录] 任务成功: ID={act_id}, 消息: {message} (已转为纯被动，等待RCS查岗)")



    def broadcast_report(self, act_id, act_name, status, progress="0/1", err_msg="", start_addr=None, end_addr=None):

        """

        [纯被动模式修正] 彻底删除了 payload 组装和 send_packet，转为仅调用 report_status_1024 更新内存

        """

        self.report_status_1024(act_id, act_name, status, progress, err_msg, start_addr, end_addr)







    def report_alarm_1013(self, error_list, ret_code=0, err_msg=""):

        """

        [Type 1013] 更新机械臂上位机报警信息

        """

        if not isinstance(error_list, list):

            self.log.logger.warning("[1013] error_list 必须是列表")

            error_list = []



        payload = {

            "errors": error_list,

            "ret_code": ret_code,

            "create_time": self.get_current_time_str(),

            "err_msg": err_msg

        }

        self.send_packet(1013, payload)



    def report_estop_1007(self, arm_emc, soft_emc, ret_code=0, err_msg=""):

        """

        [Type 1007] 更新机械臂急停信息

        """

        payload = {

            "arm_emc": arm_emc,

            "soft_emc": soft_emc,

            "ret_code": ret_code,

            "create_time": self.get_current_time_str(),

            "err_msg": err_msg

        }

        self.send_packet(1007, payload)







    def _handle_full_duplex_client(self, conn, addr):

        """

        [全双工核心] 替代原哑巴(RX)和聋子(TX)模式。

        保留了原先的滑动窗口防粘包防御性编程。

        """

        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

       

        # 加入全双工广播池

        with self.clients_lock:

            self.clients.append(conn)

           

        buffer = b''

        try:

            while self.keep_running:

                data = conn.recv(4096)

                if not data:

                    self.log.logger.warning(f"❌ [端口 {self.port}] 对方主动断开: {addr}")

                    break

               

                buffer += data

               

                # 防粘包滑动窗口 (Defensive Programming)

                while len(buffer) >= 10:

                    if buffer[0] != 0xAC:

                        buffer = buffer[1:] # 丢弃错位字节

                        continue

                   

                    try:

                        body_len = struct.unpack('>I', buffer[6:10])[0]

                    except Exception:

                        buffer = buffer[1:]

                        continue

                       

                    total_pkg_len = 10 + body_len

                   

                    if len(buffer) < total_pkg_len:

                        break # 半包，等待下一次 recv

                       

                    packet_data = buffer[:total_pkg_len]

                    buffer = buffer[total_pkg_len:] # 截断取出完整包

                   

                    # 移交解析，必须传入 conn 以实现原路镜像秒回！

                    self._parse_and_dispatch(packet_data, conn)

                   

        except ConnectionResetError:

            self.log.logger.warning(f"❌ [端口 {self.port}] 强制重置 (RST): {addr}")

        except Exception as e:

            self.log.logger.error(f"⚠️ [端口 {self.port}] 通信异常: {e}")

            traceback.print_exc()

        finally:

            with self.clients_lock:

                if conn in self.clients:

                    self.clients.remove(conn)

            try: conn.close()

            except: pass

            self.log.logger.info(f"🗑️ [端口 {self.port}] 资源已释放: {addr}")



    # --------------------------------------------------------------------------

    # 4. 主运行循环 (Main Loop & Dispatcher)

    # --------------------------------------------------------------------------

   

   

   



    def _parse_and_dispatch(self, packet_data, conn=None):
        """
        [V2.0A 核心解析器 - 纯净专注版]
        严格字段对齐，专注处理 1013/1007/1024/2200/2201-2203。
        暂时屏蔽 5000 软急停 及其他高级功能接口，一切未知指令归入兜底日志。
        """
        try:
            seq_num = struct.unpack('>H', packet_data[2:4])[0]
            msg_type = struct.unpack('>H', packet_data[4:6])[0]
            
            payload = {}
            if len(packet_data) > 10:
                try: 
                    payload_str = packet_data[10:].decode('utf-8')
                    payload = json.loads(payload_str)
                except: 
                    payload = {"RAW_HEX": packet_data[10:].hex()}
            
            curr_time = self.get_current_time_str()
            act_id = payload.get('act_id', '') # 默认取空字符串，不再取'0'
            reply_msg_type = msg_type + 10000
            
            # --- [1] 心跳与报警 (1013) ---
            if msg_type == 1013:
                # 严格遵守 V2.0A 字段
                reply = OrderedDict([
                    ("errors", []), 
                    ("ret_code", 0), 
                    ("create_time", curr_time), 
                    ("err_msg", "ok")
                ])
                self.send_packet(reply_msg_type, reply, target_conn=conn, seq_num=seq_num)
                
            # --- [2] 硬件急停查询 (1007) ---
            elif msg_type == 1007:
                # 严格遵守 V2.0A 字段
                reply = OrderedDict([
                    ("arm_emc", False), 
                    ("soft_emc", False), 
                    ("ret_code", 0), 
                    ("create_time", curr_time), 
                    ("err_msg", "ok")
                ])
                self.send_packet(reply_msg_type, reply, target_conn=conn, seq_num=seq_num)
                self.control_queue.put((msg_type, payload))
                
            # --- [3] 任务查岗与动态平账 (1024) ---
            elif msg_type == 1024:
                with self.state_lock:
                    st = self.task_state
                    start_addr, end_addr = [], []
                    orig_params = st.get('original_2200', {}).get('act_parameter', {})
                    curr_qty = st.get('current_count', 0)
                    
                    has_address_data = False # 【新增标志位】判断是否真的是搬运类任务
                    
                    # 动态平账核心运算
                    if 'startAddress' in orig_params and orig_params['startAddress']:
                        start_addr = copy.deepcopy(orig_params['startAddress'])
                        for a in start_addr: 
                            if 'count' in a: a['count'] = max(0, a['count'] - curr_qty)
                        has_address_data = True
                    
                    if 'endAddress' in orig_params and orig_params['endAddress']:
                        end_addr = copy.deepcopy(orig_params['endAddress'])
                        for a in end_addr: 
                            if 'count' in a: a['count'] = a['count'] + curr_qty
                        has_address_data = True
                            
                    # 根据 act_status 自动推导物理机械臂状态
                    current_act_status = int(st['status'])
                    if current_act_status in [1, 2]:
                        current_arm_status = 1  # 动作中
                    elif current_act_status == 3:
                        current_arm_status = 2  # 暂停中
                    elif current_act_status == 5:
                        current_arm_status = 3  # 异常
                    else:
                        current_arm_status = 0  # 空闲 (包含0, 4, 6)
                    
                    current_act_id = str(st['act_id']) if (st['act_id'] and str(st['act_id']) != "0") else str(act_id)
                    
                    # 【全新动态机制】：如果原任务没有上下料库位(单步测试)，则 act_data 为空字典 {}
                    act_data_dict = OrderedDict()
                    if has_address_data:
                        act_data_dict["progress"] = st.get('progress', '0/1')
                        act_data_dict["startAddress"] = start_addr
                        act_data_dict["endAddress"] = end_addr
                    
                    reply = OrderedDict([
                        ("act_id", current_act_id),
                        ("act_name", st['act_name']),
                        ("act_status", current_act_status),
                        ("arm_status", current_arm_status),
                        ("create_time", curr_time),
                        ("ret_code", 0),
                        ("err_msg", st['err_msg'] if st['err_msg'] else "ok"),
                        ("act_data", act_data_dict) # <--- 【智能填充】空字典或完整数组
                    ])
                self.send_packet(reply_msg_type, reply, target_conn=conn, seq_num=seq_num)
                
            # --- [4] 核心业务指令下发 (2200) ---
            elif msg_type == 2200:
                with self.state_lock: 
                    self.task_state['original_2200'] = payload
                
                reply = OrderedDict([
                    ("act_id", str(act_id)), 
                    ("ret_code", 0),
                    ("create_time", curr_time),
                    ("err_msg", "ok")
                ])
                self.send_packet(reply_msg_type, reply, target_conn=conn, seq_num=seq_num)
                
                self.log.logger.info(f"📩 [任务下发] 收到 2200 | 已回执 {reply_msg_type} | ID: {act_id}")
                processed = self.parse_task_2200(payload)
                self.business_queue.put((msg_type, processed))
                
            # --- [5] 任务控制类指令 (2201 继续, 2202 暂停, 2203 取消) ---
            elif msg_type in [2201, 2202, 2203]:
                reply = OrderedDict([
                    ("ret_code", 0), 
                    ("create_time", curr_time), 
                    ("err_msg", "ok")
                ])
                self.send_packet(reply_msg_type, reply, target_conn=conn, seq_num=seq_num)
                self.control_queue.put((msg_type, payload))
                self.log.logger.info(f"⏸️ [任务控制] 收到指令 {msg_type} | 已秒回 {reply_msg_type}")

            # --- [6] 未知功能码拦截 ---
            else:
                self.log.logger.warning(f"🚩 [发现未处理或未启用功能码] 类型: {msg_type} | 序号: {seq_num}")
                
                reply = OrderedDict([
                    ("ret_code", 0), 
                    ("create_time", curr_time), 
                    ("err_msg", "unknown_or_disabled_cmd")
                ])
                self.send_packet(reply_msg_type, reply, target_conn=conn, seq_num=seq_num)
                self.control_queue.put((msg_type, payload))

        except json.JSONDecodeError as e:
            self.log.logger.error(f"[Parser] JSON 解码失败: {e}")
        except Exception as e:
            self.log.logger.error(f"[Parser] 严重解析异常: {e}")
            traceback.print_exc()