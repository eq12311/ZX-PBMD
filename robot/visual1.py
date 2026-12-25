# 视觉通讯
import socket
import threading
import time
import traceback
import queue
import json
import logging
from logging import handlers
import os
from datetime import datetime


class VisualConnect(threading.Thread):
    def __init__(self, st_host, n_port):
        threading.Thread.__init__(self, name="ManagementConnect")
        self.lock = threading.Lock()
        self.st_host = st_host
        self.n_port = n_port
        # 协议要求的反馈队列（新增/替换原队列）
        self.selfCheckFeedbackQueue = queue.Queue()  # 自检反馈
        self.finishedPalletFeedbackQueue = queue.Queue()  # 成品托盘识别
        self.bufferPalletFeedbackQueue = queue.Queue()  # 缓存托盘识别
        self.finishedPlacementFeedbackQueue = queue.Queue()  # 成品托盘放置位置
        self.bufferPlacementFeedbackQueue = queue.Queue()  # 缓存托盘放置位置
        self.bufferGrabFeedbackQueue = queue.Queue()  # 缓存布捆抓取位置
        self.conveyorGrabFeedbackQueue = queue.Queue()  # 输送带布捆抓取
        self.QRCodeFeedbackQueue = queue.Queue()  # 二维码识别
        self.StatusReportFeedbackQueue = queue.Queue()  # 状态上报
        self.heartbeatQueue = queue.Queue()  # 心跳反馈
        self.bundlingPVCFeedbackQueue = queue.Queue()  # PVC 管端面和捆扎点识别

        self.squeue = queue.Queue()
        self.sck = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sck.bind((self.st_host, self.n_port))
        self.sck.listen(5)
        self.connection = None
        self.address = None
        self.sendthread = threading.Thread(target=self.Sender, name='ManagementSender', daemon=True)
        self.state = threading.Condition()
        self.sendPaused = True
        self.lastbuff = ""
        self.flow_num = 0  # 6位流水号，协议要求
        self.log = loginit()
        self.log.logger.info("连接视觉程序模块初始化，适配胚布码垛通信协议V0.1D")
        
        # 相机掉线检测
        self.camera_offline = False
        self.camera_offline_time = None

    def run(self):
        # 启动发送线程
        self.sendthread.start()
        self.connection, self.address = self.sck.accept()
        self.threadResume()
        while True:
            try:
                self.connection.settimeout(300)
                data = self.connection.recv(1024)
                if len(data):
                    self.ParsePackage(data)  # 数据包解析
                    self.log.logger.info(f"收到视觉数据：{data.hex()} | 原始字节：{data}")
            except OSError:
                traceback.print_exc()
                self.threadPause()
                self.connection.close()
                time.sleep(1)
                self.connection, self.address = self.sck.accept()
                self._clear_all_queues()
                self.threadResume()
            except Exception as e:
                self.log.logger.error(f'其他异常: {str(e)}')
                traceback.print_exc()
                self.threadPause()
                self.connection.close()
                time.sleep(1)
                self.connection, self.address = self.sck.accept()
                self._clear_all_queues()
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

    def _clear_all_queues(self):
        """清空所有反馈队列和发送队列，防止重连后残留数据干扰"""
        for q in [self.selfCheckFeedbackQueue, self.finishedPalletFeedbackQueue,
                  self.bufferPalletFeedbackQueue, self.finishedPlacementFeedbackQueue,
                  self.bufferPlacementFeedbackQueue, self.bufferGrabFeedbackQueue,
                  self.conveyorGrabFeedbackQueue, self.QRCodeFeedbackQueue,
                  self.StatusReportFeedbackQueue, self.heartbeatQueue,
                  self.bundlingPVCFeedbackQueue, self.squeue]:
            while not q.empty():
                try:
                    q.get_nowait()
                except queue.Empty:
                    break
        self.log.logger.info("已清空所有视觉队列")

    def Sender(self):
        while True:
            try:
                with self.state:
                    if self.sendPaused:
                        self.state.wait()
                msg = self.squeue.get()
                self.connection.send(msg)
                self.log.logger.info(f"发送视觉指令：{msg.decode('utf-8', errors='ignore')}")
            except ConnectionResetError as e:
                self.log.logger.error(f'连接被远程主机关闭：{str(e)}')
                traceback.print_exc()
                self.threadPause()
                # 尝试重连
                self.log.logger.info("尝试重新连接视觉程序...")
                try:
                    self.connection.close()
                except:
                    pass
                time.sleep(1)
                self.connection, self.address = self.sck.accept()
                self.log.logger.info("视觉程序重连成功")
                self._clear_all_queues()
                self.threadResume()
            except OSError as e:
                self.log.logger.error(f'OSError: {str(e)}')
                traceback.print_exc()
                self.threadPause()
                # 尝试重连
                self.log.logger.info("尝试重新连接视觉程序...")
                try:
                    self.connection.close()
                except:
                    pass
                time.sleep(1)
                self.connection, self.address = self.sck.accept()
                self.log.logger.info("视觉程序重连成功")
                self._clear_all_queues()
                self.threadResume()
            except Exception as e:
                self.log.logger.error(f'发送线程异常：{str(e)}')
                traceback.print_exc()
                self.threadPause()

    def extract_jsons(self, data):
        """从字节流中提取所有的 JSON 数据，返回JSON列表和剩余缓冲区"""
        jsons = []
        buffer = self.lastbuff + data.decode('utf-8', errors='ignore')
        decoder = json.JSONDecoder()
        while buffer:
            try:
                json_obj, end_pos = decoder.raw_decode(buffer)
                jsons.append(json_obj)
                buffer = buffer[end_pos:].lstrip()
            except json.JSONDecodeError:
                # 找不到有效JSON，从下一个{开始
                start_pos = buffer.find('{')
                if start_pos == -1:
                    buffer = ""
                else:
                    buffer = buffer[start_pos:]
        # 缓冲区超过5000清空，避免堆积
        self.lastbuff = buffer if len(buffer) <= 5000 else ""
        return jsons

    # 接收数据解析（适配协议反馈格式）
    def ParsePackage(self, data):
        jsons = self.extract_jsons(data)
        current_time = datetime.now().strftime('%Y-%m-%d %H:%M:%S')
        for item in jsons:
            self.log.logger.info(f"解析到JSON：{json.dumps(item, indent=4)}")
            # 1. 视觉反馈报文（含eid/dev/type/taskNum/data）
            if all(k in item for k in ['eid', 'dev', 'type', 'taskNum', 'data']) and item['eid'] == 'VISUAL':
                # 回复视觉：接收成功
                resp = {
                    "result": True,
                    "taskNum": item['taskNum'],
                    "time": current_time
                }
                self.squeue.put(bytes(json.dumps(resp), encoding='utf8'))
                # 按反馈类型放入对应队列
                type2queue = {
                    'selfCheckFeedback': self.selfCheckFeedbackQueue,
                    'finishedPalletFeedback': self.finishedPalletFeedbackQueue,
                    'bufferPalletFeedback': self.bufferPalletFeedbackQueue,
                    'finishedPlacementFeedback': self.finishedPlacementFeedbackQueue,
                    'bufferPlacementFeedback': self.bufferPlacementFeedbackQueue,
                    'bufferGrabFeedback': self.bufferGrabFeedbackQueue,
                    'conveyorGrabFeedback': self.conveyorGrabFeedbackQueue,
                    'qrCodeFeedback': self.QRCodeFeedbackQueue,
                    'bundlingPVCFeedback': self.bundlingPVCFeedbackQueue,
                    'StatusReport': self.StatusReportFeedbackQueue,
                    'heartbeat': self.heartbeatQueue
                }
                if item['type'] in type2queue:
                    type2queue[item['type']].put(item)
                
                # 相机掉线检测处理
                if item['type'] == 'StatusReport':
                    code = item.get('data', {}).get('code', 0)
                    if code > 0:
                        self.camera_offline = True
                        self.camera_offline_time = datetime.now()
                        self.log.logger.error(f"相机掉线告警! 视觉上报StatusReport异常码: {code}")
                        self.log.logger.error(f"StatusReport详情: {item}")
                    else:
                        if self.camera_offline:
                            self.log.logger.info("相机恢复正常")
                        self.camera_offline = False
                        self.camera_offline_time = None
            # 2. 视觉接收结果响应（含result/taskNum）
            elif 'result' in item and 'taskNum' in item:
                if item['result']:
                    self.log.logger.info(f"视觉接收指令成功，任务号：{item['taskNum']}")
                else:
                    self.log.logger.error(f"视觉接收指令失败，任务号：{item['taskNum']}，错误码：{item.get('code', '未知')}")

    def is_camera_offline(self):
        """检查相机是否掉线"""
        return self.camera_offline
    
    def get_camera_offline_time(self):
        """获取相机掉线时间"""
        return self.camera_offline_time

    def gen_task_num(self, req_type):
        """生成协议要求的任务编号：type+年月日+6位流水号"""
        date_str = datetime.now().strftime('%Y%m%d')
        self.flow_num = (self.flow_num + 1) % 1000000  # 6位流水号循环
        flow_str = f"{self.flow_num:06d}"
        task_num = f"{req_type}{date_str}{flow_str}"
        return task_num

    def Identification(self, dev, task, req_type):
        """
        通用识别指令下发（适配协议所有类型）
        :param dev: 设备号，如DC1
        :param task: 任务参数JSON，按协议要求传参
        :param req_type: 请求类型，如finishedPallet、qrCode等
        :return: 视觉反馈数据/None（超时/失败）
        """
        # 1. 校验请求类型
        valid_types = [
            'selfCheck', 'finishedPallet', 'bufferPallet', 'finishedPlacement',
            'bufferPlacement', 'bufferGrab', 'conveyorGrab', 'qrCode' ,'bundlingPVC'
        ]
        if req_type not in valid_types:
            self.log.logger.error(f"无效请求类型：{req_type}，有效类型：{valid_types}")
            return None
        # 2. 构造协议要求的指令报文
        current_time = datetime.now().strftime('%Y-%m-%d %H:%M:%S')
        task_num = self.gen_task_num(req_type)
        msg = {
            "eid": "VISUAL",
            "dev": dev,
            "type": req_type,
            "taskNum": task_num,
            "task": task,
            "sendTime": current_time
        }
        # 3. 映射请求类型到反馈队列
        req2feedback = {
            'selfCheck': self.selfCheckFeedbackQueue,
            'finishedPallet': self.finishedPalletFeedbackQueue,
            'bufferPallet': self.bufferPalletFeedbackQueue,
            'finishedPlacement': self.finishedPlacementFeedbackQueue,
            'bufferPlacement': self.bufferPlacementFeedbackQueue,
            'bufferGrab': self.bufferGrabFeedbackQueue,
            'conveyorGrab': self.conveyorGrabFeedbackQueue,
            'qrCode': self.QRCodeFeedbackQueue,
            'bundlingPVC': self.bundlingPVCFeedbackQueue
        }
        feedback_queue = req2feedback[req_type]
        # 4. 发送指令
        try:
            feedback_queue.queue.clear()
            self.squeue.put(bytes(json.dumps(msg), encoding='utf8'))
            self.log.logger.info(f"下发{req_type}指令，任务号：{task_num}，参数：{json.dumps(task)}")
            # 5. 等待反馈（超时10s，协议通用超时）
            recv_msg = feedback_queue.get(timeout=10)
            if recv_msg['taskNum'] == task_num:
                return recv_msg
            else:
                # taskNum 不匹配（可能因程序重启后 flow_num 重置导致），但队列已按类型隔离，仍返回结果
                self.log.logger.warning(f"任务号不匹配，下发：{task_num}，接收：{recv_msg['taskNum']}，仍返回识别结果")
                return recv_msg
        except queue.Empty:
            self.log.logger.error(f"{req_type}指令超时，未收到视觉反馈，任务号：{task_num}")
            return None
        except Exception as e:
            self.log.logger.error(f"{req_type}指令执行异常：{str(e)}，任务号：{task_num}")
            return None


class Logger(object):
    """日志类，保持原逻辑"""
    level_relations = {
        'debug': logging.DEBUG,
        'info': logging.INFO,
        'warning': logging.WARNING,
        'error': logging.ERROR,
        'crit': logging.CRITICAL
    }

    def __init__(self, filename, level='info', when='D', backCount=3,
                 fmt='【%(asctime)s】%(levelname)s: %(message)s'):
        self.logger = logging.getLogger(filename)
        self.logger.setLevel(self.level_relations.get(level))
        format_str = logging.Formatter(fmt)
        # 控制台输出
        sh = logging.StreamHandler()
        sh.setFormatter(format_str)
        # 文件输出（按天分割，保留3个）
        th = handlers.TimedRotatingFileHandler(
            filename=filename, when=when, backupCount=backCount, encoding='utf-8'
        )
        th.setFormatter(format_str)
        self.logger.addHandler(sh)
        self.logger.addHandler(th)


def loginit():
    """初始化日志，保持原逻辑"""
    basedir = os.path.abspath(os.path.dirname(__file__))
    log_path = os.path.join(basedir, 'visualLogs')
    if not os.path.exists(log_path):
        os.mkdir(log_path)
    log_filename = time.strftime("%F") + '.log'
    log_name = os.path.join(log_path, log_filename)
    return Logger(log_name, level='debug')


def main():
    """主函数：协议所有识别类型的调用示例（适配实际业务可修改）"""
    # 初始化视觉连接（IP+端口按实际配置）
    vis = VisualConnect("127.0.0.1", 3001)
    vis.start()
    time.sleep(1)  # 等待连接建立
    dev = "DC1"  # 深度相机设备号

    while True:
        # 1. 成品托盘识别
        recv = vis.Identification(dev, {}, "finishedPallet")
        if recv:
            res = recv['data']['result']
            code = recv['data']['code']
            point = recv['data']['point']
            vis.log.logger.info(f"成品托盘识别结果：{res}，中心：{point}，错误码：{code}")

        # 2. 缓存托盘识别
        recv = vis.Identification(dev, {}, "bufferPallet")
        if recv:
            res = recv['data']['result']
            point = recv['data']['point']
            vis.log.logger.info(f"缓存托盘识别结果：{res}，中心：{point}")

        # 3. 成品托盘放置位置识别（布捆直径250mm）
        recv = vis.Identification(dev, {"diameter": 250}, "finishedPlacement")
        if recv:
            res = recv['data']['result']
            point = recv['data']['point']
            vis.log.logger.info(f"成品放置位置识别结果：{res}，位置：{point}")

        # 4. 缓存托盘放置位置识别（布捆直径250mm）
        recv = vis.Identification(dev, {"diameter": 250}, "bufferPlacement")
        if recv:
            res = recv['data']['result']
            point = recv['data']['point']
            vis.log.logger.info(f"缓存放置位置识别结果：{res}，位置：{point}")

        # 5. 缓存布捆抓取位置识别
        recv = vis.Identification(dev, {}, "bufferGrab")
        if recv:
            res = recv['data']['result']
            point = recv['data']['points']
            diameter = recv['data']['diameter']
            vis.log.logger.info(f"缓存布捆抓取识别：{res}，位置：{point}，直径：{diameter}")

        # 6. 输送带布捆抓取识别
        recv = vis.Identification(dev, {}, "conveyorGrab")
        if recv:
            res = recv['data']['result']
            point = recv['data']['point']
            strapL = recv['data']['StrapPointL']
            strapR = recv['data']['StrapPointR']
            vis.log.logger.info(f"输送带布捆抓取：{res}，位置：{point}，捆扎点L：{strapL}，R：{strapR}")

        # 7. 二维码识别（qrID=1）
        recv = vis.Identification(dev, {"qrID": 1}, "qrCode")
        if recv:
            res = recv['data']['result']
            point = recv['data']['point']
            vis.log.logger.info(f"二维码识别结果：{res}，坐标/ID：{point}")

        time.sleep(5)  # 循环间隔，按实际业务调整


if __name__ == "__main__":
    try:
        main()
    except Exception as e:
        print(f"主程序异常: {str(e.args)}")
        traceback.print_exc()