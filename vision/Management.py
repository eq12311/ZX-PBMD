import sys
import socket
import threading
import json
import time
import traceback
import queue
from struct import pack, unpack
import config

class ManagementConnect(threading.Thread):
    def __init__(self,st_host,n_port, cameras, result_queue):
        threading.Thread.__init__(self, name="ManagementConnect")
        self.lock = threading.Lock()
        self.st_host = st_host
        self.n_port = n_port
        self.cameras = cameras
        # 队列
        self.result_queue = result_queue
        self.rqueue = queue.Queue()
        self.squeue = queue.Queue()
        self.sck = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        # 线程
        self.sendthread = threading.Thread(target=self.Sender, name='ManagementSender', daemon=True)
        self.state = threading.Condition()
        self.sendPaused = True
        # 停止标志
        self.running = True
        # 相机状态存储
        self.camera_states = {}  # 存储各相机当前状态，格式: {camera_id: is_online}
        self.last_reported_states = {}  # 上次上报的状态，避免重复上报
        # 任务编号管理
        self.taskNum = 0  # 当前任务编号，6位数字
        self.MAX_TASK_NUM = 999999  # 最大任务编号，超过后置0

    def run(self):
        # 启动
        self.sendthread.start()
        self.doConnect()
        while self.running:
            try:
                # wait recv
                data = self.sck.recv(1024)
                if len(data):
                    # parse
                    msg = self.ParseJsonData(data)
                    if msg is not None:
                        if self.Execute(msg) == False:   
                            formatted_msg = json.dumps(msg)
                            self.rqueue.put(formatted_msg.encode())
            
            except OSError:
                if self.running:
                    config.log.logger.error("Network error: %s", traceback.format_exc())
                    self.threadPause()
                    time.sleep(2)
                    config.log.logger.info('Connect to management error, doing connect in 2s ....')
                    self.sck = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                    self.doConnect()
            except Exception as e:
                if self.running:
                    config.log.logger.error("Other error: %s", e)
                    config.log.logger.error(traceback.format_exc())
                    self.threadPause()
                    time.sleep(4)
                    self.doConnect()
        config.log.logger.info("[TCP] ManagementConnect thread stopped")

    def doConnect(self):
        while self.running:
            try:
                self.sck.connect((self.st_host, self.n_port))
                self.threadResume()
                config.log.logger.info('Connect to management %s:%s', self.st_host, self.n_port)
                break
            except ConnectionRefusedError:
                if not self.running:
                    break
                config.log.logger.warning('Management refused or not started, reconnect to management in 3s ...')
                time.sleep(3)
            except Exception as e:
                if not self.running:
                    break
                config.log.logger.error("Do connect error: %s", e)
                config.log.logger.error(traceback.format_exc())
                time.sleep(5)

    def Sender(self):
        while self.running:
            # wait for resume
            with self.state:
                if self.sendPaused:
                    self.state.wait()
            try:
                msg = self.squeue.get(timeout=1.0)
                self.sck.send(msg)
            except queue.Empty:
                continue
            except OSError:
                if self.running:
                    config.log.logger.error("Send network error: %s", traceback.format_exc())
                    self.threadPause()
            except Exception as e:
                if self.running:
                    config.log.logger.error("Send error: %s", e)
                    config.log.logger.error(traceback.format_exc())
                    self.threadPause()
        config.log.logger.info("[TCP] ManagementSender thread stopped")

    def threadResume(self):
        with self.state:
            self.sendPaused = False
            self.state.notify()

    def threadPause(self):
        with self.state:
            self.sendPaused = True

    def stop(self):
        config.log.logger.info("[TCP] 停止ManagementConnect...")
        self.running = False
        with self.state:
            self.sendPaused = False
            self.state.notify_all()
        # 先用 shutdown 中断阻塞的 recv，再 close
        try:
            if hasattr(self, 'sck') and self.sck is not None:
                # SHUT_RD: 禁止后续的发送和接收操作，立即中断阻塞的recv
                self.sck.shutdown(socket.SHUT_RDWR)
                self.sck.close()
                config.log.logger.info("[TCP] Socket已关闭")
        except OSError as e:
            # socket可能已经关闭，这是正常情况
            config.log.logger.debug(f"[TCP] Socket关闭（可能已关闭）: {e}")
        except Exception as e:
            config.log.logger.error(f"[TCP] 关闭socket失败: {e}")

    def HeartBeat(self):
        try:
            data = {}
            data["eid"] = "VISUAL"
            data["dev"] = "VIS"
            data["type"] = "heartbeat"
            sendTime = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime())
            data["time"] = sendTime
            json_data = json.dumps(data)
            self.squeue.put(json_data.encode())
        except TypeError as e:
            config.log.logger.error("Build JSON data failed for heartbeat: %s", e)
        except Exception as e:
            config.log.logger.error("Heartbeat error: %s", e)
    def SendMsg(self,data):
        try:
            json_data = json.dumps(data)
            self.squeue.put(json_data.encode())
        except TypeError as e:
            config.log.logger.error("Build JSON data failed: %s", e)
        except Exception as e:
            config.log.logger.error("Error SendMsg: %s", e)
    def SendMsgQR(self,datas):
        try:
            reports = []
            reports.append(int(0x0E))
            AU_buffer = pack("!BBhhh", 1, 0,
                            int(datas["data"]["coordinates"][0][1]), int(datas["data"]["coordinates"][0][2]), int(datas["data"]["coordinates"][0][3])) #打包 大端模式
            for a in AU_buffer:
                reports.append(a)
            cnt = len(reports) + 1
            buffer = pack("!HHHHHH", 0x00AC, 0x0600, 0, 1, 2, cnt) #打包 大端模式
            data = []
            for a in buffer:
                data.append(a)
            for a in reports:
                data.append(a)
            #异或和校验
            sumA = 0
            for b in data:
                sumA ^= b
            data.append(sumA)
            msg = bytes(data)
            self.squeue.put(msg)
        except TypeError as e:
            config.log.logger.error("Build QR data failed: %s", e)
        except KeyError as e:
            config.log.logger.error("Key error in SendMsgQR: %s", e)
        except Exception as e:
            config.log.logger.error("SendMsgQR error: %s", e)
    def StatusReport(self):
        try:
            data = {}
            data_task = {}
            data["eid"] = "VISUAL"
            data["dev"] = "VIS"
            data["type"] = "StatusReport"
            data["taskNum"] = "StatusReport"+time.strftime("%Y%m%d", time.localtime())+"000001"
            
            data_task["code"] = 0
            data_task["describe"] = "CameraOffline"
            data["data"] = data_task
            sendTime = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime())
            data["time"] = sendTime
            json_data = json.dumps(data)
            self.squeue.put(json_data.encode())
        except TypeError as e:
            config.log.logger.error("Build JSON data failed for status report: %s", e)
        except Exception as e:
            config.log.logger.error("Status report error: %s", e)

    def StatusReporting(self,addr):
        result = ["fail","pass"]
        spindleHolder = ["existence","Non-existence"]
        try:
            data = {}
            data_task = {}
            data["eid"] = "VISUAL"
            if addr == "selfCheck":
                data["type"] = "selfCheckFeedback"
                data["taskNum"] = config.taskNum
                data_task["result"] = result[1]
                #待添加识别结果
                data_task["codeList"] = 0
                data["data"] = data_task

            elif addr == "topLevel":                
                data["type"] = "topLevelFeedback"
                data["taskNum"] = config.taskNum
                data_task["result"] = result[1]
                #待添加识别结果
                data_task["code"] = 0
                data_task["horizontalSide"] = [[0,0,300],[0,100,300]]
                data_task["verticalSide"] = [[0,0,300],[0,100,300]]
                data["data"] = data_task

            elif addr == "palletCenter":                
                data["type"] = "palletCenterFeedback"
                data["taskNum"] = config.taskNum
                data_task["result"] = result[1]
                #待添加识别结果
                data_task["code"] = 0
                data_task["PalletBottomCode"] = 231
                data_task["PalletTopCode"] = 233
                data_task["center"] = [0,100,300]
                data_task["angle"] = 0.5
                data["data"] = data_task

            elif addr == "placementLocation":                
                data["type"] = "placementLocationFeedback"
                data["taskNum"] = config.taskNum
                #待添加识别结果
                data_task["result"] = result[1]                
                data_task["code"] = 0
                data_task["point"] = [[0,100,300],[0,100,300],[0,100,300]]
                data["data"] = data_task

            elif addr == "foamSeparator":                
                data["type"] = "foamSeparatorFeedback"
                data["taskNum"] = config.taskNum
                #待添加识别结果
                data_task["result"] = result[1]                
                data_task["code"] = 0
                data_task["point"] = [0,100,300]
                data["data"] = data_task

            elif addr == "spindle":                
                data["type"] = "spindleFeedback"
                data["taskNum"] = config.taskNum
                #待添加识别结果
                data_task["result"] = result[1]                
                data_task["code"] = 0
                data_task["spindleHolder"] = spindleHolder[1]
                data_task["point"] = [0,100,300]
                data["data"] = data_task

            elif addr == "QRCode":                
                data["type"] = "QRCodeFeedback"
                data["taskNum"] = config.taskNum
                #待添加识别结果
                data_task["result"] = result[1]                
                data_task["code"] = 0
                data_task["pixel"] = [236,569]
                data_task["coordinates"] = [0,100,300]
                data_task["size"] = [100,100]
                data["data"] = data_task
            else:
                return

            sendTime = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime())
            data["sendTime"] = sendTime
            json_data = json.dumps(data)
            self.squeue.put(json_data.encode())

        except TypeError as e:
            config.log.logger.error("Build JSON data failed: %s", e)
        except Exception as e:
            config.log.logger.error("Status reporting error: %s", e)
    # 解析接收到的JSON数据
    def ParseJsonData(self,data):
        try:
            data = data.decode()
            json_data = json.loads(data)
            if "eid" in json_data:
                config.log.logger.info(json.dumps(json_data, indent=4))
                return json_data
            elif "result" in json_data:
                config.log.logger.info(json.dumps(json_data, indent=4))
                return None
            else:
                config.log.logger.warning("Missing identification parameter")
                return None
        except UnicodeDecodeError:
            config.log.logger.error("UnicodeDecodeError, parse data failed")
            return None
        except json.JSONDecodeError:
            config.log.logger.error("Parse JSON data failed")
            return None


    #状态初始化
    def Parametersinit(self):
        config.log.logger.info("状态初始化")

    def CMDResp(self,cmd,ack,err):
        try:
            data = {}
            data["result"] = ack
            data["taskNum"] = cmd["taskNum"]
            sendTime = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime())
            data["time"] = sendTime
            if ack == True:
                data["code"] = 0
            else:
                data["code"] = err
            json_data = json.dumps(data)
            self.squeue.put(json_data.encode())
        except TypeError as e:
            config.log.logger.error("Build JSON data failed: %s", e)
        except KeyError as e:
            config.log.logger.error("Key error in CMDResp: %s", e)
        except Exception as e:
            config.log.logger.error("CMDResp error: %s", e)

    def Execute(self,msg):
        try:
            if msg["type"] == "revocation":
                self.CMDResp(msg,True,0)
                #待添加处理
                return True
            else:
                
                if msg['dev'] not in self.cameras:                    
                    self.CMDResp(msg,False,9003)
                    config.log.logger.info(f"9003 无设备 拒绝执行任务,{msg}")
                else:
                    if self.cameras[msg['dev']].offline :
                        self.CMDResp(msg,False,9002)
                        config.log.logger.info(f"9002 相机离线 拒绝执行任务,{msg}")
                    elif self.cameras[msg['dev']].isbusy:
                        self.CMDResp(msg,False,9001)
                        config.log.logger.info(f"9001 相机在忙 拒绝执行任务,{msg}")
                    else:                        
                        ret = self.cameras[msg['dev']].run_task(msg)
                        if ret == True:
                            self.CMDResp(msg,True,0)
                            config.log.logger.info(f"执行任务,{msg}")
                        else:
                            self.CMDResp(msg,False,1001)
                            config.log.logger.info(f"1001 执行任务失败,{msg}")
                return True

        except json.JSONDecodeError:
            config.log.logger.error("Parse JSON data failed")
            return False
        except KeyError as e:
            config.log.logger.error("Key error in Execute: %s", e)
            return False
        except Exception as e:
            config.log.logger.error("Other error in Execute: %s", e)
            return False

    def camera_status_callback(self, camera_id, is_online, first_time=False):
        """相机状态变化回调函数"""
        try:
            config.log.logger.debug(f"相机状态回调触发: camera_id={camera_id}, is_online={is_online}")
            self.CameraStatusReport(camera_id, is_online,first_report=first_time)
        except Exception as e:
            config.log.logger.error(f"相机状态回调异常: {e}", exc_info=True)

    def get_camera_status_callback(self):
        """获取相机状态回调函数，供相机线程使用"""
        return self.camera_status_callback
    
    def CameraStatusReport(self, camera_id, is_online,first_report=False):
        """上报相机状态变化"""
        try:
            # 检查状态是否发生变化
            last_state = self.last_reported_states.get(camera_id)
            if last_state == is_online:
                # 状态未变化，不重复上报
                config.log.logger.debug(f"相机 {camera_id} 状态未变化，跳过上报: {is_online}")
                return

            # 更新状态记录
            self.camera_states[camera_id] = is_online
            self.last_reported_states[camera_id] = is_online

            # 构建上报消息
            data = {}
            data["eid"] = "VISUAL"
            data["dev"] = camera_id
            data["type"] = "StatusReport"
            # 使用6位数字格式的任务编号
            task_num_str = str(self.taskNum).zfill(6)
            data["taskNum"] = "StatusReport"+time.strftime("%Y%m%d", time.localtime())+task_num_str
            # 任务编号递增，超过最大值后置0
            with self.lock:
                self.taskNum += 1
                if self.taskNum > self.MAX_TASK_NUM:
                    self.taskNum = 0
            if first_report:
                data["data"] = {
                    "code": 0 if is_online else 9003
                }
            else:
                data["data"] = {
                    "code": 0 if is_online else 9002
                }
            sendTime = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime())
            data["sendTime"] = sendTime

            # 发送JSON数据
            json_data = json.dumps(data)
            self.squeue.put(json_data.encode())

            # 记录日志
            status_str = "在线" if is_online else "离线"
            config.log.logger.info(f"相机 {camera_id} 状态上报: {status_str}")

        except TypeError as e:
            config.log.logger.error(f"构建相机状态上报JSON数据失败: {e}")
        except Exception as e:
            config.log.logger.error(f"相机状态上报错误: {e}")
        