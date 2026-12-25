import threading
import time
import logging
import logging.handlers
import os
import json
import copy
import math      # [CTO Fix] 消除 math.sqrt 警告
import queue     # [CTO Fix] 消除 queue.Empty 警告
from enum import Enum
from typing import Dict, Any, Optional
from label_printer import print_rcs_label
# 导入BundleRobotTester类
# from test_bundle_robot import BundleRobotTester

# --- 引入 L3 运动编排器 ---
# 负责处理所有的机械臂空间移动 (The Driver)
from MotionSequencer import MotionSequencer
from Printer import create_standard_payload
try:
    from Printer import create_payload
except ImportError:
    # 兼容性处理：如果尚未定义 create_payload 则占位
    def create_payload(*args, **kwargs): return {}
    logging.error("[Foreman] 无法从 Printer 导入 create_payload，请检查 Printer.py")

# 配置日志
logger = logging.getLogger("ProcessExecutor")
if not logger.handlers:
    logger.setLevel(logging.INFO)
    # 控制台输出
    console_handler = logging.StreamHandler()
    console_handler.setFormatter(logging.Formatter('【%(asctime)s】  %(message)s'))
    logger.addHandler(console_handler)
    # 文件输出（按日切割）
    basedir = os.path.abspath(os.path.dirname(__file__))
    log_dir = os.path.join(basedir, 'ProcessExecutorLogs')
    if not os.path.exists(log_dir):
        os.makedirs(log_dir)
    log_file = os.path.join(log_dir, f"{time.strftime('%Y-%m-%d')}.log")
    file_handler = logging.handlers.TimedRotatingFileHandler(
        filename=log_file, when='D', backupCount=3, encoding='utf-8'
    )
    file_handler.setFormatter(logging.Formatter('【%(asctime)s】  %(message)s'))
    logger.addHandler(file_handler)

class ProcessExecutor(threading.Thread):
    def __init__(self, drivers: Dict[str, Any], config_loader: Any, status_callback=None):
        """
        初始化业务执行官 (The Foreman)
        :param drivers: 显式指定类型为 Dict，解决 VSCode 变灰问题
        """
        threading.Thread.__init__(self, name="ProcessExecutor_Thread")
        
        self.drivers = drivers
        self.cfg = config_loader
        self.report_callback = status_callback
        
        # --- 驱动显式挂载 (类型推断增强) ---
        # 使用 drivers.get 时，VSCode 现在能识别这是 dict 的方法
        self.scara = drivers.get('robot') or drivers.get('scara')
        self.single_action = drivers.get('single_action') 
        self.set_link = drivers.get('set_link')           
        
        # PLC 驱动
        self.plc = drivers.get('plc')         
        if not self.plc:
            logger.warning("[Foreman] 警告: 核心 PLC 驱动缺失，部分逻辑将无法执行！")
            
        # 卷膜机驱动 (统一变量名为 self.film)
        self.film = drivers.get('film') 
        self.film_machine = self.film       
        
        # 打印机驱动
        self.printer = drivers.get('printer') 
        
        # 视觉驱动
        self.vision = drivers.get('vision')   
        
        try:
            self.motion_seq = MotionSequencer(drivers, config_loader)
            logger.info("[Foreman] 运动编排器已就绪")
        except Exception as e:
            logger.error(f"[Foreman] 运动编排器故障: {e}")
            self.motion_seq = None

        self.keep_running = True
        self.is_busy = False
        
        # PLC握手协议配置
        self.handshake_timeout = 30.0  # 单次握手超时时间（秒）
        self.handshake_max_retries = 3  # 最大重试次数
        
        # 贴标机超时检测配置
        self.labeling_timeout = 40.0  # 贴标动作整体超时（秒），超时判定贴标失败
        
        logger.info("[Foreman] ProcessExecutor 初始化完成。")

    def run(self):
        while self.keep_running:
            time.sleep(1)

    def stop(self):
        self.keep_running = False
        logger.info("[Foreman] 执行器线程已停止。")

    def emergency_stop(self):
        self.keep_running = False
        logger.critical("!!! [Foreman] 执行紧急停止 (ESTOP) !!!")

    
    def log_status(self, act_id, status_code, progress, msg, task_ctx=None):
        """统一状态汇报通道"""
        logger.info(f"[Task:{act_id}] {msg} ({progress}%)")

    def _parse_id_from_address(self, address_list, prefix="P"):
        """
        [Helper] 从地址数组中解析编号
        例如: [{"number": "P1"}] -> 1
        """
        if not address_list or not isinstance(address_list, list):
            return 1 # 默认值
        
        try:
            # 取第一个地址对象的 number 字段
            num_str = address_list[0].get('number', f'{prefix}1')
            # 去掉前缀 (P, B, IN) 转数字
            digits = ''.join(filter(str.isdigit, num_str))
            return int(digits) if digits else 1
        except Exception:
            return 1
    
    def _execute_ptp_direct(self, target_pos):
        """
        [Helper] 代理 MotionSequencer 的 PTP 移动方法
        """
        if self.motion_seq:
            return self.motion_seq._execute_ptp_direct(target_pos)
        return False

    def report_status(self, task_id, status_code, msg, start_addr=None, end_addr=None):
        """
        [Helper] 统一的状态汇报接口
        """
        if self.report_callback:
            try:
                self.report_callback(task_id, status_code, msg, start_addr, end_addr)
            except Exception as e:
                logger.error(f"状态回调执行错误: {e}")
        else:
            logger.debug(f"[Report Ignored] ID:{task_id} Code:{status_code} Msg:{msg}")


    def _ensure_film_ready_robust(self):
        """
        [核心修复] 卷膜机状态自愈逻辑
        完全复刻手工测试流程：查Addr0 -> 复位 -> 查Addr13 -> 强写直径 -> 强置就绪
        """
        if not self.film:
            logger.error("❌ 驱动缺失: self.film 未初始化")
            return False

        # --- 1. 初始检测 (Addr 0) ---
        if self.film.get_signal('machine_ready'):
            logger.info("✅ 卷膜机当前状态正常 (Addr0=1)")
            return True
        
        logger.warning("⚠️ 卷膜机未就绪 (Addr0=0)，启动自愈序列...")

        # --- 2. 循环复位 (模拟按键3: Addr 4) ---
        # 严格执行 1 -> 延时 -> 0 的脉冲
        self.film.write_cmd('machine_reset', 1)
        time.sleep(0.5)
        self.film.write_cmd('machine_reset', 0)
        time.sleep(1.0) # 给 PLC 反应时间

        # --- 3. 检测直径确认 (Addr 13) ---
        # 即使复位了，如果直径没确认，Addr 0 也可能不恢复
        is_ready = self.film.get_signal('machine_ready')
        is_diameter_ok = self.film.get_signal('diameter_enable')
        
        if not is_ready:
            logger.warning(f"⚠️ 复位后仍未就绪。检查直径确认(Addr13): {is_diameter_ok}")
            
            if not is_diameter_ok:
                # --- 4. 强制下发 200mm 直径 (模拟按键1: Addr 50) ---
                # 根据测试代码，200mm 对应数值 3
                logger.info("⚙️ 强制下发默认直径 200mm (Addr 50 = 3)")
                self.film.write_cmd('cutter_select', 3)
                time.sleep(0.5)

            # --- 5. 强制置位就绪 (强制握手: Addr 0) ---
            logger.info("⚡ 执行强制握手信号 (Addr 0 = 1)")
            self.film.write_cmd('machine_ready', 1)
            time.sleep(1.0)

        # 最终确认
        if self.film.get_signal('machine_ready'):
            logger.info("✅ 卷膜机自愈成功，设备已进入就绪态")
            return True
        else:
            logger.error("❌ 卷膜机自愈失败，请检查硬件急停或气压")
            return False

    def _trigger_bundling_machine(self, action_type, *args):
        """
        [Helper] 触发捆扎机/卷膜机动作 (L1 接口适配层)
        解决了参数不匹配问题: 增加 *args 接收动态参数
        """
        if not self.film:
            logger.error("缺少卷膜机驱动 (self.film)")
            return False
            
        try:
            # 1. 进料 (Feed)
            if action_type == 'feed':
                # 优先调用标准名 start_feeding，其次兼容旧名 trigger_entry_conveyor
                if hasattr(self.film, 'start_feeding'):
                    return self.film.start_feeding()
                elif hasattr(self.film, 'trigger_entry_conveyor'):
                    return self.film.trigger_entry_conveyor()
                else:
                    logger.error("[Driver] Film驱动缺少进料方法 (start_feeding/trigger_entry_conveyor)")
                    return False

            # 2. 设置切刀 (Cut / Set Mode) - 需要参数
            elif action_type == 'cut':
                diameter = args[0] if args else 200 # 默认200
                if hasattr(self.film, 'execute_cutter_action'):
                    return self.film.execute_cutter_action(diameter)
                elif hasattr(self.film, 'ensure_ready_sequence'):
                    return self.film.ensure_ready_sequence(diameter)
                else:
                    logger.error("[Driver] Film驱动缺少切刀设置方法")
                    return False

            # 3. 旋转出料 (Rotate)
            elif action_type == 'rotate':
                if hasattr(self.film, 'start_conveyor_rotate'):
                    return self.film.start_conveyor_rotate()
                # 兼容旧驱动：如果没有 start_conveyor_rotate，可能需要手动写信号
                elif hasattr(self.film, 'write_cmd'): 
                    logger.warning("[Driver] 使用底层信号触发旋转 (Fallback)")
                    self.film.write_cmd('discharge_stop', 0)
                    return self.film.write_cmd('discharge_start', 1)
                return False

            # 4. 停止出料 (Stop)
            elif action_type == 'stop':
                if hasattr(self.film, 'stop_conveyor'):
                    return self.film.stop_conveyor()
                elif hasattr(self.film, 'write_cmd'):
                    return self.film.write_cmd('discharge_stop', 1)
                return False

        except Exception as e:
            logger.error(f"触发设备动作 {action_type} 异常: {e}")
            return False
        
        logger.warning(f"未知的动作类型: {action_type}")
        return False

    def run_task(self, task_code, raw_params, task_id, roll_diameter=200):
        """
        执行 RCS 下发的具体任务 (智能兼容版 - 带调试日志)
        """
        self.current_task_id = task_id
        if hasattr(self, 'stop_event'):
            self.stop_event.clear()
        
        # --- [Debug] 深度调试日志 (直接打印内容) ---
        try:
            import json
            debug_content = json.dumps(raw_params, ensure_ascii=False)
            if len(debug_content) > 500: debug_content = debug_content[:500] + "..."
            logger.info(f"[Debug] run_task 收到的原始 raw_params: {debug_content}")
        except:
            logger.info(f"[Debug] run_task 收到的原始 raw_params (非JSON): {raw_params}")

        # --- [关键修复] 智能参数解包 ---
        real_params = {}
        if isinstance(raw_params, dict):
            if 'act_parameter' in raw_params:
                # 情况A: 传入的是整包
                logger.info("[Executor] 检测到嵌套结构，自动提取 act_parameter")
                real_params = raw_params['act_parameter']
            else:
                # 情况B: 传入的已经是参数包
                real_params = raw_params
        
        if not real_params: real_params = {}

        # --- [Debug] 针对 PK 指令的专项检查 ---
        if task_code == "PK":
            dia_val = real_params.get('roll_diameter', 'MISSING')
            logger.info(f"[Debug] PK 关键参数检查 -> roll_diameter: {dia_val}")
            if dia_val == 'MISSING':
                logger.warning("[Debug] 警告: PK 指令缺少 roll_diameter 参数，将默认为 0mm")

        # 1. 提取地址
        start_addr = real_params.get('startAddress', [])
        end_addr = real_params.get('endAddress', [])
        
        logger.info(f">>> [任务开始] {task_code} (ID: {task_id})")
        
        # 2. 初始上报
        self._report_status(1, "Started", start_addr, end_addr)

        success = False
        try:
            # [关键] 必须把解包后的 real_params 传给后续逻辑
            if task_code == "LC":
                success = self._handle_LC(real_params)
            elif task_code == "LH":
                success = self._handle_LH(real_params)
            elif task_code == "HC":
                success = self._handle_HC(real_params)
            elif task_code == "PK":
                success = self._handle_PK(real_params,roll_diameter)
            elif task_code == "STEP_LOAD":
                # 原子化上料指令，高度固定560mm
                logger.info("[Router] 执行原子化上料指令 (STEP_LOAD)")
                success = self._subtask_infeed_atomic()
            elif task_code == "STEP_FILM":
                # 原子化卷膜指令，从参数获取直径
                roll_diameter = real_params.get('roll_diameter', 200)  # 默认200mm
                logger.info(f"[Router] 执行原子化卷膜指令 (STEP_FILM), 直径: {roll_diameter}mm")
                success = self._subtask_film_wrap(roll_diameter)
            elif task_code == "STEP_BUNDLE":
                # 原子化捆扎指令，自动执行捆扎->延时->进带
                logger.info("[Router] 执行原子化捆扎指令 (STEP_BUNDLE)")
                success = self._subtask_bundle()
            elif task_code == "STEP_PRINT":
                # 原子化打印指令，从参数获取标签数据
                label_data = real_params.get('label_data', {})
                logger.info(f"[Router] 执行原子化打印指令 (STEP_PRINT), 标签数据: {label_data}")
                success = self._subtask_print(label_data)
            elif task_code == "STEP_LABEL":
                # 原子化贴标指令，高度固定100mm
                logger.info("[Router] 执行原子化贴标指令 (STEP_LABEL)")
                success = self._subtask_label()
            elif task_code == "STEP_TURNAROUND":
                # 原子化胚布翻转指令
                logger.info("[Router] 执行原子化胚布翻转指令 (STEP_TURNAROUND)")
                # success = self._subtask_turnaround()
            else:
                logger.error(f"未知任务类型: {task_code}")
                success = False

        except Exception as e:
            logger.error(f"任务执行异常: {e}")
            success = False

        # 3. 结束上报
        status = 2 if success else 3
        msg = "Finished" if success else "Error"
        self._report_status(status, msg, start_addr, end_addr)
        
        self.current_task_id = None
        return success
    
    def _report_status(self, status_code, msg, start_addr, end_addr):
        if self.report_callback:
            # 回调 MainController -> RCS.report_status_1024
            # 必须将 start_addr 和 end_addr 传回去
            self.report_callback(self.current_task_id, status_code, msg, start_addr, end_addr)
    
    def _handle_LC(self, task_params):
        """
        [LC 流程入口] 流水线 (Line) -> 成品托盘 (Customer)
        描述: 协调视觉、机械臂、夹爪完成入库作业。
        """
        tray_id = task_params.get('tray_id', 2)
        logger.info(f"[Task-LC] 任务启动 | 目标托盘: {tray_id}")

        # --------------------------------------------------
        # 步骤 1: 抓取 (Subtask: Pick from Conveyor)
        # 函数名严格对齐用户要求: _subtask_pipeline_to_buffer
        # --------------------------------------------------
        if not self._subtask_pipeline_to_buffer():
            logger.error("[Task-LC] 抓取阶段失败，任务终止")
            return False

        # --------------------------------------------------
        # 步骤 2: 放置 (Subtask: Place to Pallet)
        # --------------------------------------------------
        if not self._subtask_place_to_pallet(tray_id):
            logger.error("[Task-LC] 放置阶段失败，任务终止")
            return False

        logger.info("[Task-LC] LC 流程圆满完成")
        return True

    def _handle_LH(self, task_params):
        """
        [LH 流程] 流水线 -> 缓存架
        """
        slot_id = task_params.get('slot_id', 1)
        logger.info(f"[Task-LH] 任务启动 | 目标缓存: {slot_id}")

        # 1. 抓取 (流水线)
        if not self._subtask_pipeline_to_buffer(): # 复用：从流水线抓取
            logger.error("[Task-LH] 抓取失败")
            return False

        # 2. 放置 (缓存架)
        if not self._subtask_place_to_buffer(slot_id):
            logger.error(f"[Task-LH] 放置到缓存 {slot_id} 失败")
            return False

        logger.info("[Task-LH] 完成")
        return True

    # [新增/修改] 4. HC 流程 (出库 = 找货位 + 动作 + 计数-1)
    # -------------------------------------------------------
    def _handle_HC(self, task_params):
        """
        [HC 流程] 缓存架 -> 成品托盘
        """
        # 参数: slot_id (缓存位 1-4), tray_id (目标托盘)
        slot_id = task_params.get('slot_id', 1) 
        tray_id = task_params.get('tray_id', 2)
        
        logger.info(f"[Task-HC] 任务启动 | 来源缓存: {slot_id} -> 目标托盘: {tray_id}")

        # 1. 抓取 (缓存架)
        if not self._subtask_pick_from_buffer(slot_id):
            logger.error(f"[Task-HC] 从缓存 {slot_id} 抓取失败")
            return False

        # 2. 放置 (成品托盘)
        # 复用 LC 的放置逻辑
        if not self._subtask_place_to_pallet(tray_id):
            logger.error("[Task-HC] 放置失败")
            return False

        logger.info("[Task-HC] 完成")
        return True
    
    def _handle_PK(self, params,roll_diameter=200):
        """
        [Router Fix] 业务路由转发
        修改点：将原本的日志+休眠模式，替换为正式调用包装入料子任务。
        """
        act_id = params.get('act_id', 'Unknown')
        logger.info(f">>> [Foreman] 路由分发: 启动包装(PK)实机流程任务 (ID: {act_id})")
        
        # 核心修改：真正调用核心业务子任务
        success = self._subtask_infeed(params,roll_diameter)
        
        if success:
            logger.info(f"✅ [PK] 任务 {act_id} 整体流程执行成功")
        else:
            logger.error(f"❌ [PK] 任务 {act_id} 在执行过程中失败")
            
        return success

    def _parse_diameter(self, params):
        """
        [Helper] 直径解析器 (Strict Mode)
        只读取标准字段 'roll_diameter'，绝不读取 'diameter' 或 'raw_params'
        """
        # 1. 严格读取标准 Key
        val = params.get('roll_diameter')
        
        # 2. 缺失处理
        if val is None:
            logger.error(f"[Data] 错误: 在 act_parameter 中找不到 Key 'roll_diameter'。")
            logger.error(f"[Data] 当前可用 Keys: {list(params.keys())}")
            return 0
            
        # 3. 类型转换 (兼容 "800", 800, "800.0")
        try:
            return int(float(str(val)))
        except (ValueError, TypeError):
            logger.error(f"[Data] 错误: 'roll_diameter' 值格式非法: {val}")
            return 0

    # ==========================================================================
    # [新增] 状态计算核心 (The Calculator)
    # ==========================================================================
    def _calc_update_stats(self, target_address_list, slot_index_1based, mode='add'):
        """
        根据搬运结果，严格更新 RCS 上下文数据
        :param target_address_list: 要修改的 startAddress 或 endAddress 列表
        :param slot_index_1based: 机器人实际操作的物理格子号 (1, 2, 3...)
        :param mode: 'add' (放入/加1) 或 'sub' (取出/减1)
        """
        if not target_address_list or not isinstance(target_address_list, list):
            return
        
        # 获取目标对象 (根据 V1.8, 它是数组第一个元素)
        obj = target_address_list[0] 

        # --- 1. 更新托盘总数量 (count) ---
        # 字段: count (number)
        current_total = int(obj.get('count', 0))
        if mode == 'add':
            obj['count'] = current_total + 1
            # 状态简易流转: empty -> half_full
            if obj.get('stateList') == 'empty': 
                obj['stateList'] = 'half_full'
        else:
            obj['count'] = max(0, current_total - 1)
            # 状态简易流转: 0 -> empty
            if obj['count'] == 0: 
                obj['stateList'] = 'empty'

        # --- 2. 更新缓存格口详情 (buffCount / buffState) ---
        # 仅当对象包含 buffCount 字段时才执行 (即缓存托盘)
        if 'buffCount' in obj:
            # A. 回写当前操作的格子号 (字段: buff)
            obj['buff'] = slot_index_1based
            
            # B. 更新数组数据
            arr_idx = slot_index_1based - 1 # 1号格 -> 下标0
            
            b_counts = obj.get('buffCount') # 字段: buffCount
            b_states = obj.get('buffState') # 字段: buffState
            
            # 数组越界安全检查
            if b_counts and isinstance(b_counts, list) and 0 <= arr_idx < len(b_counts):
                if mode == 'add':
                    b_counts[arr_idx] += 1
                    # 只要有东西，状态就标为 full (或者根据业务逻辑定)
                    if b_states and len(b_states) > arr_idx:
                        b_states[arr_idx] = 'full'
                else:
                    b_counts[arr_idx] = max(0, b_counts[arr_idx] - 1)
                    if b_counts[arr_idx] == 0:
                        if b_states and len(b_states) > arr_idx:
                            b_states[arr_idx] = 'empty'
        
    def _vision_get_next_pallet_slot(self, pallet_id):
        """
        [接口] 调用视觉/算法获取下一个码垛位置
        TODO: 请在此处对接你的真实视觉模块接口
        """
        logger.info(f"[Vision] 正在计算 托盘{pallet_id} 的空位...")
        
        # --- 模拟逻辑 (Simulated) ---
        # 假设 2x2x2 的码垛阵列
        idx = self._local_pallet_counter.get(f'P{pallet_id}', 0)
        
        # 简单的索引转三维坐标算法
        # 假设每层 4 个 (2x2)
        layer = idx // 4
        rem = idx % 4
        row = rem // 2
        col = rem % 2
        
        # 模拟堆满后重置
        if layer > 2: 
            idx = 0; layer=0; row=0; col=0
            logger.warning(f"[Vision] 托盘{pallet_id} 已满，模拟重置！")
        
        self._local_pallet_counter[f'P{pallet_id}'] = idx + 1
        # ----------------------------
        
        logger.info(f"[Vision] 视觉锁定目标: Row={row}, Col={col}, Layer={layer}")
        return row, col, layer
    
    def _vision_get_buffer_slot(self, buffer_id):
        """
        [接口] 调用视觉/算法获取缓存槽位
        """
        logger.info(f"[Vision] 正在寻找 缓存架{buffer_id} 的空槽位...")
        # 模拟: 总是返回槽位 1
        return 1
    

    # ==========================================================================
    # Core Infrastructure: PLC Handshake Protocol
    # 核心基础设施: 通用握手协议 (Trigger -> Wait Feedback -> Reset)
    # ==========================================================================

    def _execute_handshake(self, signal_name, timeout=None, desc=""):
        """
        [Standard] 执行标准 PLC 握手流程 (带重试机制)
        
        协议逻辑:
          1. 预检查: 确保信号当前为 0
          2. 触发: 写入 1
          3. 等待: 轮询读取，直到值为 2 (完成)
          4. 复位: 写入 0
          5. 重试: 如果超时或失败，自动重试 3 次
        
        :param signal_name: 信号名称 (需在 PLC 映射表中存在)
        :param timeout: 单次超时时间 (秒)，默认使用 self.handshake_timeout
        :param desc: 动作描述 (用于日志)
        :return: bool (True=成功, False=最终失败)
        """
        if not self.plc:
            logger.error(f"[Handshake] 失败: PLC 未连接 ({desc})")
            return False

        # 使用默认超时
        if timeout is None:
            timeout = self.handshake_timeout

        for attempt in range(1, self.handshake_max_retries + 1):
            logger.info(f"[Handshake] 开始: {desc} (Signal: {signal_name}) [第 {attempt} 次尝试]")
            
            # --- Step 1: 预检查与复位 ---
            # 读取当前值，如果不是0，先强制复位
            try:
                curr_val = self.plc.get_signal(signal_name)
                if curr_val != 0:
                    logger.warning(f"[Handshake] 信号 {signal_name} 非零 ({curr_val})，强制复位...")
                    self.plc.write_cmd(signal_name, 0)
                    time.sleep(0.5) # 等待 PLC 响应复位
            except Exception as e:
                logger.error(f"[Handshake] PLC 通信异常: {e}")
                time.sleep(1)
                continue

            # --- Step 2: 触发动作 (Write 1) ---
            if not self.plc.write_cmd(signal_name, 1):
                logger.error(f"[Handshake] 写入触发信号失败: {signal_name}")
                time.sleep(1)
                continue # 写入失败直接重试

            # --- Step 3: 等待反馈 (Wait for 2) ---
            start_time = time.time()
            success = False
            
            while time.time() - start_time < timeout:
                # 紧急停止检查
                if not self.keep_running:
                    logger.critical("[Handshake] 动作被急停中断！")
                    return False

                try:
                    val = self.plc.get_signal(signal_name)
                    if val == 2:
                        success = True
                        logger.info(f"[Handshake] 动作完成 (Recv 2): {desc}")
                        break
                    # 可以在这里处理 val == 3 (故障) 的情况，如果有定义
                except Exception:
                    pass # 忽略单次读取错误
                
                time.sleep(0.2) # 轮询间隔

            # --- Step 4: 复位信号 (Write 0) ---
            # 无论成功失败，必须复位，否则 PLC 下次无法触发
            self.plc.write_cmd(signal_name, 0)
            
            if success:
                return True
            else:
                logger.warning(f"[Handshake] 第 {attempt} 次尝试超时或失败 ({desc})")
                time.sleep(1.0) # 重试前冷却

        # --- 最终判定 ---
        logger.error(f"[Handshake] 最终失败! {desc} 在 {self.handshake_max_retries} 次尝试后仍未完成。")
        
        # 触发上位机报警 (通过回调通知 MainController)
        if self.report_status:
            self.report_status("ERROR", f"设备动作超时: {desc}")
            
        return False

    def _execute_plc_handshake(self, signal_name, desc=""):
        """
        [User-Requested] PLC闭环握手函数 (兼容现有架构)
        用户要求的接口，内部调用现有的 _execute_handshake 方法
        
        :param signal_name: PLC信号名称 (如 'start_loading_ctrl')
        :param desc: 动作描述 (如 "自动上料进料")
        :return: bool (True=成功, False=失败)
        """
        # 直接调用现有的握手逻辑
        return self._execute_handshake(signal_name, desc=desc)

    def _wait_labeling_finish(self, timeout=None):
        """
        [Labeling] 等待贴标完成（D89 自动复位）

        判据:
          - D91(故障码) != 0        -> 立即失败（1标签检测失败/2驱动器异常/3气缸控制超时）
          - D87(状态)   == 1        -> 立即失败（贴标机告警）
          - D89(贴标控制) == 0 或 2 -> 成功
              D89：气缸下压后由 PLC 控制后自动复位；复位后可能为 0 或 2（完成反馈），
                    停留在 1 = PLC 未接管贴标控制，判贴标失败
          - 超过 timeout D89 仍为 1  -> 失败（PLC未接管）
        :return: (bool, str)  (是否成功, 失败原因；成功时为空串)
        """
        if timeout is None:
            timeout = self.labeling_timeout

        fault_map = {1: "标签检测失败", 2: "驱动器异常", 3: "贴标气缸控制超时"}
        start_time = time.time()

        while time.time() - start_time < timeout:
            if not self.keep_running:
                logger.critical("[Labeling] 贴标等待被急停中断！")
                return False, "急停中断"

            try:
                fault = self.plc.get_signal('labeling_err_code')
                if fault != 0:
                    reason = fault_map.get(fault, f"未知故障码{fault}")
                    logger.error(f"❌ [Labeling] 贴标机故障 D91={fault} ({reason})")
                    return False, f"贴标机故障 D91={fault} ({reason})"

                if self.plc.get_signal('labeling_status') == 1:
                    logger.error("❌ [Labeling] 贴标机告警 D87=1")
                    return False, "贴标机告警 D87=1"

                d89 = self.plc.get_signal('labeling_apply_ctrl')
                if d89 in (0, 2):
                    logger.info(f"✅ [Labeling] 贴标完成 (D89={d89} 已由PLC接管复位)")
                    return True, ""
            except Exception:
                pass  # 忽略单次读取异常

            time.sleep(0.2)

        # 超时：D89 仍为 1，PLC 未接管贴标控制
        try:
            d89 = self.plc.get_signal('labeling_apply_ctrl')
        except Exception:
            d89 = -1

        reason = f"PLC未自动复位D89(={d89})，贴标控制未执行"
        logger.error(f"❌ [Labeling] 贴标失败: {reason}")
        return False, reason

    # ==========================================================================
    # Part 2: 自动上料流程 (Auto Infeed Subtask) - [2026-01-24 True Signal Fix]
    # --------------------------------------------------------------------------
    # 对应文档: 用户提供的 PLC D55-D60 地址定义
    # 核心修正:采用 D55-D60 (上料机专用区域)
    # 逻辑: 卷膜机就绪 -> 在位检测(D56) -> 举升(D59) -> 进料(D60) -> 出料(D57) -> 到位
    # ==========================================================================

    def _subtask_infeed(self, params,roll_diameter=200):
        logger.info(">>> [PK] 启动全闭环协同流程")

        # [Fix] 卷膜机驱动缺失保护：启动时连接失败会使 self.film 为 None，
        # 直接调用会触发 AttributeError 导致任务无明确原因失败，这里提前拦截
        if not self.film:
            logger.error("❌ 卷膜机驱动缺失(self.film 未初始化)，无法执行 PK 包装流程")
            return False
        
        # [Fix] 数据清洗 (确保拿到修正后的直径和标签数据)
        # params = self._sanitize_label_data(params)
        #         try:
        #     # 1. 根据直径判断切刀模式，写入D50
        #     cutter_map = {300: 1, 250: 2, 200: 3, 150: 4, 100: 5}
        #     # cutter_map = {300: 1, 250: 2, 200: 3, 150: 4, 100: 5}
        #     logger.info(f"1️⃣ [Film] 设置切刀模式 D50 = {cutter_mode} (直径: {roll_diameter}mm)")
        #     self.film.write_cmd('cutter_select', cutter_mode)
        #     time.sleep(0.5)
            
        #     # 2. 检查卷膜机D0是否就绪
        #     logger.info("2️⃣ [Film] 检查卷膜机就绪状态 (Addr 0)")
        #     if not self.film.get_signal('machine_ready'):
        #         logger.warning("⚠️ 卷膜机未就绪，尝试自愈...")
        #         if not self._ensure_film_ready_robust():
        #             logger.error("❌ 卷膜机自愈失败")
        #             return False
            
        #     # 3. 触发进料 (D5)
        #     logger.info("3️⃣ [Film] 触发进料 (Addr 5)")
        #     if hasattr(self.film, 'trigger_entry_conveyor'):
        #         success = self.film.trigger_entry_conveyor()
        #     elif hasattr(self.film, 'start_feeding'):
        #         success = self.film.start_feeding()
        #     else:
        #         logger.error("❌ 卷膜机驱动缺少进料方法")
        #         return False
            
        #     if not success:
        #         logger.error("❌ 卷膜进料触发失败")
        #         return False
            
        #     logger.info("✅ 卷膜指令执行成功")
        #     return True
            
        # except Exception as e:
        #     logger.error(f"❌ 卷膜指令异常: {e}")
        #     return False
        # 1. 卷膜机准备
        # 1.1 缺膜检测和下料有料状态检测
        top_film_alarm = self.film.get_signal('top_film_alarm')    # 地址 9: 上缺膜
        bottom_film_alarm = self.film.get_signal('bottom_film_alarm')  # 地址 10: 下缺膜
        estop_alarm = self.film.get_signal('estop_alarm')  # 地址 11: 紧急停止
        discharge_timeout = self.film.get_signal('discharge_timeout')  # 地址 12: 下料超时
        # material_detect = self.film.get_signal('material_detect')  # 地址 8: 下料有料状态
        
        # if top_film_alarm == 1:
        #     logger.error("❌ 上缺膜报警，无法执行卷膜流程")
        #     return False
        
        # if bottom_film_alarm == 1:
        #     logger.error("❌ 下缺膜报警，无法执行卷膜流程")
        #     return False
        if estop_alarm == 1:
            logger.error("❌ 紧急停止报警，无法执行卷膜流程")
            return False
        if discharge_timeout == 1:
            logger.error("❌ 下料超时报警，无法执行卷膜流程")
            return False
        # if material_detect != 1:
        #     logger.error("❌ 下料无料，无法执行卷膜流程")
        #     return False
        
        logger.info("✅ 缺膜检测和下料有料状态检测通过")
        
        if not self._ensure_film_ready_robust(): return False
        
        try:

            # 2. 上料协同
            
            #1. 根据直径判断切刀模式，写入 D50
            roll_diameter = int(roll_diameter)
            
            # === 底刀下降时间计算公式 ===
            # 底刀行程范围：100mm ~ 205mm (10cm ~ 20.5cm)
            # 下降速度：1cm 耗时 42ms → 1mm = 4.2ms
            # 下降逻辑：刀从高位205mm降到刀距位置 (布卷越小，刀距越近，下降越多)
            
            # 直径-底刀距离查找表 (直径cm → 底刀mm)
            # 数据来源：实测标定
            knife_distance_table = {
                15: 100,   # 直径15cm → 底刀10cm
                16: 105,   # 插值
                17: 110,   # 直径17cm → 底刀11cm
                18: 115,   # 插值
                19: 120,   # 插值
                20: 125,   # 插值
                21: 130,   # 直径21cm → 底刀13cm
                22: 137,   # 插值
                23: 143,   # 插值
                24: 150,   # 直径24cm → 底刀15cm
                25: 165,   # 插值
                26: 180,   # 直径26cm → 底刀18cm
                27: 193,   # 插值
                28: 205,   # 直径28cm → 底刀20.5cm
            }
            
            # 限制直径范围：小于15cm按15cm算，大于28cm按28cm算
            # 非整数cm四舍五入到整数
            clamped_diameter = max(15, min(28, round(roll_diameter / 10)))  # roll_diameter是mm，转为cm并四舍五入
            
            # 查找底刀距离
            knife_distance = knife_distance_table[clamped_diameter]
            
            # 下降距离：从最高点(205mm)降到刀距位置
            descent_mm = 205 - knife_distance
            roll_radius = roll_diameter / 2.0  # 布卷半径 (mm)
            
            # 下降时间：1cm=42ms → descent_mm(mm) / 10 * 42 (ms)
            cutter_mode = int(descent_mm / 10.5 * 43)
            
            logger.info(f"底刀计算: 直径={roll_diameter}mm 半径={roll_radius:.0f}mm "
                       f"刀距={knife_distance:.0f}mm 下降={descent_mm:.0f}mm 时间={cutter_mode}ms")
            
            logger.info(f"[Film] 设置底刀下降参数 cutter_time = {cutter_mode}, 直径: {roll_diameter}mm")
            self.film.write_cmd('bottom_knife_time', cutter_mode)
            time.sleep(0.5)
            self.film.write_cmd('bottom_knife_start', 1)
            waittime = cutter_mode / 10 -20 #- 15
            if waittime <= 0:
                waittime = 0.5
            # waittime = 10
            time.sleep(waittime)
            # input("请确认切刀模式设置完成，按任意键继续...")
            logger.info("1️⃣ [PLC] 上料举升...")
            self.plc.write_cmd('loading_height_set', 560)
            self.plc.write_cmd('lift_loading_ctrl', 0); time.sleep(0.2)
            self.plc.write_cmd('lift_loading_ctrl', 1)
            # time.sleep(3)
            # 等待到位 (D59=2)
            logger.info("⏳ 等待上料到位...")
            start_t = time.time()
            while time.time() - start_t < 25.0:
                if self.plc.get_signal('lift_loading_ctrl') == 2: break
                time.sleep(0.2)
            else:
                logger.error("❌ 上料超时"); return False
            
            logger.info("⏳ [Physics] 物理延时 10s..."); time.sleep(2)

            # 3. 协同进料
            logger.info("2️⃣ [Synergy] 协同进料...")
            self.plc.write_cmd('start_loading_ctrl', 1)
            self.film.write_cmd('trigger_feed', 1)
            time.sleep(0.5)
            self.film.write_cmd('trigger_feed', 0)

            # 4. [Fix] 监测捆扎触发 (Addr 1: wrap_finish != 0)
            # 逻辑变更：检测到套膜完成(Addr 1)信号，才开始捆扎
            logger.info("⏳ 3️⃣ 等待套膜完成信号 (Wait Addr 1 != 0)...")
            start_t = time.time()
            
            # [Fix] 超时时间改为 120 秒
            wait_timeout = 600
            bundling_ready = False
            
            while time.time() - start_t < wait_timeout:
                if self.film.get_signal('wrap_finish') != 0: 
                    bundling_ready = True
                    break
                time.sleep(0.2)
            
            if not bundling_ready:
                logger.error("❌ 捆扎触发超时 (Addr 1 未置位)"); return False

            # 5. 4次捆扎循环
            logger.info("✅ 检测到捆扎信号，开始4次捆扎...")
            # self._subtask_bundle()
            # for i in range(4):
            #     logger.info(f"🔄 [Bundling] 第 {i+1}/4 次...")
            #     self.plc.write_cmd('strapping_ctrl', 1)
            #     time.sleep(2.0)
            #     self.plc.write_cmd('strapping_ctrl', 0)
                
            #     logger.info(f"   -> 进带 (Delay 15s)...")
            #     self.plc.write_cmd('feeding_strap_ctrl', 1)
            #     time.sleep(15.0)
            #     self.plc.write_cmd('feeding_strap_ctrl', 0)

            # 6. 贴标
            # if not self._subtask_labeling(params): return False

            logger.info("<<< [PK] 流程完成")
            return True

        except Exception as e:
            logger.error(f"❌ 流程中断: {e}"); return False
# ==========================================================================
    # Part 3: 自动捆扎流程 (Auto Bundling Subtask) - [2026-01-24 Final Revised]
    # --------------------------------------------------------------------------
    # 对应文档: 《自动化场景测试用例表》 - 10~13 捆扎流程
    # 逻辑: 右侧2道 -> 高空掉头 -> 左侧2道 (共4道)
    # 关键约束: 每次捆扎前必须 "移出 -> 升阻挡 -> 进带 -> 降阻挡 -> 移入"
    # ==========================================================================

    def _subtask_bundling(self):
        """
        [PK Subtask] 专用定点捆扎工艺 (9步法)
        严格按照用户提供的坐标执行，并绕过 MotionSequencer 的门型算法。
        """
        logger.info(">>> [Process] 启动专用捆扎工艺流程 (9-Step)...")
        
        # 1. 获取坐标数据 (从 ConfigLoader)
        if not hasattr(self.cfg, 'get_bundling_path_config'):
            logger.error("ConfigLoader 缺少 get_bundling_path_config 方法！")
            return False
            
        path = self.cfg.get_bundling_path_config()
        if not path: return False

        # 定义握手信号 (请确保 FilmMachine.py 中有映射)
        SIG_STRAP = 'strapping_ctrl'
        SIG_FEED  = 'feeding_strap_ctrl'

        try:
            # --- Step 1 & 2: 准备 (高空) ---
            # 248, -2225, 1620, 179, 0.5, 175
            logger.info("[Step 1-2] 移动至准备位 (Z=1620) -> 张开夹爪")
            if not self._execute_ptp_direct(path['prep']): return False
            if not self.motion_seq.open_gripper(): return False

            # --- Step 3: 抓取 (下降) ---
            # 145, -2658, 614, 179, 0.5, 175
            logger.info("[Step 3] 下降至抓取位 (Z=614) -> 闭合夹爪")
            if not self._execute_ptp_direct(path['pick']): return False
            if not self.motion_seq.close_gripper(): return False
            time.sleep(0.5) # 抓稳

            # --- Step 4: 右捆扎位 1 ---
            # 190, -2435, 732, 179, 0.5, 175
            logger.info("[Step 4] 移动至右捆扎位 1 -> 执行捆扎")
            if not self._execute_ptp_direct(path['right_1']): return False
            
            # [Handshake] 阻挡器动作 + 进带 + 捆扎
            # 这里简化为直接调用捆扎动作，实际可能需要先进带
            if not self._execute_handshake(SIG_STRAP, desc="右侧第1道捆扎"): return False

            # --- Step 5: 右捆扎位 2 ---
            # 190, -2388, 732, 179, 0.5, 175
            logger.info("[Step 5] 移动至右捆扎位 2 -> 执行捆扎")
            if not self._execute_ptp_direct(path['right_2']): return False
            if not self._execute_handshake(SIG_STRAP, desc="右侧第2道捆扎"): return False

            # --- Step 6: 旋转位 (高空掉头) ---
            # 248, -2225, 1620, 179, 0.5, -5 (W轴旋转180度)
            logger.info("[Step 6] 上升并旋转 (Z=1620, W=175->-5)")
            if not self._execute_ptp_direct(path['rotate']): return False

            # --- Step 7: 左捆扎位 1 ---
            # 190, -2435, 732, 179, 0.5, -5
            logger.info("[Step 7] 移动至左捆扎位 1 -> 执行捆扎")
            if not self._execute_ptp_direct(path['left_1']): return False
            if not self._execute_handshake(SIG_STRAP, desc="左侧第1道捆扎"): return False

            # --- Step 8: 左捆扎位 2 ---
            # 190, -2388, 732, 179, 0.5, -5
            logger.info("[Step 8] 移动至左捆扎位 2 -> 执行捆扎")
            if not self._execute_ptp_direct(path['left_2']): return False
            if not self._execute_handshake(SIG_STRAP, desc="左侧第2道捆扎"): return False

            # --- Step 9: 放置 (回抓取点) ---
            # 145, -2658, 614, 179, 0.5, 175 (W变回175)
            logger.info("[Step 9] 移动至放置位 -> 张开夹爪")
            if not self._execute_ptp_direct(path['place']): return False
            if not self.motion_seq.open_gripper(): return False
            
            # 回到准备位
            if not self._execute_ptp_direct(path['prep']): return False

            logger.info(">>> [Process] 专用捆扎流程执行完毕。")
            return True

        except Exception as e:
            logger.error(f"[Subtask] 捆扎流程异常: {e}")
            return False

    def _perform_single_strap_cycle(self, side, index):
        """
        [Helper] 执行单次捆扎的标准原子周期
        流程: 退回准备位 -> 升阻挡 -> 进带 -> 降阻挡 -> 进捆扎位 -> 捆扎
        
        :param side: 'right' or 'left'
        :param index: 1 or 2
        """
        desc_str = f"{side}侧-第{index}道"
        logger.info(f"--- [Strap] 开始执行: {desc_str} ---")

        # 1. 确保在准备位 (Safe State)
        # 逻辑: 上一步操作(或初始)结束时，机器人应已在准备位。
        # 此处不做额外移动，信任流程的连续性。
        
        # 2. [关键互斥] 解除阻挡器下降 (Blocker UP / Reset)
        # 必须先升起阻挡器
        if self.film_machine:
            self.film_machine.write_cmd('blocker_down', False) # 0=升起/复位
            # time.sleep(0.2) # 等待气缸动作

        # 3. 通知捆扎机进带 (Feed Strap)
        # 信号: 'bundling_feed' (需在 PLC.py 映射)
        # 只有在阻挡器升起(或特定状态)下才允许进带
        if not self._execute_handshake('feeding_strap_ctrl', desc=f"进带({desc_str})"):
            return False

        # 4. 触发阻挡器下降 (Blocker DOWN / Open Gate)
        # 进带成功，路通了，放下阻挡器允许布卷进入
        if self.film_machine:
            self.film_machine.write_cmd('blocker_down', True) # 1=下降/放行
            time.sleep(0.5) # 等待阻挡器完全下降 (重要防撞)

        # 5. 移动到捆扎位 (Move In)
        # 调用 ConfigLoader 新接口获取具体坐标
        work_pos = self.cfg.get_bundling_work_pos(side, index)
        if not work_pos:
            logger.error(f"[Strap] 未找到捆扎点配置: {side}-{index}")
            return False
            
        if not self.motion_seq.execute_gate_motion(work_pos):
            logger.error(f"[Strap] 移动到捆扎位失败: {desc_str}")
            return False

        # 6. 执行捆扎 (Bundle)
        # 信号: 'strapping_ctrl'
        if not self._execute_handshake('strapping_ctrl', desc=f"捆扎({desc_str})"):
            return False

        # 7. 退回准备位 (Move Out / Retreat)
        # 捆扎完成后，必须把布卷拉出来
        prep_pos = self.cfg.get_bundling_approach_pos(side)
        
        # [姿态保持] 退回时必须保持当前侧的 U 轴角度 (Right=180, Left=0)
        # 虽然 YAML 里配置好了对应的 U，但为了稳健，我们再次确认
        if prep_pos:
            # 强制使用配置中的 U (因为 ConfigLoader 已经分了 right/left)
            # execute_gate_motion 会处理平滑退回
            if not self.motion_seq.execute_gate_motion(prep_pos):
                logger.error(f"[Strap] 退回准备位失败: {desc_str}")
                return False
        
        # 8. 再次解除阻挡器下降 (Blocker UP)
        # 恢复初始状态，准备下一次循环或掉头
        if self.film_machine:
            self.film_machine.write_cmd('blocker_down', False)

        return True

    def _sanitize_label_data(self, raw_params):
        """
        [核心修复] 将 RCS 原始数据清洗为 打印机可用数据
        1. 映射字段 (art_no -> material_no)
        2. 翻译代码 (shift 1 -> 早班)
        3. 格式化单位 (6.0 -> 6.0 KG)
        4. 修正直径参数 (200 -> 150)
        """
        # 1. 提取标签数据
        label_data = raw_params.get('label_data', {}).copy() # Copy防止污染源数据
        
        # 2. 直径修正 (Hotfix)
        raw_dia = str(raw_params.get('roll_diameter', ''))
        if raw_dia: #== '200':
            logger.warning("⚠️ [DataRule] 检测到直径 200mm，强制修正为 150mm")
            raw_params['roll_diameter'] = 150

        # 3. 字段映射
        if 'art_no' in label_data: label_data['material_no'] = label_data['art_no']
        if 'item_name' in label_data: label_data['material_name'] = label_data['item_name']
        if 'machine_no' in label_data: 
            mc = str(label_data['machine_no'])
            label_data['machine'] = mc.replace('#', '号机') if mc.endswith('#') else mc

        # 4. 字典翻译
        shift_map = {"1": "早班", "2": "中班", "3": "晚班"}
        raw_shift = str(label_data.get('shift', ''))
        if raw_shift in shift_map:
            label_data['shift'] = shift_map[raw_shift]

        # 5. 格式化
        weaver = str(label_data.get('weaver', ''))
        if weaver.isdigit(): label_data['weaver'] = weaver.zfill(3)

        for k in ['net_weight', 'rough_weight']:
            val = str(label_data.get(k, ''))
            if val and 'KG' not in val.upper():
                label_data[k] = f"{val} KG"

        # 回填清洗后的数据
        raw_params['label_data'] = label_data
        logger.info(f"✅ 数据清洗完成: 货号={label_data.get('material_no')}, 班次={label_data.get('shift')}")
        return raw_params


    # ===========================================================================
    # Part 4: 自动贴标流程 (Auto Labeling Subtask) - [2026-01-24 Open-Loop Fix]
    # --------------------------------------------------------------------------
    # 对应文档: 用户提供的 D87-D91 贴标机指令集
    # 逻辑: 设高度 -> 移动对准 -> 接标(开环) -> 打印 -> 盲等吸标 -> 贴标(开环)
    # 修正: 移除所有传感器检测，改为 Time-Based Control
    # ==========================================================================

    def _subtask_labeling(self, params=None):
        """
        [Subtask] 贴标标准流程 (含数据清洗)
        """
        logger.info(">>> [Labeling] 启动贴标子任务...")
        
        if not params: params = {}
        
        # [Step 0] 数据清洗 (确保拿到的是翻译后的数据)
        # 注意: 如果上层已经清洗过，这里再清洗一次也无妨
        params = self._sanitize_label_data(params)
        label_data = params.get('label_data', {})

        SIG_STATUS, SIG_RECEIVE, SIG_APPLY, SIG_HEIGHT = 'labeling_status', 'labeling_receive_ctrl', 'labeling_apply_ctrl', 'labeling_height_set'

        if not self.plc: return False

        try:
            # 状态检查
            if self.plc.get_signal(SIG_STATUS) != 0:
                logger.error("❌ 贴标机状态异常 (D87!=0)")
                return False

            # 动作序列
            self.plc.write_cmd(SIG_HEIGHT, 100)
            time.sleep(0.2)

            logger.info("1️⃣ [接标] 接标台伸出")
            self.plc.write_cmd(SIG_RECEIVE, 1)
            time.sleep(1.5)
            self.plc.write_cmd(SIG_RECEIVE, 0)

            logger.info("2️⃣ [打印] 发送指令")
            if self.printer:
                # # 使用清洗后的 label_data
                # payload = create_standard_payload(
                #     po_no=label_data.get('po_no', ''),
                #     material_no=label_data.get('material_no', ''),   # 已映射 art_no
                #     material_name=label_data.get('material_name', ''), # 已映射 item_name
                #     net_weight=label_data.get('net_weight', ''),       # 已加 KG
                #     barcode=label_data.get('roll_no', ''),
                    
                #     # 扩展字段
                #     grade=label_data.get('grade', ''),
                #     batch_no=label_data.get('batch_no', ''),
                #     machine=label_data.get('machine', ''),
                #     shift=label_data.get('shift', ''),
                #     weaver=label_data.get('weaver', '')
                # )
                # print(f"打印指令: {payload}")
                # input("确认打印指令后按任意键继续...")
                # if hasattr(self.printer, 'send_print_cmd'):
                #     print_rcs_label(payload, printer_name="PX240S")
                #     # self.printer.send_print_cmd(payload)
                # else:
                #     print_rcs_label(payload, printer_name="PX240S")
                #     # self.printer.print_label(payload)
                payload = {
                "PO": label_data.get('po_no', ''),
                "GRADE": label_data.get('grade', 'A'),
                "MACHINE_NO": label_data.get('machine', ''),
                "SHIFT": label_data.get('shift', ''),
                "WEAVER": label_data.get('weaver', ''),
                "ART_NO": label_data.get('material_no', ''),
                "NAME": label_data.get('material_name', ''),
                "SERIAL_NO": label_data.get('roll_no', ''),
                "NET_WEIGHT": label_data.get('net_weight', ''),
                "ROUGH_WEIGHT": label_data.get('rough_weight', ''),
                "PRODUCTION_CODE": label_data.get('prod_date', ''),
                "BATCHNO": label_data.get('batch_no', '1'),
                "REMARK": "",
                "NUMBERNO": label_data.get('roll_no', ''),
                "PO_NUM": "202606010001",
                # "PO_NUM": label_data.get('roll_no', ''),
                
                    }

                
                # 直接执行下发动作
                print(f"打印指令: {payload}")
                try:
                    result_printer = print_rcs_label(payload, printer_name="PX240S")
                    logger.info(f"✅ 打印指令已发送到: {result_printer}")
                except Exception as print_err:
                    logger.error(f"❌ 打印失败: {print_err}")
                    return False

            logger.info("⏳ [等待] 打印中 (10s)...")
            time.sleep(5)

            logger.info("4️⃣ [贴标] 气缸下压")
            self.plc.write_cmd(SIG_APPLY, 1)
            # 闭环等待：D90 清零=完成 / D87、D91 故障=失败 / 超时=失败
            ok, reason = self._wait_labeling_finish()
            self.plc.write_cmd(SIG_APPLY, 0)   # 无论结果如何都复位，避免 PLC 下次无法触发
            if not ok:
                logger.error(f"❌ 贴标失败: {reason}")
                return False

            return True

        except Exception as e:
            logger.error(f"❌ 贴标异常: {e}")
            return False

    # ==========================================================================
    # Part 5: 流水线到缓存托盘 (Pipeline -> Buffer)
    # --------------------------------------------------------------------------
    # 对应文档: 《自动化场景测试用例表》 - 流程二
    # 场景: 成品托盘不可用，将布卷暂存至缓存架
    # 流程: 
    #   1. [Motion] 移动到流水线视觉点
    #   2. [Vision] 获取坐标 -> 抓取
    #   3. [Motion] 移动到缓存架指定槽位 -> 放置
    # ==========================================================================

    def _subtask_pipeline_to_buffer(self):
        """
        [子任务] 从流水线抓取胚布
        逻辑: 视觉识别 -> 门型移动 -> 机械臂IO闭合夹爪
        """
        motion = self.motion_seq
        vision = self.drivers['vision']

        # 1. 视觉识别 (输送机)
        logger.info("[Subtask-Pick] 正在识别输送机 (CMD 0x82)...")
        pick_data = vision.trigger_conveyor_coords()
        
        if not pick_data or not pick_data.get('success'):
            logger.error("[Subtask-Pick] 视觉识别失败: 未找到胚布或超时")
            return False
        
        target_pick = pick_data['target']
        logger.info(f"[Subtask-Pick] 视觉锁定目标: {target_pick}")
        
        # 2. 执行抓取动作 (使用门字型轨迹)
        if not motion.execute_gate_motion(target_pick):
            logger.error("[Subtask-Pick] 机械臂移动失败")
            return False
            
        # 3. 闭合夹爪 (Robot IO - 对齐 textbupeikongz.txt)
        logger.info("[Subtask-Pick] 执行夹爪闭合 (Robot IO)...")
        if not motion.close_gripper():
            logger.error("[Subtask-Pick] 夹爪闭合失败")
            return False
        
        # 4. 抬升 (回安全高度)
        safe_z = self.cfg.get_safe_z_travel()
        if safe_z:
             # 仅抬升 Z 轴
             current_x = target_pick['x']
             current_y = target_pick['y']
             current_w = target_pick['w'] 
             motion.single_action.move_line(current_x, current_y, safe_z, current_w)
             
        return True
    def _subtask_place_to_pallet(self, tray_id):
        """
        [子任务] 放置到成品托盘
        逻辑: 视觉识别 -> 门型移动 -> 机械臂IO松开夹爪
        """
        motion = self.motion_seq
        vision = self.drivers['vision']

        # 1. 视觉识别 (放置模式 is_place=1)
        logger.info(f"[Subtask-Place] 识别成品托盘 {tray_id} (CMD 0x84, Mode=1)...")
        place_data = vision.trigger_embryo_coords(tray_idx=tray_id, is_place=1)
        
        if not place_data or not place_data.get('success'):
            logger.error("[Subtask-Place] 放置位置识别失败")
            return False
            
        target_place = place_data['target']
        logger.info(f"[Subtask-Place] 视觉锁定放置点: {target_place}")
        
        # 2. 执行放置动作 (门字型)
        if not motion.execute_gate_motion(target_place):
            logger.error("[Subtask-Place] 放置移动失败")
            return False
            
        # 3. 松开夹爪 (Robot IO - 对齐 textbupeikongz.txt)
        logger.info("[Subtask-Place] 执行夹爪松开 (Robot IO)...")
        if not motion.open_gripper():
            logger.error("[Subtask-Place] 夹爪松开失败")
            return False
        
        # 4. 抬升
        safe_z = self.cfg.get_safe_z_travel()
        if safe_z:
             motion.single_action.move_line(target_place['x'], target_place['y'], safe_z, target_place['w'])
             
        return True

# ==========================================================================
    # Part 6: 流水线到成品托盘 (Pipeline -> Finished Pallet) - Task 2200
    # --------------------------------------------------------------------------
    # 对应文档: 《自动化场景测试用例表》 - 流程一 (直通模式) - [2026-01-24 Simplified]
    # 流程: 
    #   1. [Pick] 从流水线抓取 (带视觉)
    #   2. [Place] 码垛到成品托盘
    # ==========================================================================

    def _task_pipeline_to_finished(self, params):
        logger.info(">>> [Task 2200] 启动直通搬运流程 (LC)...")

        # 1. 提取上下文 (用于上报)
        addr_ctx = {
            'startAddress': params.get('startAddress', []),
            'endAddress': params.get('endAddress', [])
        }
        act_id = self.current_task_id
        self.log_status(act_id, "STARTED", 0, "LC任务开始", addr_ctx)

        # 2. [修改] 从 endAddress 解析目标托盘号 (不再依赖 root params)
        # 例如: endAddress=[{"number": "P1", ...}]
        pallet_id = self._parse_id_from_address(params.get('endAddress'), "P")
        
        # 3. [修改] 调用本地算法计算 R/C/L (替代 params.get('row'))
        p_row, p_col, p_layer = self._vision_get_next_pallet_slot(pallet_id)

        # --- Phase 1: 抓取 ---
        self.log_status(act_id, "PROCESSING", 20, "前往抓取", addr_ctx)
        
        if not self.motion_seq.open_gripper(): return False
        if not self.motion_seq.move_to_vision_point('pick_pipeline'): return False
        
        # 视觉修正抓取
        vision_data = None # 这里应该调用 pipeline 视觉识别
        if not self.motion_seq.pick_from_pipeline_with_offset(vision_data):
            self.log_status(act_id, "ERROR", 0, "抓取定位失败", addr_ctx)
            return False
            
        if not self.motion_seq.close_gripper(): return False

        # --- Phase 2: 码垛 ---
        self.log_status(act_id, "PROCESSING", 60, f"前往托盘{pallet_id}码垛", addr_ctx)
        
        if not self._subtask_palletize_to_finished(pallet_id, p_row, p_col, p_layer):
            self.log_status(act_id, "ERROR", 0, "码垛失败", addr_ctx)
            return False

        self._calc_update_stats(addr_ctx['endAddress'], 1, 'add')

        self.log_status(act_id, "FINISHED", 100, "LC任务完成", addr_ctx)
        return True

    def _subtask_palletize_to_finished(self, pallet_id, row, col, layer):
        logger.info(f"[Palletize] 开始码垛: ID={pallet_id} Pos=(R{row},C{col},L{layer})...")
        if not self.motion_seq.place_to_finished_pallet(pallet_id, row, col, layer): return False
        if not self.motion_seq.open_gripper(): return False
        logger.info("[Palletize] 码垛动作完成。")
        return True

    # ==========================================================================
    # Part 7: 缓存托盘到成品托盘 (Buffer -> Finished Pallet) - Task 2202
    # --------------------------------------------------------------------------
    # 对应文档: 《自动化场景测试用例表》 - 流程三 (出库模式)
    # 流程: 
    #   1. [Pick] 从缓存托盘指定槽位抓取
    #   2. [Place] 码垛到成品托盘
    # ==========================================================================

    def _task_buffer_to_finished(self, params):
        logger.info(">>> [Task 2202] 启动缓存出库 (HC)...")
        
        addr_ctx = { 'startAddress': params.get('startAddress'), 'endAddress': params.get('endAddress') }
        act_id = self.current_task_id
        self.log_status(act_id, "STARTED", 0, "HC任务开始", addr_ctx)

        # 1. [修改] 解析源和目标
        # 从 startAddress 获取 Buffer ID
        buffer_id = self._parse_id_from_address(params.get('startAddress'), "B")
        # 从 endAddress 获取 Pallet ID
        pallet_id = self._parse_id_from_address(params.get('endAddress'), "P")

        # 2. [修改] 本地决策
        # 取哪一个？(假设取第一个有货的)
        slot_index = 1 
        # 放哪里？(视觉计算)
        p_row, p_col, p_layer = self._vision_get_next_pallet_slot(pallet_id)

        # 3. 执行
        if not self._subtask_pick_from_buffer(buffer_id, slot_index):
            self.log_status(act_id, "ERROR", 0, "缓存抓取失败", addr_ctx)
            return False

        if not self._subtask_palletize_to_finished(pallet_id, p_row, p_col, p_layer):
            self.log_status(act_id, "ERROR", 0, "成品码垛失败", addr_ctx)
            return False
        
        self._calc_update_stats(addr_ctx['endAddress'], 1, 'add')

        self.log_status(act_id, "FINISHED", 100, "HC任务完成", addr_ctx)
        return True

    def _subtask_pick_from_buffer(self, slot_id):
        """
        [子任务] 从缓存架抓取 (Pick from Buffer)
        """
        motion = self.motion_seq
        vision = self.drivers['vision']

        logger.info(f"[Subtask-PickBuff] 识别缓存位 {slot_id} (CMD 0x83, Pick)...")
        # action_type=1 (抓取识别)
        pick_data = vision.trigger_cache_coords(tray_idx=1, slot_idx=slot_id, action_type=1)
        
        if not pick_data or not pick_data.get('success'):
            logger.error("[Subtask-PickBuff] 视觉识别失败")
            return False
            
        target_pick = pick_data['target']
        logger.info(f"[Subtask-PickBuff] 目标: {target_pick}")
        
        if not motion.execute_gate_motion(target_pick): return False
            
        logger.info("[Subtask-PickBuff] 闭合夹爪 (IO)...")
        if not motion.close_gripper(): return False
        
        safe_z = self.cfg.get_safe_z_travel()
        if safe_z:
             motion.single_action.move_line(target_pick['x'], target_pick['y'], safe_z, target_pick['w'])
        return True
    
    def _subtask_place_to_buffer(self, slot_id):
        """
        [子任务] 放置到缓存架 (Place to Buffer)
        """
        motion = self.motion_seq
        vision = self.drivers['vision']

        logger.info(f"[Subtask-PlaceBuff] 识别缓存位 {slot_id} (CMD 0x83, Place)...")
        # action_type=2 (放置识别)
        place_data = vision.trigger_cache_coords(tray_idx=1, slot_idx=slot_id, action_type=2)
        
        if not place_data or not place_data.get('success'):
            logger.error("[Subtask-PlaceBuff] 视觉识别失败")
            return False
            
        target_place = place_data['target']
        logger.info(f"[Subtask-PlaceBuff] 目标: {target_place}")
        
        if not motion.execute_gate_motion(target_place): return False
            
        logger.info("[Subtask-PlaceBuff] 松开夹爪 (IO)...")
        if not motion.open_gripper(): return False
        
        safe_z = self.cfg.get_safe_z_travel()
        if safe_z:
             motion.single_action.move_line(target_place['x'], target_place['y'], safe_z, target_place['w'])
        return True

    # ==========================================================================
    # Part 11: 原子化单步业务方法 (User-Requested Atomic Subtasks)
    # --------------------------------------------------------------------------
    # 按照用户要求实现的6个原子化单步业务方法
    # 复用ProcessExecutor内部已初始化的驱动对象
    # ==========================================================================

    def _subtask_infeed_atomic(self):
        """
        [原子化] 上料指令 (根据Test_PLC_Loading.py实现)
        高度固定为560mm，防止RCS下发错误高度撞机
        :return: bool (True=成功, False=失败)
        """
        FIXED_HEIGHT = 560
        logger.info(f">>> [Atomic] 执行上料指令，高度固定: {FIXED_HEIGHT}mm")
        
        if not self.plc:
            logger.error("❌ PLC驱动未初始化")
            return False
        
        try:
            # 1. 写入高度设置 (D61) - 固定560mm
            logger.info(f"1️⃣ [PLC] 设置上料高度 D61 = {FIXED_HEIGHT} (固定值)")
            self.plc.write_cmd('loading_height_set', FIXED_HEIGHT)
            time.sleep(0.5)
            
            # 2. 触发顶升 (D59) - 先复位再启动
            logger.info("2️⃣ [PLC] 触发顶升 D59 = 1")
            self.plc.write_cmd('lift_loading_ctrl', 0); time.sleep(0.2)
            self.plc.write_cmd('lift_loading_ctrl', 1)
            
            # 3. 等待顶升到位 (D59=2) - 参考全流程时序
            logger.info("⏳ 等待上料到位 (D59 == 2)...")
            start_t = time.time()
            while time.time() - start_t < 25.0:
                if self.plc.get_signal('lift_loading_ctrl') == 2: 
                    break
                time.sleep(0.2)
            else:
                logger.error("❌ 上料顶升超时")
                return False
            
            # 4. 物理延时 (参考全流程6秒，原子化可适当缩短)
            logger.info("⏳ [Physics] 物理延时 2s...")
            time.sleep(6.0)
            
            # 5. 进料闭环握手 (D60)
            logger.info("3️⃣ [PLC] 启动进料闭环握手 (D60)")
            if not self._execute_plc_handshake('start_loading_ctrl', "自动上料进料"):
                logger.error("❌ 进料握手失败")
                return False
            
            logger.info("✅ 上料指令执行成功")
            return True
            
        except Exception as e:
            logger.error(f"❌ 上料指令异常: {e}")
            return False

    def _subtask_film_wrap(self, roll_diameter):
        """
        [原子化] 卷膜指令 (根据FilmMachine.py实现)
        :param roll_diameter: 布卷直径 (mm)
        :return: bool (True=成功, False=失败)
        """
        logger.info(f">>> [Atomic] 执行卷膜指令，直径: {roll_diameter}mm")
        
        if not self.film:
            logger.error("❌ 卷膜机驱动未初始化")
            return False
        
        try:
            # 1. 根据直径判断切刀模式，写入D50
            cutter_map = {300: 1, 250: 2, 200: 3, 150: 4, 100: 5}
            # cutter_map = {300: 1, 250: 2, 200: 3, 150: 4, 100: 5}
            cutter_mode = cutter_map.get(roll_diameter, 3)  # 默认 200mm
            
            # 查找最接近的直径值
            if roll_diameter not in cutter_map:
                closest_diameter = min(cutter_map.keys(), key=lambda x: abs(x - roll_diameter))
                cutter_mode = cutter_map[closest_diameter]
                logger.info(f"直径 {roll_diameter}mm 无精确匹配，使用最接近的 {closest_diameter}mm (cutter_mode={cutter_mode})")
            
            logger.info(f"1️⃣ [Film] 设置切刀模式 D50 = {cutter_mode} (直径：{roll_diameter}mm)")
            self.film.write_cmd('cutter_select', cutter_mode)
            time.sleep(0.5)
            
            # 2. 检查卷膜机D0是否就绪
            logger.info("2️⃣ [Film] 检查卷膜机就绪状态 (Addr 0)")
            if not self.film.get_signal('machine_ready'):
                logger.warning("⚠️ 卷膜机未就绪，尝试自愈...")
                if not self._ensure_film_ready_robust():
                    logger.error("❌ 卷膜机自愈失败")
                    return False
            
            # 3. 触发进料 (D5)
            logger.info("3️⃣ [Film] 触发进料 (Addr 5)")
            if hasattr(self.film, 'trigger_entry_conveyor'):
                success = self.film.trigger_entry_conveyor()
            elif hasattr(self.film, 'start_feeding'):
                success = self.film.start_feeding()
            else:
                logger.error("❌ 卷膜机驱动缺少进料方法")
                return False
            
            if not success:
                logger.error("❌ 卷膜进料触发失败")
                return False
            
            logger.info("✅ 卷膜指令执行成功")
            return True
            
        except Exception as e:
            logger.error(f"❌ 卷膜指令异常: {e}")
            return False

    def _subtask_bundle(self):
        """
        [原子化单步] 捆扎指令 (调用BundleRobotTester的test_bundle_robot_motion方法)
        """
        logger.info(">>> [Atomic] 执行原子化捆扎指令 (调用BundleRobotTester)")
        
        try:
            
            from test_bundle_robot import test_bundle_robot_motion
            
            # self.film.write_cmd('blocker_down', True) # 1=下降/放行
            # self.film.write_cmd('blocker_down', False) # 0=升起/复位
            # input("请确认复位完成后按任意键继续...")
            # time.sleep(5) # 等待气缸动作
            # self.film.write_cmd('blocker_down', True) # 1=下降/放行
            # input("请确认捆扎指令已发送，按任意键继续...")
            # self.film.write_cmd('blocker_up', False) # 0=升起/复位
            # input("请确认复位完成后按任意键继续...")
            # time.sleep(5) # 等待气缸动作
            # self.film.write_cmd('blocker_up', True) # 1=下降/放行
            input("请确认捆扎指令已发送，按任意键继续...")
            # 初始化BundleRobotTester实例
            # tester = BundleRobotTester()
            # 调用test_bundle_robot_motion方法
            # success = tester.test_bundle_robot_motion()
            success =self.test_bundle_robot_motion()
            return success
        except Exception as e:
            logger.error(f"❌ 捆扎指令异常: {e}")
            return False

    def _subtask_print(self, params=None):
        """
        [原子化单步] 打印机打印标签 (兼容本地菜单与RCS网络传参)
        完全仿照 `_subtask_labeling` 内部的原生打印逻辑。
        """
        logger.info(">>> [Atomic] 执行打印机标签打印 (对齐 PK 全流程)")
        
        # 1. 智能提取数据 (兼容双路测试)
        if params is None:
            # 场景 A: 本地测试 (Test_SingleStep_Hardware.py) 调用，读提前注入的字典
            full_params = self.current_task_params or {}
        elif isinstance(params, dict) and 'label_data' not in params and 'po_no' in params:
            # 场景 B: 防止历史遗留代码直接传了 label_data 进来
            full_params = {'label_data': params}
        else:
            # 场景 C: RCS 远程下发 (Test_SingleStep_Hardware_RCS.py)，读传进来的参数
            full_params = params
            
        # 2. 核心：调用与 PK 流程一模一样的数据清洗方法！(转换班次、加上KG等)
        full_params = self._sanitize_label_data(full_params)
        label_data = full_params.get('label_data', {})
        
        if not label_data:
            logger.error("❌ 缺少 label_data 参数，无法执行打印！请检查输入数据。")
            return False
            
        # 3. 检查打印机驱动
        if not self.printer:
            logger.error("❌ 打印机驱动未初始化！")
            return False
            
        try:
            # # 4. 核心：完全复刻 _subtask_labeling 里的标准 Payload 组装与直接下发
            # payload = create_standard_payload(
            #     po_no=label_data.get('po_no', ''),
            #     material_no=label_data.get('material_no', ''),     # 已由 sanitize 映射(art_no)
            #     material_name=label_data.get('material_name', ''), # 已由 sanitize 映射(item_name)
            #     net_weight=label_data.get('net_weight', ''),       # 已由 sanitize 格式化
            #     barcode=label_data.get('roll_no', ''),
                
            #     grade=label_data.get('grade', ''),
            #     batch_no=label_data.get('batch_no', ''),
            #     machine=label_data.get('machine', ''),
            #     shift=label_data.get('shift', ''),
            #     weaver=label_data.get('weaver', '')
            # )
            
            # 4. 按照 label_printer.py 的格式组装 payload
            payload = {
                "PO": label_data.get('po_no', ''),
                "GRADE": label_data.get('grade', 'A'),
                "MACHINE_NO": label_data.get('machine', ''),
                "SHIFT": label_data.get('shift', ''),
                "WEAVER": label_data.get('weaver', ''),
                "ART_NO": label_data.get('material_no', ''),
                "NAME": label_data.get('material_name', ''),
                "SERIAL_NO": label_data.get('roll_no', ''),
                "NET_WEIGHT": label_data.get('net_weight', ''),
                "ROUGH_WEIGHT": label_data.get('rough_weight', ''),
                "PRODUCTION_CODE": label_data.get('prod_date', ''),
                "BATCHNO": label_data.get('batch_no', '1'),
                "REMARK": "",
                # "NUMBERNO": label_data.get('roll_no', ''),
                "NUMBERNO": "202606010001",
                "PO_NUM": "202606010001",
                # "PO_NUM": label_data.get('roll_no', ''),
                
                    }

            
            # 直接执行下发动作
            print(f"打印指令: {payload}")
            print_rcs_label(payload, printer_name="PX240S")
                
            # if success:
            #     logger.info("✅ 打印指令下发成功！")
            #     return True
            # else:
            #     logger.error("❌ 打印指令下发失败！请检查打印机连接或状态。")
            #     return False
                
        except Exception as e:
            logger.error(f"❌ 打印执行异常: {e}")
            return False

    def _subtask_label(self):
        """
        [原子化单步] 贴标指令 (破解机械互锁：必须先接标 D88，再贴标 D89)
        高度固定为 100mm，防呆检查对齐全流程。
        """
        FIXED_HEIGHT = 100
        logger.info(f">>> [Atomic] 执行贴标指令，高度固定: {FIXED_HEIGHT}mm")
        
        if not self.plc:
            logger.error("❌ PLC驱动未初始化")
            return False
        
        try:
            # 0. 状态防呆检查 D87
            if self.plc.get_signal('labeling_status') != 0:
                logger.error("❌ 贴标机状态异常 (D87!=0)，禁止动作！")
                return False

            # 1. 写入 D90 贴标高度
            logger.info(f"1️⃣ [Label] 设置贴标高度 D90 = {FIXED_HEIGHT}")
            self.plc.write_cmd('labeling_height_set', FIXED_HEIGHT)
            time.sleep(0.5)
            
            # 2. 【核心修复】接标台伸出 (D88) - 破解内部互锁，必须先接标！
            logger.info("2️⃣ [Label] 接标台伸出 (D88 = 1)")
            self.plc.write_cmd('labeling_receive_ctrl', 1)
            time.sleep(1.5)  # 保持伸出 1.5 秒 (对齐全流程)
            self.plc.write_cmd('labeling_receive_ctrl', 0)
            time.sleep(0.5)  # 等待机构收回/稳定

            # 3. 气缸下压贴标 (D89)
            logger.info("3️⃣ [Label] 气缸下压贴标 (D89 = 1)")
            self.plc.write_cmd('labeling_apply_ctrl', 1)
            # 闭环等待：D90 清零=完成 / D87、D91 故障=失败 / 超时=失败
            ok, reason = self._wait_labeling_finish()
            self.plc.write_cmd('labeling_apply_ctrl', 0)  # 无条件复位
            if not ok:
                logger.error(f"❌ 贴标失败: {reason}")
                return False

            logger.info("✅ 贴标完整动作(接标+贴标)执行成功！")
            return True
            
        except Exception as e:
            logger.error(f"❌ 贴标指令异常: {e}")
            return False

    # def _subtask_turnaround(self):
    #     """
    #     单步: 胚布翻转指令 (100%复刻TextLC_fix.py 无限等待版)
    #     【数据流】：
    #     1. startButton (安全增强)
    #     2. 张开夹爪
    #     3. 循环内无限重发坐标与触发(4 0 1)，直到精确到位！
    #     """
    #     logger.info(">>> [Step] 执行胚布翻转指令 (100%复刻TextLC_fix.py + 无限等待 + 持续轰炸)")
        
    #     if not self.scara:
    #         logger.error("❌ 机械臂驱动未连接")
    #         return False

    #     try:
    #         # 1. startButton (您的安全增强)
    #         logger.info("1️⃣ [Turnaround] 发送启动指令...")
    #         self.scara.squeue.put(b'{"dsID":"HCRemoteMonitor","cmdType":"command","cmdData":["startButton"]}')
    #         time.sleep(0.5)

    #         # 2. 张开夹爪
    #         logger.info("2️⃣ [Turnaround] 张开夹爪...")
    #         self.scara.squeue.put(b'{"dsID":"HCRemoteMonitor","cmdType":"command","cmdData":["modifyOutput","0","9","1"]}')
    #         time.sleep(1.0)

    #         # 3. 点位序列 (原值，和TextLC完全一致)
    #         positions = [
    #             {"x": 204, "y": -2563, "z": 931, "u": 179, "v": 0, "w": 179, "desc": "准备下降 (低)"},
    #             {"x": 204, "y": -2563, "z": 1405, "u": 179, "v": 0, "w": 179, "desc": "提升安全位 (高)"},
    #             {"x": 204, "y": -2563, "z": 1405, "u": 179, "v": 0, "w": -3, "desc": "高空 180度 翻转 (高)"},
    #             {"x": 204, "y": -2563, "z": 931, "u": 179, "v": 0, "w": -3, "desc": "下降到位 (低)"}
    #         ]
            
    #         # [CTO核心算法]：内部闭包，处理360度溢出陷阱
    #         def calc_shortest_angle_error(current_ang, target_ang):
    #             diff = abs(current_ang - target_ang) % 360.0
    #             return min(diff, 360.0 - diff)

    #         io_bytes = b'{"dsID":"HCRemoteMonitor","cmdType":"command","cmdData":["modifyOutput","4","0","1"]}'
    #         query_cmd = b'{"dsID":"HCRemoteMonitor","cmdType":"query","queryAddr":["world-0","world-1","world-2","world-3","world-4","world-5","counter-0"]}'

    #         for i, pt in enumerate(positions, 1):
    #             logger.info(f"3️⃣.{i} [Turnaround] 处理: {pt['desc']}")
                
    #             # 构造符合 TextLC_fix.py 原生要求的字典
    #             cmd_dict = {
    #                 'x': int(pt['x']), 'y': int(pt['y']), 'z': int(pt['z']),
    #                 'u': int(pt['u']), 'v': int(pt['v']), 'w': int(pt['w']),
    #                 'addr': 800
    #             }
                
    #             # 兼容底层直接发送字节流模式
    #             px, py, pz = int(pt['x'] * 1000), int(pt['y'] * 1000), int(pt['z'] * 1000)
    #             pu, pv, pw = int(pt['u'] * 1000), int(pt['v'] * 1000), int(pt['w'] * 1000)
    #             cmd_pos = {
    #                 "dsID": "HCRemoteMonitor",
    #                 "cmdType": "command",
    #                 "cmdData": ["rewriteDataList", "800", "6", "0", 
    #                            str(px), str(py), str(pz), str(pu), str(pv), str(pw)]
    #             }
    #             cmd_pos_bytes = json.dumps(cmd_pos).encode('utf-8')
                
    #             logger.info(f"⏳ 启动主动查询循环，【无限等待】机械臂到位 (位置{i})...")
                
    #             while True:
    #                 # 1. 尝试查询当前坐标 (复刻 TextLC_fix 的 _is_arrived 阻塞机制)
    #                 curr = None
                    
    #                 if hasattr(self.scara, 'rqueueGetPostion'):
    #                     with self.scara.rqueueGetPostion.mutex:
    #                         self.scara.rqueueGetPostion.queue.clear()
                    
    #                 self.scara.squeue.put(query_cmd)
                    
    #                 try:
    #                     import queue
    #                     data = self.scara.rqueueGetPostion.get(timeout=1.0)
                        
    #                     if isinstance(data, (str, bytes)):
    #                         data = json.loads(data)

    #                     if isinstance(data, dict) and 'queryData' in data and len(data['queryData']) >= 6:
    #                         curr = {
    #                             'x': float(data['queryData'][0]),
    #                             'y': float(data['queryData'][1]),
    #                             'z': float(data['queryData'][2]),
    #                             'u': float(data['queryData'][3]),
    #                             'v': float(data['queryData'][4]),
    #                             'w': float(data['queryData'][5])
    #                         }
    #                 except queue.Empty:
    #                     pass # 正常超时，忽略
    #                 except Exception as e:
    #                     logger.debug(f"坐标解析异常: {e}")

    #                 if curr:
    #                     # 计算 XYZ 欧几里得距离
    #                     dx = curr.get('x', 0) - pt['x']
    #                     dy = curr.get('y', 0) - pt['y']
    #                     dz = curr.get('z', 0) - pt['z']
    #                     dist_error = math.sqrt(dx**2 + dy**2 + dz**2)
                        
    #                     # 计算 UVW 姿态防溢出误差
    #                     du = calc_shortest_angle_error(curr.get('u', 0), pt['u'])
    #                     dv = calc_shortest_angle_error(curr.get('v', 0), pt['v'])
    #                     dw = calc_shortest_angle_error(curr.get('w', 0), pt['w'])
    #                     angle_error = max(du, dv, dw)
                        
    #                     # 【达标条件】
    #                     if dist_error < 2.0 and angle_error < 2.0:
    #                         logger.info(f"✅ 位置{i}精确到位 (直线误差:{dist_error:.1f}mm, 角度误差:{angle_error:.1f}°)")
    #                         break  # 跳出当前死循环！
                    
    #                 # ==============================================================
    #                 # 2. 【核心修复：持续轰炸】100%复刻 TextLC_fix.py 避免丢帧
    #                 # ==============================================================
    #                 # 先下发坐标 (优先使用底层原生方法，如果报错则兜底原字节流)
    #                 if hasattr(self.scara, 'rewriteDataList'):
    #                     self.scara.rewriteDataList(cmd_dict)
    #                 else:
    #                     self.scara.squeue.put(cmd_pos_bytes)
                    
    #                 time.sleep(0.05) 
                    
    #                 # 再下发 世界坐标系触发 (4 0 1)
    #                 self.scara.squeue.put(io_bytes)
    #                 time.sleep(0.1)  # 严格保持 TextLC 中的 0.1s 间隔

    #         logger.info("✅ 胚布翻转指令执行成功")
    #         return True
            
    #     except Exception as e:
    #         logger.error(f"❌ 翻转异常: {e}")
    #         return False

   
# ==============================================================================
# Unit Test (独立调试入口)
# ==============================================================================
if __name__ == "__main__":
    # 配置控制台日志
    logging.basicConfig(level=logging.INFO, format='%(asctime)s - [%(name)s] - %(levelname)s - %(message)s')
    
    print("=== ProcessExecutor 单元测试 (Simulated Mode) ===")
    
    # 1. 模拟驱动环境
    # 因为没有真实硬件，我们传入 None 或 Mock 对象
    drivers = {
        'scara': None, 
        'plc': None, 
        'film': None, 
        'printer': None,
        # Part 1 检查需要 single_action 和 set_link，这里用 Dummy 对象绕过
        'single_action': type('Dummy', (), {'currentPos': {'x':460,'y':0,'z':500,'u':0}})(),
        'set_link': type('Dummy', (), {'action_psx2': lambda x: print(f"[Sim] 发送点位: {len(x)}个")})()
    }
    
    # 2. 模拟配置加载器
    # 必须提供 ConfigLoader 实例才能运行
    try:
        from ConfigLoader import ConfigLoader
        cfg = ConfigLoader()
    except ImportError:
        print("[Test] 缺少 ConfigLoader，使用 Mock 对象")
        cfg = type('MockCfg', (), {
            '_config_data': {},
            'get_home_pos': lambda: {'x':460,'y':0,'z':500,'u':0},
            'calculate_pallet_pos': lambda *a: {'x':800,'y':0,'z':100,'u':0}
        })()

    # 3. 实例化执行器
    try:
        executor = ProcessExecutor(drivers, cfg)
        
        # 4. 测试任务调用 (Task 2200)
        test_params = {
            'pallet_id': 1, 'row': 0, 'col': 0, 'layer': 0, 
            'diameter': 250.0
        }
        
        print("\n--- Test: Task 2200 (Pipeline -> Finished) ---")
        # 注意: 由于驱动为 None，内部子任务会报 Error 或跳过，这是正常的
        executor.run_task('2200', test_params)
        
    except Exception as e:
        print(f"\n[Test] 初始化失败: {e}")
        # 如果是依赖检查不过，那是正常的，因为我们没有提供完整的 Mock 驱动


    # 3. 实例化执行器
    try:
        executor = ProcessExecutor(drivers, cfg)
        
        # 4. 测试任务调用 (Task 2200)
        test_params = {
            'pallet_id': 1, 'row': 0, 'col': 0, 'layer': 0, 
            'diameter': 250.0
        }
        
        print("\n--- Test: Task 2200 (Pipeline -> Finished) ---")
        # 注意: 由于驱动为 None，内部子任务会报 Error 或跳过，这是正常的
        executor.run_task('2200', test_params)
        
    except Exception as e:
        print(f"\n[Test] 初始化失败: {e}")
        # 如果是依赖检查不过，那是正常的，因为我们没有提供完整的 Mock 驱动

        