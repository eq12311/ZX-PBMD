import time
import copy
import logging
import queue  
import math
import os
import sys
import types
# 配置日志
logger = logging.getLogger("MotionSequencer")

class MotionSequencer:
    def __init__(self, drivers, config_loader):
        """
        初始化动作编排器
        """
        self.drivers = drivers
        self.cfg = config_loader
        
        # --- 1. 驱动存在性检查 ---
        # 检查驱动对象是否存在
        if 'single_action' not in self.drivers:
            logger.critical("[Motion] 严重错误: 缺少 'single_action' 实例！")
            raise RuntimeError("Missing SingleAction driver")
            
        if 'set_link' not in self.drivers:
            logger.critical("[Motion] 严重错误: 缺少 'set_link' 驱动！")
            raise RuntimeError("Missing SetLink driver")
        
        self.single_action = self.drivers['single_action']
        self.set_link = self.drivers['set_link']
        
        # 尝试获取 ScaraDriver 实例 (用于实时坐标反馈)
        if 'robot' in self.drivers:
            self.scara = self.drivers['robot']
        elif 'scara' in self.drivers:
            self.scara = self.drivers['scara']
        else:
            logger.error("[Motion] 警告: 未在 drivers 中找到 'robot' 实例，实时反馈将不可用！")
            self.scara = None
        
        # --- 2. 加载 L4 静态配置 ---
        try:
            motion_conf = self.cfg._config_data.get('motion_planning_config', {})
            self.safe_z_travel = motion_conf.get('safe_z_travel', 1800)
            self.interp_steps = motion_conf.get('interpolation_steps', 3) 
        except Exception as e:
            logger.warning(f"[Motion] 配置加载异常，使用默认安全参数: {e}")
            self.safe_z_travel = 1800
            self.interp_steps = 3

        # [Tanaka Fix] 关键修复：定义示教器监听地址
        # 如果缺少这一行，execute_gate_motion 中的 self.streaming_addr 引用会直接报错
        self.streaming_addr = 800 

        logger.info(f"[Navigator] 初始化完成。SafeZ={self.safe_z_travel}, StreamAddr={self.streaming_addr}")
    def get_realtime_pose(self, timeout=1.0):
        """
        [Fix] 主动从驱动获取实时坐标
        修正: 发送标准 JSON 格式指令，确保 ScaraDriver 能正确解析回复
        """
        if not self.scara:
            return None

        try:
            # 1. 清空旧的队列
            while not self.scara.rqueueGetPostion.empty():
                self.scara.rqueueGetPostion.get_nowait()
            
            # 2. 发送查询指令 (JSON格式 + Bytes)
            # [Tanaka Fix] 之前用的 "0,0,0..." 导致驱动解析失败。
            # 现在改为驱动能听懂的标准 JSON 查询。
            cmd_str = '{"dsID":"HCRemoteMonitor","cmdType":"query","queryAddr":["world-0","world-1","world-2","world-3","world-4","world-5","counter-0"]}'
            query_cmd = bytes(cmd_str, encoding='utf8')
            
            self.scara.squeue.put(query_cmd)
            
            # 3. 阻塞等待反馈
            pose_data = self.scara.rqueueGetPostion.get(timeout=timeout)
            
            # 4. 解析数据 (ScaraDriver 解析后的格式)
            # 驱动返回的是: {'queryData': ['176.0', '20.0', ...]}
            if isinstance(pose_data, dict) and 'queryData' in pose_data:
                # 确保数据长度足够
                q_data = pose_data['queryData']
                if len(q_data) >= 6:
                    return {
                        'x': float(q_data[0]),
                        'y': float(q_data[1]),
                        'z': float(q_data[2]),
                        'u': float(q_data[3]),
                        'v': float(q_data[4]),
                        'w': float(q_data[5])
                    }
            return None
            
        except queue.Empty:
            # logger.warning("[Motion] 获取实时坐标超时")
            return None
        except Exception as e:
            logger.error(f"[Motion] 获取坐标通信异常: {e}")
            return None

    @property
    def current_pos(self):
        """
        [修正版] 获取当前机械臂物理坐标 (实时)
        优先尝试通讯获取，失败则降级处理。
        """
        # 1. 尝试主动获取实时坐标
        real_pose = self.get_realtime_pose(timeout=0.5) # 设置合理的超时
        
        # 校验数据有效性 (确保包含 x 坐标)
        if real_pose and isinstance(real_pose, dict) and 'x' in real_pose:
            # logger.debug(f"[Motion] 实时坐标更新: {real_pose}") # 调试时可开启
            return copy.deepcopy(real_pose)
        
        # 2. 降级方案: 如果通信失败，尝试读取 SingleAction 的缓存
        # (虽然可能是旧数据，但比 Home 点稍好)
        if hasattr(self.single_action, 'currentPos'):
            pos = self.single_action.currentPos
            if pos and isinstance(pos, dict) and 'x' in pos:
                logger.warning("[Motion] 实时获取失败，使用 SingleAction 缓存数据。")
                return copy.deepcopy(pos)

        # 3. 最终保底: 返回 Home 点以确保计算安全 (避免空指针)
        logger.warning("[Motion] 无法获取位置，使用 Home 点作为计算基准 (高风险)！")
        return self.cfg.get_home_pos()


    def _wait_for_arrival(self, target_pos, timeout=30.0, tolerance=2.0):
        """
        [New] 阻塞等待机械臂到达目标位置 (闭环控制核心)
        :param target_pos: 目标坐标 {'x':..., 'y':...}
        :param timeout: 最大等待时间 (秒)
        :param tolerance: 到位判定阈值 (mm)
        :return: bool (True=到位, False=超时)
        """
        if not self.scara:
            logger.warning("[Motion] 缺少 SCARA 驱动实例，无法等待到位，默认跳过等待。")
            time.sleep(1.0) # 模拟动作时间
            return True

        start_time = time.time()
        
        while True:
            # 1. 超时检查
            if time.time() - start_time > timeout:
                logger.error(f"[Motion] 等待动作超时 ({timeout}s)！当前可能未到位或卡死。")
                return False

            # 2. 获取实时坐标 (调用上面的属性)
            current = self.current_pos
            if not current:
                time.sleep(0.1)
                continue

            # 3. 计算空间偏差 (XYZ 欧氏距离)
            try:
                dx = current['x'] - target_pos['x']
                dy = current['y'] - target_pos['y']
                dz = current['z'] - target_pos['z']
                distance = math.sqrt(dx*dx + dy*dy + dz*dz)

                # 4. 计算角度偏差 (U轴)
                du = abs(current['u'] - target_pos['u'])
                if du > 180: du = 360 - du

                # 5. 判定是否到位
                # 距离小于阈值 且 角度误差可接受
                if distance < tolerance and du < 3.0:
                    # logger.info(f"[Motion] 动作到位. 误差: {distance:.2f}mm")
                    return True
                    
            except KeyError:
                logger.warning("[Motion] 坐标数据缺失 Key，跳过本次判定")
            except Exception as e:
                logger.error(f"[Motion] 到位检测异常: {e}")

            # 6. 等待下一轮查询
            time.sleep(0.1)

# ==========================================================================
# Part 2: 核心算法实现 
# 包含:
#   1. _polar_interpolation: 极坐标插值 (原 route_planning 逻辑)
#   2. execute_gate_motion: 标准门字型轨迹生成与下发
# ==========================================================================

    def _polar_interpolation(self, start_pos, end_pos, steps=None):
        """
        [Algorithm] 极坐标路径插值 (Re-implementation of Legacy Logic)
        
        对应旧代码: SetLink.py 中生成 pos3 (P2->P4) 的逻辑
        核心数学: 
          - 在笛卡尔空间进行线性/极坐标混合插值
          - 强制保持 Z 轴在 safe_z_travel 高度
        
        :param start_pos: 起始点 (通常是 P1)
        :param end_pos: 目标点 (通常是 P5)
        :param steps: 插值点数量 (默认使用 self.interp_steps)
        """
        if steps is None:
            steps = self.interp_steps
            
        path_list = []
        
        # 简单的线性插值 (Liner Interpolation)
        for i in range(1, steps + 1):
            ratio = i / (steps + 1)
            
            # 创建中间点
            mid_point = copy.deepcopy(start_pos)
            
            # 计算中间坐标 (X, Y, U)
            mid_point['x'] = start_pos['x'] + (end_pos['x'] - start_pos['x']) * ratio
            mid_point['y'] = start_pos['y'] + (end_pos['y'] - start_pos['y']) * ratio
            
            # 角度处理 (简单线性过渡)
            u_diff = end_pos['u'] - start_pos['u']
            # 处理跨越 180/-180 的情况 (最短路径原则)
            if u_diff > 180: u_diff -= 360
            if u_diff < -180: u_diff += 360
            mid_point['u'] = start_pos['u'] + u_diff * ratio
            
            # [关键] Z轴强制锁定在安全平面
            mid_point['z'] = self.safe_z_travel
            
            path_list.append(mid_point)
            
        return path_list
    
    def _sanitize_path(self, path_list):
        """
        [Helper] 数据清洗：确保所有点位包含完整 Key (x,y,z,u,v,w) 且为有效数字
        """
        # 定义标准 Key 及默认值 (防止驱动层因缺键报错)
        defaults = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'u': 0.0, 'v': 0.0, 'w': 0.0}
        
        # 深拷贝，避免修改原始引用
        safe_list = copy.deepcopy(path_list)
        
        for i, point in enumerate(safe_list):
            for key, default_val in defaults.items():
                # 1. 补全缺失的键
                if key not in point or point[key] is None:
                    point[key] = default_val
                
                # 2. 类型安全检查 (强制转 float)
                try:
                    point[key] = float(point[key])
                except (ValueError, TypeError):
                    logger.warning(f"[Motion] 清洗警告: 点位[{i}] '{key}' 数值异常，重置为 0.0")
                    point[key] = 0.0
                    
        return safe_list
    
    def _apply_driver_patch(self):
        """
        [Tanaka Patch] 在初始化时动态修复 ScaraDriver 的缺陷
        """
        if hasattr(self.scara, '_patched_by_motion_seq'):
            return

        import types
        
        def patched_rewriteDataList(driver_self, pos):
            # 强制 int 转换逻辑
            # 注意：这里的 pos 是毫米单位
            msg = "{\"dsID\":\"HCRemoteMonitor\",\"cmdType\":\"command\",\"cmdData\":[\"rewriteDataList\",\"" + str(pos["addr"]) + "\",\"6\",\"0\""
            msg += ",\"" + str(int(pos['x'] * 1000)) + "\""
            msg += ",\"" + str(int(pos['y'] * 1000)) + "\""
            msg += ",\"" + str(int(pos['z'] * 1000)) + "\""
            msg += ",\"" + str(int(pos['u'] * 1000)) + "\""
            msg += ",\"" + str(int(pos.get('v', 0) * 1000)) + "\""
            msg += ",\"" + str(int(pos.get('w', 0) * 1000)) + "\""
            msg += "]}"
            
            driver_self.rqueueRewriteDataList.queue.clear()
            driver_self.squeue.put(bytes(msg, encoding='utf8'))
            
            # 等待确认
            try:
                data = driver_self.rqueueRewriteDataList.get(timeout=driver_self.rTime)
                return True
            except Exception:
                return False

        # 应用补丁
        self.scara.rewriteDataList = types.MethodType(patched_rewriteDataList, self.scara)
        self.scara._patched_by_motion_seq = True
        logger.info("[Motion] 已应用 ScaraDriver 整数发送补丁。")
    
    def _monitor_arrival(self, target_p, tolerance, timeout):
        """
        [Helper] 闭环等待核心函数
        负责阻塞程序，直到机械臂到达目标位置或超时
        """
        try:
            start_t = time.time()
            # logger.info(f"[Monitor] 等待到达... Tol={tolerance}mm") # 调试可开启
            
            while time.time() - start_t < timeout:
                curr = self.current_pos 
                if not curr:
                    time.sleep(0.1)
                    continue
                
                # 数据完整性防御
                if 'x' not in target_p or 'x' not in curr:
                    # logger.warning(f"[Monitor] 数据缺失, 跳过本轮检测")
                    time.sleep(0.1)
                    continue

                # 1. 计算欧氏距离 (XYZ)
                dx = curr['x'] - target_p['x']
                dy = curr['y'] - target_p['y']
                dz = curr['z'] - target_p['z']
                dist = math.sqrt(dx*dx + dy*dy + dz*dz)
                
                # 2. 计算角度偏差 (U轴)
                du = abs(curr['u'] - target_p['u'])
                if du > 180: du = 360 - du

                # 3. 判定到达
                # 距离小于容差 且 角度偏差小于 5度
                if dist < tolerance and du < 5.0:
                    return True
                
                time.sleep(0.1) # 采样间隔
            
            # 如果循环结束还没返回True，说明超时了
            # 注意：dist 变量在这里可能未定义如果一次都没成功计算过，所以加个 try
            try:
                logger.error(f"[Monitor] 动作超时! 最终误差: {dist:.1f}mm")
            except:
                logger.error("[Monitor] 动作超时! 无法获取最终误差")
                
            return False
            
        except Exception as e:
            logger.critical(f"[Monitor] 监控过程发生崩溃: {e}", exc_info=True)
            return False
    def execute_gate_motion(self, target_pos, speed=50):
        """
        [算法] 门字型轨迹 (集成 视觉补丁 + 安全限位 + 差值平滑)
        """
        # --- [1] 视觉与安全补丁 ---
        if target_pos:
            final_pos = self._map_vision_to_robot(target_pos) # 映射 W -> U, 补全轴
        
        if not self._check_safety_limits(final_pos):
            logger.error(f"[Motion] 目标点触发安全限位报警: {final_pos}")
            return False
            
        current_pos = self.single_action.currentPos
        if not current_pos: return False

        # 获取安全高度
        safe_z = 1800
        if hasattr(self.cfg, 'get_safe_z_travel'):
            safe_z = self.cfg.get_safe_z_travel()

        logger.info(f"[Motion] 执行平滑轨迹: SafeZ={safe_z}")

        try:
            # 准备数据 (当前点 vs 目标点)
            
            # --- 步骤 A: 垂直抬升 (P0 -> P1) ---
            # P1: (Cur.X, Cur.Y, SafeZ, Cur.U...)
            p1 = copy.deepcopy(current_pos)
            p1['z'] = safe_z
            
            # 如果当前高度低于安全高度，先抬升
            if current_pos['z'] < safe_z:
                self.single_action.move_line(p1['x'], p1['y'], p1['z'], 
                                           p1.get('u',0), p1.get('v',0), p1.get('w',0))

            # --- 步骤 B: 水平平滑移动 (P1 -> P2) ---
            # P2: (Tgt.X, Tgt.Y, SafeZ, Tgt.U...)
            p2 = copy.deepcopy(final_pos)
            p2['z'] = safe_z # 保持在安全高度
            
            # [核心修改] 调用 _polar_interpolation 进行平滑插值
            # 这一段是长距离移动，使用插值防止抖动
            # 将 safe_z 传递给插值函数（虽然函数内部也会强制赋值，但保持一致）
            smooth_path = self._polar_interpolation(p1, p2, safe_z=safe_z)
            
            for pt in smooth_path:
                self.single_action.move_line(pt['x'], pt['y'], pt['z'], 
                                           pt['u'], pt['v'], pt['w'])
            
            # --- 步骤 C: 垂直下降 (P2 -> Target) ---
            # 下降通常需要精准，最后一步直接到位
            self.single_action.move_line(final_pos['x'], final_pos['y'], final_pos['z'], 
                                       final_pos['u'], final_pos['v'], final_pos['w'])
            
            time.sleep(0.1)
            return True
            
        except Exception as e:
            logger.error(f"[Motion] 轨迹执行异常: {e}")
            return False


    def _set_gripper_io(self, value):
        """
        [Helper] 封装 ScaraDriver 的 modifyOutput
        :param value: 1 (张开) 或 0 (闭合)
        """
        if not self.scara:
            logger.error("[Gripper] 缺少 SCARA 驱动，无法控制夹爪")
            return False
            
        # 构造驱动需要的字典参数
        # [注意] ScaraDriver.py 中存在拼写错误 "funtion"，必须保持一致
        io_params = {
            "borad": 0,      # 板卡号
            "point": 9,      # 端口号
            "funtion": value # ScaraDriver 里的键名是 funtion 不是 function
        }
        
        try:
            # 调用驱动发送指令
            if self.scara.modifyOutput(io_params):
                logger.info(f"[Gripper] IO 设置成功: 0.9 -> {value}")
                return True
            else:
                logger.error("[Gripper] IO 设置失败 (无响应)")
                return False
        except Exception as e:
            logger.error(f"[Gripper] IO 控制异常: {e}")
            return False

    def open_gripper(self):
        """[Action] 张开夹爪"""
        logger.info("[Gripper] 执行张开动作...")
        # 发送 1
        if self._set_gripper_io(1):
            time.sleep(0.5) # 等待气缸动作
            return True
        return False

    def close_gripper(self):
        """[Action] 闭合夹爪"""
        logger.info("[Gripper] 执行闭合动作...")
        # 发送 0
        if self._set_gripper_io(0):
            time.sleep(0.5) # 等待气缸动作
            return True
        return False
    def _execute_ptp_move(self, target_pos, speed=50):
        """
        [内部] 执行点到点移动 (PTP)
        直接调用 SetLink 的 action_psx2 (Type 8 自由路径)
        """
        # 确保传入的是列表
        path_list = [target_pos]
        # 生成指令
        instr = self.set_link.action_psx2(path_list)
        # 下发执行
        self.single_action.add_instructions(instr)
        # 等待完成
        return self.single_action.wait_until_idle()
    def _map_vision_to_robot(self, vision_data):
        """
        [Helper] 坐标映射
        修改：不再强制将 w 映射为 u，而是保留 w 轴数据，并补全其他轴
        """
        robot_pos = copy.deepcopy(vision_data)
        
        # 确保包含所有必要的轴，缺失补0.0
        for axis in ['x', 'y', 'z', 'u', 'v', 'w']:
            if axis not in robot_pos:
                robot_pos[axis] = 0.0
                
        return robot_pos

    # ==========================================================================
    # [新增] 专用捆扎工艺流程 (Dedicated Bundling Process)
    # ==========================================================================
    def execute_dedicated_bundling_sequence(self):
        """
        执行全自动捆扎流程 (14步法)
        核心逻辑: 
        1. 必须先在机外 (Prep) 执行进带 (Feed)。
        2. 然后移入机内 (Strap Pos) 执行捆扎 (Strap)。
        3. 抓取前必须解除阻挡器 (Stopper)。
        """
        logger.info(">>> [Motion] 启动专用捆扎工艺 (机外进带版)...")
        
        path = self.cfg.get_bundling_path_config()
        if not path:
            logger.error("[Motion] 未找到捆扎路径配置!")
            return False

        # 信号定义 (请与 PLC 地址表确认)
        SIG_STOPPER = 'stopper_ctrl'        # 阻挡器解除
        SIG_FEED    = 'feeding_strap_ctrl'  # 进带 (必须在机外)
        SIG_STRAP   = 'strapping_ctrl'      # 捆扎 (在机内)

        try:
            # --- 1. 初始准备 (高空) ---
            logger.info("[Step 1] 移动至高空准备位 -> 张开夹爪")
            if not self._execute_ptp_direct(path['start_high']): return False
            if not self.open_gripper(): return False

            # [Action] 解除阻挡器 (关键: 防止干涉)
            if not self._execute_handshake(SIG_STOPPER, desc="解除阻挡器"): return False

            # --- 2. 抓取 (下降) ---
            logger.info("[Step 2] 下降抓取 -> 闭合夹爪")
            if not self._execute_ptp_direct(path['pick']): return False
            if not self.close_gripper(): return False
            time.sleep(0.5) # 抓稳

            # --- 3. 提升至准备位 (机外 X=145) ---
            logger.info("[Step 3] 提升至准备位 (机外 X=145)")
            if not self._execute_ptp_direct(path['prep_w175']): return False

            # ========================== 右侧流程 ==========================
            # [Cycle 1] 机外进带 -> 移入 -> 捆扎 -> 移出
            if not self._execute_handshake(SIG_FEED, desc="[右1] 机外进带"): return False
            
            logger.info("[Step 4] 移入右捆扎位 1")
            if not self._execute_ptp_direct(path['right_1']): return False
            if not self._execute_handshake(SIG_STRAP, desc="[右1] 执行捆扎"): return False

            logger.info("[Step 5] 退回准备位 (机外 X=145)")
            if not self._execute_ptp_direct(path['prep_w175']): return False

            # [Cycle 2] 机外进带 -> 移入 -> 捆扎 -> 移出
            if not self._execute_handshake(SIG_FEED, desc="[右2] 机外进带"): return False

            logger.info("[Step 6] 移入右捆扎位 2")
            if not self._execute_ptp_direct(path['right_2']): return False
            if not self._execute_handshake(SIG_STRAP, desc="[右2] 执行捆扎"): return False

            logger.info("[Step 7] 退回准备位 (机外 X=145)")
            if not self._execute_ptp_direct(path['prep_w175']): return False

            # ========================== 换向流程 ==========================
            # --- 8. 高空旋转 ---
            logger.info("[Step 8] 上升并旋转 (W: 175 -> -5)")
            if not self._execute_ptp_direct(path['rotate_trans']): return False

            # --- 下降至左侧准备位 (机外) ---
            logger.info("[Step Pre-Left] 下降至左侧准备位")
            if not self._execute_ptp_direct(path['prep_w_neg5']): return False

            # ========================== 左侧流程 ==========================
            # [Cycle 3] 机外进带 -> 移入 -> 捆扎 -> 移出
            if not self._execute_handshake(SIG_FEED, desc="[左1] 机外进带"): return False

            logger.info("[Step 9] 移入左捆扎位 1")
            if not self._execute_ptp_direct(path['left_1']): return False
            if not self._execute_handshake(SIG_STRAP, desc="[左1] 执行捆扎"): return False

            logger.info("[Step 10] 退回准备位 (机外 X=145)")
            if not self._execute_ptp_direct(path['prep_w_neg5']): return False

            # [Cycle 4] 机外进带 -> 移入 -> 捆扎 -> 移出
            if not self._execute_handshake(SIG_FEED, desc="[左2] 机外进带"): return False

            logger.info("[Step 11] 移入左捆扎位 2")
            if not self._execute_ptp_direct(path['left_2']): return False
            if not self._execute_handshake(SIG_STRAP, desc="[左2] 执行捆扎"): return False

            logger.info("[Step 12] 退回准备位 (机外 X=145)")
            if not self._execute_ptp_direct(path['prep_w_neg5']): return False

            # ========================== 结束流程 ==========================
            # --- 13. 旋转复位 ---
            logger.info("[Step 13] 上升并复位旋转 (W: -5 -> 175)")
            if not self._execute_ptp_direct(path['rotate_reset']): return False

            # --- 14. 放置 ---
            logger.info("[Step 14] 放置布卷 -> 张开夹爪")
            if not self._execute_ptp_direct(path['place']): return False
            if not self.open_gripper(): return False
            
            # 回初始位
            if not self._execute_ptp_direct(path['start_high']): return False

            logger.info(">>> [Motion] 专用捆扎流程完成。")
            return True

        except Exception as e:
            logger.error(f"[Motion] 捆扎流程异常: {e}")
            return False

    def _execute_ptp_direct(self, target_pos):
        """
        [Helper] 绕过门型算法，直接执行 PTP 移动 (Type 8)
        """
        try:
            # 生成 Type 8 指令 (自由路径)
            instr = self.set_link.action_psx2([target_pos])
            # 下发并等待
            self.single_action.add_instructions(instr)
            return self.single_action.wait_until_idle()
        except Exception as e:
            logger.error(f"[PTP] 移动指令生成失败: {e}")
            return False

    def _execute_handshake(self, signal_name, timeout=10, desc=""):
        """
        [Helper] 执行 PLC 握手 (Trigger -> Wait -> Reset)
        """
        if not self.plc:
            logger.warning(f"[Sim] 模拟握手: {desc} ({signal_name})")
            time.sleep(0.5)
            return True

        logger.info(f"[IO] 握手: {desc} ({signal_name})...")
        try:
            # 1. Trigger
            self.plc.write_cmd(signal_name, 1)
            
            # 2. Wait
            start = time.time()
            success = False
            while time.time() - start < timeout:
                val = self.plc.get_signal(signal_name)
                # 假设 PLC 收到后将值改为 2 作为反馈，或者根据项目约定
                # 这里沿用通用逻辑：等待反馈位 (如果 signal_name 同时也是反馈读取位)
                # 实际项目中可能 Trigger 和 Feedback 是不同的地址，这里简化处理
                if val == 2: 
                    success = True
                    break
                time.sleep(0.2)
            
            # 3. Reset
            self.plc.write_cmd(signal_name, 0)
            
            if not success:
                logger.error(f"[IO] 握手超时: {desc}")
                return False
            return True
        except Exception as e:
            logger.error(f"[IO] 握手异常: {e}")
            return False

# ==========================================================================
    # Part 3: 业务动作原语 (Business Motion Primitives)
    # --------------------------------------------------------------------------
    # 说明: 
    #   这些函数是 ProcessExecutor 调用的高级接口。
    #   它们负责: 1. 从 L4 ConfigLoader 获取基准坐标
    #            2. 应用视觉偏移 (Vision Offset)
    #            3. 调用 execute_gate_motion 执行安全移动
    #   它们不包含: 气缸动作、传感器检测、PLC 握手 (这些由 ProcessExecutor 负责)
    # ==========================================================================

    def move_to_vision_point(self, point_key='pick_pipeline'):
        """
        [Primitive] 移动到视觉观测点 (拍照位)
        :param point_key: 'pick_pipeline' (流水线) 或 'place_buffer_pallet' (缓存/成品)
        """
        # 1. 从 L4 获取固定视觉点坐标
        # 对应 config_coords.yaml -> vision_points
        try:
            target_pos = self.cfg.get_vision_point(point_key)
            if not target_pos:
                logger.error(f"[Motion] 未找到视觉点配置: {point_key}")
                return False
            
            logger.info(f"[Navigator] 前往视觉观测点: {point_key}")
            # 使用门字型算法移动过去 (保证安全)
            return self.execute_gate_motion(target_pos)
        except Exception as e:
            logger.error(f"[Motion] 获取视觉点失败: {e}")
            return False

    def pick_from_pipeline_with_offset(self, vision_data=None):
        """
        [Primitive] 应用视觉补偿执行流水线抓取
        
        场景: 机械臂已在视觉点拍完照，现在去抓具体的布卷。
        逻辑: 基准点(或当前点) + 视觉偏移 -> 目标抓取点 -> 门字型移动
        
        :param vision_data: 视觉识别结果字典 {'x': 505.5, 'y': -200.1, ...}
                            如果为 None，则去默认抓取基准点。
        """
        # 1. 获取抓取基准点 (Pipeline Base Pick Point)
        # 对应 config_coords.yaml -> pipeline_area.pick_base_p3
        base_pos = self.cfg.get_pipeline_pick_base()
        
        if not base_pos:
            logger.error("[Motion] 无法获取流水线抓取基准点！")
            return False

        final_target = copy.deepcopy(base_pos)

        # 2. 应用视觉数据 (如果有)
        if vision_data:
            # 直接用没加偏移
            # 
            if 'x' in vision_data and 'y' in vision_data:
                final_target['x'] = vision_data['x']
                final_target['y'] = vision_data['y']
                final_target['u'] = vision_data.get('u', base_pos['u']) # 角度修正
                # Z轴通常由基准点决定 (抓取深度)，视觉也给了 Z
                final_target['z'] = base_pos['z'] 
                
            logger.info(f"[Navigator] 视觉修正目标: ({final_target['x']:.1f}, {final_target['y']:.1f})")
        else:
            logger.warning("[Navigator] 无视觉数据，使用默认基准点抓取！")

        # 3. 执行门字型动作 (从当前位置 -> 抓取点)
        return self.execute_gate_motion(final_target)

    def place_to_finished_pallet(self, pallet_id, row, col, layer):
        """
        [Primitive] 放置到成品托盘 (计算阵列坐标)
        :param pallet_id: 托盘号 (1-3)
        :param row, col, layer: 阵列索引
        """
        # 1. 调用 L4 核心算法计算目标坐标
        target_pos = self.cfg.calculate_pallet_pos(pallet_id, row, col, layer)
        
        if not target_pos:
            logger.error(f"[Motion] 成品托盘坐标计算失败: ID={pallet_id}, R{row}C{col}L{layer}")
            return False
            
        logger.info(f"[Navigator] 前往成品托盘: ID={pallet_id} (R{row}/C{col}/L{layer})")
        return self.execute_gate_motion(target_pos)

    def place_to_buffer(self, buffer_id, slot_index):
        """
        [Primitive] 放置到缓存区 (计算槽位坐标)
        :param buffer_id: 缓存托盘号 (1-3)
        :param slot_index: 槽位号 (1-4)
        """
        # 1. 调用 L4 计算缓存槽位坐标
        target_pos = self.cfg.calculate_buffer_pos(buffer_id, slot_index)
        
        if not target_pos:
            logger.error(f"[Motion] 缓存槽位坐标获取失败: Buffer={buffer_id}, Slot={slot_index}")
            return False
            
        logger.info(f"[Navigator] 前往缓存区: Buffer={buffer_id}, Slot={slot_index}")
        return self.execute_gate_motion(target_pos)

    # ==========================================================================
    # 工艺交互位置移动 (Process Positioning)
    # ==========================================================================


    def move_to_bundling_point(self, side, point_index):
        """
        [Primitive] 移动到捆扎作业点
        :param side: 'right' (右侧) 或 'left' (左侧)
        :param point_index: 1 或 2 (第几道捆扎)
        """
        # 构建 Key 字符串查询 L4 配置
        # 例如: 'bundling_station.right_side.pos_1'
        key_str = f"bundling_station.{side}_side.pos_{point_index}"
        
        target_pos = self.cfg.get_bundling_station(key_str)
        if not target_pos:
            logger.error(f"[Motion] 未找到捆扎点配置: {key_str}")
            return False
            
        logger.info(f"[Navigator] 移动至捆扎点: {side} - {point_index}")
        return self.execute_gate_motion(target_pos)

    def perform_turnaround(self):
        """
        [Primitive] 执行掉头动作 (U轴旋转)
        用于在左右侧捆扎之间切换姿态，防止线缆缠绕。
        """
        # 1. 获取当前位置
        current_p = self.current_pos
        
        # 2. 计算目标位置 (原地旋转 U+180 或 去指定安全点旋转)
        # 根据 config_coords.yaml -> bundling_station.rotation_trans
        target_p = copy.deepcopy(current_p)
        
        # 简单逻辑: 如果当前是 180度，转到 0度；反之亦然
        # 这里仅作示例，具体依据现场线缆情况
        target_p['u'] = (target_p['u'] + 180) % 360
        
        logger.info(f"[Navigator] 执行掉头动作: U {current_p['u']} -> {target_p['u']}")
        return self.execute_gate_motion(target_p)
