# -*- coding: utf-8 -*-
# ==============================================================================
# Module: ConfigLoader.py (Part 1 - Infrastructure)
# Project: 众鑫胚布自动化包装产线
# Layer: L4 Data Layer
# Author: Shinsuke Tanaka (CTO)
# Description: 
#   负责读取 config_coords.yaml 静态配置文件。
#   实现单例模式，确保配置全局唯一。
#   提供全局安全参数读取接口。
# ==============================================================================

import yaml
import os
import sys
import logging
import copy
import threading # 新增锁


# 配置日志 (跟随项目现有日志规范)
logging.basicConfig(level=logging.INFO, format='%(asctime)s - [ConfigLoader] - %(levelname)s - %(message)s')
logger = logging.getLogger(__name__)

class ConfigLoader:
    """
    L4 数据层配置管理器 (单例模式)
    职责：
    1. 加载 YAML 静态配置
    2. 提供 'Get' 接口访问静态点位
    3. 提供 'Calculate' 接口计算阵列/网格坐标
    """
    _instance = None
    _config_data = {}
    _is_loaded = False

# [新增] 线程锁，防止多线程同时改计数
    _lock = threading.Lock()
    
    # [新增] 缓存托盘计数器 (Key: BufferID, Value: 当前布卷数量)
    # 假设有3个缓存位，初始都是0
    _buffer_counts = {1: 0, 2: 0, 3: 0}
    # [新增] 缓存位最大容量
    _BUFFER_CAPACITY = 4 

    def __new__(cls, *args, **kwargs):
        """单例模式实现：确保全局只有一个配置加载器实例"""
        if cls._instance is None:
            cls._instance = super(ConfigLoader, cls).__new__(cls)
        return cls._instance

    def __init__(self):
        """初始化：仅在首次创建时加载文件"""
        if not self._is_loaded:
            self._load_config()
            self._is_loaded = True

    def _load_config(self):
        """
        加载 config_coords.yaml 文件
        自动搜索当前目录及父目录
        """
        # 1. 确定文件路径
        base_dir = os.path.dirname(os.path.abspath(__file__))
        file_name = 'config_coords.yaml'
        config_path = os.path.join(base_dir, file_name)

        # 2. 尝试读取
        if not os.path.exists(config_path):
            logger.error(f"严重错误: 配置文件未找到! 路径: {config_path}")
            # 尝试向上查找一级 (兼容调试环境)
            parent_dir = os.path.dirname(base_dir)
            config_path = os.path.join(parent_dir, file_name)
            if not os.path.exists(config_path):
                logger.critical(f"无法定位配置文件 {file_name}，系统无法启动。")
                sys.exit(1)

        try:
            with open(config_path, 'r', encoding='utf-8') as f:
                self._config_data = yaml.safe_load(f)
            logger.info(f"配置加载成功: {config_path}")
            # 简单校验关键字段
            if 'global_safety' not in self._config_data:
                logger.warning("配置文件缺少 'global_safety' 字段，可能导致运行风险！")
        except Exception as e:
            logger.critical(f"解析 YAML 文件失败: {e}")
            sys.exit(1)

    # ==========================================================================
    # 1. 全局与安全参数接口 (Global & Safety)
    # ==========================================================================
    
    def get_global_safety(self):
        """获取全局安全配置 (Safe Z, Home Pos)"""
        return self._config_data.get('global_safety', {})

    def get_safe_z_travel(self):
        """快捷获取: 水平移动安全高度"""
        return self._config_data.get('global_safety', {}).get('safe_z_travel', 450)

    def get_safe_z_interact(self):
        """快捷获取: 设备交互安全高度"""
        return self._config_data.get('global_safety', {}).get('safe_z_interact', 550)

    def get_home_pos(self):
        """获取机械臂 HOME 点"""
        return self._config_data.get('global_safety', {}).get('home_pos', None)

    def get_tool_frame(self, tool_key='gripper_main'):
        """
        获取工具坐标定义
        :param tool_key: 'gripper_main' (默认)
        """
        tools = self._config_data.get('tool_frames', {})
        return tools.get(tool_key, None)
    def get_bundling_path_config(self):
        """
        返回定点捆扎流程的严格坐标序列
        逻辑: 必须在 X=145 (机外) 进带，然后进入 X=190 (机内) 捆扎
        """
        path = {
            # 1. 初始高空准备位
            'start_high':     {'x': 248, 'y': -2225, 'z': 1620, 'u': 179, 'v': 0.5, 'w': 175, 'gripper': 0},
            
            # 2. 抓取位 (低空)
            'pick':           {'x': 145, 'y': -2658, 'z': 614,  'u': 179, 'v': 0.5, 'w': 175, 'gripper': 1},
            
            # 3,5,7. 捆扎准备位 (通用退回点，机器外 X=145, Z=732)
            'prep_w175':      {'x': 145, 'y': -2658, 'z': 732,  'u': 179, 'v': 0.5, 'w': 175, 'gripper': 1},
            
            # 4. 右捆扎位 1 (机器内 X=190)
            'right_1':        {'x': 190, 'y': -2435, 'z': 732,  'u': 179, 'v': 0.5, 'w': 175, 'gripper': 1},
            
            # 6. 右捆扎位 2 (机器内 X=190)
            'right_2':        {'x': 190, 'y': -2388, 'z': 732,  'u': 179, 'v': 0.5, 'w': 175, 'gripper': 1},
            
            # 8. 旋转位 (高空掉头)
            'rotate_trans':   {'x': 248, 'y': -2225, 'z': 1620, 'u': 179, 'v': 0.5, 'w': -5,  'gripper': 1},
            
            # 10,12. 左侧准备位 (机器外 X=145, Z=732, W=-5)
            'prep_w_neg5':    {'x': 145, 'y': -2658, 'z': 732,  'u': 179, 'v': 0.5, 'w': -5,  'gripper': 1},
            
            # 9. 左捆扎位 1 (机器内 X=190)
            'left_1':         {'x': 190, 'y': -2435, 'z': 732,  'u': 179, 'v': 0.5, 'w': -5,  'gripper': 1},
            
            # 11. 左捆扎位 2 (机器内 X=190)
            'left_2':         {'x': 190, 'y': -2388, 'z': 732,  'u': 179, 'v': 0.5, 'w': -5,  'gripper': 1},
            
            # 13. 旋转复位 (高空)
            'rotate_reset':   {'x': 248, 'y': -2225, 'z': 1620, 'u': 179, 'v': 0.5, 'w': 175, 'gripper': 1},
            
            # 14. 放置位
            'place':          {'x': 145, 'y': -2658, 'z': 614,  'u': 179, 'v': 0.5, 'w': 175, 'gripper': 0}
        }
        return path
 # --------------------------------------------------------------------------
# (End of Part 1) - 请接续 Part 2 代码
# --------------------------------------------------------------------------

# ==========================================================================
# 2. 视觉与交互点接口 (Vision & Interaction)
# ==========================================================================
    
    def get_vision_point(self, name):
        """
        获取视觉观测点
        :param name: 'pick_pipeline' 或 'place_buffer_pallet'
        :return: 坐标字典
        """
        return self._config_data.get('vision_points', {}).get(name)

    def get_pipeline_point(self, name):
        """
        获取流水线相关点位 (如 transition_p1, pick_base_p3)
        """
        return self._config_data.get('pipeline_area', {}).get(name)

    def get_bundling_station(self, key):
        """
        获取捆扎机相关点位
        :param key: 支持点分路径, 如 'right_side.pos_1' 或 'approach_pos'
        :return: 坐标字典
        """
        data = self._config_data.get('bundling_station', {})
        
        # 支持简单的点分路径访问 (nested key access)
        if '.' in key:
            parts = key.split('.')
            for part in parts:
                data = data.get(part, {})
                if data is None: return None
            return data
            
        return data.get(key)

    # ==========================================================================
    # [新增] 捆扎机专用语义接口 (Bundling Specific Accessors)
    # 对应 YAML: bundling_station (6点位 + 高空掉头)
    # 目的: 封装 Key 拼接逻辑，让 ProcessExecutor 调用时不容易写错字符串
    # ==========================================================================

    def get_bundling_turnaround_point(self):
        """
        获取高空掉头极限安全点 (Z=550, U=0)
        对应 YAML: turnaround_high_z
        """
        # 复用已有的 get_bundling_station 通用接口
        # 该点位必须保证 Z 轴足够高，防止带料旋转时撞机
        return self.get_bundling_station('turnaround_high_z')

    def get_bundling_approach_pos(self, side):
        """
        获取捆扎机准备位 (进出关口)
        :param side: 'right' (对应 approach_pos_right) 或 'left' (对应 approach_pos_left)
        :return: 坐标字典
        """
        # 自动拼接 Key: approach_pos_right / approach_pos_left
        # 确保 side 参数是 'right' 或 'left'
        if side not in ['right', 'left']:
            logger.error(f"[Config] 捆扎侧参数错误: {side}")
            return None
            
        key = f"approach_pos_{side}"
        return self.get_bundling_station(key)

    def get_bundling_work_pos(self, side, index):
        """
        获取具体的捆扎作业点
        :param side: 'right' 或 'left'
        :param index: 1 或 2 (第几道捆扎)
        :return: 坐标字典
        """
        # 自动拼接 Key: right_side.pos_1 / left_side.pos_2
        # 注意: YAML 中第一层是 right_side / left_side
        key = f"{side}_side.pos_{index}"
        return self.get_bundling_station(key)

    def get_bundling_exit_pos(self):
        """
        获取捆扎完成后的离开点 (Exit Pos)
        对应 YAML: exit_pos
        """
        return self.get_bundling_station('exit_pos')
    # ==========================================================================
    # 3. 核心解算引擎: 成品码垛计算 (Finished Pallet Calculation)
    # 对应 YAML: finished_pallet_system
    # 逻辑: Target = Station_Base + (Col * Pitch_X) + (Row * Pitch_Y) + (Layer * Pitch_Z)
    # ==========================================================================
    
    def calculate_pallet_pos(self, pallet_id, row, col, layer):
        """
        计算成品托盘上具体布卷的物理坐标
        :param pallet_id: 托盘号 (1, 2, 3)
        :param row: 行索引 (0-based)
        :param col: 列索引 (0-based)
        :param layer: 层索引 (0-based)
        :return: {'x':.., 'y':.., 'z':.., 'u':.., 'v':.., 'w':..} or None
        """
        # 1. 获取系统配置
        system_cfg = self._config_data.get('finished_pallet_system', {})
        if not system_cfg:
            logger.error("[Config] 严重缺失: finished_pallet_system 未定义")
            return None

        # 2. 获取基准工位 (Station Base)
        # 对应 YAML: stations -> id_1 / id_2 / id_3
        station_key = f"id_{pallet_id}"
        station_data = system_cfg.get('stations', {}).get(station_key)
        
        if not station_data:
            logger.error(f"[Config] 请求的成品托盘 ID={pallet_id} 不存在")
            return None
            
        if not station_data.get('enabled', False):
            logger.warning(f"[Config] 成品托盘 ID={pallet_id} 已禁用")
            return None

        base = station_data['base_point']

        # 3. 获取布局参数 (Grid Layout)
        layout = system_cfg.get('grid_layout', {})
        pitch_x = layout.get('pitch_x', 152)
        pitch_y = layout.get('pitch_y', 152)
        pitch_z = layout.get('pitch_z', 300)

        # 4. 计算偏移量 (Offset)
        # 假设: X/Y/Z 正向增加。若现场方向相反，需在此处改为 -= 
        offset_x = float(col) * pitch_x
        offset_y = float(row) * pitch_y
        offset_z = float(layer) * pitch_z

        # 5. 合成最终坐标 (Deep Copy 防止修改原配置缓存)
        target_pos = copy.deepcopy(base)
        target_pos['x'] += offset_x
        target_pos['y'] += offset_y
        target_pos['z'] += offset_z
        
        # 附加元数据便于调试
        target_pos['_desc'] = f"Pallet-{pallet_id}_L{layer}_R{row}_C{col}"
        
        return target_pos
    



    # ==========================================================================
    # 4. 核心解算引擎: 缓存区计算 (Buffer Calculation)
    # 对应 YAML: buffer_system
    # 逻辑: Target = Station_Base + (Slot_Index * Pitch)
    # ==========================================================================

    def calculate_buffer_pos(self, buffer_id, slot_index):
        """
        计算缓存托盘槽位的物理坐标
        :param buffer_id: 缓存托盘号 (1, 2, 3)
        :param slot_index: 槽位号 (1-4) 注意: 输入通常是1-based
        :return: 坐标字典
        """
        # 1. 获取配置
        system_cfg = self._config_data.get('buffer_system', {})
        
        # 2. 获取基准工位
        station_key = f"id_{buffer_id}"
        station_data = system_cfg.get('stations', {}).get(station_key)
        
        if not station_data:
            logger.error(f"[Config] 缓存托盘 ID={buffer_id} 不存在")
            return None

        if not station_data.get('enabled', False):
            logger.warning(f"[Config] 缓存托盘 ID={buffer_id} 已禁用")
            return None

        base = station_data['base_point']

        # 3. 获取布局参数
        layout = system_cfg.get('slot_layout', {})
        pitch_y = layout.get('pitch_y', 200)
        
        # 4. 计算偏移 (Slot 1 是基准，Slot 2 偏移 1个pitch)
        # slot_index 输入为 1~4，转换为 0~3 索引
        idx = max(0, slot_index - 1)
        offset_y = idx * pitch_y

        # 5. 合成坐标
        target_pos = copy.deepcopy(base)
        target_pos['y'] += offset_y
        
        target_pos['_desc'] = f"Buffer-{buffer_id}_Slot-{slot_index}"
        
        return target_pos
    def get_next_buffer_slot(self, buffer_id, mode):
        """
        计算 LH(入库) 或 HC(出库) 的目标槽位
        :param buffer_id: 缓存托盘号
        :param mode: 'LH' (入库/放) 或 'HC' (出库/取)
        :return: 槽位号 (1-4) 或 None (满/空)
        """
        buffer_id = int(buffer_id)
        with self._lock:
            count = self._buffer_counts.get(buffer_id, 0)
            
            if mode == 'LH': # 入库
                if count >= self._BUFFER_CAPACITY:
                    logger.warning(f"缓存 {buffer_id} 已满 ({count})，无法放入")
                    return None
                # 放入下一个位置 (例如当前0个，放第1个)
                return count + 1
            
            elif mode == 'HC': # 出库
                if count <= 0:
                    logger.warning(f"缓存 {buffer_id} 已空，无法取出")
                    return None
                # 取出当前最后一个 (例如当前1个，取第1个)
                return count
        return None

    def update_buffer_count(self, buffer_id, change):
        """
        [修改] 支持字符串 ID
        """
        bid = str(buffer_id)

        with self._lock:
            old_val = self._buffer_counts.get(bid, 0)
            new_val = old_val + change
            
            # 边界保护
            if new_val < 0: new_val = 0
            if new_val > self._BUFFER_CAPACITY: new_val = self._BUFFER_CAPACITY
            
            self._buffer_counts[bid] = new_val
            # 调试日志 (可选)
            # logging.info(f"[Memory] 缓存#{bid} 更新: {old_val} -> {new_val}")

# ==========================================================================
    # 5. 高级配置接口 (Offsets & Configs)
    # ==========================================================================

    def get_vision_config(self, key=None):
        """
        获取视觉配置 (如标定矩阵、缩放比例)
        对应 YAML: vision_config
        """
        cfg = self._config_data.get('vision_config', {})
        if key:
            return cfg.get(key)
        return cfg

    def get_motion_config(self, key=None):
        """
        获取运动规划参数 (如过渡点半径、平滑度)
        对应 YAML: motion_planning_config
        """
        cfg = self._config_data.get('motion_planning_config', {})
        if key:
            return cfg.get(key)
        return cfg

    def get_system_offset(self, key):
        """
        获取系统级偏移量 (如推入补偿、夹爪角度修正)
        对应 YAML: system_offsets
        :param key: 例如 'gripper_angle_bias' 或 'push_depth_compensation'
        :return: float value (default 0.0)
        """
        return self._config_data.get('system_offsets', {}).get(key, 0.0)
    

    def get_safe_z_travel(self):
        """获取水平安全移动高度"""
        return self._config_data.get('global_safety', {}).get('safe_z_travel', 1800)

    def get_min_z_limit(self):
        """[新增] 获取 Z 轴最低工作限位"""
        # 默认为 350，以防配置文件中缺失
        return self._config_data.get('global_safety', {}).get('min_z_limit', 350.0)


# ==============================================================================
# 单元测试 (Unit Test) - 仅当直接运行此文件时执行
# 作用: 验证 ConfigLoader 能否正确读取 YAML 并计算出合理的坐标
# ==============================================================================
if __name__ == "__main__":
    print("=== ConfigLoader L4 数据层单元测试开始 ===")
    
    # 1. 初始化 (测试单例模式与文件加载)
    try:
        loader = ConfigLoader()
        print("[Init] ConfigLoader 初始化成功")
    except Exception as e:
        print(f"[Init] 致命错误: {e}")
        sys.exit(1)
    
    # 2. 测试全局参数
    safe_z = loader.get_safe_z_travel()
    print(f"[Global] 水平安全高度 (Safe Z): {safe_z}")
    
    # 3. 测试捆扎机点位 (嵌套Key访问测试)
    # 尝试获取 'bundling_station.right_side.pos_1'
    bundle_pos = loader.get_bundling_station('right_side.pos_1')
    if bundle_pos:
        print(f"[Bundling] 右侧捆扎点1: {bundle_pos}")
    else:
        print("[Bundling] 警告: 未找到右侧捆扎点配置")

    # 4. 测试成品托盘计算 (核心逻辑测试)
    # 场景: 1号托盘, 第1层(layer=0), 第1行(row=0), 第2列(col=1)
    print("\n--- [核心] 成品托盘坐标计算测试 ---")
    pallet_test = loader.calculate_pallet_pos(pallet_id=1, row=0, col=1, layer=0)
    if pallet_test:
        print(f"[Pallet Calc] 1号托盘 (R0, C1, L0): {pallet_test}")
        # 验证逻辑: X 坐标应该等于 基准点X + Pitch_X (152.0)
        # 假设基准是 800.0, 结果应为 952.0
    else:
        print("[Pallet Calc] 计算失败")
    
    # 5. 测试缓存区计算
    print("\n--- [核心] 缓存托盘坐标计算测试 ---")
    # 场景: 2号缓存托盘, 第2个槽位
    buffer_test = loader.calculate_buffer_pos(buffer_id=2, slot_index=2)
    if buffer_test:
        print(f"[Buffer Calc] 2号缓存 (Slot 2): {buffer_test}")
    else:
        print("[Buffer Calc] 计算失败")
    
    # 6. 测试高级偏移量
    cam_offset = loader.get_vision_config('camera_mount_offset_w')
    print(f"\n[Offset] 相机安装角度修正: {cam_offset}")
    
    push_comp = loader.get_system_offset('push_depth_compensation')
    print(f"[Offset] 推入动作补偿值: {push_comp}")

    print("\n=== 测试结束: L4 数据层验证完毕 ===")