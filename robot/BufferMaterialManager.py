# -*- coding: utf-8 -*-
"""
缓存托盘物料管理 (Buffer Material Manager)

功能:
  - 记录缓存托盘 4 个槽位的物料分布，每个槽位深度 105cm(1050mm)
  - 槽位容量按胚布直径动态计算: 剩余空间 = 1050mm - 已放各卷直径之和
    （直径30cm最多放3根: 1050/300=3.5→3；直径25cm可放4根: 1050/250=4.2→4）
  - 每根胚布记录: 物料ID、布卷直径(mm)、入库时间
  - 数据持久化到 buffer_material.json（UTF-8，可直接打开查看每个槽位的物料分布）
  - 入库/出库由 FabricPackagingBusiness 的 L_H(放入)/H_C(取走)/H_H(槽位间搬运) 自动调用

手动查看分布:
  python BufferMaterialManager.py
"""
import os
import json
import threading
from datetime import datetime


class BufferMaterialManager:
    """缓存托盘槽位物料管理器（文件持久化，线程安全，所有方法不抛异常）"""

    def __init__(self, file_path=None, max_slots=4, slot_depth_mm=1050, min_usable_mm=230):
        """
        :param file_path: 持久化文件路径，默认为脚本同目录下 buffer_material.json
        :param max_slots: 槽位数量（默认4个槽位）
        :param slot_depth_mm: 单个槽位可放深度（默认1050mm = 105cm）
        :param min_usable_mm: 最小可用空间阈值（默认230mm = 23cm），所有槽位剩余
                              空间低于该值视为托盘无可用放置空间
        """
        self.max_slots = max_slots
        self.slot_depth_mm = slot_depth_mm
        self.min_usable_mm = min_usable_mm
        self.lock = threading.Lock()
        if file_path is None:
            file_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'buffer_material.json')
        self.file_path = file_path
        self._data = self._load()

    # ------------------------------------------------------------------
    # 内部方法
    # ------------------------------------------------------------------
    def _default_data(self):
        return {
            "更新时间": "",
            "托盘编号": "",
            "槽位": {str(i + 1): {"数量": 0, "深度mm": self.slot_depth_mm, "物料": []}
                     for i in range(self.max_slots)}
        }

    def _load(self):
        """从文件加载，文件不存在/损坏时返回默认结构（缺槽自动补齐）"""
        try:
            with open(self.file_path, 'r', encoding='utf-8') as f:
                data = json.load(f)
            slots = data.get("槽位", {})
            for i in range(self.max_slots):
                slots.setdefault(str(i + 1), {"数量": 0, "深度mm": self.slot_depth_mm, "物料": []})
            data["槽位"] = slots
            return data
        except Exception:
            return self._default_data()

    def _save(self):
        """写回文件（UTF-8 缩进格式，可直接打开查看）"""
        try:
            self._data["更新时间"] = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
            with open(self.file_path, 'w', encoding='utf-8') as f:
                json.dump(self._data, f, ensure_ascii=False, indent=2)
            return True
        except Exception:
            return False

    def _rolls(self, slot):
        return self._data["槽位"].get(str(int(slot)), {}).get("物料", [])

    # ------------------------------------------------------------------
    # 业务接口
    # ------------------------------------------------------------------
    def set_tray_number(self, number):
        """记录托盘编号（来自RCS地址中的number字段，如 tp2）"""
        try:
            with self.lock:
                self._data["托盘编号"] = number or ""
                return self._save()
        except Exception:
            return False

    def slot_remaining(self, slot):
        """查询槽位剩余可放空间(mm) = 槽深 - 已放各卷直径之和"""
        try:
            used = sum(float(r.get("直径mm", 0) or 0) for r in self._rolls(slot))
            return self.slot_depth_mm - used
        except Exception:
            return 0

    def can_fit(self, slot, diameter):
        """判断指定直径(mm)的胚布能否放入槽位（剩余空间 >= 直径）"""
        try:
            if not diameter or diameter <= 0:
                return True  # 直径未知时不做空间判定
            return self.slot_remaining(slot) >= float(diameter)
        except Exception:
            return False

    def find_slot_with_space(self, diameter, preferred=1, exclude=None):
        """
        按剩余空间寻找能放下该直径胚布的槽位
        :param diameter: 胚布直径(mm)
        :param preferred: 优先槽位
        :param exclude: 需要排除的槽位（int 或 list/set，如源槽位、已试过满的槽位）
        :return: 槽位号(1~4)；找不到返回 None
        """
        try:
            if exclude is None:
                excl = set()
            elif isinstance(exclude, (list, set, tuple)):
                excl = {int(x) for x in exclude}
            else:
                excl = {int(exclude)}
            order = [int(preferred)] + [s for s in range(1, self.max_slots + 1) if s != int(preferred)]
            for s in order:
                if s in excl:
                    continue
                if self.can_fit(s, diameter):
                    return s
        except Exception:
            pass
        return None

    def top_roll(self, slot):
        """
        查询槽位最上方的胚布（最后放入的）
        :return: 物料信息 dict；槽位为空返回 None
        """
        try:
            rolls = self._rolls(slot)
            return rolls[-1] if rolls else None
        except Exception:
            return None

    def all_remaining_below_min(self):
        """所有槽位剩余空间是否都低于最小可用阈值(23cm)（托盘无可用放置空间）"""
        try:
            return all(self.slot_remaining(s) < self.min_usable_mm for s in range(1, self.max_slots + 1))
        except Exception:
            return False

    def add_roll(self, slot, material_id="", diameter=None):
        """
        向指定槽位入库一根胚布（自动校验剩余空间是否放得下）
        :param slot: 槽位号 1~4
        :param material_id: 物料ID（来自RCS任务 act_parameter.materialID）
        :param diameter: 布卷直径(mm)，来自视觉识别
        :return: True=成功; False=失败（槽位不存在/剩余空间不足/文件写入失败）
        """
        try:
            key = str(int(slot))
            with self.lock:
                slot_data = self._data["槽位"].get(key)
                if slot_data is None:
                    return False
                if diameter and float(diameter) > 0:
                    used = sum(float(r.get("直径mm", 0) or 0) for r in slot_data["物料"])
                    if self.slot_depth_mm - used < float(diameter):
                        return False  # 剩余空间放不下
                slot_data["物料"].append({
                    "物料ID": material_id or "",
                    "直径mm": round(float(diameter), 1) if diameter is not None else 0,
                    "入库时间": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
                })
                slot_data["数量"] = len(slot_data["物料"])
                return self._save()
        except Exception:
            return False

    def remove_roll(self, slot):
        """
        从指定槽位出库一根胚布（后放先取/栈顶）
        :return: 出库的物料信息 dict；槽位为空返回 None
        """
        try:
            key = str(int(slot))
            with self.lock:
                slot_data = self._data["槽位"].get(key)
                if not slot_data or slot_data["数量"] <= 0:
                    return None
                roll = slot_data["物料"].pop()
                slot_data["数量"] = len(slot_data["物料"])
                self._save()
                return roll
        except Exception:
            return None

    def get_slot_count(self, slot):
        """查询槽位当前根数"""
        try:
            return self._data["槽位"].get(str(int(slot)), {}).get("数量", 0)
        except Exception:
            return 0

    def get_status(self):
        """返回完整分布数据 dict"""
        return self._data

    def display(self):
        """生成可读的物料分布文本（用于日志打印）"""
        try:
            lines = ["===== 缓存托盘物料分布 ====="]
            lines.append(f"托盘编号: {self._data.get('托盘编号', '')}  更新时间: {self._data.get('更新时间', '')}")
            for i in range(self.max_slots):
                key = str(i + 1)
                rolls = self._rolls(key)
                remaining = self.slot_remaining(key)
                remaining_str = int(remaining) if float(remaining).is_integer() else round(remaining, 1)
                if rolls:
                    detail = "; ".join(
                        f"[{r.get('物料ID', '')} 直径{r.get('直径mm', 0)}mm {r.get('入库时间', '')}]"
                        for r in rolls
                    )
                    lines.append(f"槽位{key}: {len(rolls)}根 剩余{remaining_str}/{self.slot_depth_mm}mm  {detail}")
                else:
                    lines.append(f"槽位{key}: 空 剩余{remaining_str}/{self.slot_depth_mm}mm")
            return "\n".join(lines)
        except Exception:
            return "缓存托盘物料分布读取失败"


if __name__ == "__main__":
    mgr = BufferMaterialManager()
    print(mgr.display())
    print(f"\n分布数据文件: {mgr.file_path}")
