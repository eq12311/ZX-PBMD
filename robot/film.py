from pymodbus.client import ModbusTcpClient
from pymodbus.exceptions import ModbusException
import time

# -------------------------- 配置卷膜机Modbus TCP参数 --------------------------
MODBUS_IP = "192.168.10.11"  # 通讯地址
MODBUS_PORT = 502            # 端口
CLIENT_TIMEOUT = 3           # 通讯超时时间(秒)
READ_INTERVAL = 0.5          # 非高频读取间隔(秒)，避免频繁通讯
# 地址映射（与文档完全对应）
ADDR_ALLOW_FEED = 0          # 允许进料
ADDR_FILM_FINISH = 1         # 套膜完成
ADDR_RELEASE_ROTATE = 2      # 解除下料旋转
ADDR_STOPPER_UP = 3          # 阻挡器上升
ADDR_FILM_RESET = 4          # 套膜回位
ADDR_FEED_TRIGGER = 5        # 进料触发
ADDR_TRIGGER_ROTATE = 6      # 触发下料旋转
ADDR_STOPPER_DOWN = 7        # 阻挡器下降
ADDR_BLANK_HAVE_MAT = 8      # 下料有料状态
ADDR_UP_LACK_FILM = 9        # 上缺膜
ADDR_DOWN_LACK_FILM = 10     # 下缺膜
ADDR_EMERGENCY_STOP = 11     # 急停提示
ADDR_BLANK_TIMEOUT = 12      # 下料超时报警
ADDR_DIAMETER_CONFIRM = 13   # 直径确认
ADDR_HAND_AUTO = 14          # 手自动
ADDR_SEND_DIAMETER = 50      # 下发直径
ADDR_AUTO_FEED_START = 4156  # 自动上料台启动进料

# 直径对应值（文档定义：1=300,2=250,3=200,4=150,5=100）
DIAMETER_MAP = {
    1: 300,
    2: 250,
    3: 200,
    4: 150,
    5: 100
}

class FilmWinderModbus:
    def __init__(self, ip, port, timeout):
        """初始化Modbus客户端"""
        self.client = ModbusTcpClient(ip, port=port, timeout=timeout)
        self.connected = False

    def connect(self):
        """连接卷膜机Modbus服务器"""
        try:
            self.connected = self.client.connect()
            if self.connected:
                # 使用实例的IP和端口，而不是全局变量
                print(f"成功连接卷膜机：{self.client.host}:{self.client.port}")
            else:
                print("连接卷膜机失败，请检查网络/设备地址")
            return self.connected
        except Exception as e:
            print(f"连接异常：{str(e)}")
            return False

    def read_register(self, addr, quantity=1):
        """
        读取保持寄存器（单个/多个）
        :param addr: 起始地址
        :param quantity: 读取数量
        :return: 读取值（单个值/列表），失败返回None
        """
        if not self.connected:
            print("未连接Modbus，读取失败")
            return None
        try:
            # 读取保持寄存器（Modbus功能码03）
            response = self.client.read_holding_registers(address=addr, count=quantity, unit=1)
            if isinstance(response, ModbusException):
                print(f"读取地址{addr}失败：{response}")
                return None
            # 返回单个值/列表
            return response.registers[0] if quantity == 1 else response.registers
        except Exception as e:
            print(f"读取地址{addr}异常：{str(e)}")
            return None

    def write_register(self, addr, value):
        """
        写入保持寄存器（单个值）
        :param addr: 目标地址
        :param value: 写入值（整数）
        :return: 成功True/失败False
        """
        if not self.connected:
            print("未连接Modbus，写入失败")
            return False
        try:
            # 写入单个寄存器（Modbus功能码06）
            response = self.client.write_register(address=addr, value=value, unit=1)
            if isinstance(response, ModbusException):
                print(f"写入地址{addr}({value})失败：{response}")
                return False
            return True
        except Exception as e:
            print(f"写入地址{addr}({value})异常：{str(e)}")
            return False

    def check_allow_feed(self, diameter_code=3):
        """检测允许进料状态（地址0），非正常则自动配置直径恢复
        :param diameter_code: 直径代码（1=300, 2=250, 3=200, 4=150, 5=100）
        """
        print("===== 检测允许进料状态（地址0） =====")
        allow_feed = self.read_register(ADDR_ALLOW_FEED)
        if allow_feed is None:
            return False
        # 正常状态：地址0为允许进料（文档：常闭允许，常开不允许）
        if allow_feed == 0:  # 适配常闭逻辑，可根据实际设备微调0/1
            print("地址0：允许进料，状态正常")
            return True
        else:
            print("地址0：不允许进料，开始配置直径恢复...")
            # 步骤1：读取直径确认地址13
            dia_confirm = self.read_register(ADDR_DIAMETER_CONFIRM)
            if dia_confirm is None:
                return False
            # 步骤2：地址13=1，直接写地址50为指定直径代码
            if dia_confirm == 1:
                print(f"地址13值为{dia_confirm}，直接写入地址50={diameter_code}（{DIAMETER_MAP[diameter_code]}mm）")
                self.write_register(ADDR_SEND_DIAMETER, diameter_code)
            # 步骤3：地址13=0，先确认地址1，再写地址50为指定直径代码
            else:
                print(f"地址13值为{dia_confirm}，先确认地址1（套膜完成）")
                self.read_register(ADDR_FILM_FINISH)  # 仅确认，不判断值
                print(f"写入地址50={diameter_code}（对应{DIAMETER_MAP[diameter_code]}mm）")
                self.write_register(ADDR_SEND_DIAMETER, diameter_code)
            # 步骤4：再次检测地址0，确认恢复
            time.sleep(READ_INTERVAL)
            allow_feed_new = self.read_register(ADDR_ALLOW_FEED)
            if allow_feed_new == 0:
                print("地址0已恢复：允许进料")
                return True
            else:
                print("地址0配置后仍未恢复允许进料，请检查设备")
                return False

    def trigger_feed(self):
        """触发进料流程：地址5置1 + 启动自动上料台（4156）"""
        print("\n===== 开始触发进料流程 =====")
        # 步骤1：进料触发地址5置1（给0.5秒，文档要求）
        print("地址5（进料触发）置1，保持0.5秒")
        self.write_register(ADDR_FEED_TRIGGER, 1)
        time.sleep(0.5)
        self.write_register(ADDR_FEED_TRIGGER, 0)  # 置0复位
        # 步骤2：启动自动上料台（地址4156置1，全自动流程启动）
        print("地址4156（自动上料台）置1，启动全自动卷膜流程")
        self.write_register(ADDR_AUTO_FEED_START, 1)
        return True

    def wait_process_finish(self):
        """等待流程结束：循环读取地址8（下料有料），有料则套膜机回位"""
        print("\n===== 等待卷膜流程完成，监控下料有料状态（地址8） =====")
        while True:
            have_mat = self.read_register(ADDR_BLANK_HAVE_MAT)
            if have_mat is None:
                time.sleep(READ_INTERVAL)
                continue
            # 文档：地址8常闭有料（0=有料，1=无料），可根据实际设备微调
            if have_mat == 0:
                print("地址8检测到下料有料，流程完成，套膜机回归原位（地址4置1）")
                self.write_register(ADDR_FILM_RESET, 1)
                time.sleep(0.5)
                self.write_register(ADDR_FILM_RESET, 0)  # 复位
                break
            # 非高频循环，避免占用通讯
            time.sleep(READ_INTERVAL)
    def control_stopper_up(self):
        """控制阻挡器上升（地址3置1）"""
        print("\n===== 控制阻挡器上升 ======")
        print("地址3（阻挡器上升）置1，保持0.5秒")
        self.write_register(ADDR_STOPPER_UP, 1)
        time.sleep(0.5)
        self.write_register(ADDR_STOPPER_UP, 0)  # 置0复位
        print("阻挡器上升指令已发送")
        return True

    def control_stopper_down(self):
        """控制阻挡器下降（地址7置1）"""
        print("\n===== 控制阻挡器下降 ======")
        print("地址7（阻挡器下降）置1，保持0.5秒")
        self.write_register(ADDR_STOPPER_DOWN, 1)
        time.sleep(0.5)
        self.write_register(ADDR_STOPPER_DOWN, 0)  # 置0复位
        print("阻挡器下降指令已发送")
        return True
    def close(self):
        """关闭Modbus连接"""
        if self.connected:
            self.client.close()
            print("\nModbus连接已关闭")

# -------------------------- 主运行逻辑 --------------------------
if __name__ == "__main__":
    # 初始化卷膜机Modbus客户端
    film_winder = FilmWinderModbus(MODBUS_IP, MODBUS_PORT, CLIENT_TIMEOUT)
    # 连接设备
    if not film_winder.connect():
        exit(1)
    try:
        # # 步骤1：检测并恢复允许进料状态
        # if not film_winder.check_allow_feed():
        #     film_winder.close()
        #     exit(1)
        # # 步骤2：触发进料，启动全自动流程
        # film_winder.trigger_feed()
        # # 步骤3：等待流程完成，套膜机回位
        # film_winder.wait_process_finish()
        # print("\n===== 本次卷膜机流程执行完成 =====")
        while True:
            film_winder.control_stopper_up()
            time.sleep(5)
            film_winder.control_stopper_down()
            time.sleep(5)
    except KeyboardInterrupt:
        print("\n用户手动终止流程")
    finally:
        # 无论是否异常，最终关闭连接
        film_winder.close()