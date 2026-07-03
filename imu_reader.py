import logging
import math
import threading
import time
from typing import Tuple

from config import SystemConfig, IMUConfig
from modbus_client import ModbusRTUClient

logger = logging.getLogger(__name__)


class IMUReader:
    """加速度计串口通信（0x77协议），共享RS485总线
    帧格式: 标识符(0x77) + 数据长度 + 地址码 + 命令字 + 数据域 + 校验和
    请求加速度: 77 04 00 54 58
    应答: 77 0D 00 54 [9字节加速度数据] [校验和]
    数据域: AccX(3B) + AccY(3B) + AccZ(3B)，压缩BCD码

    不再使用独立轮询线程，由自动稳定线程直接调用read_once()
    通过 ModbusClient.acquire_bus() 获取总线锁，确保与Modbus通信互斥
    """

    FRAME_HEADER = 0x77
    CMD_READ_ACC = 0x54

    def __init__(self, client: ModbusRTUClient, config: SystemConfig):
        self._client = client
        self._imu_config: IMUConfig = config.imu
        self._lock = threading.Lock()

        # 角度数据（从加速度计算得出）
        self._pitch: float = 0.0
        self._roll: float = 0.0
        self._yaw: float = 0.0

        # 原始加速度数据
        self._acc_x: float = 0.0
        self._acc_y: float = 0.0
        self._acc_z: float = 0.0

        self._last_update: float = 0.0
        self._error_count: int = 0
        self._log_callback = None

    def set_log_callback(self, callback):
        self._log_callback = callback

    def _emit_log(self, direction: str, message: str):
        if self._log_callback:
            try:
                self._log_callback(direction, message)
            except Exception:
                pass

    def _build_request_frame(self) -> bytes:
        """构建读取加速度请求帧: 77 04 00 54 58 0D 0A
        注意：IMU设备需要0D 0A(CR LF)作为帧终止符才会处理命令
        """
        addr = self._imu_config.address
        cmd = self._imu_config.command
        length = 0x04  # 地址码 + 命令字 + 空数据域(0字节) + 校验和 = 4
        checksum = (length + addr + cmd) & 0xFF
        return bytes([self.FRAME_HEADER, length, addr, cmd, checksum, 0x0D, 0x0A])

    @staticmethod
    def _decode_bcd_accel(data: bytes) -> float:
        """解码3字节压缩BCD加速度值
        Byte0: S(高4位符号) X(低4位整数部分)
        Byte1: Y1(高4位) Y2(低4位) 小数前两位
        Byte2: Y3(高4位) Y4(低4位) 小数后两位
        value = (X + Y1*0.1 + Y2*0.01 + Y3*0.001 + Y4*0.0001) * sign
        """
        if len(data) < 3:
            return 0.0
        b0, b1, b2 = data[0], data[1], data[2]
        sign_nibble = (b0 >> 4) & 0x0F
        x = b0 & 0x0F
        y1 = (b1 >> 4) & 0x0F
        y2 = b1 & 0x0F
        y3 = (b2 >> 4) & 0x0F
        y4 = b2 & 0x0F
        value = x + y1 * 0.1 + y2 * 0.01 + y3 * 0.001 + y4 * 0.0001
        if sign_nibble != 0:
            value = -value
        return value

    @staticmethod
    def _accel_to_angles(acc_x: float, acc_y: float, acc_z: float) -> Tuple[float, float]:
        """从三轴加速度计算pitch和roll（单位：度）
        pitch = atan2(AccX, sqrt(AccY² + AccZ²))
        roll = atan2(AccY, sqrt(AccX² + AccZ²))
        """
        pitch = math.degrees(math.atan2(acc_x, math.sqrt(acc_y ** 2 + acc_z ** 2)))
        roll = math.degrees(math.atan2(acc_y, math.sqrt(acc_x ** 2 + acc_z ** 2)))
        return pitch, roll

    def read_once(self) -> Tuple[float, float, float]:
        """发送一次加速度读取请求并解析响应
        通过 acquire_bus() 获取总线锁，与Modbus通信互斥
        由自动稳定线程直接调用，不再有独立轮询线程
        """
        frame = self._build_request_frame()

        # 通过 acquire_bus 获取总线锁，确保与Modbus通信互斥
        with self._client.acquire_bus() as bus:
            ser = bus.serial
            if not ser or not ser.is_open:
                raise RuntimeError("串口未连接")

            ser.reset_input_buffer()
            ser.write(frame)
            ser.flush()

            send_hex = frame.hex(' ').upper()
            self._emit_log("TX", f"IMU: {send_hex}")

            # 累积读取响应，等待完整帧到达
            # 响应帧格式: 77 0D 00 54 [9字节数据] [校验和] = 14字节
            response = b''
            deadline = time.time() + 0.2  # IMU响应200ms超时（设备可能需要处理时间）
            while time.time() < deadline:
                if not ser or not ser.is_open:
                    raise RuntimeError("串口已关闭")
                waiting = ser.in_waiting
                if waiting > 0:
                    chunk = ser.read(waiting)
                    if chunk:
                        response += chunk
                    # 检查是否已收到完整帧
                    if len(response) >= 2:
                        data_length = response[1]
                        expected_len = 1 + data_length
                        if len(response) >= expected_len:
                            break
                    time.sleep(0.003)
                elif response:
                    # 已开始接收但暂无新数据，短暂等待
                    time.sleep(0.003)
                else:
                    time.sleep(0.002)

        # 锁已释放，其他线程可以使用总线

        if not response:
            raise RuntimeError("IMU无响应(超时)")

        # 搜索帧头0x77，跳过可能的残留数据
        header_pos = response.find(bytes([self.FRAME_HEADER]))
        if header_pos < 0:
            recv_hex = response.hex(' ').upper()
            raise RuntimeError(f"IMU响应中未找到帧头0x77: {recv_hex}")
        if header_pos > 0:
            # 跳过帧头前的残留数据
            self._emit_log("WARN", f"跳过{header_pos}字节残留数据")
            response = response[header_pos:]

        recv_hex = response.hex(' ').upper()
        self._emit_log("RX", f"IMU: {recv_hex} ({len(response)}B)")

        # 解析响应帧
        if len(response) < 6:
            raise RuntimeError(f"IMU响应帧过短: {len(response)}字节")

        data_length = response[1]
        cmd = response[3]

        if cmd != self._imu_config.command:
            raise RuntimeError(f"IMU命令字不匹配: 期望0x{self._imu_config.command:02X}, 收到0x{cmd:02X}")

        # 校验和：除标识符外所有字节的累加和低8位
        expected_frame_len = 1 + data_length
        if len(response) < expected_frame_len:
            raise RuntimeError(f"IMU帧不完整: 期望{expected_frame_len}字节, 实际{len(response)}字节")

        checksum_calc = sum(response[1:expected_frame_len - 1]) & 0xFF
        checksum_recv = response[expected_frame_len - 1]
        if checksum_calc != checksum_recv:
            raise RuntimeError(f"IMU校验和失败: 计算=0x{checksum_calc:02X}, 接收=0x{checksum_recv:02X}")

        # 数据域：9字节（AccX 3B + AccY 3B + AccZ 3B）
        data_start = 4
        data_end = expected_frame_len - 1
        data_domain = response[data_start:data_end]

        if len(data_domain) < 9:
            raise RuntimeError(f"IMU数据域不足: {len(data_domain)}字节, 需要9字节")

        # 详细输出每个轴的原始BCD字节，便于调试解码
        x_raw = data_domain[0:3]
        y_raw = data_domain[3:6]
        z_raw = data_domain[6:9]
        self._emit_log("LOG",
                       f"BCD原始: X={x_raw.hex(' ').upper()} "
                       f"Y={y_raw.hex(' ').upper()} "
                       f"Z={z_raw.hex(' ').upper()}")

        acc_x = self._decode_bcd_accel(data_domain[0:3])
        acc_y = self._decode_bcd_accel(data_domain[3:6])
        acc_z = self._decode_bcd_accel(data_domain[6:9])

        # 输出解码后的加速度值
        self._emit_log("LOG",
                       f"Acc解码: X={acc_x:+.4f} Y={acc_y:+.4f} Z={acc_z:+.4f}")

        pitch, roll = self._accel_to_angles(acc_x, acc_y, acc_z)

        # 输出计算角度
        self._emit_log("LOG",
                       f"角度: P={pitch:+.1f}° R={roll:+.1f}°")

        with self._lock:
            self._acc_x = acc_x
            self._acc_y = acc_y
            self._acc_z = acc_z
            self._pitch = pitch
            self._roll = roll
            self._yaw = 0.0  # 加速度计无法获取yaw

        self._last_update = time.time()
        self._error_count = 0
        return pitch, roll, 0.0

    def get_angles(self) -> Tuple[float, float, float]:
        with self._lock:
            return self._pitch, self._roll, self._yaw

    def get_accel(self) -> Tuple[float, float, float]:
        with self._lock:
            return self._acc_x, self._acc_y, self._acc_z

    @property
    def pitch(self) -> float:
        with self._lock:
            return self._pitch

    @property
    def roll(self) -> float:
        with self._lock:
            return self._roll

    @property
    def yaw(self) -> float:
        with self._lock:
            return self._yaw

    @property
    def last_update(self) -> float:
        return self._last_update

    def get_status_string(self) -> str:
        p, r, y = self.get_angles()
        ax, ay, az = self.get_accel()
        age = time.time() - self._last_update if self._last_update > 0 else -1
        return (
            f"  俯仰(Pitch): {p:+7.2f}°\n"
            f"  横滚(Roll):  {r:+7.2f}°\n"
            f"  偏航(Yaw):   {y:+7.2f}°\n"
            f"  AccX: {ax:+.4f}g  AccY: {ay:+.4f}g  AccZ: {az:+.4f}g\n"
            f"  数据年龄:    {age:.1f}s"
        )
