import struct
import time
import threading
import logging
from typing import Optional

import serial

from config import SerialConfig

logger = logging.getLogger(__name__)

CRC16_TABLE = [
    0x0000, 0xC0C1, 0xC181, 0x0140, 0xC301, 0x03C0, 0x0280, 0xC241,
    0xC601, 0x06C0, 0x0780, 0xC741, 0x0500, 0xC5C1, 0xC481, 0x0440,
    0xCC01, 0x0CC0, 0x0D80, 0xCD41, 0x0F00, 0xCFC1, 0xCE81, 0x0E40,
    0x0A00, 0xCAC1, 0xCB81, 0x0B40, 0xC901, 0x09C0, 0x0880, 0xC841,
    0xD801, 0x18C0, 0x1980, 0xD941, 0x1B00, 0xDBC1, 0xDA81, 0x1A40,
    0x1E00, 0xDEC1, 0xDF81, 0x1F40, 0xDD01, 0x1DC0, 0x1C80, 0xDC41,
    0x1400, 0xD4C1, 0xD581, 0x1540, 0xD701, 0x17C0, 0x1680, 0xD641,
    0xD201, 0x12C0, 0x1380, 0xD341, 0x1100, 0xD1C1, 0xD081, 0x1040,
    0xF001, 0x30C0, 0x3180, 0xF141, 0x3300, 0xF3C1, 0xF281, 0x3240,
    0x3600, 0xF6C1, 0xF781, 0x3740, 0xF501, 0x35C0, 0x3480, 0xF441,
    0x3C00, 0xFCC1, 0xFD81, 0x3D40, 0xFF01, 0x3FC0, 0x3E80, 0xFE41,
    0xFA01, 0x3AC0, 0x3B80, 0xFB41, 0x3900, 0xF9C1, 0xF881, 0x3840,
    0x2800, 0xE8C1, 0xE981, 0x2940, 0xEB01, 0x2BC0, 0x2A80, 0xEA41,
    0xEE01, 0x2EC0, 0x2F80, 0xEF41, 0x2D00, 0xEDC1, 0xEC81, 0x2C40,
    0xE401, 0x24C0, 0x2580, 0xE541, 0x2700, 0xE7C1, 0xE681, 0x2640,
    0x2200, 0xE2C1, 0xE381, 0x2340, 0xE101, 0x21C0, 0x2080, 0xE041,
    0xA001, 0x60C0, 0x6180, 0xA141, 0x6300, 0xA3C1, 0xA281, 0x6240,
    0x6600, 0xA6C1, 0xA781, 0x6740, 0xA501, 0x65C0, 0x6480, 0xA441,
    0x6C00, 0xACC1, 0xAD81, 0x6D40, 0xAF01, 0x6FC0, 0x6E80, 0xAE41,
    0xAA01, 0x6AC0, 0x6B80, 0xAB41, 0x6900, 0xA9C1, 0xA881, 0x6840,
    0x7800, 0xB8C1, 0xB981, 0x7940, 0xBB01, 0x7BC0, 0x7A80, 0xBA41,
    0xBE01, 0x7EC0, 0x7F80, 0xBF41, 0x7D00, 0xBDC1, 0xBC81, 0x7C40,
    0xB401, 0x74C0, 0x7580, 0xB541, 0x7700, 0xB7C1, 0xB681, 0x7640,
    0x7200, 0xB2C1, 0xB381, 0x7340, 0xB101, 0x71C0, 0x7080, 0xB041,
    0x5000, 0x90C1, 0x9181, 0x5140, 0x9301, 0x53C0, 0x5280, 0x9241,
    0x9601, 0x56C0, 0x5780, 0x9741, 0x5500, 0x95C1, 0x9481, 0x5440,
    0x9C01, 0x5CC0, 0x5D80, 0x9D41, 0x5F00, 0x9FC1, 0x9E81, 0x5E40,
    0x5A00, 0x9AC1, 0x9B81, 0x5B40, 0x9901, 0x59C0, 0x5880, 0x9841,
    0x8801, 0x48C0, 0x4980, 0x8941, 0x4B00, 0x8BC1, 0x8A81, 0x4A40,
    0x4E00, 0x8EC1, 0x8F81, 0x4F40, 0x8D01, 0x4DC0, 0x4C80, 0x8C41,
    0x4400, 0x84C1, 0x8581, 0x4540, 0x8701, 0x47C0, 0x4680, 0x8641,
    0x8201, 0x42C0, 0x4380, 0x8341, 0x4100, 0x81C1, 0x8081, 0x4040,
]


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc = (crc >> 8) ^ CRC16_TABLE[(crc ^ byte) & 0xFF]
    return crc


def _build_frame(slave_addr: int, func_code: int, data: bytes) -> bytes:
    payload = bytes([slave_addr, func_code]) + data
    crc = crc16(payload)
    return payload + struct.pack("<H", crc)


def _parse_response(data: bytes, expected_func: int) -> bytes:
    if len(data) < 5:
        raise ModbusError(f"响应帧过短: {len(data)} 字节")
    crc_received = struct.unpack("<H", data[-2:])[0]
    crc_calc = crc16(data[:-2])
    if crc_received != crc_calc:
        raise ModbusError(f"CRC校验失败: 接收=0x{crc_received:04X}, 计算=0x{crc_calc:04X}")
    slave_addr = data[0]
    func_code = data[1]
    if func_code & 0x80:
        exception_code = data[2] if len(data) > 2 else 0
        raise ModbusError(f"从站{slave_addr}异常响应, 功能码=0x{func_code:02X}, 异常码={exception_code}")
    if func_code != expected_func:
        raise ModbusError(f"功能码不匹配: 期望=0x{expected_func:02X}, 实际=0x{func_code:02X}")
    return data[2:-2]


class ModbusError(Exception):
    pass


# 预计算所有IO控制帧：5个从站(1-5) × 4种数据(0x00-0x03) = 20条
# 帧格式: 从站地址 + 0x0F + 0x0000 + 0x0002 + 0x01 + 数据字节 + CRC
_CONTROL_FRAMES: dict = {}


def _init_control_frames():
    for addr in range(1, 6):
        for data_byte in range(4):
            func_code = 0x0F
            start_addr = 0x0000
            coil_count = 0x0002
            byte_count = 0x01
            frame_data = struct.pack(">HHB", start_addr, coil_count, byte_count) + bytes([data_byte])
            frame = _build_frame(addr, func_code, frame_data)
            _CONTROL_FRAMES[(addr, data_byte)] = frame


_init_control_frames()


class _BusContext:
    """RS485总线上下文管理器，确保帧间延时和互斥访问"""

    def __init__(self, client: 'ModbusRTUClient'):
        self._client = client
        self.serial = None
        self._locked = False

    def __enter__(self):
        if not self._client._lock.acquire(timeout=2.0):
            raise RuntimeError("总线锁获取超时")
        self._locked = True
        self.serial = self._client._serial
        # 帧间延时
        elapsed = time.time() - self._client._last_send_time
        if elapsed < self._client.INTER_FRAME_DELAY:
            time.sleep(self._client.INTER_FRAME_DELAY - elapsed)
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self._client._last_send_time = time.time()
        if self._locked:
            self._client._lock.release()
            self._locked = False
        return False


class ModbusRTUClient:
    # Modbus RTU帧间最小间隔（秒）
    # 多设备RS485总线需要足够长的帧间间隔，确保设备有充足时间处理和响应
    # 实测30ms仍不够，设备响应可能延迟导致总线拥塞
    INTER_FRAME_DELAY = 0.050  # 50ms
    # 设备响应等待超时（秒）
    # Modbus设备典型响应时间5-20ms，留余量80ms
    RESPONSE_TIMEOUT = 0.080

    def __init__(self, config: SerialConfig):
        self._config = config
        self._serial: Optional[serial.Serial] = None
        self._lock = threading.Lock()
        self._connected = False
        self._log_callback = None
        self._last_send_time: float = 0.0

    def set_log_callback(self, callback):
        self._log_callback = callback

    def _emit_log(self, direction: str, message: str):
        if self._log_callback:
            try:
                self._log_callback(direction, message)
            except Exception:
                pass

    @property
    def connected(self) -> bool:
        return self._connected and self._serial is not None and self._serial.is_open

    def connect(self) -> bool:
        try:
            self._serial = serial.Serial(
                port=self._config.port,
                baudrate=self._config.baudrate,
                bytesize=self._config.bytesize,
                parity=self._config.parity,
                stopbits=self._config.stopbits,
                timeout=self._config.timeout,
            )
            self._connected = True
            logger.info(f"串口已连接: {self._config.port} @ {self._config.baudrate}")
            return True
        except serial.SerialException as e:
            logger.error(f"串口连接失败: {e}")
            self._connected = False
            return False

    def disconnect(self):
        with self._lock:
            if self._serial and self._serial.is_open:
                self._serial.close()
            self._connected = False
            logger.info("串口已断开")

    def acquire_bus(self):
        """获取RS485总线锁和串口对象，用于非Modbus协议通信（如IMU 0x77协议）
        用法:
            with client.acquire_bus() as bus:
                bus.serial.write(frame)
                bus.serial.flush()
                response = bus.serial.read(...)
        返回 BusContext 上下文管理器，自动处理帧间延时
        """
        return _BusContext(self)

    @property
    def serial_port(self):
        """获取串口对象（仅用于检查状态，不保证线程安全）"""
        return self._serial

    def send_control(self, slave_addr: int, data_byte: int) -> bool:
        """发送预计算的IO控制帧，等待并读取完整设备响应（send-and-read）
        设备会按Modbus协议回复响应帧，必须完整读取否则响应残留会污染后续通信
        0x0F响应固定8字节: 从站地址(1) + 功能码(1) + 起始地址(2) + 线圈数量(2) + CRC(2)
        _last_send_time在响应读取完成后更新，确保下一帧间隔从本帧事务结束算起
        slave_addr: 1-5
        data_byte: 0x00=停止, 0x01=注水(DO1), 0x02=抽水(DO2), 0x03=同时开
        """
        frame = _CONTROL_FRAMES.get((slave_addr, data_byte))
        if frame is None:
            logger.error(f"无效控制参数: 从站={slave_addr}, 数据=0x{data_byte:02X}")
            return False
        if not self._serial:
            logger.error(f"控制帧发送失败: 串口对象为None, 从站={slave_addr}")
            return False
        if not self._serial.is_open:
            logger.error(f"控制帧发送失败: 串口未打开, 从站={slave_addr}")
            return False
        if not self._lock.acquire(timeout=1.0):
            logger.warning(f"控制帧发送跳过(锁超时): 从站={slave_addr}")
            return False
        try:
            # 帧间延时：从上一帧事务结束后算起
            elapsed = time.time() - self._last_send_time
            if elapsed < self.INTER_FRAME_DELAY:
                time.sleep(self.INTER_FRAME_DELAY - elapsed)

            self._serial.reset_input_buffer()
            self._serial.write(frame)
            self._serial.flush()

            send_hex = frame.hex(' ').upper()
            self._emit_log("TX", send_hex)

            # 读取设备响应（0x0F响应固定8字节）
            # 等待响应到达，超时RESPONSE_TIMEOUT
            response = b''
            expected_len = 8
            deadline = time.time() + self.RESPONSE_TIMEOUT
            while time.time() < deadline:
                if not self._serial or not self._serial.is_open:
                    break
                waiting = self._serial.in_waiting
                if waiting > 0:
                    chunk = self._serial.read(waiting)
                    if chunk:
                        response += chunk
                    if len(response) >= expected_len:
                        break
                elif response:
                    time.sleep(0.002)
                else:
                    time.sleep(0.002)

            if response:
                recv_hex = response.hex(' ').upper()
                self._emit_log("RX", recv_hex)
            else:
                self._emit_log("WARN", f"从站{slave_addr}无响应")

            # 关键：在响应读取完成后更新时间戳
            # 这样下一帧的INTER_FRAME_DELAY从本帧事务结束算起
            # 确保设备有足够时间处理命令，避免总线拥塞
            self._last_send_time = time.time()

            return True
        except Exception as e:
            logger.error(f"控制帧发送失败: {e}")
            return False
        finally:
            self._lock.release()

    def _send_and_receive(self, frame: bytes, expected_func: int, retry: int = 3) -> bytes:
        if not self._serial or not self._serial.is_open:
            raise ModbusError("串口未连接")
        if not self._lock.acquire(timeout=2.0):
            raise ModbusError("总线锁获取超时")
        try:
            for attempt in range(retry):
                try:
                    # 再次检查串口状态（可能被disconnect关闭）
                    if not self._serial or not self._serial.is_open:
                        raise ModbusError("串口已关闭")

                    # 帧间延时：确保与上一帧间隔至少INTER_FRAME_DELAY
                    elapsed = time.time() - self._last_send_time
                    if elapsed < self.INTER_FRAME_DELAY:
                        time.sleep(self.INTER_FRAME_DELAY - elapsed)

                    self._serial.reset_input_buffer()
                    self._serial.write(frame)
                    self._serial.flush()  # 确保数据已完全发出，RS485收发切换完成
                    self._last_send_time = time.time()
                    send_hex = frame.hex(' ').upper()
                    self._emit_log("TX", send_hex)

                    # 累积读取响应：等待数据到达，无新数据时认为帧结束
                    response = b''
                    deadline = time.time() + self._serial.timeout
                    while time.time() < deadline:
                        # 再次检查串口状态
                        if not self._serial or not self._serial.is_open:
                            raise ModbusError("串口已关闭")
                        waiting = self._serial.in_waiting
                        if waiting > 0:
                            chunk = self._serial.read(waiting)
                            if chunk:
                                response += chunk
                            # 收到数据后等5ms，检查是否还有后续数据
                            time.sleep(0.005)
                        elif response:
                            # 已收到数据且无更多数据，帧结束
                            break
                        else:
                            # 尚未收到任何数据，短暂等待再查
                            time.sleep(0.002)

                    if not response:
                        raise ModbusError("从站无响应(超时)")

                    recv_hex = response.hex(' ').upper()
                    self._emit_log("RX", recv_hex)
                    return _parse_response(response, expected_func)
                except ModbusError as e:
                    self._emit_log("ERR", str(e))
                    if attempt < retry - 1:
                        logger.warning(f"通信重试 {attempt + 1}/{retry}: {e}")
                        time.sleep(0.05)
                    else:
                        raise
        finally:
            self._lock.release()

    def write_single_coil(self, slave_addr: int, coil_addr: int, value: bool, retry: int = 3) -> bool:
        func_code = 0x05
        coil_value = 0xFF00 if value else 0x0000
        data = struct.pack(">HH", coil_addr, coil_value)
        frame = _build_frame(slave_addr, func_code, data)
        try:
            self._send_and_receive(frame, func_code, retry)
            return True
        except ModbusError as e:
            logger.error(f"写线圈失败(从站={slave_addr}, 地址={coil_addr}): {e}")
            return False

    def write_multiple_coils(self, slave_addr: int, start_addr: int, values: list, retry: int = 3) -> bool:
        func_code = 0x0F
        num_coils = len(values)
        byte_count = (num_coils + 7) // 8
        coil_bytes = bytearray(byte_count)
        for i, v in enumerate(values):
            if v:
                coil_bytes[i // 8] |= 1 << (i % 8)
        data = struct.pack(">HHB", start_addr, num_coils, byte_count) + bytes(coil_bytes)
        frame = _build_frame(slave_addr, func_code, data)
        try:
            self._send_and_receive(frame, func_code, retry)
            return True
        except ModbusError as e:
            logger.error(f"写多线圈失败(从站={slave_addr}, 起始地址={start_addr}): {e}")
            return False

    def write_io_do(self, slave_addr: int, data_byte: int, retry: int = 3) -> bool:
        """发送IO控制器DO输出指令（功能码0x0F）
        data_byte: 0x00=停止, 0x01=DO1开, 0x02=DO2开, 0x03=同时开
        起始地址=0x0000, 线圈数量=0x0002
        """
        func_code = 0x0F
        start_addr = 0x0000
        coil_count = 0x0002
        byte_count = 0x01
        data = struct.pack(">HHB", start_addr, coil_count, byte_count) + bytes([data_byte])
        frame = _build_frame(slave_addr, func_code, data)
        try:
            self._send_and_receive(frame, func_code, retry)
            return True
        except ModbusError as e:
            logger.error(f"IO控制失败(从站={slave_addr}, 数据=0x{data_byte:02X}): {e}")
            return False

    def read_io_do(self, slave_addr: int, retry: int = 3) -> int:
        """读取IO控制器DO输出状态（功能码0x01）
        返回数据字节值：0x00=停止, 0x01=DO1开, 0x02=DO2开, 0x03=同时开
        起始地址=0x0000, 线圈数量=0x0002
        """
        func_code = 0x01
        start_addr = 0x0000
        coil_count = 0x0002
        data = struct.pack(">HH", start_addr, coil_count)
        frame = _build_frame(slave_addr, func_code, data)
        try:
            resp_data = self._send_and_receive(frame, func_code, retry)
            if len(resp_data) > 0:
                return resp_data[1]
            return -1
        except ModbusError as e:
            logger.error(f"IO状态读取失败(从站={slave_addr}): {e}")
            return -1

    def read_holding_registers(self, slave_addr: int, start_addr: int, count: int = 1, retry: int = 3) -> list:
        func_code = 0x03
        data = struct.pack(">HH", start_addr, count)
        frame = _build_frame(slave_addr, func_code, data)
        try:
            resp_data = self._send_and_receive(frame, func_code, retry)
            byte_count = resp_data[0]
            reg_values = []
            for i in range(count):
                offset = 1 + i * 2
                if offset + 1 < len(resp_data):
                    val = struct.unpack(">H", resp_data[offset:offset + 2])[0]
                    reg_values.append(val)
            return reg_values
        except ModbusError as e:
            logger.error(f"读保持寄存器失败(从站={slave_addr}, 起始地址={start_addr}): {e}")
            return []

    def read_input_registers(self, slave_addr: int, start_addr: int, count: int = 1, retry: int = 3) -> list:
        func_code = 0x04
        data = struct.pack(">HH", start_addr, count)
        frame = _build_frame(slave_addr, func_code, data)
        try:
            resp_data = self._send_and_receive(frame, func_code, retry)
            byte_count = resp_data[0]
            reg_values = []
            for i in range(count):
                offset = 1 + i * 2
                if offset + 1 < len(resp_data):
                    val = struct.unpack(">H", resp_data[offset:offset + 2])[0]
                    reg_values.append(val)
            return reg_values
        except ModbusError as e:
            logger.error(f"读输入寄存器失败(从站={slave_addr}, 起始地址={start_addr}): {e}")
            return []

    def write_single_register(self, slave_addr: int, reg_addr: int, value: int, retry: int = 3) -> bool:
        func_code = 0x06
        data = struct.pack(">HH", reg_addr, value)
        frame = _build_frame(slave_addr, func_code, data)
        try:
            self._send_and_receive(frame, func_code, retry)
            return True
        except ModbusError as e:
            logger.error(f"写保持寄存器失败(从站={slave_addr}, 地址={reg_addr}): {e}")
            return False
