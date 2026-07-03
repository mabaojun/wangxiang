import logging
import time
from typing import Dict

from config import SystemConfig, TankId, PumpAction, DeviceConfig
from modbus_client import ModbusRTUClient

logger = logging.getLogger(__name__)

TANK_NAMES = {
    TankId.CENTER: "中心",
    TankId.NORTH: "北",
    TankId.SOUTH: "南",
    TankId.EAST: "东",
    TankId.WEST: "西",
}

ACTION_TO_BYTE = {
    PumpAction.STOP: 0x00,
    PumpAction.FILL: 0x01,
    PumpAction.DRAIN: 0x02,
}

ACTION_NAMES = {
    PumpAction.STOP: "停止",
    PumpAction.FILL: "注水",
    PumpAction.DRAIN: "抽水",
}


class TankController:
    def __init__(self, client: ModbusRTUClient, config: SystemConfig):
        self._client = client
        self._config = config
        self._states: Dict[TankId, PumpAction] = {
            tid: PumpAction.STOP for tid in TankId
        }

    def get_state(self, tank_id: TankId) -> PumpAction:
        return self._states[tank_id]

    def get_all_states(self) -> Dict[TankId, PumpAction]:
        return dict(self._states)

    def set_pump(self, tank_id: TankId, action: PumpAction) -> bool:
        """设置单个舱的水泵状态，fire-and-forget发送，始终更新内部状态"""
        dev: DeviceConfig = self._config.tanks[tank_id]
        data_byte = ACTION_TO_BYTE[action]
        ok = self._client.send_control(dev.address, data_byte)

        # 始终更新内部状态（fire-and-forget，假定设备执行了命令）
        self._states[tank_id] = action
        if ok:
            logger.info(f"{TANK_NAMES[tank_id]}舱({dev.address}) → {ACTION_NAMES[action]} (DO=0x{data_byte:02X})")
        else:
            logger.warning(f"{TANK_NAMES[tank_id]}舱({dev.address}) 发送未确认，假定执行 {ACTION_NAMES[action]}")

        return ok

    def stop_all(self) -> bool:
        """停止所有舱"""
        all_ok = True
        for tid in TankId:
            if not self.set_pump(tid, PumpAction.STOP):
                all_ok = False
        return all_ok

    def emergency_stop(self):
        """紧急停止：向所有舱发送停止指令，每条之间额外延时确保总线不拥塞"""
        for tid in TankId:
            dev: DeviceConfig = self._config.tanks[tid]
            self._client.send_control(dev.address, 0x00)
            self._states[tid] = PumpAction.STOP
            time.sleep(0.05)  # 额外50ms，确保设备处理完再发下一条
        logger.warning("紧急停止：所有舱DO输出已关闭")

    def all_drain(self) -> bool:
        """所有舱抽水（上浮）"""
        all_ok = True
        for tid in TankId:
            if not self.set_pump(tid, PumpAction.DRAIN):
                all_ok = False
            time.sleep(0.05)
        return all_ok

    def all_fill(self) -> bool:
        """所有舱注水（下潜）"""
        all_ok = True
        for tid in TankId:
            if not self.set_pump(tid, PumpAction.FILL):
                all_ok = False
            time.sleep(0.05)
        return all_ok

    def apply_attitude_output(self, pitch_output: float, roll_output: float):
        """根据PID输出调整各舱状态，每条命令间增加延时避免总线拥塞
        PID输出>0: 当前角度偏负(该侧偏低)，需要该侧抽水(变轻上浮)
        PID输出<0: 当前角度偏正(该侧偏高)，需要该侧注水(变重下沉)
        """
        if pitch_output > 0:
            # pitch偏负=北边偏低，北舱抽水(变轻上浮)，南舱注水(变重下沉)
            self.set_pump(TankId.NORTH, PumpAction.DRAIN)
            time.sleep(0.03)
            self.set_pump(TankId.SOUTH, PumpAction.FILL)
        elif pitch_output < 0:
            # pitch偏正=北边偏高，北舱注水(变重下沉)，南舱抽水(变轻上浮)
            self.set_pump(TankId.NORTH, PumpAction.FILL)
            time.sleep(0.03)
            self.set_pump(TankId.SOUTH, PumpAction.DRAIN)
        else:
            self.set_pump(TankId.NORTH, PumpAction.STOP)
            time.sleep(0.03)
            self.set_pump(TankId.SOUTH, PumpAction.STOP)

        time.sleep(0.03)

        if roll_output > 0:
            # roll偏负=东边偏低，东舱注水(变重下沉)，西舱抽水(变轻上浮)
            self.set_pump(TankId.EAST, PumpAction.FILL)
            time.sleep(0.03)
            self.set_pump(TankId.WEST, PumpAction.DRAIN)
        elif roll_output < 0:
            # roll偏正=东边偏高，东舱抽水(变轻上浮)，西舱注水(变重下沉)
            self.set_pump(TankId.EAST, PumpAction.DRAIN)
            time.sleep(0.03)
            self.set_pump(TankId.WEST, PumpAction.FILL)
        else:
            self.set_pump(TankId.EAST, PumpAction.STOP)
            time.sleep(0.03)
            self.set_pump(TankId.WEST, PumpAction.STOP)

    def apply_keyboard_action(self, key: str) -> bool:
        key = key.lower()
        if key == "q":
            return self.all_drain()
        elif key == "z":
            return self.all_fill()
        elif key == " ":
            self.emergency_stop()
            return True
        elif key == "w":
            self.set_pump(TankId.NORTH, PumpAction.FILL)
            self.set_pump(TankId.SOUTH, PumpAction.DRAIN)
            self.set_pump(TankId.EAST, PumpAction.STOP)
            self.set_pump(TankId.WEST, PumpAction.STOP)
            return True
        elif key == "s":
            self.set_pump(TankId.NORTH, PumpAction.DRAIN)
            self.set_pump(TankId.SOUTH, PumpAction.FILL)
            self.set_pump(TankId.EAST, PumpAction.STOP)
            self.set_pump(TankId.WEST, PumpAction.STOP)
            return True
        elif key == "a":
            self.set_pump(TankId.EAST, PumpAction.DRAIN)
            self.set_pump(TankId.WEST, PumpAction.FILL)
            self.set_pump(TankId.NORTH, PumpAction.STOP)
            self.set_pump(TankId.SOUTH, PumpAction.STOP)
            return True
        elif key == "d":
            self.set_pump(TankId.EAST, PumpAction.FILL)
            self.set_pump(TankId.WEST, PumpAction.DRAIN)
            self.set_pump(TankId.NORTH, PumpAction.STOP)
            self.set_pump(TankId.SOUTH, PumpAction.STOP)
            return True
        return False

    def get_status_string(self) -> str:
        lines = []
        for tid in TankId:
            state = self._states[tid]
            name = TANK_NAMES[tid]
            dev: DeviceConfig = self._config.tanks[tid]
            lines.append(f"  {name}舱(Addr={dev.address}): {ACTION_NAMES[state]}")
        return "\n".join(lines)
