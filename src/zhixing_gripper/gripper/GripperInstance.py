"""Shared Modbus control with model-specific feedback for ChangingTek grippers."""

import threading


MODEL_CTAG2F120 = "ctag2f120"
MODEL_CTAG2F90D = "ctag2f90d"
SUPPORTED_MODELS = (MODEL_CTAG2F120, MODEL_CTAG2F90D)


def combine_signed_int32(high, low):
    value = ((int(high) & 0xFFFF) << 16) | (int(low) & 0xFFFF)
    return value - 0x100000000 if value & 0x80000000 else value


class GripperInstance:
    """Thread-safe access to the shared control protocol.

    CTAG2F120 and CTAG2F90-D use the same 0x0100..0x0108 motion
    registers, but their position-feedback registers are different.
    """

    REG_ENABLE = 0x0100
    REG_TARGET_POS_HIGH = 0x0102
    REG_TARGET_POS_LOW = 0x0103
    REG_TARGET_SPEED = 0x0104
    REG_TARGET_FORCE = 0x0105
    REG_TARGET_ACCELERATION = 0x0106
    REG_TARGET_DECELERATION = 0x0107
    REG_MOTION_TRIGGER = 0x0108

    # CTAG2F120 status and feedback.
    REG_120_TORQUE_REACHED = 0x0601
    REG_120_POSITION_REACHED = 0x0602
    REG_120_READY = 0x0604
    REG_120_REAL_SPEED = 0x060B
    REG_120_REAL_CURRENT = 0x060C
    REG_120_USER_POS_HIGH = 0x060D
    REG_120_USER_POS_LOW = 0x060E
    REG_120_ALARM = 0x0612

    # CTAG2F90-D feedback from the vendor Servo SDK.
    # Servo operation manual V2.1.0, section 12; servo Modbus protocol.
    REG_90D_MOTION_STATUS = 0x0401
    REG_90D_ALARM_A = 0x0402
    REG_90D_ALARM_B = 0x0403
    REG_90D_REAL_POS_HIGH = 0x0418
    REG_90D_REAL_POS_LOW = 0x0419
    REG_90D_REAL_SPEED = 0x041A
    REG_90D_REAL_CURRENT = 0x041B

    TRIGGER_MOVE = 1

    def __init__(self, instrument, slave_address, logger, model=MODEL_CTAG2F120):
        if model not in SUPPORTED_MODELS:
            raise ValueError(f"unsupported gripper model: {model}")
        self.instrument = instrument
        self.slave_address = slave_address
        self.logger = logger
        self.model = model
        self.lock = threading.RLock()
        self.safe = True

    @staticmethod
    def _check_range(name, value, minimum, maximum):
        value = int(value)
        if not minimum <= value <= maximum:
            raise ValueError(f"{name} must be in [{minimum}, {maximum}], got {value}")
        return value

    def _write_register(self, address, value):
        with self.lock:
            self.instrument.write_register(address, int(value), functioncode=6)

    def _read_register(self, address):
        with self.lock:
            return self.instrument.read_register(address, functioncode=3)

    def enable(self):
        self._write_register(self.REG_ENABLE, 1)

    def disable(self):
        self._write_register(self.REG_ENABLE, 0)

    def write_position(self, position):
        position = self._check_range("position", position, 0, 12000)
        high = (position >> 16) & 0xFFFF
        low = position & 0xFFFF
        with self.lock:
            self.instrument.write_registers(
                registeraddress=self.REG_TARGET_POS_HIGH,
                values=[high, low],
            )

    def write_speed(self, speed):
        self._write_register(
            self.REG_TARGET_SPEED,
            self._check_range("speed", speed, 0, 100),
        )

    def write_force(self, force):
        self._write_register(
            self.REG_TARGET_FORCE,
            self._check_range("force", force, 0, 100),
        )

    def write_acceleration(self, acceleration):
        self._write_register(
            self.REG_TARGET_ACCELERATION,
            self._check_range("acceleration", acceleration, 0, 5000),
        )

    def write_deceleration(self, deceleration):
        self._write_register(
            self.REG_TARGET_DECELERATION,
            self._check_range("deceleration", deceleration, 0, 5000),
        )

    def trigger_motion(self):
        self._write_register(self.REG_MOTION_TRIGGER, self.TRIGGER_MOVE)

    def configure(self, speed, force, acceleration, deceleration):
        self.write_speed(speed)
        self.write_force(force)
        self.write_acceleration(acceleration)
        self.write_deceleration(deceleration)

    def move_to_position(self, position, speed, force,
                        acceleration, deceleration):
        with self.lock:
            if not self.safe:
                return False

            self.write_position(position)
            self.configure(speed, force, acceleration, deceleration)

            # 当前整组写入均受同一把锁保护。
            self.trigger_motion()
            return True

    def is_ready(self):
        if self.model != MODEL_CTAG2F120:
            return True
        return self._read_register(self.REG_120_READY) == 1

    def detect_warnings(self):
        # 保留现有协议范围：90D 暂不读取 120 的报警寄存器。
        if self.model != MODEL_CTAG2F120:
            return True

        with self.lock:
            alarm = self._read_register(self.REG_120_ALARM)

            if not alarm:
                # 报警消失也不自动解除软件故障锁定。
                return self.safe

            self.safe = False
            self.logger.error(
                f"CTAG2F120 报警: code=0x{alarm:04X}"
            )

            # 即使写速度失败，也尝试关闭使能。
            try:
                self._write_register(self.REG_TARGET_SPEED, 0)
            finally:
                self.disable()

            return False

    def read_position(self):
        if self.model == MODEL_CTAG2F120:
            high_address = self.REG_120_USER_POS_HIGH
            low_address = self.REG_120_USER_POS_LOW
        else:
            high_address = self.REG_90D_REAL_POS_HIGH
            low_address = self.REG_90D_REAL_POS_LOW

        with self.lock:
            high = self.instrument.read_register(high_address, functioncode=3)
            low = self.instrument.read_register(low_address, functioncode=3)
        return combine_signed_int32(high, low)

    def read_motion_status(self):
        """Read hardware completion flags, without estimating force from current.

        CTAG2F120: closed-loop operation manual V1.1.1, sections 2.2--2.5.
        CTAG2F90-D: servo operation manual V2.1.0, section 12.
        Torque-reached refers to the target written to REG_TARGET_FORCE.
        """
        with self.lock:
            if self.model == MODEL_CTAG2F120:
                return {
                    'torque_reached': self._read_register(self.REG_120_TORQUE_REACHED) == 1,
                    'position_reached': self._read_register(self.REG_120_POSITION_REACHED) == 1,
                    'ready': self._read_register(self.REG_120_READY) == 1,
                    'alarm': int(self._read_register(self.REG_120_ALARM)),
                }
            status = int(self._read_register(self.REG_90D_MOTION_STATUS))
            alarm_a = int(self._read_register(self.REG_90D_ALARM_A))
            alarm_b = int(self._read_register(self.REG_90D_ALARM_B))
            return {
                'position_reached': bool(status & 0x0001),
                'torque_reached': bool(status & 0x0008),
                'ready': bool(status & 0x0010),
                'alarm': alarm_a | (alarm_b << 16),
            }

    def read_speed(self):
        address = (
            self.REG_120_REAL_SPEED
            if self.model == MODEL_CTAG2F120
            else self.REG_90D_REAL_SPEED
        )
        return self._read_register(address)

    def read_current(self):
        address = (
            self.REG_120_REAL_CURRENT
            if self.model == MODEL_CTAG2F120
            else self.REG_90D_REAL_CURRENT
        )
        return self._read_register(address)
