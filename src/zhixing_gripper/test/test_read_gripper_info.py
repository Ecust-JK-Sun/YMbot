from gripper.GripperInstance import MODEL_CTAG2F120
from gripper.GripperInstance import MODEL_CTAG2F90D
from gripper.read_gripper_info import ReadOnlyGripperInfo
from gripper.read_gripper_info import format_snapshot


class ReadOnlyInstrument:
    def __init__(self, registers):
        self.calls = []
        self.registers = registers

    def read_register(self, address, functioncode):
        self.calls.append((address, functioncode))
        return self.registers[address]


def test_120_reader_uses_user_position_registers():
    instrument = ReadOnlyInstrument(
        {0x060D: 0, 0x060E: 6000, 0x060B: 12, 0x060C: 34, 0x0612: 0}
    )
    snapshot = ReadOnlyGripperInfo(
        instrument=instrument, model=MODEL_CTAG2F120
    ).read()

    assert instrument.calls == [
        (0x060D, 3),
        (0x060E, 3),
        (0x060B, 3),
        (0x060C, 3),
        (0x0612, 3),
    ]
    assert snapshot["position"] == 6000
    assert snapshot["position_mm"] == 60.0
    assert "60.00 mm" in format_snapshot(snapshot)


def test_90d_reader_uses_servo_sdk_registers():
    instrument = ReadOnlyInstrument(
        {0x0418: 0, 0x0419: 9000, 0x041A: 12, 0x041B: 34}
    )
    snapshot = ReadOnlyGripperInfo(
        instrument=instrument, model=MODEL_CTAG2F90D
    ).read()

    assert instrument.calls == [
        (0x0418, 3),
        (0x0419, 3),
        (0x041A, 3),
        (0x041B, 3),
    ]
    assert snapshot["position"] == 9000
    assert "model=CTAG2F90-D" in format_snapshot(snapshot)
