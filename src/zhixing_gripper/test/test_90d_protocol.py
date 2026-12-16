from gripper.GripperInstance import GripperInstance
from gripper.GripperInstance import MODEL_CTAG2F120
from gripper.GripperInstance import MODEL_CTAG2F90D


class FakeInstrument:
    def __init__(self):
        self.registers = {}
        self.writes = []

    def write_register(self, address, value, functioncode):
        self.writes.append((address, value, functioncode))

    def write_registers(self, registeraddress, values):
        self.writes.append((registeraddress, list(values)))

    def read_register(self, address, functioncode):
        assert functioncode == 3
        return self.registers.get(address, 0)


class FakeLogger:
    def __init__(self):
        self.errors = []

    def error(self, message):
        self.errors.append(message)


def make_gripper(model):
    instrument = FakeInstrument()
    logger = FakeLogger()
    return GripperInstance(instrument, 1, logger, model=model), instrument, logger


def test_models_share_complete_motion_register_sequence():
    gripper, instrument, _ = make_gripper(MODEL_CTAG2F120)

    gripper.enable()
    assert gripper.move_to_position(6000, 20, 30, 2000, 2000) is True

    assert instrument.writes == [
        (0x0100, 1, 6),
        (0x0102, [0, 6000]),
        (0x0104, 20, 6),
        (0x0105, 30, 6),
        (0x0106, 2000, 6),
        (0x0107, 2000, 6),
        (0x0108, 1, 6),
    ]


def test_120_reads_user_position_feedback():
    gripper, instrument, _ = make_gripper(MODEL_CTAG2F120)
    instrument.registers[0x060D] = 0
    instrument.registers[0x060E] = 6000

    assert gripper.read_position() == 6000


def test_90d_reads_servo_sdk_position_feedback():
    gripper, instrument, _ = make_gripper(MODEL_CTAG2F90D)
    instrument.registers[0x0418] = 0
    instrument.registers[0x0419] = 9000

    assert gripper.read_position() == 9000


def test_120_alarm_stops_and_disables_gripper():
    gripper, instrument, logger = make_gripper(MODEL_CTAG2F120)
    instrument.registers[0x0612] = 0x02

    assert gripper.detect_warnings() is False
    assert gripper.safe is False
    assert instrument.writes == [(0x0104, 0, 6), (0x0100, 0, 6)]
    assert "0x0002" in logger.errors[0]


def test_parameter_ranges_are_enforced():
    gripper, _, _ = make_gripper(MODEL_CTAG2F120)

    try:
        gripper.write_acceleration(5001)
    except ValueError as error:
        assert "[0, 5000]" in str(error)
    else:
        raise AssertionError("acceleration=5001 must be rejected")


def test_120_reads_hardware_torque_and_position_reached():
    gripper, instrument, _ = make_gripper(MODEL_CTAG2F120)
    instrument.registers.update({0x0601: 1, 0x0602: 0, 0x0604: 1, 0x0612: 0})
    assert gripper.read_motion_status() == dict(
        torque_reached=True, position_reached=False, ready=True, alarm=0,
    )
    instrument.registers.update({0x0601: 0, 0x0602: 1})
    assert gripper.read_motion_status()['position_reached'] is True
    assert gripper.read_motion_status()['torque_reached'] is False
    assert instrument.writes == []


def test_90d_reads_servo_status_bit_masks_and_alarm_b():
    gripper, instrument, _ = make_gripper(MODEL_CTAG2F90D)
    instrument.registers[0x0401] = 0x8018
    assert gripper.read_motion_status() == dict(
        torque_reached=True, position_reached=False, ready=True, alarm=0,
    )
    instrument.registers[0x0401] = 0x8011
    status = gripper.read_motion_status()
    assert status['position_reached'] is True
    assert status['torque_reached'] is False
    instrument.registers[0x0401] = 0x8004  # Zero speed is not completion.
    status = gripper.read_motion_status()
    assert not status['position_reached'] and not status['torque_reached']
    instrument.registers[0x0403] = 2
    assert gripper.read_motion_status()['alarm'] == 0x20000
    assert instrument.writes == []
