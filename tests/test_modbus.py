import os
import time

import pytest
from robot_application_toolkit.modbus import ModbusMaster, SerialLine, decode, frame, request_frame


def test_coils_lsb_first_clipped_and_single_write_echo():
    assert request_frame(1, 1, 0, 8, []) == bytes.fromhex("0101000000083dcc")
    assert decode(request_frame(1, 1, 0, 10, []), bytes.fromhex("010102a50382ad")) == [
        1,
        0,
        1,
        0,
        0,
        1,
        0,
        1,
        1,
        1,
    ]
    on = request_frame(1, 5, 0, 1, [1])
    assert on == bytes.fromhex("01050000ff008c3a")
    assert decode(on, on) == [1]
    with pytest.raises(OSError, match="echo"):
        decode(on, bytes.fromhex("010500000000cdca"))


def test_register_byte_order_and_faults():
    request = request_frame(7, 3, 0, 2, [])
    assert decode(request, bytes.fromhex("07030400011234c084")) == [1, 0x1234]
    for payload, error in [
        ("078302", "exception 0x02"),
        ("06030400011234", "slave"),
        ("07040400011234", "function"),
        ("0703020001", "size"),
    ]:
        with pytest.raises(OSError, match=error):
            decode(request, frame(bytes.fromhex(payload)))
    with pytest.raises(OSError, match="CRC"):
        decode(request, bytes.fromhex("07030400011234c085"))


def test_serial_line_exclusive_and_bounded():
    master, slave = os.openpty()
    settings = (os.ttyname(slave), 9600, "none", 1, 0.03)
    line = SerialLine(*settings)
    try:
        with pytest.raises(BlockingIOError):
            SerialLine(*settings)
        with pytest.raises(TimeoutError):
            line.exchange(request_frame(1, 1, 0, 8, []), 0)
        assert os.read(master, 32) == bytes.fromhex("0101000000083dcc")
    finally:
        line.close()
        os.close(slave)
        os.close(master)


def test_simulation_isolates_slaves_and_tables_and_checks_write_policy():
    bus = ModbusMaster(None, [(7, 6, 0), (7, 5, 0)])
    end = time.time() + 1
    for args in [
        (0, 1, 0, 1, []),
        (248, 1, 0, 1, []),
        (7, 3, 0, 126, []),
        (7, 1, 65535, 2, []),
        (7, 1, 0, 0, []),
        (7, 1, 0, 1, [1]),
        (7, 15, 0, 1, [1]),
        (7, 5, 0, 1, [2]),
        (7, 5, 255, 1, [1]),
        (7, 6, 0, 1, [1]),
        (7, 5, 0, 1, [1], end - 2),
    ]:
        with pytest.raises(ValueError):
            bus.transact(*args)
    assert bus.transact(7, 6, 0, 1, [65432], end) == [65432]
    assert bus.transact(7, 3, 0, 2, []) == [65432, 0]
    for slave, function in ((7, 1), (7, 4), (8, 3)):
        assert bus.transact(slave, function, 0, 1, []) == [0]
