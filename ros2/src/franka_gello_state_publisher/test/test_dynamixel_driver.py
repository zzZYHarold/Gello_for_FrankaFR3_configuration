import os
from threading import Lock
from unittest import mock

import pytest
from dynamixel_sdk import (
    COMM_RX_CORRUPT, COMM_RX_TIMEOUT, COMM_SUCCESS, COMM_TX_FAIL, GroupSyncWrite, PacketHandler,
)

from franka_gello_state_publisher.dynamixel.driver import DynamixelDriver, _GelloPortHandler


def test_partial_reads_share_one_timeout():
    port = _GelloPortHandler("fake")
    port.ser = mock.Mock()
    port.ser.read.side_effect = [b"ab", b"", b"c", b"", b""]
    port.packet_timeout = 40
    port.getTimeSinceStart = mock.Mock(side_effect=[12, 35, 41])
    with mock.patch("select.select") as wait:
        wait.side_effect = [([port.ser], [], []), ([], [], [])]
        assert port.readPort(4) == b"ab"
        wait.assert_not_called()
        assert port.readPort(2) == b"c"
        assert port.readPort(1) == b""
        assert port.readPort(1) == b""  # already expired
        assert wait.call_args_list == [
            mock.call([port.ser], [], [], 0.028),
            mock.call([port.ser], [], [], 0.005),
        ]


@pytest.mark.parametrize("partial, expected", [(b"", COMM_RX_TIMEOUT), (b"\xff", COMM_RX_CORRUPT)])
def test_serial_timeout_and_recovery(partial, expected):
    master, slave = os.openpty()
    port = _GelloPortHandler(os.ttyname(slave))
    handler = PacketHandler(2.0)
    try:
        assert port.setBaudRate(115200)
        os.write(master, partial)
        port.setPacketTimeoutMillis(10)
        _, result, _ = handler.readRx(port, 1, 4)
        assert result == expected

        packet = bytes([255, 255, 253, 0, 1, 8, 0, 85, 0, 42, 0, 0, 0])
        crc = handler.updateCRC(0, packet, len(packet))
        os.write(master, packet + crc.to_bytes(2, "little"))
        port.setPacketTimeoutMillis(50)
        data, result, _ = handler.readRx(port, 1, 4)
        assert result == COMM_SUCCESS
        assert data == [42, 0, 0, 0]
    finally:
        if port.is_open:
            port.closePort()
        os.close(master)
        os.close(slave)


def test_write_succeeds_after_failed_write():
    driver = DynamixelDriver.__new__(DynamixelDriver)
    driver._ids = [1, 2]
    driver._lock = Lock()
    driver._packetHandler = mock.Mock()
    driver._packetHandler.syncWriteTxOnly.side_effect = [COMM_TX_FAIL, COMM_SUCCESS]
    group_sync_write = GroupSyncWrite(mock.Mock(), driver._packetHandler, 84, 2)
    driver._groupSyncWriteHandlers = {"kp_p": group_sync_write}
    driver._ctrl_table = {"kp_p": {"addr": 84, "len": 2}}

    with pytest.raises(RuntimeError, match="Failed to syncwrite kp_p"):
        driver.write_value_by_name("kp_p", [5, 5])
    driver.write_value_by_name("kp_p", [5, 5])

    assert driver._packetHandler.syncWriteTxOnly.call_count == 2
