# -*- coding: utf-8 -*-

from __future__ import absolute_import, division, print_function, unicode_literals
from battery import Battery, Cell
from utils import bytearray_to_string, logger
from struct import unpack_from
import sys

class EVTVTeslaBMS(Battery):
    BATTERYTYPE = "EVTV Tesla BMS CAN"

    # CAN Frame IDs (standard, not extended)
    CAN_ID_150 = 0x150
    CAN_ID_68F = 0x68F
    CAN_ID_650 = 0x650
    CAN_ID_651 = 0x651
    CAN_ID_652 = 0x652

    def __init__(self, port, baud, address):
        super(EVTVTeslaBMS, self).__init__(port, baud, address)
        self.type = self.BATTERYTYPE
        self.device_address = int.from_bytes(address, byteorder="big") if address is not None else 0
        self.cell_count = 6  # Default, can be updated from CAN data
        self.cells = [Cell(False) for _ in range(self.cell_count)]
        self.voltage = 0
        self.current = 0
        self.capacity_remain = 0
        self.max_cell_voltage = 0
        self.min_cell_voltage = 0
        self.average_cell_voltage = 0
        self.max_temperature = 0
        self.min_temperature = 0
        self.high_voltage_cutoff = 0
        self.low_voltage_cutoff = 0
        self.hardware_version = None
        self.serial_number = None
        self.poll_interval = 1000

    def connection_name(self) -> str:
        return f"CAN socketcan:{self.port}" + (f"__{self.device_address}" if self.device_address != 0 else "")

    def unique_identifier(self) -> str:
        return self.port + ("__" + bytearray_to_string(self.address).replace("\\", "0") if self.address is not None else "")

    def test_connection(self):
        result = False
        try:
            result = self.get_settings()
            result = result and self.refresh_data()
        except Exception:
            (
                exception_type,
                exception_object,
                exception_traceback,
            ) = sys.exc_info()
            file = exception_traceback.tb_frame.f_code.co_filename
            line = exception_traceback.tb_lineno
            logger.error(f"Exception occurred: {repr(exception_object)} of type {exception_type} in {file} line #{line}")
            result = False
        return result

    def get_settings(self):
        # No static settings, all from CAN frames
        if len(self.cells) == 0:
            for _ in range(self.cell_count):
                self.cells.append(Cell(False))
        return True

    def refresh_data(self):
        result = self.decode_can()
        return result

    def decode_can(self):
        # Parse all CAN messages in the cache
        data_check = 0
        for frame_id, data in self.can_transport_interface.can_message_cache_callback().items():
            if frame_id == self.CAN_ID_150:
                # Pack Current (int16), Pack Voltage (uint16), Pack AmpHours (int16), MaxTemp (uint8), MinTemp (uint8)
                if len(data) >= 8:
                    self.current = unpack_from('<h', data, 0)[0] / 10.0  # A, signed
                    self.voltage = unpack_from('<H', data, 2)[0] / 10.0  # V
                    self.capacity_remain = unpack_from('<h', data, 4)[0] / 10.0  # Ah, signed
                    self.max_temperature = data[6]
                    self.min_temperature = data[7]
                    data_check |= 1
            elif frame_id == self.CAN_ID_68F:
                # Sequence (uint8), TotalModules (uint8), 6 cell voltages (uint8 each)
                if len(data) >= 8:
                    self.cell_count = 6
                    for i in range(6):
                        voltage = data[2 + i] / 100.0 + 2.0  # V
                        if len(self.cells) <= i:
                            self.cells.append(Cell(False))
                        self.cells[i].voltage = voltage
                    data_check |= 2
            elif frame_id == self.CAN_ID_651:
                # LowCellVoltage (uint16), HighCellVoltage (uint16), AverageCellVoltage (uint16)
                if len(data) >= 6:
                    self.min_cell_voltage = unpack_from('<H', data, 0)[0] / 1000.0
                    self.max_cell_voltage = unpack_from('<H', data, 2)[0] / 1000.0
                    self.average_cell_voltage = unpack_from('<H', data, 4)[0] / 1000.0
                    data_check |= 4
            elif frame_id == self.CAN_ID_652:
                # HighVoltageCutoff (uint16), LowVoltageCutoff (uint16)
                if len(data) >= 8:
                    self.high_voltage_cutoff = unpack_from('<H', data, 4)[0] / 1000.0
                    self.low_voltage_cutoff = unpack_from('<H', data, 6)[0] / 1000.0
                    data_check |= 8
        # Consider data valid if at least pack and cell voltages are present
        return data_check & 3 == 3

