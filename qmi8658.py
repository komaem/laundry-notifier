# QMI8658 加速度センサー最小ドライバ（加速度のみ使用）
# 初期化値: CTRL1 AI=1（アドレス自動増加）、CTRL2 ±8g/125Hz、CTRL7 加速度のみ有効化

import struct
import time

_WHO_AM_I = 0x00
_CTRL1 = 0x02
_CTRL2 = 0x03
_CTRL7 = 0x08
_AX_L = 0x35

EXPECTED_ID = 0x05
_SCALE = 4096.0  # ±8g: 32768 / 8


class QMI8658:
    def __init__(self, i2c, addr=0x6B):
        self.i2c = i2c
        self.addr = addr
        chip_id = self._read(0x00, 1)[0]
        if chip_id != EXPECTED_ID:
            raise RuntimeError("QMI8658 not found: id=0x%02x" % chip_id)
        self._write(_CTRL1, 0x40)
        self._write(_CTRL2, 0x26)  # ±8g (aFS=010), 125Hz
        self._write(_CTRL7, 0x01)  # accel enable
        time.sleep_ms(50)

    def _write(self, reg, val):
        self.i2c.writeto_mem(self.addr, reg, bytes([val]))

    def _read(self, reg, n):
        return self.i2c.readfrom_mem(self.addr, reg, n)

    def accel(self):
        """(ax, ay, az) を g 単位で返す"""
        raw = self._read(_AX_L, 6)
        x, y, z = struct.unpack("<hhh", raw)
        return x / _SCALE, y / _SCALE, z / _SCALE
