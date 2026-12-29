# BMI270 加速度センサー最小ドライバ（加速度のみ使用）

import time
import ubinascii
import uzlib


# BMI270 初期化用コンフィグ（Bosch Sensortec BMI270-Sensor-API、
# BSD-3-Clause。zlib圧縮+base64で埋め込み）
_BMI270_CONFIG_B64 = (
    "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"
)


class BMI270:
    """BMI270 加速度のみ。accel() は (ax, ay, az) を g 単位で返す。"""

    def __init__(self, i2c, addr=0x68):
        self.i2c = i2c
        self.addr = addr
        chip = self._read(0x00, 1)[0]
        if chip != 0x24:
            raise OSError("BMI270 chip id 0x%02x" % chip)
        # 初期化シーケンス（データシート Quick Start）
        self._write(0x7C, 0x00)          # adv_power_save 無効
        time.sleep_ms(1)
        self._write(0x59, 0x00)          # コンフィグ読み込み準備
        import ubinascii
        import uzlib
        config = uzlib.decompress(ubinascii.a2b_base64(_BMI270_CONFIG_B64))
        for i in range(0, len(config), 32):
            self.i2c.writeto_mem(self.addr, 0x5E, config[i:i + 32])
        self._write(0x59, 0x01)          # コンフィグ読み込み完了
        time.sleep_ms(20)
        status = self._read(0x21, 1)[0]
        if not (status & 0x01):
            raise OSError("BMI270 config load failed 0x%02x" % status)
        self._write(0x40, 0xA8)          # ACC_CONF: 100Hz
        self._write(0x41, 0x00)          # ACC_RANGE: +-2g
        self._write(0x7D, 0x04)          # PWR_CTRL: 加速度のみ有効
        time.sleep_ms(10)

    def _read(self, reg, n):
        return self.i2c.readfrom_mem(self.addr, reg, n)

    def _write(self, reg, val):
        self.i2c.writeto_mem(self.addr, reg, bytes([val]))

    def accel(self):
        d = self._read(0x0C, 6)
        out = []
        for i in (0, 2, 4):
            v = d[i] | (d[i + 1] << 8)
            if v >= 32768:
                v -= 65536
            out.append(v / 16384.0)
        return tuple(out)
