"""讀 PS5（DualSense）／Xbox 搖桿：直接讀 /dev/input/js*，不需要 ROS。從 kid_rl_ws 的 rl_deploy/pad.py 複製（12-27）。

小黑的核心沒有 hid-playstation → 走 hid-generic，軸和按鍵的編號不同；用「有沒有 BTN_C」分辨，兩種都支援。
"""

from __future__ import annotations

import fcntl
import glob
import os
import struct
import threading
import time

ABS_X, ABS_Y, ABS_Z, ABS_RX, ABS_HAT0Y, BTN_C = 0x00, 0x01, 0x02, 0x03, 0x11, 0x132
GENERIC = {n: 0x130 + i for i, n in enumerate(("square", "cross", "circle", "triangle", "l1", "r1", "l2", "r2", "create", "options"))}
PLAYSTATION = dict(cross=0x130, circle=0x131, triangle=0x133, square=0x134, l1=0x136, r1=0x137, l2=0x138, r2=0x139,
                   create=0x13A, options=0x13B)
# Xbox（藍牙或 USB）：A X Y 的位置 = PS5 的 × □ △，所以共用同一組名字。藍牙右搖桿是 ABS_Z（扳機是 GAS/BRAKE），USB（xpad）是 ABS_RX。
XBOX = dict(cross=0x130, circle=0x131, square=0x133, triangle=0x134, l1=0x136, r1=0x137, create=0x13A, options=0x13B)
ABS_GAS = 0x09


class Pad:
    """在背景讀 js 裝置。ax：{ABS 代碼: −1～1}；down：按著的鍵名；presses：還沒處理的「剛按下」。"""

    def __init__(self, say):
        self.say, self.ok, self.ax, self.down, self.presses = say, False, {}, set(), []
        self.lock = threading.Lock()
        threading.Thread(target=self._run, daemon=True).start()

    @staticmethod
    def _open():
        for p in sorted(glob.glob("/dev/input/js*")):
            try:
                fd = os.open(p, os.O_RDONLY)
            except OSError as e:
                yield None, p, str(e)
                continue
            b = bytearray(128)
            fcntl.ioctl(fd, 0x80006A13 | (len(b) << 16), b)
            name = b.split(b"\0")[0].decode(errors="replace")
            if any(k in name for k in ("DualSense", "Wireless Controller", "X-Box", "Xbox")) and not any(k in name for k in ("Motion", "Touchpad")):
                yield fd, p, name
                return
            os.close(fd)

    def _run(self):
        while True:                                          # 整個比賽都開著：什麼錯都不能讓這個執行緒停掉
            try:
                self._loop()
            except Exception as e:                           # 例如剛打開搖桿就斷線
                self.say(f"讀搖桿出錯，重來：{type(e).__name__}：{e}")
                time.sleep(1.0)

    def _loop(self):
        told = None
        while True:
            fd = None
            for fd, p, name in self._open():
                if fd is None and told != name:
                    told = name
                    self.say(f"❌ 開不了 {p}：{name}")
            if fd is None:
                if told is None:
                    told = "none"
                    self.say("等搖桿…（按搖桿的 PS／Xbox 鍵連線；沒有要用就不用理）")
                time.sleep(1.0)
                continue
            try:
                self._read(fd, p, name)
            except OSError as e:
                self.say(f"⚠️ 搖桿斷線（{e.strerror}）")
            finally:
                with self.lock:
                    self.ok, self.ax, self.down, self.presses = False, {}, set(), []
                os.close(fd)
                told = None
            time.sleep(0.5)

    def _read(self, fd, p, name):
        xbox = "xbox" in name.lower().replace("-", "")
        am, bm = bytearray(64), bytearray(1024)
        fcntl.ioctl(fd, 0x80406A32, am)
        fcntl.ioctl(fd, 0x84006A34, bm)
        nb = bytearray(1)
        fcntl.ioctl(fd, 0x80016A12, nb)
        codes = struct.unpack("<512H", bm)[:nb[0]]
        generic = BTN_C in codes
        nax = bytearray(1)
        fcntl.ioctl(fd, 0x80016A11, nax)
        axes = am[:nax[0]]
        if xbox:
            table, self.right_x, kind = XBOX, (ABS_Z if ABS_GAS in axes else ABS_RX), "Xbox"
            if self.right_x not in axes or not set(XBOX.values()) <= set(codes):
                self.say(f"❌ 認不得這支 Xbox 搖桿的排列，不使用：軸 {[hex(c) for c in axes]} 鍵 {[hex(c) for c in codes]}")
                while os.read(fd, 8):                    # 只等它斷線；ok 維持 False → 站立
                    pass
                raise OSError(0, "讀不到資料")
        else:
            table, self.right_x, kind = (GENERIC, ABS_Z, "hid-generic") if generic else (PLAYSTATION, ABS_RX, "hid-playstation")
        names = {c: n for n, c in table.items()}
        self.say(f"✅ 搖桿 {name}（{p}，{kind}，{nb[0]} 鍵）")
        while True:
            raw = os.read(fd, 8)
            if len(raw) < 8:
                raise OSError(0, "讀不到資料")
            _, v, typ, num = struct.unpack("<IhBB", raw)
            init, typ = typ & 0x80, typ & 0x7F
            with self.lock:
                self.ok = True
                if typ == 2:
                    c = am[num]
                    old = self.ax.get(c, 0.0)
                    self.ax[c] = v / 32767.0
                    if c == ABS_HAT0Y and not init and abs(self.ax[c]) > 0.5 >= abs(old):
                        self.presses.append("up" if v < 0 else "down")
                elif typ == 1 and num < len(codes) and codes[num] in names:
                    n = names[codes[num]]
                    if v:
                        self.down.add(n)
                        if not init:
                            self.presses.append(n)
                    else:
                        self.down.discard(n)

    def get(self):
        """(連著嗎, 前, 左, 左轉, 按著的鍵, 剛按下的鍵)"""
        with self.lock:
            pr, self.presses = self.presses, []
            if not self.ok:
                return False, 0.0, 0.0, 0.0, set(), []
            a = self.ax
            return True, -a.get(ABS_Y, 0.0), -a.get(ABS_X, 0.0), -a.get(self.right_x, 0.0), set(self.down), pr
