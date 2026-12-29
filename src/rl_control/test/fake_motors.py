"""假馬達：用虛擬序列埠（pty）模擬 23 顆 Dynamixel，給 test_node.py 用。真的 SDK、真的 driver 可以直接連上來。

    python3 fake_motors.py <資料夾>      # 建立 <資料夾>/U2D2_P1～P3，從 stdin 收命令
命令：power off|on（全部斷電／上電，上電後扭力是關的）、unplug P3、plug P3（拔、插 USB）、freeze on|off（讀值卡住）、
      set ID 位址 長度 值、gains（全部馬達的 P I D）、get（印出全部馬達的 goal／pos／torque／speed，一行 JSON）、clearlog、log（印出目標變化紀錄）、
      mute ID 次數（接下來幾次直接問它都不回應）
"""
import json
import os
import pty
import select
import sys
import time
import tty

from dynamixel_sdk.protocol2_packet_handler import Protocol2PacketHandler

CRC = Protocol2PacketHandler()
WIRING = {"P1": list(range(1, 10)), "P2": [22, 23], "P3": list(range(10, 22))}
STAND = [3027, 1926, 2046, 2044, 1024, 2144, 2024, 2049, 2048, 2048, 2021, 1766, 2498, 2281, 2021, 2048, 2075, 2330, 1598, 1815, 2075, 2048, 2048]


def crc(b):
    return CRC.updateCRC(0, b, len(b))


class Motor:
    def __init__(self, i):
        self.i, self.r = i, bytearray(160)
        self.pos = float(STAND[i - 1])
        self.t = time.monotonic()
        self.put(116, 4, STAND[i - 1])
        self.put(144, 2, 152 + i % 3)
        self.put(84, 2, 800)
        self.frozen = False

    def get(self, a, n):
        return int.from_bytes(self.r[a:a + n], "little")

    def put(self, a, n, v):
        self.r[a:a + n] = int(v).to_bytes(n, "little", signed=v < 0)

    def update(self):
        now = time.monotonic()
        dt, self.t = now - self.t, now
        if self.frozen:
            return
        old = self.pos
        if self.r[64]:
            sp = self.get(112, 4) or 260                     # Profile Velocity，0 = 不限（給一個馬達極速）
            step, d = sp * 0.229 * 4096 / 60 * dt, self.get(116, 4) - self.pos
            self.pos += max(-step, min(step, d))
        self.put(132, 4, round(self.pos))
        self.put(128, 4, round((self.pos - old) / max(dt, 1e-3) * 60 / 4096 / 0.229))
        self.put(126, 2, self.i)


class Port:
    def __init__(self, name, folder, motors):
        self.name, self.link, self.motors, self.buf = name, os.path.join(folder, "U2D2_" + name), motors, b""
        self.fd = self.sl = None
        self.plug()

    def plug(self):
        self.fd, self.sl = pty.openpty()
        tty.setraw(self.fd), tty.setraw(self.sl)
        if os.path.lexists(self.link):
            os.remove(self.link)
        os.symlink(os.ttyname(self.sl), self.link)

    def unplug(self):
        os.remove(self.link)
        os.close(self.sl), os.close(self.fd)
        self.fd = None

    def feed(self, on, log):
        self.buf += os.read(self.fd, 4096)
        while True:
            k = self.buf.find(b"\xff\xff\xfd\x00")
            if k < 0 or len(self.buf) < k + 7:
                return
            n = int.from_bytes(self.buf[k + 5:k + 7], "little") + 7
            if len(self.buf) < k + n:
                return
            p, self.buf = self.buf[k:k + n], self.buf[k + n:]
            if crc(p[:-2]) == int.from_bytes(p[-2:], "little") and on:
                self.handle(p[4], p[7], p[8:-2].replace(b"\xff\xff\xfd\xfd", b"\xff\xff\xfd"), log)

    def reply(self, i, params=b"", err=0):
        p = params.replace(b"\xff\xff\xfd", b"\xff\xff\xfd\xfd")
        h = b"\xff\xff\xfd\x00" + bytes([i]) + (len(p) + 4).to_bytes(2, "little") + b"\x55" + bytes([err]) + p
        return h + crc(h).to_bytes(2, "little")

    def handle(self, i, ins, p, log):
        out = b""
        m = self.motors.get(i)
        if m and MUTE.get(i, 0) > 0:
            MUTE[i] -= 1
            return
        if ins == 1 and m:
            out = self.reply(i, b"\xfc\x03\x2d")
        elif ins == 2 and m:
            m.update()
            a, n = p[0] | p[1] << 8, p[2] | p[3] << 8
            out = self.reply(i, bytes(m.r[a:a + n]))
        elif ins == 3 and m:
            m.update()
            a = p[0] | p[1] << 8
            m.r[a:a + len(p) - 2] = p[2:]
            log.append((round(time.monotonic(), 4), i, "reg%d" % a, int.from_bytes(p[2:], "little")))
            out = self.reply(i)
        elif ins == 0x82:
            a, n = p[0] | p[1] << 8, p[2] | p[3] << 8
            for j in p[4:]:
                if j in self.motors:
                    self.motors[j].update()
                    out += self.reply(j, bytes(self.motors[j].r[a:a + n]))
        elif ins == 0x83:
            a, n = p[0] | p[1] << 8, p[2] | p[3] << 8
            for k in range(4, len(p), n + 1):
                q = self.motors.get(p[k])
                if q:
                    q.update()
                    old = q.get(116, 4), q.get(112, 4)
                    q.r[a:a + n] = p[k + 1:k + 1 + n]
                    new = q.get(116, 4), q.get(112, 4)
                    if new != old:
                        log.append((round(time.monotonic(), 4), q.i, *new))
        if out:
            os.write(self.fd, out)


MUTE = {}                                      # ID → 接下來幾個直接問它的封包不回應


def main():
    folder = sys.argv[1]
    M = {i: Motor(i) for i in range(1, 24)}
    ports = {n: Port(n, folder, {i: M[i] for i in ids}) for n, ids in WIRING.items()}
    on, log = True, []
    print("ready", flush=True)
    while True:
        fds = {p.fd: p for p in ports.values() if p.fd is not None}
        for fd in select.select([*fds, 0], [], [])[0]:
            if fd:
                fds[fd].feed(on, log)
                continue
            line = sys.stdin.readline()
            if not line:
                return
            c = line.split()
            if c[0] == "power":
                on = c[1] == "on"
                if on:
                    for m in M.values():
                        m.r[64] = 0
                        m.put(116, 4, round(m.pos)), m.put(112, 4, 0)
                        m.put(80, 4, 0), m.put(84, 2, 800)
            elif c[0] in ("plug", "unplug"):
                getattr(ports[c[1]], c[0])()
            elif c[0] == "freeze":
                for m in M.values():
                    m.frozen = c[1] == "on"
            elif c[0] == "set":
                M[int(c[1])].put(int(c[2]), int(c[3]), int(c[4]))
            elif c[0] == "mute":
                MUTE[int(c[1])] = int(c[2])
            elif c[0] == "clearlog":
                log.clear()
            if c[0] == "get":
                for m in M.values():
                    m.update()
                print(json.dumps({m.i: [m.get(116, 4), round(m.pos), m.r[64], m.get(112, 4)] for m in M.values()}), flush=True)
            elif c[0] == "gains":
                print(json.dumps({m.i: [m.get(84, 2), m.get(82, 2), m.get(80, 2)] for m in M.values()}), flush=True)
            elif c[0] == "log":
                print(json.dumps(log), flush=True)
            else:
                print("ok", flush=True)


if __name__ == "__main__":
    main()
