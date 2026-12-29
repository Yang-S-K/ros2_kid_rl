"""小人型的馬達層：掃描、同步讀寫、扭力、斷線重連、電壓。不碰 ROS、不認得 policy。

行為照 motor_control/driver_node.py：
  - 以埠為單位隔離，一個埠出錯只影響那個埠，背景重連
  - 開機不洩力、不動馬達：扭力開著的馬達，目標沿用它原本的 Goal Position
  - 寫入一律是 加速度(4)＋速度(4)＋位置(4)
跟它不同的地方：
  - 每圈固定讀 電流＋速度＋位置（policy 要用速度），不能關
  - 開扭力前先把目標改成現在的位置並寫進馬達，再開扭力
  - 某個埠連續讀不到超過 LOST_S（例如斷電），讀回來時會重新確認扭力，不沿用斷電前的紀錄
"""

from __future__ import annotations

import collections
import statistics
import threading
import time

from dynamixel_sdk import COMM_SUCCESS, GroupSyncRead, GroupSyncWrite, PacketHandler, PortHandler

from . import fast_port

PORTS = ("/dev/U2D2_P1", "/dev/U2D2_P2", "/dev/U2D2_P3")
ALL_IDS = tuple(range(1, 24))                  # 1～21 身體、22～23 頭
ADDR_PID, FACTORY_PD = 80, (800, 0)            # 位置增益 D(2)＋I(2)＋P(2)，在 RAM，馬達斷電就回出廠的 P 800、D 0
ADDR_TORQUE, ADDR_WRITE, ADDR_GOAL, ADDR_READ, ADDR_VOLT = 64, 108, 116, 126, 144
LEN_WRITE, LEN_READ = 12, 10                   # 讀：電流(2)＋速度(4)＋位置(4)
ERR_MASK = 0x7F                                # 狀態封包的 bit7 = 警報，指令照樣有執行，不算錯
LOST_S = 0.2
VOLT_KEEP_S = 10.0


def _signed(v: int, bits: int) -> int:
    return v - (1 << bits) if v >> (bits - 1) else v


class Motor:
    __slots__ = ("pos", "vel", "cur", "goal", "speed", "accel", "torque", "pd", "pd_try")

    def __init__(self):
        self.pos = self.goal = None            # 還沒讀到／還沒有目標
        self.vel = self.cur = self.speed = self.accel = 0
        self.torque = None                     # True／False；None = 不知道（沒連上、剛斷過）
        self.pd, self.pd_try = None, 0         # 上次寫進去的 (P, D)；None = 不知道


class KidBus:
    def __init__(self, ports=PORTS, baud=1000000, ids=ALL_IDS, log=None):
        self.log = log or (lambda level, msg: None)
        self.port_names, self.baud, self.ids = list(ports), baud, tuple(ids)
        self.m = {i: Motor() for i in ids}
        self.ports: dict = {}                  # 埠名 → {ph, gr, gw, ids, alive, t_ok, lost}
        self.id_port: dict = {}                # 馬達 ID → 埠名（只有活著的）
        self.t_read, self.t_write, self.fails = {}, {}, collections.Counter()      # 最近一圈每個埠花幾 ms、累計失敗
        self.torque_changed = False            # 扭力狀態有變，要發布
        self._busy = set()                     # 正在重連的埠
        self._recheck: list = []               # 讀回來後要重新確認扭力的 ID
        self._volt, self._volt_i = {}, 0
        self._closing = False
        self.pk = PacketHandler(2.0)
        self.log("info", f"USB latency_timer = {fast_port.apply(ports)} ms")
        for n in self.port_names:
            self._open(n)
        for _ in range(2):                     # 偶爾會有一顆剛好沒回應，不再問的話它整場都不會動
            for n, p in self.ports.items():
                for i in [i for i in self.ids if i not in self.id_port]:
                    if self._find(p["ph"], p["gr"], i):
                        p["ids"].append(i)
                        self.id_port[i] = n
                        self.log("info", f"{n}：ID {i} 再問一次有回應")
        lost = [i for i in self.ids if i not in self.id_port]
        self.log("warn" if lost else "info", f"共連接 {len(self.id_port)} 顆馬達，沒找到：{lost or '無'}")

    # ── 連線 ──────────────────────────────────────────────────────────
    def _find(self, ph, gr, i: int) -> bool:
        """問一顆馬達在不在。在的話讀扭力和原本的目標，加進讀取清單。"""
        if self.pk.ping(ph, i)[1] != COMM_SUCCESS:
            return False
        m = self.m[i]
        m.torque = bool(self._read_torque(ph, i))
        m.goal = None                          # None → 第一次讀到位置時用現在位置
        if m.torque:                           # 用原本的目標，不然每重開一次，負重的關節就往下沉一點
            v, res, err = self.pk.read4ByteTxRx(ph, i, ADDR_GOAL)
            if res == COMM_SUCCESS and not err & ERR_MASK:
                m.goal = _signed(v, 32)
        gr.addParam(i)
        return True

    def _open(self, name: str, quiet: bool = False) -> bool:
        """quiet：不印訊息。不能用「暫時換掉 self.log」的做法：好幾個埠同時重連會互相蓋掉，訊息就永遠不見了（12-26 小黑實際發生）。"""
        log = (lambda level, msg: None) if quiet else self.log
        old = self.ports.get(name, {}).get("ids")
        try:
            ph = PortHandler(name)
            if not (ph.openPort() and ph.setBaudRate(self.baud)):
                raise OSError("openPort 失敗")
        except Exception as e:                 # 裝置不存在時 SDK 是丟例外，不是回 False
            log("warn", f"無法開啟 {name}：{e}")
            return False
        gr = GroupSyncRead(ph, self.pk, ADDR_READ, LEN_READ)
        found = [i for i in old or [i for i in self.ids if i not in self.id_port] if self._find(ph, gr, i)]
        if found and old:                      # 重連：別顆有回應，少的那顆再問兩次
            found += [i for i in old if i not in found and (self._find(ph, gr, i) or self._find(ph, gr, i))]
        if not found:
            ph.closePort()
            log("warn", f"{name} 上沒有找到馬達")
            return False
        self.ports[name] = dict(ph=ph, gr=gr, gw=GroupSyncWrite(ph, self.pk, ADDR_WRITE, LEN_WRITE), ids=found, alive=True,
                                t_ok=time.monotonic(), lost=False)
        for i in found:
            self.id_port[i] = name
        self.torque_changed = True
        self.log("info", f"{name}：ID {found}，扭力開著 {[i for i in found if self.m[i].torque] or '無'}")
        return True

    def _read_torque(self, ph, i):
        """→ 1／0；讀不到回 None。"""
        for _ in range(3):
            try:
                v, res, err = self.pk.read1ByteTxRx(ph, i, ADDR_TORQUE)
                if res == COMM_SUCCESS and not err & ERR_MASK:
                    return 1 if v else 0
            except Exception:
                return None
        return None

    def _port_error(self, name: str, e) -> None:
        """USB 斷線這類 I/O 例外：隔離這個埠，背景每秒重試，直到連上。"""
        if name in self._busy or self._closing:
            return
        self._busy.add(name)
        p = self.ports[name]
        p["alive"] = False
        for i in p["ids"]:
            self.id_port.pop(i, None)
            self.m[i].torque = None
        self.torque_changed = True
        self.log("error", f"{name} 讀寫出錯（{e}），先隔離，背景重連")
        threading.Thread(target=self._reconnect, args=(name,), daemon=True).start()

    def _reconnect(self, name: str) -> None:
        try:
            self.ports[name]["ph"].closePort()
        except Exception:
            pass
        first = True
        while not self._closing:
            time.sleep(1.0)
            try:
                ok = self._open(name, quiet=not first)      # 重試時不要一直洗版
            except Exception:
                ok = False
            if ok:
                self.log("info", f"{name} 重連成功，{len(self.ports[name]['ids'])} 顆馬達")
                break
            first = False
        self._busy.discard(name)

    # ── 每圈 ──────────────────────────────────────────────────────────
    def read(self) -> set:
        """讀全部馬達，回傳這次真的讀到的 ID。讀不到的保留舊值，但不在回傳裡。"""
        got = set()
        self.t_read = {}
        for name, p in list(self.ports.items()):
            if not p["alive"]:
                continue
            gr, t0 = p["gr"], time.perf_counter()
            try:
                ok = gr.txRxPacket() == COMM_SUCCESS
                self.t_read[name] = (time.perf_counter() - t0) * 1000
                if not ok:
                    self.fails[name] += 1
                now, n = time.monotonic(), 0
                for i in p["ids"]:
                    if not gr.isAvailable(i, ADDR_READ, LEN_READ):
                        continue
                    m, n = self.m[i], n + 1
                    m.cur = _signed(gr.getData(i, 126, 2), 16)
                    m.vel = _signed(gr.getData(i, 128, 4), 32)
                    m.pos = _signed(gr.getData(i, 132, 4), 32)
                    if m.goal is None:
                        m.goal = m.pos
                    got.add(i)
                if n == len(p["ids"]):
                    if p["lost"]:
                        p["lost"] = False
                        self._recheck += [i for i in p["ids"] if i not in self._recheck]
                    p["t_ok"] = now
                elif not p["lost"] and now - p["t_ok"] > LOST_S:
                    p["lost"] = True
                    for i in p["ids"]:
                        self.m[i].torque = None
                    self.torque_changed = True
                    self.log("warn", f"{name} 讀不到馬達（斷電？）：ID {p['ids']}")
            except Exception as e:
                self._port_error(name, e)
        for i in self._recheck[:3]:            # 一圈最多問 3 顆，不要卡住迴圈
            name = self.id_port.get(i)
            v = self._read_torque(self.ports[name]["ph"], i) if name else None
            if v is None and name:
                break                          # 還在開機，下一圈再問
            self._recheck.remove(i)
            if v is not None:
                self.m[i].torque, self.torque_changed = bool(v), True
                if not v:
                    self.m[i].goal = None      # 斷過電：舊目標不能再用，下一圈改用現在位置
        return got

    def write(self, skip=()) -> None:
        """把每顆的目標寫出去。skip = 這一圈不送的 ID。"""
        self.t_write = {}
        for name, p in list(self.ports.items()):
            if p["alive"]:
                self._write_port(name, p, [i for i in p["ids"] if i not in skip])

    def _write_port(self, name, p, ids) -> None:
        gw, n = p["gw"], 0
        t0 = time.perf_counter()
        gw.clearParam()
        for i in ids:
            m = self.m[i]
            if m.goal is None:
                continue
            gw.addParam(i, max(0, min(32767, int(m.accel))).to_bytes(4, "little") + max(0, min(1023, int(m.speed))).to_bytes(4, "little")
                        + max(0, min(4096, int(m.goal))).to_bytes(4, "little"))
            n += 1
        if n:
            try:
                gw.txPacket()
            except Exception as e:
                self._port_error(name, e)
        self.t_write[name] = (time.perf_counter() - t0) * 1000

    # ── 扭力、電壓 ────────────────────────────────────────────────────
    def set_torque(self, ids, on: bool) -> list:
        """逐顆開關（每顆約 1 ms，會卡住迴圈）。回傳沒成功的 ID。"""
        bad = []
        if on:                                 # 先讓目標 = 現在位置，再開扭力，才不會跳
            for i in ids:
                m = self.m.get(i)
                if m and m.pos is not None:
                    m.goal = m.pos
            for name, p in list(self.ports.items()):
                mine = [i for i in ids if self.id_port.get(i) == name]
                if p["alive"] and mine:
                    self._write_port(name, p, mine)
        for i in ids:
            name = self.id_port.get(i)
            if name is None:
                continue
            for _ in range(3):
                try:
                    res, err = self.pk.write1ByteTxRx(self.ports[name]["ph"], i, ADDR_TORQUE, int(on))
                except Exception:
                    break
                if res == COMM_SUCCESS and not err & ERR_MASK:
                    self.m[i].torque, self.torque_changed = on, True
                    break
            else:
                bad.append(i)
        return bad

    def set_pd(self, i: int, want: tuple) -> bool:
        """讓一顆馬達的位置增益 (P, D) 變成 want（I 固定 0）。每圈叫都可以：已經是了就不送，約 1 ms；失敗就下一圈再試，最多 3 次。
        回傳這一圈有沒有改成功。⚠️ 腿不要用：模型是照出廠 800/0/0 訓練的。"""
        m, name = self.m[i], self.id_port.get(i)
        if name is None or m.torque is None:   # 沒連上、斷電：回來時增益是出廠值，要重寫
            m.pd, m.pd_try = None, 0
            return False
        if m.pd == want:
            return False
        m.pd_try += 1
        try:
            data = [b for v in (want[1], 0, want[0]) for b in int(v).to_bytes(2, "little")]
            res, err = self.pk.writeTxRx(self.ports[name]["ph"], i, ADDR_PID, len(data), data)
            ok = res == COMM_SUCCESS and not err & ERR_MASK
        except Exception:                      # 下一圈的 read() 會處理斷線
            ok = False
        if ok or m.pd_try >= 3:
            if not ok:
                self.log("warn", f"ID {i} 的增益沒有設定成功（要 P {want[0]}、D {want[1]}），先照舊")
            m.pd, m.pd_try = want, 0
        return ok

    def read_voltage(self):
        """輪流讀一顆的電壓，回傳最近 10 秒讀值的中位數（V）；沒有就回 None。每秒叫一次就好。"""
        now, ids = time.monotonic(), sorted(self.id_port)
        if ids:
            i = ids[self._volt_i % len(ids)]
            self._volt_i += 1
            try:
                v, res, err = self.pk.read2ByteTxRx(self.ports[self.id_port[i]]["ph"], i, ADDR_VOLT)
                if res == COMM_SUCCESS and not err & ERR_MASK and 50 <= v <= 250:
                    self._volt[i] = (now, v / 10)
            except Exception:                  # 下一圈的 read() 會處理斷線
                pass
        self._volt = {i: x for i, x in self._volt.items() if now - x[0] < VOLT_KEEP_S}
        return statistics.median(v for _, v in self._volt.values()) if self._volt else None

    def close(self) -> None:
        """只關埠，不動扭力。"""
        self._closing = True
        for p in self.ports.values():
            try:
                p["ph"].closePort()
            except Exception:
                pass
