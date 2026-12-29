"""policy_node：取代 motor_control/driver_node，唯一使用馬達序列埠的程式，同時負責 RL policy。

    平常由 camera.launch.py 啟動。driver_node 原本的 topic 全部照舊，motion、傳統走路、網頁不用改。

每 20 ms 一圈：讀全部馬達 → 狀態機（policy 開著才推論）→ 寫全部馬達。
  - 哪些馬達歸 policy 由 state_machine.Controller 決定（policy.yaml 的 joints）。那些的 /joint_commands、/Head_Topic 會被丟掉，其他照做。
  - 迴圈裡不印訊息、不存檔，都丟給 recorder 的背景執行緒。

driver_node 原有的：
  收 /joint_commands、/Head_Topic、/set_torque、/set_motor_read、/latency_ping
  發 /joint_states、/joint_velocities、/joint_currents、/torque_state、/motor_timing、/latency_pong
新增的：
  發 /battery_voltage（Float32，V，每秒一次）
  發 /policy/state（String，JSON）：Controller.status() 的內容，有變化就發，另外每秒 10 次
  發 /policy/list（String，JSON 陣列）：全部 policy 的名稱，有人要才發
  收 /package/MotionBusy（Bool，motionpackage 發的）：動作清單播放中，這時不進場
  收 /policy/cmd（String，JSON），全部走同一個 topic，先後順序不會亂：
     {"op": "on", "name": "base", "seq": 1, "src": "策略的 node 名稱"}     開 policy
     {"op": "off", "seq": 2, "src": "…"}                                 關 policy
     {"op": "walk", "on": 1}                                            開始／停止踏步
     {"op": "vel", "v": [vx, vy, wz]}                                   速度（m/s、m/s、rad/s）
     {"op": "list"}                                                     要 policy 列表
  src 可以不寫；有寫的話，那個 node 不見了（策略結束或當掉）就自動停下、腿回 stand。
"""

from __future__ import annotations

import os

for _k in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS"):      # 一定要在 import numpy 之前。不設的話 Jetson 會空轉吃 6 顆 CPU
    os.environ.setdefault(_k, "1")

import json  # noqa: E402
import time  # noqa: E402

import rclpy  # noqa: E402
import yaml  # noqa: E402
from ament_index_python.packages import get_package_share_directory  # noqa: E402
from rcl_interfaces.msg import SetParametersResult  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import Bool, Float32, Int16MultiArray, String  # noqa: E402
from tku_msgs.msg import HeadPackage, SensorPackage, SensorSet  # noqa: E402

from . import state_machine as sm  # noqa: E402
from .adapters.base import Sensors  # noqa: E402
from .loader import PolicyStore, all_names  # noqa: E402
from .recorder import Recorder  # noqa: E402
from .robots import kid  # noqa: E402
from .robots import parts  # noqa: E402

DT = 0.02
LEGS = parts.LEGS
WAIST = 9
HEAD = {1: 22, 2: 23}                      # /Head_Topic 的 ID → 馬達 ID
STATES = (sm.MOTION, sm.ENTER, sm.HOLD, sm.POLICY, sm.EXIT, sm.LOST)


class Stat:
    """累積一段時間的 ms，取平均／最大後清空（給網頁延遲表用）。"""

    def __init__(self):
        self.n, self.sum, self.max = 0, 0.0, 0.0

    def add(self, ms):
        self.n, self.sum, self.max = self.n + 1, self.sum + ms, max(self.max, ms)

    def take(self):
        if not self.n:
            return None
        d = {"avg": self.sum / self.n, "max": self.max}
        self.__init__()
        return d


class PolicyNode(Node):
    def __init__(self):
        super().__init__("policy_node")
        g = {p.name: p.value for p in self.declare_parameters("", [
            ("baudrate", 1000000), ("ports", list(kid.PORTS)), ("read_velocity", False), ("read_current", False),
            ("config", ""), ("preload", "base"), ("record_dir", "~/rl_control_logs")])}
        self.pub_vel, self.pub_cur = bool(g["read_velocity"]), bool(g["read_current"])
        self.rec = Recorder(g["record_dir"], self._log_now)
        self.log = self.rec.log
        cfg = g["config"] or os.path.join(get_package_share_directory("rl_control"), "config", "kid.yaml")
        with open(cfg, encoding="utf-8") as f:
            self.waist_pd = tuple(int(x) for x in (yaml.safe_load(f) or {}).get("waist_pd", kid.FACTORY_PD))
        self.store = PolicyStore(background=True)
        self.ctl = sm.Controller(self.store, sm.Config.from_yaml(cfg), log=self.log)
        if g["preload"]:
            self.store.request(g["preload"])               # 開機先載好；失敗也不影響當 driver 用

        self.bus = kid.KidBus(g["ports"], g["baudrate"], log=self.log)
        self.s, self.t_read = Sensors(), {}                # t_read：每顆上次讀到的時間
        self.src, self.t_src, self.src_seen = "", 0.0, False   # 開 policy 的 node 名稱、什麼時候、有沒有看到過它
        self.names: list = []
        self.torque_todo: list = []                        # policy 開著時，扭力一圈開關一顆
        self.last_status, self.t_status, self.t_warn = None, 0.0, {}
        self.n_loop, self.t_prev, self.t_total = 0, None, 0.0

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.p_torque = self.create_publisher(Int16MultiArray, "/torque_state", latched)
        self.p_pos = self.create_publisher(JointState, "/joint_states", 10)
        self.p_vel = self.create_publisher(JointState, "/joint_velocities", 10)
        self.p_cur = self.create_publisher(JointState, "/joint_currents", 10)
        self.p_pong = self.create_publisher(String, "/latency_pong", 10)
        self.p_timing = self.create_publisher(String, "/motor_timing", 10)
        self.p_volt = self.create_publisher(Float32, "/battery_voltage", 10)
        self.p_state = self.create_publisher(String, "/policy/state", 10)
        self.p_list = self.create_publisher(String, "/policy/list", 10)
        self.p_zero = self.create_publisher(SensorSet, "/sensorset", 10)

        self.create_subscription(JointState, "/joint_commands", self._on_joints, 10)
        self.create_subscription(HeadPackage, "/Head_Topic", self._on_head, 10)
        self.create_subscription(Int16MultiArray, "/set_torque", self._on_torque, 10)
        self.create_subscription(Int16MultiArray, "/set_motor_read", self._on_read_mode, 10)
        self.create_subscription(String, "/latency_ping", self._on_ping, 10)
        self.create_subscription(SensorPackage, "/package/sensorpackage", self._on_imu, 10)
        self.create_subscription(String, "/policy/cmd", self._on_policy, 50)
        self.create_subscription(Bool, "/package/MotionBusy", self._on_busy, latched)
        self.add_on_set_parameters_callback(self._on_params)

        self.st = {k: Stat() for k in ("cmd_age", "cmd_wait", "loop_period", "loop_busy")}
        self.st_port = {n: dict(write=Stat(), read=Stat()) for n in self.bus.port_names}
        self.fail0 = dict(self.bus.fails)
        self.t_cmd = None
        self.create_timer(DT, self._loop)
        self.create_timer(1.0, self._every_second)
        self.log("info", "policy_node 就緒：馬達照原樣（沒有洩力、沒有動），全部歸 motion")

    # ── 訊息 ──────────────────────────────────────────────────────────
    def _log_now(self, level, msg):
        lg = self.get_logger()                             # rclpy 規定同一行只能印同一種等級，不能合併成一行
        if level == "error":
            lg.error(msg)
        elif level == "warn":
            lg.warning(msg)
        else:
            lg.info(msg)

    def _warn(self, key, msg, every=1.0):
        now = time.monotonic()
        if now - self.t_warn.get(key, -1e9) >= every:
            self.t_warn[key] = now
            self.log("warn", msg)

    # ── driver_node 原有的回呼 ────────────────────────────────────────
    def _on_joints(self, msg):
        ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if ns > 0:
            age = (self.get_clock().now().nanoseconds - ns) / 1e6
            if -1000.0 < age < 10000.0:
                self.st["cmd_age"].add(age)
        if self.t_cmd is None:
            self.t_cmd = time.perf_counter()
        held, blocked, moved = set(self.ctl.ids), [], []
        for i, name in enumerate(msg.name):
            try:
                mid, pos = int(name), int(msg.position[i])
                vel = int(msg.velocity[i]) if len(msg.velocity) > i else 0
            except (ValueError, IndexError, OverflowError):
                continue
            if mid not in self.bus.id_port:
                continue
            if mid in held:
                blocked.append(mid)
                continue
            m = self.bus.m[mid]
            if m.goal != pos:                              # 目標沒變就不算在動（還回去時 motion 會把 stand 再送一次）
                moved.append(mid)
            m.goal, m.speed = pos, vel
        self._blocked(blocked)
        self.ctl.commanded(moved)

    def _blocked(self, ids):
        if ids:
            self._warn("lock", f"{self.ctl.pol.name} 控制中，{parts.text(ids)}的指令被擋下（其他照做）。要動請先關 policy")

    def _on_head(self, msg):
        mid = HEAD.get(msg.id)
        if mid in self.ctl.ids:
            self._blocked([mid])
        elif mid in self.bus.id_port:
            self.ctl.commanded([mid])
            self.bus.m[mid].goal, self.bus.m[mid].speed = int(msg.position), int(msg.speed)

    def _on_torque(self, msg):
        if len(msg.data) < 2:
            return
        ids, on = (list(kid.ALL_IDS) if msg.data[0] == 0 else [int(msg.data[0])]), msg.data[1] == 1
        self.log("info", f"扭力 {'開' if on else '關'}：{'全部' if msg.data[0] == 0 else 'ID %d' % msg.data[0]}")
        if self.ctl.owner == "policy":
            if on or not LEGS & set(ids):                  # 不能卡住迴圈：排隊，一圈做一顆；已經是那個狀態的不用做
                self.torque_todo += [(i, on) for i in ids if i in self.bus.id_port and self.bus.m[i].torque is not on]
                return
            self.ctl.legs_torque_off()
        self.torque_todo.clear()
        bad = self.bus.set_torque(ids, on)
        if bad:
            self.log("warn", f"扭力沒有設定成功：ID {bad}")
        self._pub_torque()

    def _on_read_mode(self, msg):
        """只決定要不要發布速度／電流；馬達每圈都固定讀，因為 policy 需要。"""
        if len(msg.data) >= 2 and msg.data[0] in (0, 1):
            setattr(self, ("pub_vel", "pub_cur")[msg.data[0]], bool(msg.data[1]))

    def _on_params(self, params):
        for p in params:
            if p.name == "read_velocity":
                self.pub_vel = bool(p.value)
            elif p.name == "read_current":
                self.pub_cur = bool(p.value)
        return SetParametersResult(successful=True)

    def _on_ping(self, msg):
        t = time.time()
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(d, dict):
            d["t_robot"] = t
            self.p_pong.publish(String(data=json.dumps(d)))

    # ── policy 的回呼 ─────────────────────────────────────────────────
    def _on_imu(self, m):
        s = self.s
        old = (s.quat, s.gyr, s.acc)
        s.quat, s.gyr = (m.quat_w, m.quat_x, m.quat_y, m.quat_z), (m.gyr_x, m.gyr_y, m.gyr_z)
        s.acc = (m.acc_x, m.acc_y, m.acc_z)
        # IMU 斷線後 switch 還是 50 Hz 一直發同一筆（12-26 小黑實際發生），所以數值有變才算收到新資料。
        # 真的 IMU 有雜訊：開 policy 的 8500 圈裡，整筆相同最多連續 1 圈，stale_s 是 10 圈
        if (s.quat, s.gyr, s.acc) != old:
            s.t_imu = time.monotonic()

    def _on_policy(self, msg):
        try:
            d = json.loads(msg.data)
            op = d["op"]
            if op == "on":
                if self.ctl.motion_busy and not self.count_publishers("/package/MotionBusy"):
                    self.ctl.motion_busy = False           # 播到一半 motionpackage 被關掉
                src = str(d.get("src", ""))
                if src != self.src:                        # 換人控制（策略／網頁／搖桿）：不能照上一個人的速度繼續走
                    self.ctl.req_walk, self.ctl.req_vel = False, (0.0, 0.0, 0.0)
                self.src, self.t_src, self.src_seen = src, time.monotonic(), False
                self.ctl.policy_on(str(d["name"]), int(d.get("seq", 0)))
            elif op == "off":
                self.ctl.policy_off(int(d.get("seq", 0)))
            elif op == "walk":
                self.ctl.set_walk(bool(d["on"]))
            elif op == "vel":
                self.ctl.set_velocity(*(float(x) for x in d["v"]))
            elif op == "list":
                if self.ctl.owner == "motion" or not self.names:   # 要讀硬碟，policy 開著時用上一次的
                    self.names = all_names(self.store.root)
                self.p_list.publish(String(data=json.dumps(self.names)))
            else:
                raise ValueError(f"沒有 {op}")
        except (ValueError, KeyError, TypeError, OSError) as e:
            self._warn("cmd", f"/policy/cmd 看不懂：{msg.data[:120]}（{type(e).__name__}：{e}）")

    def _check_client(self):
        """開 policy 的 node 還在不在（Ctrl+C、程式出錯約 0.02 秒會知道；kill -9 約 20 秒）。"""
        if not self.src or (self.ctl.owner == "motion" and not self.ctl.next):
            return
        if any(p.node_name == self.src for p in self.get_publishers_info_by_topic("/policy/cmd")):
            self.src_seen = True
        elif self.src_seen or time.monotonic() - self.t_src > 3.0:   # node 名稱有時比第一筆指令晚到，先等看到它
            self.src = ""
            self.ctl.client_lost()

    def _on_busy(self, msg):
        self.ctl.motion_busy = msg.data

    # ── 主迴圈 ────────────────────────────────────────────────────────
    def _loop(self):
        t0, now = time.perf_counter(), time.monotonic()
        gap = (t0 - self.t_prev) * 1000 if self.t_prev else 20.0
        self.t_prev = t0
        self.st["loop_period"].add(gap)
        if self.t_cmd is not None:
            self.st["cmd_wait"].add((t0 - self.t_cmd) * 1000)
            self.t_cmd = None

        bus, ctl, s = self.bus, self.ctl, self.s
        got = bus.read()
        t1 = time.perf_counter()
        s.now = now
        for i in got:
            self.t_read[i] = now
        if LEGS <= got:                                    # 腿要整組都讀到才更新；其他的超過 stale_s 沒讀到就拿掉
            s.t_pos = now
            ok = [i for i, t in self.t_read.items() if now - t <= ctl.cfg.stale_s]
            s.pos = {i: bus.m[i].pos for i in ok}
            s.vel = {i: bus.m[i].vel for i in ok}
        s.torque = {i: m.torque for i, m in bus.m.items() if m.torque is not None}
        was = ctl.state
        ctl.saw_goals({i: m.goal for i, m in bus.m.items() if m.goal is not None})
        try:
            out = ctl.tick(s)
        except Exception as e:                             # 不應該發生。發生時馬達停在最後的目標，driver 的功能繼續
            self._warn("tick", f"狀態機出錯：{type(e).__name__}：{e}")
            out = sm.Out()
        if out.goal is not None:
            for i, t in out.goal.items():
                bus.m[i].goal, bus.m[i].speed, bus.m[i].accel = t, out.profile_vel, 0
        if out.zero_imu:
            self.p_zero.publish(SensorSet(reset=True))
        t2 = time.perf_counter()
        bus.write(skip=ctl.ids if out.goal is None else ())
        t3 = time.perf_counter()

        if bus.set_pd(WAIST, self.waist_pd):               # 開機、重連、斷電再上電都會寫一次；已經是了就不送
            self.log("info", "腰（9）的增益 P %d、D %d" % bus.m[WAIST].pd)
        if self.torque_todo:
            i, on = self.torque_todo.pop(0)
            if bus.set_torque([i], on):
                self.log("warn", f"扭力沒有設定成功：ID {i}")
        self.n_loop += 1
        if self.n_loop % 50 == 25:                         # 每秒一次，跟 _every_second 錯開
            v = bus.read_voltage()
            if v is not None:
                self.p_volt.publish(Float32(data=float(v)))
        self._publish(now)
        if ctl.state == sm.POLICY:
            self._record(now, (t2 - t1) * 1000)
        elif was == sm.POLICY:
            self.rec.end_policy(ctl.pol.name)
        if self.n_loop % 10 == 0:
            self._check_client()

        t4 = time.perf_counter()
        self.t_total = (t4 - t0) * 1000
        self.st["loop_busy"].add(self.t_total)
        for n, st in self.st_port.items():
            if n in bus.t_read:
                st["read"].add(bus.t_read[n])
            if n in bus.t_write:
                st["write"].add(bus.t_write[n])
        self.rec.loop(now, gap, (t1 - t0) * 1000, (t2 - t1) * 1000, (t3 - t2) * 1000, (t4 - t3) * 1000, self.t_total,
                      STATES.index(ctl.state))
        if ctl.owner == "policy" and self.t_total > 20:
            self._warn("slow", f"這一圈花了 {self.t_total:.0f} ms（超過 20）")

    def _publish(self, now):
        stamp, m = self.get_clock().now().to_msg(), self.bus.m
        ids = [i for i in kid.ALL_IDS if m[i].goal is not None or m[i].pos is not None]
        names = [str(i) for i in ids]
        p, v, c = JointState(name=names), JointState(name=names), JointState(name=names)
        p.header.stamp = v.header.stamp = c.header.stamp = stamp
        p.position = [float(m[i].pos or 0) for i in ids]
        v.velocity = [float(m[i].vel) if self.pub_vel or self.pub_cur else 0.0 for i in ids]
        c.effort = [float(m[i].cur) if self.pub_cur else 0.0 for i in ids]
        self.p_pos.publish(p)
        self.p_vel.publish(v)
        self.p_cur.publish(c)
        if self.bus.torque_changed:
            self._pub_torque()
        d = self.ctl.status()
        key = {k: x for k, x in d.items() if k not in ("vel", "tilt")}
        if key != self.last_status or now - self.t_status >= 0.1 - DT / 2:
            self.last_status, self.t_status = key, now
            self.p_state.publish(String(data=json.dumps(d, ensure_ascii=False)))

    def _record(self, now, ctl_ms):
        b, ad = self.bus.m, self.ctl.pol.adapter
        row = dict(t=now, tilt=self.ctl.tilt_deg, vel_cmd=tuple(self.ctl.cmd.cur), loop_ms=self.t_total, ctl_ms=ctl_ms,
                   cur=[b[i].cur for i in ad.ids], order=ad.ids, quat=self.s.quat, gyr=self.s.gyr, acc=self.s.acc,
                   age_imu=(now - self.s.t_imu) * 1000, arms=[b[i].pos or 0 for i in range(1, 10)])
        try:
            row.update(ad.record())
        except Exception as e:
            self._warn("rec", f"轉接程式的 record() 出錯：{type(e).__name__}：{e}", 10)
        self.rec.policy(row)

    def _pub_torque(self):
        self.bus.torque_changed = False
        self.p_torque.publish(Int16MultiArray(data=[int(bool(self.bus.m[i].torque)) for i in kid.ALL_IDS]))

    def _every_second(self):
        self._pub_torque()                                 # 晚連上的網頁不一定收得到 latched，定期重發
        ports = {}
        for n, st in self.st_port.items():
            f = self.bus.fails[n]
            d = dict(write=st["write"].take(), read=st["read"].take(), fail=f - self.fail0.get(n, 0))
            self.fail0[n] = f
            if self.bus.ports.get(n, {}).get("alive"):
                ports[n] = d
        d = {k: x.take() for k, x in self.st.items()}
        d.update(ports=ports, sim=False)
        self.p_timing.publish(String(data=json.dumps(d)))

    def shutdown(self):
        """不洩力。馬達停在最後的目標。"""
        if self.ctl.owner == "policy":
            self._log_now("warn", "policy 還開著就被關掉：馬達停在現在的目標，沒有平衡控制，請扶好")
        self.bus.close()
        self.rec.close()


def main():
    rclpy.init()
    node = PolicyNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():                                     # 關閉的瞬間剛好在發訊息會出錯，不用理
            raise
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
