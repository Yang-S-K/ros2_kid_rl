"""搖桿控制 RL 走路。跟網頁、策略一樣只送 /policy/cmd，不碰馬達。camera.launch.py 會一起開（不要：joy:=false）。

    ros2 run rl_control joy_node --test      只印搖桿讀到什麼，不送任何指令（不用開 launch）

    △            開 policy、拿到控制權（已經開著就只拿控制權）。**沒按 △ 之前，推搖桿不會動**
    左搖桿       前後、左右移        右搖桿 左右   旋轉        放開 = 停下站著
    十字 上／下  速度檔 25／50／75／100%（乘在這個模型的速度上限上）
    ×            停（誰在控制都有效；搖桿要放回中間才能再動）
    ○            定時前進（walk_vx 0.20 m/s、walk_s 8 秒）；再按 ○、按 × 或推搖桿就中斷
    □            關 policy，站穩後腿回 stand
    Options 按住 1 秒              扭力沒開 → 全部開扭力；已經開著 → 回 stand（policy 關著、沒在播動作時才有效）
    L1＋R1＋Create 按住 1 秒       扭力全關（會軟倒，先扶住）
    Xbox：Menu ☰ = Options、Y = △、X = □、A = ×、B = ○、LB＋RB＋View ⧉ = L1＋R1＋Create

控制權：別人（策略、網頁）重新開關 policy，或 policy 停掉，搖桿就放掉控制權，要再按 △。
搖桿斷線 → 停下站著，接回來要先放回中間。用搖桿開的 policy，這支程式結束時會自動停下、回 stand。
"""

from __future__ import annotations

import json
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, Int16, Int16MultiArray, String

from .pad import Pad

DT = 0.05
SCALES = (0.25, 0.5, 0.75, 1.0)
DEAD = 0.15                                # 死區；外面重新拉成 0～1，剛離開死區時速度從 0 開始
ARM_S = 0.3                                # 搖桿要連續在中間這麼久才解鎖（剛連線的第一筆讀數不可靠）
RELEASE_S = 0.2                            # 全部放開這麼久才停下（避免在死區邊緣一直切）
HOLD_S = 1.0
STAND_SECTOR = 29
SEQ0 = 700000                              # 搖桿送的編號從這裡開始，跟策略的（1、2、3…）和網頁的（0）分開


def dead(v: float) -> float:
    a = min(abs(v), 1.0)
    return 0.0 if a < DEAD else (a - DEAD) / (1.0 - DEAD) * (1.0 if v > 0 else -1.0)


class Sticks:
    """三個軸（−1～1，前、左、左轉為正）→ 速度，None = 停下。變化快慢由 policy_node 的指令層限制，這裡不做。"""

    def __init__(self):
        self.scale_i = 1
        self.reset()

    def reset(self):
        self.armed, self.arm_t, self.low_t, self.moving = False, 0.0, 0.0, False

    def step(self, axes, limits, dt=DT):
        """limits = [vx_min, vx_max, vy_max, wz_forward, wz_inplace]，policy_node 報的。"""
        f, y, w = (dead(v) for v in axes)
        vx_min, vx_max, vy_max, wz_fwd, wz_inp = limits
        if vx_min >= 0:
            f = max(f, 0.0)                                # 這個模型不會後退
        if not self.armed:
            self.arm_t = 0.0 if any(dead(v) for v in axes) else self.arm_t + dt
            self.armed = self.arm_t >= ARM_S - 1e-9
            return None
        if f or y or w:
            self.moving, self.low_t = True, 0.0
        elif self.moving:
            self.low_t += dt
            self.moving = self.low_t < RELEASE_S - 1e-9
        if not self.moving:
            return None
        s = SCALES[self.scale_i]
        return tuple(round(v * s, 3) for v in (f * (vx_max if f > 0 else -vx_min), y * vy_max, w * (wz_fwd if f or y else wz_inp)))


class JoyNode(Node):
    def __init__(self, pad=None):
        super().__init__("joy_node")
        g = {p.name: p.value for p in self.declare_parameters("", [("policy", "base"), ("walk_vx", 0.20), ("walk_s", 8.0)])}
        self.policy, self.walk_vx, self.walk_s = g["policy"], float(g["walk_vx"]), float(g["walk_s"])
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.p_cmd = self.create_publisher(String, "/policy/cmd", 50)
        self.p_torque = self.create_publisher(Int16MultiArray, "/set_torque", 10)
        self.p_sector = self.create_publisher(Int16, "/package/Sector", 10)
        self.create_subscription(String, "/policy/state", self._on_state, 10)
        self.create_subscription(Int16MultiArray, "/torque_state", self._on_torque, latched)
        self.create_subscription(Bool, "/package/MotionBusy", self._on_busy, latched)
        self.st, self.t_st, self.busy, self.torque = {}, -1e9, False, []
        self.sticks = Sticks()
        self.seq, self.mine, self.t_take = SEQ0, None, 0.0   # mine：拿到控制權時 policy 的編號；None = 沒有控制權
        self.sent = None                                     # 上次送的速度；None = 我這邊是停著的
        self.walk_end, self.hold, self.t_print = 0.0, {}, 0.0
        self.pad = pad or Pad(self.say)
        self.create_timer(DT, self._tick)

    def say(self, msg):
        self.get_logger().info(msg)

    # ── 收 ────────────────────────────────────────────────────────────
    def _on_state(self, m):
        self.st, self.t_st = json.loads(m.data), time.monotonic()
        if self.mine is None:
            return
        if self.st["seq"] != self.mine:
            if self.mine == self.seq and self.t_st - self.t_take < 0.5:
                return                                       # 我剛送出的「開」還沒反映在狀態裡
            self._release("別人開關了 policy")
        elif not self.st["ids"] and not self.st["next"] or self.st["state"] in ("EXIT", "LOST") and not self.st["next"]:
            self._release(self.st["fail"] or "policy 關了")

    def _on_torque(self, m):
        self.torque = list(m.data)

    def _on_busy(self, m):
        self.busy = m.data

    # ── 送 ────────────────────────────────────────────────────────────
    def _send(self, **d):
        self.p_cmd.publish(String(data=json.dumps(d)))

    def _drive(self, v):
        """v = (vx, vy, wz) 或 None（停下）。有變才送。"""
        if v is None:
            if self.sent is not None:
                self.sent = None
                self._send(op="walk", on=0)
                self.say("停下")
            return
        if v != self.sent:
            self._send(op="vel", v=list(v))
        if self.sent is None:
            self._send(op="walk", on=1)
        self.sent = v
        if time.monotonic() - self.t_print > 1.0:
            self.t_print = time.monotonic()
            self.say("前後 %+.2f  左右 %+.2f  旋轉 %+.2f（%d%%）" % (*v, SCALES[self.sticks.scale_i] * 100))

    def _release(self, why):
        self.mine, self.sent, self.walk_end = None, None, 0.0
        self.sticks.reset()
        self.say(f"搖桿放掉控制權：{why}。要再用按 △")

    def _take(self):
        self.sticks.reset()
        self.walk_end, self.sent, self.t_take = 0.0, None, time.monotonic()
        if self.st["state"] in ("ENTER", "HOLD") or self.st["next"]:
            self.say("policy 正在進場，站好後再按 △")
            return
        self.seq += 1
        self.mine = self.seq
        name = self.st["policy"] if self.st["ready"] else self.policy   # 已經開著（可能是別的 policy）：接手，不重新進場
        self._send(op="on", name=name, seq=self.seq, src=self.get_name())
        self.say(f"搖桿接手，{name} 已經開著" if self.st["ready"] else f"開 policy {name}，約 4 秒，站好後才能推")

    # ── 每 50 ms ──────────────────────────────────────────────────────
    def _held(self, key, on):
        """按住滿 HOLD_S 時回傳一次 True，放開才重新計時。"""
        t = self.hold[key] = self.hold.get(key, 0.0) + DT if on else 0.0
        if t >= HOLD_S:
            self.hold[key] = -1e9
            return True
        return False

    def _tick(self):
        ok, f, y, w, down, presses = self.pad.get()
        alive = time.monotonic() - self.t_st < 1.0
        if self._held("off", {"l1", "r1", "create"} <= down):
            self.p_torque.publish(Int16MultiArray(data=[0, 0]))
            self.say("扭力全關")
        if self._held("options", "options" in down):
            self._options(alive)
        for k in presses:
            if k in ("up", "down"):
                self.sticks.scale_i = min(max(self.sticks.scale_i + (1 if k == "up" else -1), 0), len(SCALES) - 1)
                self.say(f"速度檔 {SCALES[self.sticks.scale_i] * 100:.0f}%")
            elif k not in ("triangle", "square", "cross", "circle"):
                continue
            elif not alive:
                self.say("收不到 policy_node 的狀態，不動作")
            elif k == "triangle":
                self._take()
            elif k == "square":
                self.seq += 1
                self._send(op="off", seq=self.seq)
                if self.mine is not None:
                    self._release("按了 □，站穩後回 stand")
            elif k == "cross":
                self.walk_end, self.sent = 0.0, None
                self.sticks.reset()
                self._send(op="walk", on=0)
                self.say("× 停。搖桿放回中間才能再動")
            else:
                self._timed((f, y, w))
        if not ok:
            self.sticks.reset()
        if self.mine is None:
            return
        if not (ok and alive and self.st["ready"] and self.st["limits"]):
            self.walk_end = 0.0
            self.sticks.reset()                              # 進場中推著搖桿不放，開好後也不會馬上衝出去
            self._drive(None)
            return
        v = self.sticks.step((f, y, w), self.st["limits"])
        if self.walk_end:
            if v is not None:
                self.walk_end = 0.0
                self.say("推了搖桿，改由搖桿控制")
            elif time.monotonic() < self.walk_end:
                v = (self.walk_vx, 0.0, 0.0)
            else:
                self.walk_end = 0.0
                self.say("定時前進結束")
        self._drive(v)

    def _timed(self, axes):
        if self.walk_end:
            self.walk_end = 0.0                              # 這一輪後面的 _drive(None) 會停下
        elif self.mine is None or not self.st["ready"]:
            self.say("○ 不動作：先按 △，等 policy 站好")
        elif not self.sticks.armed or any(dead(v) for v in axes):
            self.say("○ 不動作：搖桿要先放開")
        else:
            self.walk_end = time.monotonic() + self.walk_s
            self.say(f"定時前進 {self.walk_vx:.2f} m/s、{self.walk_s:g} 秒")

    def _options(self, alive):
        if not alive or self.st["ids"] or self.st["next"] or self.busy:
            self.say("Options 不動作：policy 要先關掉，而且沒有在播動作")
        elif len(self.torque) < 21 or not all(self.torque[9:21]):   # 只看腿（ID 10～21）
            self.p_torque.publish(Int16MultiArray(data=[0, 1]))
            self.say("扭力全開。要站起來就再按住 Options 1 秒")
        else:
            self.p_sector.publish(Int16(data=STAND_SECTOR))
            self.say("回 stand")

    def shutdown(self):
        if rclpy.ok() and self.sent is not None:
            self._drive(None)
            time.sleep(0.1)


def test():
    """只印，不需要 ROS。速度上限用 WB2 的當例子。"""
    say = lambda m: print(m, flush=True)  # noqa: E731
    pad, st, last = Pad(say), Sticks(), None
    say("測試：不送任何指令。每顆按鍵、每個方向都試一次，Ctrl-C 離開")
    try:
        while True:
            ok, f, y, w, down, pr = pad.get()
            v = st.step((f, y, w), [-0.3, 0.4, 0.1, 0.47, 1.1]) if ok else None
            line = f"前 {f:+.1f} 左 {y:+.1f} 左轉 {w:+.1f}｜按著 {' '.join(sorted(down)) or '-'}｜{' '.join(pr)}｜→ {v or '停'}"
            if ok and line != last:
                say(line)
                last = line
            time.sleep(DT)
    except KeyboardInterrupt:
        pass


def main():
    if "--test" in sys.argv:
        test()
        return
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # 收到 Ctrl-C 時還要能送出「停」
    node = JoyNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()


if __name__ == "__main__":
    main()
