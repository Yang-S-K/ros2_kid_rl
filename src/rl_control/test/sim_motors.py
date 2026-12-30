"""假馬達＋假 IMU，後面是 MuJoCo 物理（tools/sim_run.py 那台）。給 sim_system.py 用。

    ~/microduck_rl/.venv/bin/python sim_motors.py <資料夾> [seed]
<資料夾>/U2D2_P1～P3：馬達（協定跟 fake_motors.py 同一份）；<資料夾>/IMU：Arduino IMU 的文字格式，真的 switch.py 可以直接讀。
腿的目標一寫進來就往前算 20 ms，所以跟 policy_node 的迴圈同步；40 ms 沒人寫也會自己往前算。
有模擬：BAM 腿馬達、零點誤差、IMU 延遲、Profile Velocity（等速）、手腰頭照馬達目標動。沒有模擬：扭力關掉後軟掉、馬達讀寫花的時間。
stdin 命令：fake_motors.py 的 get／log／clearlog，加上 pose（真實位置和傾角）、reset（扶起來站回 stand）、push 牛頓 角度（推軀幹 0.1 秒）、quit（存 sim.npz）
"""
import glob
import json
import os
import pty
import select
import sys
import time
import tty

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.dirname(HERE)]
# dynamixel_sdk（純 Python）：pip --user 或 ROS 的 apt 套件都找得到；放最後面，不蓋掉這個環境的套件
for d in glob.glob(os.path.expanduser("~/.local/lib/python3*/site-packages")) + glob.glob("/opt/ros/*/lib/python3*/site-packages"):
    if os.path.isdir(d + "/dynamixel_sdk"):
        sys.path.append(d)
sys.path.append("/usr/lib/python3/dist-packages")            # dynamixel_sdk 要用的 pyserial（apt 裝在系統 Python）

import numpy as np  # noqa: E402

import fake_motors as F  # noqa: E402
from rl_control import safety  # noqa: E402
from rl_control.robots import kid_joints as jm  # noqa: E402
from rl_control.tools import sim_run  # noqa: E402

LEGS = set(jm.LEG_IDS)


class Motor(F.Motor):
    def __init__(self, i):
        super().__init__(i)
        self.r[64] = 1
        self.eff = float(self.get(116, 4))                  # 馬達內部現在追的目標（受 Profile Velocity 限制）

    def update(self):                                       # 位置、速度由物理寫進來
        pass

    def follow(self, dt):
        if self.r[64]:
            v = self.get(112, 4) * 0.229 * 4096 / 60 * dt
            d = self.get(116, 4) - self.eff
            self.eff += max(-v, min(v, d)) if v else d


class Port(F.Port):
    wrote = False

    def handle(self, i, ins, p, log):
        super().handle(i, ins, p, log)
        self.wrote |= ins == 0x83


class Imu:
    def __init__(self, folder):
        self.fd, self.sl = pty.openpty()
        tty.setraw(self.fd), tty.setraw(self.sl)
        os.set_blocking(self.fd, False)
        link = os.path.join(folder, "IMU")
        if os.path.lexists(link):
            os.remove(link)
        os.symlink(os.ttyname(self.sl), link)

    def send(self, quat, acc, gyr):                          # 感測器倒著裝：正立時 acc z = −1，左轉時 yaw 變小
        R = safety.quat_mat(quat)
        ypr = np.degrees([np.arctan2(R[1, 0], R[0, 0]), -np.arcsin(np.clip(R[2, 0], -1, 1)), np.arctan2(R[2, 1], R[2, 2])])
        f = lambda v, n: ",".join(f"{x:.{n}f}" for x in v)  # noqa: E731
        try:
            os.write(self.fd, f"#YPR={f(ypr, 2)}\n#QUAT={f(quat, 5)}\n#ACC={f(acc, 4)}\n#GYR={f(gyr, 3)}\n".encode())
        except BlockingIOError:                             # 沒有人在讀
            pass

    def zero_asked(self):
        try:
            return b" " in os.read(self.fd, 256)
        except (BlockingIOError, OSError):
            return False


def main():
    folder, seed = sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 0
    out = os.dup(1)
    os.dup2(2, 1)                                           # 模擬程式印的東西不能混進 stdout
    r = sim_run.SimRobot(seed=seed, tag="system")
    say = lambda x: os.write(out, (x + "\n").encode())  # noqa: E731
    r.sim.dep = type("Hold", (), {"step": lambda self, **k: (r.hold, None, None)})()
    x, d = r.sim, r.sim.d
    M = {i: Motor(i) for i in range(1, 24)}
    ports = {n: Port(n, folder, {i: M[i] for i in ids}) for n, ids in F.WIRING.items()}
    imu, log, rows, push = Imu(folder), [], [], [0, 0.0, 0.0]

    noise = np.random.default_rng(seed)                     # 陀螺雜訊 °/s：真的 IMU 靜止時數值也一直在變，沒有的話會被當成斷線

    def step():
        for m in M.values():
            m.follow(sim_run.DT)
        r.hold = {i: M[i].eff for i in jm.LEG_IDS}
        for i in r.up_idx:
            r.set_upper(i, M[i].eff)
        d.xfrc_applied[x.base, :2] = (push[1], push[2]) if push[0] > 0 else (0, 0)
        push[0] -= 1
        x.control_step()
        r.t += sim_run.DT
        x.snap()
        for k, i in enumerate(x.ids):
            M[i].put(132, 4, round(x.pos_ticks[i])), M[i].put(128, 4, round(x.vel_raw[i]))
            M[i].put(126, 2, int(np.clip(x.dirs[k] * x.tau_m[k] / x.B["kt"][k] / 2.69e-3, -2047, 2047)))
            M[i].pos = x.pos_ticks[i]
        for i, m in M.items():
            if i not in LEGS:
                m.pos = m.eff
                m.put(132, 4, round(m.eff))
        if imu.zero_asked():
            q = x.read_quat
            x.q0_inv = np.array([q[0], -q[1], -q[2], -q[3]])
        imu.send(x.rel_quat(x.read_quat), safety.quat_mat(x.read_quat).T @ [0, 0, 1.0], np.degrees(x.read_gyro) + noise.normal(0, 0.05, 3))
        rows.append((time.time(), *d.qpos[:3], r.yaw, r.tilt))

    for m in M.values():
        m.put(144, 2, round(x.a.vin * 10))
    say("ready")
    last = time.monotonic()
    while True:
        fds = {p.fd: p for p in ports.values()}
        for fd in select.select([*fds, 0], [], [], 0.005)[0]:
            if fd:
                fds[fd].feed(True, log)
                continue
            c = sys.stdin.readline().split()
            if not c or c[0] == "quit":
                np.savez_compressed(os.path.join(folder, "sim.npz"), rows=np.array(rows))
                return
            if c[0] == "get":
                say(json.dumps({m.i: [m.get(116, 4), round(m.pos), m.r[64], m.get(112, 4)] for m in M.values()}))
            elif c[0] == "log":
                say(json.dumps(log))
            elif c[0] == "pose":
                say(json.dumps(dict(x=d.qpos[0], y=d.qpos[1], z=d.qpos[2], yaw=np.degrees(r.yaw), tilt=r.tilt, t=r.t)))
            elif c[0] == "reset":
                r._start_pose()
                for m in M.values():
                    m.put(116, 4, round(r.hold[m.i]) if m.i in LEGS else F.STAND[m.i - 1])
                    m.eff = float(m.get(116, 4))
                say("ok")
            elif c[0] == "push":
                a = r.yaw + np.radians(float(c[2]))
                push[:] = [5, float(c[1]) * np.cos(a), float(c[1]) * np.sin(a)]
                say("ok")
            else:
                log.clear() if c[0] == "clearlog" else None
                say("ok")
        now = time.monotonic()
        if ports["P3"].wrote or now - last > 0.04:
            ports["P3"].wrote, last = False, now
            step()


if __name__ == "__main__":
    main()
