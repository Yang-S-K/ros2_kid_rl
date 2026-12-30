"""整套系統接 MuJoCo 即時跑：policy_node、motionpackage、walking_node、switch（IMU）、策略，全部是上機用的程式和設定。

    python3 sim_system.py <項目> <seed> <輸出資料夾>        （先 source 編譯好的工作區；只能在有 kid_v2 的電腦上用）
項目：rl_test（測試策略從頭到尾，環境變數 POLICY 可以換 policy）、switch（走路中直接換成別的 policy）、hold（不走路的動作，做完手停在原地）、mix（連續 5 輪：開 → 隨機速度＋走路中動手 → 停或直接關 → 回 stand → 全身動作）、
      push（走路中從旁邊推倒）、soak（一直重複 mix，SOAK_MIN 分鐘，記錄每個程式的記憶體）、old（只有傳統步態：預設參數在模擬裡約 2.5 秒會倒）
結果：最後一行 JSON；資料夾裡有各程式的 log、policy 紀錄（rec/）、sim.npz（時間、x、y、z、yaw、傾角）。
"""
import json
import os
import random
import subprocess
import sys
import time

os.environ.setdefault("TEST_DOMAIN", str(100 + int(sys.argv[2]) % 60))
import test_system as T  # noqa: E402
from ament_index_python.packages import get_package_prefix  # noqa: E402
from strategy.API import API  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
PY = os.path.expanduser("~/microduck_rl/.venv/bin/python")
rclpy = T.rclpy


class Run:
    def __init__(self, what, seed, out):
        self.rnd = random.Random(seed)
        subprocess.run(["rm", "-rf", out])
        os.makedirs(out)
        self.out = out
        self.s = s = T.System(out, cfg=False, fake=(PY, os.path.join(HERE, "sim_motors.py"), str(seed)), imu=False)
        s.motion()
        s.walking()
        s.node("motionpackage.switch", lambda: s.count_publishers("/package/sensorpackage") >= 2,
               args=["--ros-args", "-p", f"port:={out}/IMU", "-p", "pub_hz:=50.0"])
        time.sleep(3.0)                                                 # switch 開序列埠後等 2 秒
        s.sector(29)
        time.sleep(1.0)
        self.tilt0 = s.cmd("pose")["tilt"]
        self.r = dict(what=what, seed=seed, ok=False, stage="開始")

    def api(self):
        a = API("sim_strategy")
        self.a = a
        return a

    def wait(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self.a, timeout_sec=0.02)

    def pose(self):
        p = self.s.cmd("pose")
        assert p["z"] > 0.25 and p["tilt"] < 45, f"跌倒 {p}"
        return p

    def need(self, ok, why):
        assert ok, f"{why}：{self.s.state}"

    def rl_test(self):
        q = self.s.node("strategy.rl_test.rl_test", lambda: True, args=["auto", os.environ.get("POLICY", "base")])
        while q.poll() is None:
            self.pose()
            time.sleep(0.2)
        self.need(q.returncode == 0, "測試策略沒跑完")

    def mix(self):
        self.api()
        self.wait(1)
        self.rounds(5)

    def rounds(self, n):
        a, rnd = self.a, self.rnd
        for k in range(n):
            self.r["stage"] = f"第 {k + 1} 輪"
            self.need(a.policyOn() and a.waitPolicyReady(), "沒開成")
            a.sendbodyAuto(1)
            for _ in range(rnd.randint(3, 6)):
                a.sendVelocity(rnd.uniform(-0.1, 0.25), rnd.uniform(-0.05, 0.05), rnd.uniform(-0.4, 0.4))
                if rnd.random() < 0.5:
                    i = rnd.choice((1, 5))
                    a.sendSingleMotor(i, (-200 if i == 1 else 200), 60)
                    self.wait(1.0)
                    a.sendSingleMotor(i, (200 if i == 1 else -200), 60)
                self.wait(rnd.uniform(0.5, 2.0))
                self.need(a.policy_state["ready"], "走到一半停了")
                self.pose()
            if rnd.random() < 0.5:
                a.sendbodyAuto(0)
                self.wait(rnd.uniform(0.0, 1.5))
            a.policyOff()
            self.need(a.waitStand(), "沒回到 stand")
            self.pose()
            if rnd.random() < 0.7:                                      # 其餘的：回 stand 後馬上再開
                a.sendBodySector(29)
                self.wait(1.0)
            self.pose()

    def switch(self):
        a = self.api()
        self.wait(1)
        for n in ("base", "t_full", "t_test", "t_full", "strategy_example/own_walk", "base"):
            self.r["stage"] = n
            self.need(a.policyOn(n) and a.waitPolicyReady(20) and a.policy_state["policy"] == n, "沒換成")   # 上一個還在走
            a.sendVelocity(self.rnd.uniform(0.05, 0.2), 0, self.rnd.uniform(-0.3, 0.3))
            a.sendbodyAuto(1)
            self.wait(3)
            self.need(a.policy_state["ready"], "走到一半停了")
            self.pose()
        a.policyOff()
        self.need(a.waitStand(), "沒回到 stand")
        self.pose()

    def hold(self):
        """不走路的動作 → 手停在原地 → 換 base 走 → 關 → 手還在原地 → 再開一次。"""
        a = self.api()
        self.wait(1)
        for k in range(2):
            self.r["stage"] = f"第 {k + 1} 次"
            self.need(a.policyOn("t_hold") and a.waitPolicyReady(25), "沒開成")
            a.sendbodyAuto(1)
            self.need(a.waitPolicyDone(6), "動作沒做完")
            up = {i: g for i, g in self.s.goals().items() if i <= 8}
            self.need(a.policyOn("base") and a.waitPolicyReady(25), "沒換成")
            a.sendVelocity(self.rnd.uniform(0.05, 0.2), 0, self.rnd.uniform(-0.3, 0.3))
            a.sendbodyAuto(1)
            self.wait(4)
            self.need(a.policy_state["ready"], "走到一半停了")
            self.pose()
            a.policyOff()
            self.need(a.waitStand(), "沒回到 stand")
            self.need({i: self.s.goals()[i] for i in up} == up, "手動了")
            self.pose()

    def push(self):
        a = self.api()
        self.wait(1)
        self.need(a.policyOn() and a.waitPolicyReady(), "沒開成")
        a.sendVelocity(0.1, 0, 0)
        a.sendbodyAuto(1)
        self.wait(2)
        self.s.cmd("push 150 90")
        end = time.monotonic() + 8
        while self.s.state["ids"] and time.monotonic() < end:
            self.wait(0.05)
        self.r["fail"], self.r["pose"] = self.s.state["fail"], self.s.cmd("pose")
        n = self.s.count.get("in:/ContinousMode_Topic", 0)
        a.sendbodyAuto(1)
        self.wait(1)
        self.need(not self.s.state["ids"] and "傾角" in self.r["fail"], "推倒後沒有停")
        self.need(self.s.count.get("in:/ContinousMode_Topic", 0) == n, "變成傳統步態")
        self.need(a.policyOn() and not a.waitPolicyReady() and "沒站正" in a.policy_state["fail"], "躺著還能進場")

    def memory(self):
        """每個程式的常駐記憶體（MB）和累積 CPU 秒數。"""
        row = {}
        for q in self.s.procs:
            name = os.path.basename(str(q.args[2 if q.args[1] == "-m" else 1])).rpartition(".")[2]
            with open(f"/proc/{q.pid}/status") as f:
                row[name] = int(next(x for x in f if x.startswith("VmRSS")).split()[1]) / 1024
            with open(f"/proc/{q.pid}/stat") as f:
                c = f.read().rpartition(")")[2].split()
            row[name + "_cpu"] = (int(c[11]) + int(c[12])) / os.sysconf("SC_CLK_TCK")
        with open("/proc/self/status") as f:
            row["策略"] = int(next(x for x in f if x.startswith("VmRSS")).split()[1]) / 1024
        return row

    def soak(self):
        s, end = self.s, time.monotonic() + 60 * float(os.environ.get("SOAK_MIN", "50"))
        env = {k: v for k, v in os.environ.items() if k != "PYTHONNOUSERSITE"}
        port = str(9100 + self.r["seed"])
        for c in ([get_package_prefix("rosbridge_server") + "/lib/rosbridge_server/rosbridge_websocket", "--ros-args", "-p", f"port:={port}", "-p", "address:=127.0.0.1"],
                  [os.path.join(HERE, "web_client.py"), port]):
            s.procs.append(subprocess.Popen(["/usr/bin/python3", *c], stdout=open(self.out + "/web.log", "a"), stderr=subprocess.STDOUT, env=env))
        self.api()
        self.wait(2)
        t0, n, falls, stops = time.monotonic(), 0, 0, []
        out = open(self.out + "/memory.jsonl", "w")
        last = -99.0
        while time.monotonic() < end:
            try:
                self.rounds(1)
            except AssertionError as e:                                 # 倒了或沒成功：記下來，扶起來繼續
                stops.append(f"{time.monotonic() - t0:.0f} s {str(e)[:160]}")
                falls += "跌倒" in str(e)
                self.a.policyOff()
                s.cmd("reset")
                self.wait(6)
                s.cmd("reset")
                s.sector(29)
                self.wait(1.5)
            n += 1
            if time.monotonic() - last > 20:
                last = time.monotonic()
                t = json.loads(s.last["/motor_timing"].data)
                out.write(json.dumps(dict(t=last - t0, n=n, busy=t["loop_busy"], period=t["loop_period"], **self.memory()), ensure_ascii=False) + "\n")
                out.flush()
            dead = [q.args for q in s.procs if q.poll() is not None]
            assert not dead, f"有程式自己結束：{dead}"
        self.r.update(rounds=n, falls=falls, stops=stops)

    def old(self):
        a = self.api()
        self.wait(1)
        a.sendContinuousValue(0, 0, 0)
        a.sendbodyAuto(1)
        for _ in range(12):
            self.wait(0.5)
            self.pose()
        a.sendbodyAuto(0)
        self.wait(2)
        self.pose()

    def go(self):
        try:
            getattr(self, self.r["what"])()
            self.r["ok"] = True
        except Exception as e:
            self.r["why"] = f"{type(e).__name__}：{e}"
        time.sleep(0.5)
        self.r["blocked"] = self.s.log().count("被擋下")
        self.r["slow"] = self.s.log().count("這一圈花了")
        self.s.fake.stdin.write("quit\n")
        self.s.fake.stdin.flush()
        self.s.fake.wait(5)
        self.s.close()
        print(json.dumps(self.r, ensure_ascii=False), flush=True)


if __name__ == "__main__":
    rclpy.init()
    Run(sys.argv[1], int(sys.argv[2]), os.path.abspath(sys.argv[3])).go()
    rclpy.shutdown()
