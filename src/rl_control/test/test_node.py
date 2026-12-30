"""policy_node 整合測試：真的 ROS、真的 SDK，接假馬達（fake_motors.py）。要先 source 編譯好的工作區。

    PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest -q test/test_node.py
只用本機網路、獨立的 domain，不會碰到機器人。沒有 source 工作區時自動跳過。
"""
import json
import os
import shutil
import subprocess
import sys
import threading
import time

import pytest

os.environ.update(ROS_DOMAIN_ID=os.environ.get("TEST_DOMAIN", "77"), ROS_LOCALHOST_ONLY="1")
rclpy = pytest.importorskip("rclpy")
pytest.importorskip("tku_msgs")
pytest.importorskip("ament_index_python")
try:
    from ament_index_python.packages import get_package_share_directory
    get_package_share_directory("rl_control")
except Exception:
    pytest.skip("沒有 source 編譯好的工作區", allow_module_level=True)
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import Float32, Int16, Int16MultiArray, String  # noqa: E402
from tku_msgs.msg import HeadPackage, SensorPackage, SensorSet  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
LEGS = [str(i) for i in range(10, 22)]


class Bed(Node):
    """假馬達＋假 IMU＋一個可以送指令、收全部 topic 的 node。"""

    def __init__(self, tmp, name="bed", fake=(sys.executable, os.path.join(HERE, "fake_motors.py")), imu=True):
        super().__init__(name)
        self.tmp, self.procs, self.last, self.count, self.zero = str(tmp), [], {}, {}, 0
        self.imu, self.acc, self.jit = imu, (0.0, 0.0, -1.0), 0.0          # imu = "frozen"：一直發同一筆（真的 switch 斷線後就是這樣）
        self.quat, self.yaw = (1.0, 0.0, 0.0, 0.0), 0.0
        self.states = []
        self.fake = subprocess.Popen([fake[0], fake[1], self.tmp, *fake[2:]],
                                     stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
        assert self.fake.stdout.readline().strip() == "ready"
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for t, k, q in (("/joint_states", JointState, 10), ("/joint_velocities", JointState, 10), ("/joint_currents", JointState, 10),
                        ("/torque_state", Int16MultiArray, latched), ("/motor_timing", String, 10), ("/latency_pong", String, 10),
                        ("/battery_voltage", Float32, 10), ("/policy/state", String, 50)):
            self.create_subscription(k, t, lambda m, t=t: self._got(t, m), q)
        self.create_subscription(SensorSet, "/sensorset", self._zero, 10)
        self.p = {t: self.create_publisher(k, t, 10) for t, k in (
            ("/joint_commands", JointState), ("/Head_Topic", HeadPackage), ("/set_torque", Int16MultiArray),
            ("/set_motor_read", Int16MultiArray), ("/latency_ping", String), ("/package/sensorpackage", SensorPackage),
            ("/policy/cmd", String), ("/package/Sector", Int16), ("/ContinousMode_Topic", Int16))}
        self.create_timer(0.02, self._imu)
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self)
        self.th = threading.Thread(target=self._spin, daemon=True)
        self.alive = True
        self.th.start()

    def _spin(self):
        while self.alive:
            self.ex.spin_once(timeout_sec=0.05)

    def _got(self, t, m):
        self.last[t], self.count[t] = m, self.count.get(t, 0) + 1
        if t == "/policy/state":
            s = json.loads(m.data)["state"]
            if not self.states or self.states[-1] != s:
                self.states.append(s)

    def _zero(self, m):
        self.zero += m.reset

    def _imu(self):
        if self.imu:
            if self.imu != "frozen":
                self.jit = 0.0005 - self.jit                               # 真的 IMU 有雜訊，每筆都不同
            q, a = self.quat, self.acc
            self.p["/package/sensorpackage"].publish(SensorPackage(quat_w=q[0], quat_x=q[1], quat_y=q[2], quat_z=q[3],
                                                                   acc_x=a[0] + self.jit, acc_y=a[1], acc_z=a[2], yaw=self.yaw))

    def run(self, module, *params):
        args = [sys.executable, "-m", module, "--ros-args", "-p", f"ports:=[{','.join(f'{self.tmp}/U2D2_P{i}' for i in (1, 2, 3))}]"]
        for x in params:
            args += ["-p", x]
        self.out = open(os.path.join(self.tmp, "node.log"), "a")
        q = subprocess.Popen(args, stdout=self.out, stderr=subprocess.STDOUT, env={**os.environ, "PYTHONUNBUFFERED": "1"})
        self.procs.append(q)
        n = self.count.get("/joint_states", 0)
        assert self.wait(lambda: self.count.get("/joint_states", 0) > n + 20 and self.p["/joint_commands"].get_subscription_count(), 15), self.log()
        return q

    def files(self):
        d = self.tmp + "/rec"
        return os.listdir(d) if os.path.isdir(d) else []

    def log(self):
        return open(os.path.join(self.tmp, "node.log")).read()

    def cmd(self, c):
        self.fake.stdin.write(c + "\n")
        self.fake.stdin.flush()
        r = self.fake.stdout.readline().strip()
        return json.loads(r) if c in ("get", "log", "pose", "gains") else r

    def motors(self):
        return {int(k): v for k, v in self.cmd("get").items()}         # ID → [goal, pos, torque, speed]

    def wait(self, f, sec=5.0):
        t = time.monotonic()
        while time.monotonic() - t < sec:
            if f():
                return True
            time.sleep(0.01)
        return False

    def joints(self, goals, speed=0):
        m = JointState(name=[str(i) for i in goals], position=[float(v) for v in goals.values()], velocity=[float(speed)] * len(goals))
        m.header.stamp = self.get_clock().now().to_msg()
        self.p["/joint_commands"].publish(m)

    def torque(self, i, on):
        self.p["/set_torque"].publish(Int16MultiArray(data=[i, on]))

    def policy(self, **d):
        self.p["/policy/cmd"].publish(String(data=json.dumps(d)))

    @property
    def state(self):
        return json.loads(self.last["/policy/state"].data)

    def close(self):
        self.alive = False
        self.th.join(1)
        for q in self.procs:
            q.terminate()
        for q in self.procs:
            try:
                q.wait(8)
            except subprocess.TimeoutExpired:
                q.kill()
        self.fake.kill()
        self.destroy_node()


@pytest.fixture(scope="module", autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def bed(tmp_path):
    b = Bed(tmp_path)
    (tmp_path / "cfg.yaml").write_text("state_machine: {enter_ramp_s: 1.0, exit_ramp_s: 1.0}\n")
    yield b
    b.close()


def start(b):
    b.run("rl_control.policy_node", f"config:={b.tmp}/cfg.yaml", f"record_dir:={b.tmp}/rec")


def torque_on(b):
    b.torque(0, 1)
    assert b.wait(lambda: "/torque_state" in b.last and all(b.last["/torque_state"].data)), b.log()


def go_policy(b, **kw):
    torque_on(b)
    time.sleep(0.4)
    b.states.clear()
    b.policy(op="on", name="base", seq=1, **kw)
    assert b.wait(lambda: b.state["ready"], 8), (b.state, b.log())


def driver_script(b):
    """平常會送給 driver 的東西，回傳每一步之後馬達收到的 [目標, 扭力, 速度]。"""
    out = []

    def snap(sec=0.25):
        time.sleep(sec)
        out.append({i: [v[0], v[2], v[3]] for i, v in b.motors().items()})
    snap()
    torque_on(b)
    snap()
    b.joints({1: 3000, 5: 1100, 12: 1800, 18: 2300}, 60)
    snap()
    b.joints({3: 2100, 99: 5, 7: 5000}, 2000)                          # 沒有的 ID、超出範圍的目標和速度
    snap()
    b.p["/Head_Topic"].publish(HeadPackage(id=1, position=1800, speed=80))
    b.p["/Head_Topic"].publish(HeadPackage(id=2, position=2200, speed=90))
    snap()
    b.torque(5, 0)
    snap()
    b.torque(5, 1)
    snap()
    b.torque(0, 0)
    snap(1.0)
    b.p["/set_motor_read"].publish(Int16MultiArray(data=[1, 1]))
    b.p["/latency_ping"].publish(String(data='{"id": 7}'))
    time.sleep(1.3)
    return out


def topics(b):
    t = {k: (list(m.name) if isinstance(m, JointState) else None) for k, m in b.last.items() if k not in ("/battery_voltage", "/policy/state")}
    return t, set(json.loads(b.last["/motor_timing"].data)), json.loads(b.last["/latency_pong"].data)["id"], list(b.last["/joint_currents"].effort)


def test_same_as_driver_node(tmp_path):
    got = []
    for mod in ("motor_control.driver_node", "rl_control.policy_node"):
        d = tmp_path / mod
        d.mkdir()
        b = Bed(d)
        try:
            b.run(mod, *([f"record_dir:={d}/rec"] if "rl" in mod else []))
            got.append((driver_script(b), topics(b)))
        finally:
            b.close()
        time.sleep(0.3)
    (a, ta), (c, tc) = got
    for k, (x, y) in enumerate(zip(a, c)):
        assert x == y, (k, {i: (x[i], y[i]) for i in x if x[i] != y[i]})
    assert ta == tc


def test_restart_keeps_torque_and_goal(bed):
    start(bed)
    torque_on(bed)
    bed.joints({5: 1300}, 100)
    time.sleep(1.5)
    for i in (12, 13):
        bed.cmd(f"set {i} 132 4 0")
    before = bed.motors()
    bed.cmd("clearlog")
    bed.procs.pop().terminate()
    time.sleep(1.0)
    assert bed.motors() == before
    start(bed)
    time.sleep(0.5)
    after = bed.motors()
    assert {i: v[:3] for i, v in after.items()} == {i: v[:3] for i, v in before.items()}


def test_policy_cycle(bed):
    start(bed)
    go_policy(bed)
    assert bed.zero == 1 and bed.states[-3:] == ["ENTER", "HOLD", "POLICY"]
    base = bed.motors()
    bed.joints({12: 1000, 5: 1200}, 50)                                 # 腿擋下、手照做
    time.sleep(0.5)
    m = bed.motors()
    assert m[12][0] != 1000 and abs(m[12][0] - base[12][0]) < 250 and m[5][0] == 1200 and m[5][3] == 50 and m[12][3] == 0
    assert "被擋下" in bed.log()
    bed.policy(op="vel", v=[0.2, 0, 0])
    bed.policy(op="walk", on=1)
    assert bed.wait(lambda: bed.state["vel"][0] == 0.2, 2)
    bed.cmd("clearlog")
    time.sleep(1.0)
    n = sum(1 for x in bed.cmd("log") if x[1] == 13)
    assert 35 <= n <= 55                                                # 50 Hz 在動腿
    bed.policy(op="walk", on=0)
    assert bed.wait(lambda: bed.state["stable"], 4)
    bed.policy(op="off", seq=2)
    assert bed.wait(lambda: bed.state["state"] == "MOTION", 5) and bed.state["seq"] == 2 and bed.state["fail"] == ""
    from rl_control.robots import kid_joints as jm
    st = jm.read_stand_ini(ids=jm.LEG_IDS)
    assert all(abs(bed.motors()[i][0] - st[i]) <= 1 for i in st)
    bed.joints({12: 1700}, 50)                                          # 還給 motion 之後可以動腿
    time.sleep(0.2)
    assert bed.motors()[12][0] == 1700
    assert bed.wait(lambda: any(x.startswith("v3_") for x in bed.files()), 3)
    import numpy as np
    f = [x for x in bed.files() if x.startswith("v3_")][0]
    z = np.load(os.path.join(bed.tmp, "rec", f))
    assert z["obs"].shape[1] == 50 and len(z["t"]) > 100 and set(z["mode"]) == {0, 1, 2}


def test_policy_with_head(tmp_path, monkeypatch):
    """joints: all：頭也歸 policy，/Head_Topic 和 /joint_commands 都擋下；手的扭力被關掉就停下、回 stand。"""
    from rl_control import loader
    d = tmp_path / "s/Parameter/policy"
    for n in ("base", "t_full"):
        shutil.copytree(os.path.join(loader.STRATEGY_DIR, "Parameter/policy", n), d / n)
    y, a = d / "t_full/policy.yaml", d / "t_full/adapter.py"
    y.write_text(y.read_text().replace("joints: body", "joints: all"))
    a.write_text(a.read_text().replace("stand = jm.read_stand_ini(ids=jm.ALL_STAND_IDS)", "stand = {**jm.read_stand_ini(ids=jm.ALL_STAND_IDS), 22: 2048, 23: 2100}"))
    monkeypatch.setenv("KID_STRATEGY_DIR", str(tmp_path / "s"))
    bed = Bed(tmp_path)
    (tmp_path / "cfg.yaml").write_text("state_machine: {enter_ramp_s: 1.0, exit_ramp_s: 1.0}\n")
    try:
        start(bed)
        torque_on(bed)
        bed.policy(op="on", name="t_full", seq=1)
        assert bed.wait(lambda: bed.state["ready"], 12), (bed.state, bed.log())
        assert bed.state["ids"] == list(range(1, 24)) and bed.motors()[23][0] == 2100
        bed.p["/Head_Topic"].publish(HeadPackage(id=2, position=1800, speed=50))
        time.sleep(0.1)                                    # 警告每秒只印一次，兩個一起送的話先處理哪個不一定（Humble、Jazzy 不同）
        bed.joints({22: 1500, 9: 1500}, 50)
        time.sleep(0.4)
        m = bed.motors()
        assert (m[23][0], m[22][0]) == (2100, 2048) and m[9][0] != 1500 and "頭（23）的指令被擋下" in bed.log()
        bed.torque(5, 0)
        assert bed.wait(lambda: "手（5）的扭力被關掉" in bed.state["fail"], 1) and bed.wait(lambda: not bed.state["ids"], 8), bed.state
        assert bed.state["goal"]["5"] is None and bed.state["goal"]["23"] == 2100 and bed.motors()[5][2] == 0
        bed.p["/Head_Topic"].publish(HeadPackage(id=2, position=1800, speed=50))
        time.sleep(0.3)
        assert bed.motors()[23][0] == 1800 and "23" not in bed.state["goal"]
    finally:
        bed.close()


def test_waist_gain(tmp_path):
    """腰的增益固定 380/500：開機、policy 開關、換成控制腰的 policy 都一樣；斷電再上電會重寫；其他馬達一律不動。"""
    bed = Bed(tmp_path)
    (tmp_path / "cfg.yaml").write_text("waist_pd: [380, 500]\nstate_machine: {enter_ramp_s: 1.0, exit_ramp_s: 1.0}\n")

    def ok():
        g = bed.cmd("gains")
        return tuple(g["9"]) == (380, 0, 500) and all(tuple(v) == (800, 0, 0) for i, v in g.items() if i != "9")
    writes = lambda: sum(x[2] == "reg80" for x in bed.cmd("log"))
    try:
        start(bed)
        assert bed.wait(ok, 2)                                          # 扭力還沒開就寫好了
        go_policy(bed)
        bed.policy(op="on", name="t_full", seq=7)
        assert bed.wait(lambda: bed.state["ready"] and bed.state["policy"] == "t_full", 15) and ok()
        bed.policy(op="off", seq=9)
        assert bed.wait(lambda: bed.state["state"] == "MOTION", 8) and ok() and writes() == 1    # 不是每圈寫
        bed.cmd("power off")
        time.sleep(1.0)
        bed.cmd("power on")
        assert not ok() and bed.wait(ok, 3) and writes() == 2, writes()
        bed.cmd("unplug P1")
        time.sleep(0.5)
        bed.cmd("plug P1")
        assert bed.wait(lambda: "重連成功" in bed.log(), 5) and bed.wait(lambda: writes() == 3, 2) and ok()
    finally:
        bed.close()


def test_torque_while_policy(bed):
    start(bed)
    go_policy(bed)
    bed.torque(5, 0)
    assert bed.wait(lambda: bed.last["/torque_state"].data[4] == 0, 1) and bed.state["ready"]
    bed.torque(0, 1)                                                    # 全開：只補開 ID 5，policy 不受影響
    assert bed.wait(lambda: all(bed.last["/torque_state"].data), 1) and bed.state["ready"]
    bed.torque(0, 0)
    assert bed.wait(lambda: bed.state["state"] == "MOTION" and not any(bed.last["/torque_state"].data), 2)
    assert "扭力" in bed.state["fail"] and all(v[2] == 0 for v in bed.motors().values())


def test_power_cycle(bed):
    """走路中馬達斷電再上電：不動、不自己上扭力；重新開扭力時不會跳回舊目標。"""
    start(bed)
    go_policy(bed)
    bed.cmd("power off")
    assert bed.wait(lambda: bed.state["state"] == "LOST", 2)
    bed.cmd("set 12 116 4 1500")
    time.sleep(0.5)
    bed.cmd("power on")
    assert bed.wait(lambda: bed.state["state"] == "MOTION", 3) and "斷過電" in bed.state["fail"]
    assert bed.wait(lambda: not any(bed.last["/torque_state"].data), 2)
    bed.cmd("clearlog")
    torque_on(bed)
    time.sleep(0.3)
    m = bed.motors()
    assert all(abs(m[i][0] - m[i][1]) <= 2 for i in m)
    bed.policy(op="on", name="base", seq=5)
    time.sleep(0.3)
    assert bed.state["seq"] == 5


def test_motor_misses_ping(bed):
    """啟動時有馬達剛好沒回應：再問就要找到，不能整場不受控制（12-25 發現，60 次有 2 次）。"""
    bed.cmd("mute 5 1")
    bed.cmd("mute 12 2")
    start(bed)
    assert "沒找到：無" in bed.log(), bed.log()
    torque_on(bed)
    bed.joints({5: 1234, 12: 1950}, 100)
    time.sleep(0.4)
    m = bed.motors()
    assert m[5][0] == 1234 and m[12][0] == 1950


@pytest.mark.parametrize("port", ["P3", "P1"])
def test_unplug(bed, port):
    """拔掉 USB 再插回：腿的埠 → 停 policy、插回後慢慢回 stand；手的埠 → policy 不受影響。"""
    start(bed)
    go_policy(bed)
    bed.cmd(f"unplug {port}")
    time.sleep(0.6)
    assert bed.state["state"] == ("LOST" if port == "P3" else "POLICY"), bed.log()
    bed.cmd(f"plug {port}")
    assert bed.wait(lambda: "重連成功" in bed.log(), 5)
    if port == "P3":
        assert bed.wait(lambda: bed.state["state"] == "MOTION", 5) and "EXIT" in bed.states
    bed.joints({5: 1234, **({12: 1750} if port == "P3" else {})}, 100)
    time.sleep(0.3)
    m = bed.motors()
    assert m[5][0] == 1234 and (port == "P1" or m[12][0] == 1750) and all(bed.last["/torque_state"].data)


def test_unplug_all(bed):
    """整個 USB hub 斷掉再插回：三個埠都要連回來，而且每個都要印「重連成功」（12-26 小黑：訊息被永久關掉）。"""
    start(bed)
    torque_on(bed)
    for p in ("P1", "P2", "P3"):
        bed.cmd(f"unplug {p}")
    assert bed.wait(lambda: bed.log().count("先隔離") == 3, 3), bed.log()
    time.sleep(2.6)                                        # 至少重試兩次，後面幾次是安靜的
    for p in ("P2", "P1", "P3"):
        bed.cmd(f"plug {p}")
        time.sleep(0.4)
    assert bed.wait(lambda: bed.log().count("重連成功") == 3, 6), bed.log()
    bed.joints({5: 1234, 12: 1950}, 100)
    time.sleep(0.4)
    m = bed.motors()
    assert m[5][0] == 1234 and m[12][0] == 1950


@pytest.mark.parametrize("kind", ["imu", "imu_frozen", "freeze", "tilt", "client"])
def test_auto_stop(bed, kind):
    start(bed)
    c = None
    if kind == "client":
        code = ("import rclpy,time;from std_msgs.msg import String;rclpy.init();n=rclpy.create_node('my_strategy');"
                "p=n.create_publisher(String,'/policy/cmd',10);time.sleep(60)")
        c = subprocess.Popen([sys.executable, "-c", code])
        assert bed.wait(lambda: bed.count_publishers("/policy/cmd") == 2, 5)
    go_policy(bed, **({"src": "my_strategy"} if c else {}))
    bed.policy(op="vel", v=[0.2, 0, 0])
    bed.policy(op="walk", on=1)
    time.sleep(1.0)
    assert bed.state["walk"] and bed.state["ready"]
    if kind == "imu":
        bed.imu = False
    elif kind == "imu_frozen":
        bed.imu = "frozen"
    elif kind == "freeze":
        bed.cmd("freeze on")
    elif kind == "tilt":
        bed.quat = (0.94, 0.342, 0.0, 0.0)
    else:
        c.send_signal(2)
    assert bed.wait(lambda: bed.state["state"] == "EXIT", 4), (bed.state, bed.log())
    assert {"imu": "IMU", "imu_frozen": "IMU", "freeze": "卡住", "tilt": "傾角", "client": ""}[kind] in bed.state["fail"]
    bed.cmd("freeze off")
    assert bed.wait(lambda: bed.state["state"] == "MOTION", 5)
    if c:
        c.wait(5)


def test_loop_rate(bed):
    """開著 policy 走路時的迴圈（假馬達沒有傳輸時間，只看程式本身花多少）。"""
    start(bed)
    go_policy(bed)
    bed.policy(op="vel", v=[0.2, 0, 0])
    bed.policy(op="walk", on=1)
    n = bed.count["/joint_states"]
    time.sleep(3.0)
    assert 140 <= bed.count["/joint_states"] - n <= 160
    assert bed.last["/battery_voltage"].data == pytest.approx(15.2, abs=0.3)
    t = json.loads(bed.last["/motor_timing"].data)
    print("loop_busy", t["loop_busy"], "period", t["loop_period"])
    bed.procs.pop().terminate()
    assert bed.wait(lambda: any(x.startswith("loop_") for x in bed.files()), 5)
