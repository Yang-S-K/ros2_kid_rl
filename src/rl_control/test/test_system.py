"""整套系統測試：policy_node＋motionpackage＋walking_node＋策略 API，接假馬達和假 IMU。執行方式跟 test_node.py 一樣。

motionpackage 的家目錄換成暫存資料夾，動作檔由這裡產生，不會讀寫 ~/ros2_kid_rl。
"""
import json
import os
import shutil
import subprocess
import sys
import threading
import time

import pytest

from test_node import Bed, rclpy, ros, torque_on  # noqa: F401
from rl_control import loader
from rl_control.robots import kid_joints as jm
from std_msgs.msg import Bool, Int16, String
from tku_msgs.msg import Interface, SensorSet, SingleMotorData

pytest.importorskip("strategy.API")
from strategy.API import API  # noqa: E402

STAND = jm.read_stand_ini(ids=range(1, 22))
ENV_HOME = {"PYTHONUSERBASE": os.path.expanduser("~/.local")}


def ini(path, sector, state, data):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    key = "motionlist" if state == 0 else "motordata"
    with open(path, "w") as f:
        f.write(f"[Data]\nid = {sector}\nmotionstate = {state}\n{key} = {','.join(map(str, data))}\n")


def rel(moves, speed=60):
    return [x for i in range(1, 22) for x in (speed, moves.get(i, 0))]


class System(Bed):
    def __init__(self, tmp, cfg=True, **kw):
        super().__init__(tmp, **kw)
        self.create_subscription(Bool, "/package/MotionBusy", lambda m: self.last.__setitem__("busy", m.data),
                                 rclpy.qos.QoSProfile(depth=1, durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL))
        for t, k in (("/ContinousMode_Topic", Int16), ("/sensorset", SensorSet), ("/ChangeContinuousValue_Topic", Interface),
                     ("/SendBodyAuto_Topic", Interface), ("/walking_reset_anchor", Bool)):
            self.create_subscription(k, t, lambda m, t=t: self._got("in:" + t, m), 10)
        self.p["/package/SingleMotorData"] = self.create_publisher(SingleMotorData, "/package/SingleMotorData", 10)
        self.p["/package/Undo"] = self.create_publisher(Bool, "/package/Undo", 10)
        self.p["/ChangeContinuousValue_Topic"] = self.create_publisher(Interface, "/ChangeContinuousValue_Topic", 10)
        self.home = os.path.join(self.tmp, "home")
        s = os.path.join(self.home, "ros2_kid_rl/src/strategy/strategy")
        os.makedirs(s + "/Parameter")
        for f in ("stand.ini", "29.ini"):
            shutil.copy(os.path.join(loader.STRATEGY_DIR, "Parameter", f), s + "/Parameter")
        with open(s + "/strategy.ini", "w") as f:
            f.write("t/Parameter")
        d = s + "/t/Parameter/sector/"
        ini(d + "1.ini", 1, 2, rel({5: 100}))                            # 只動手
        ini(d + "2.ini", 2, 2, rel({5: 100, 12: 50}))                    # 手＋腿
        ini(d + "3.ini", 3, 0, [1, 400, 1, 400, 1, 400, 0, 0])           # 清單：只動手，約 1.2 秒
        ini(d + "4.ini", 4, 0, [2, 800, 2, 800, 0, 0])                   # 清單：手＋腿
        self.run("rl_control.policy_node", f"record_dir:={self.tmp}/rec", *([f"config:={self.tmp}/cfg.yaml"] if cfg else []))

    def node(self, module, ready, home=False, args=()):
        out = open(os.path.join(self.tmp, module + ".log"), "a")
        env = {**os.environ, "PYTHONUNBUFFERED": "1", **({**ENV_HOME, "HOME": self.home} if home else {})}
        q = subprocess.Popen([sys.executable, "-m", module, *args], stdout=out, stderr=subprocess.STDOUT, env=env)
        self.procs.append(q)
        assert self.wait(ready, 10), self.text(module)
        return q

    def motion(self):
        self.node("motionpackage.motionpackage", lambda: self.p["/package/Sector"].get_subscription_count()
                  and self.count_subscribers("/policy/state") >= 2, home=True)
        time.sleep(0.5)

    def walking(self):
        n = self.count_subscribers("/policy/state")
        self.node("walking.walking_node", lambda: self.p["/ContinousMode_Topic"].get_subscription_count()
                  >= 1 and self.count_subscribers("/policy/state") > n, home=True)
        time.sleep(1.0)

    def text(self, module):
        return open(os.path.join(self.tmp, module + ".log")).read()

    def sector(self, n):
        self.p["/package/Sector"].publish(Int16(data=n))

    def single(self, i, d):
        self.p["/package/SingleMotorData"].publish(SingleMotorData(id=i, position=d, speed=60))

    def walk_old(self, on):
        self.p["/ContinousMode_Topic"].publish(Int16(data=int(on)))

    def goals(self):
        return {i: v[0] for i, v in self.motors().items()}

    def on(self, sec=8):
        self.policy(op="on", name="base", seq=1)
        assert self.wait(lambda: self.state["seq"] == 1 and self.state["ready"], sec), (self.state, self.log())

    def off(self):
        self.policy(op="off", seq=2)
        assert self.wait(lambda: self.state["seq"] == 2 and not self.state["ids"], 8), self.state
        time.sleep(0.2)


@pytest.fixture
def sy(tmp_path):
    (tmp_path / "cfg.yaml").write_text("state_machine: {enter_ramp_s: 1.0, exit_ramp_s: 1.0}\n")
    b = System(tmp_path)
    try:
        torque_on(b)
        yield b
    finally:
        b.close()


def near_stand(g, tol=1):
    return all(abs(g[i] - STAND[i]) <= tol for i in jm.LEG_IDS)


def test_motion_blocks_legs_and_syncs(sy):
    sy.motion()
    sy.sector(29)
    time.sleep(0.5)
    sy.on()
    a = sy.goals()
    sy.sector(29)                                                        # 絕對動作：腿擋下
    sy.sector(2)                                                         # 相對動作：手照做、腿擋下
    sy.single(12, 80)
    sy.single(1, -40)
    time.sleep(0.6)
    b = sy.goals()
    assert b[5] == STAND[5] + 100 and b[1] == STAND[1] - 40
    assert all(abs(b[i] - a[i]) < 60 for i in jm.LEG_IDS) and "這些的動作不執行" in sy.text("motionpackage.motionpackage")
    assert "被擋下" not in sy.log()                                       # motion 自己就擋掉了，沒有送到 policy_node
    sy.off()
    g = sy.goals()
    assert near_stand(g, 0) and g[5] == STAND[5] + 100                    # 手留在原地
    sy.p["/package/Undo"].publish(Bool(data=True))                        # 紀錄已清掉，不會把腿帶回舊目標
    time.sleep(0.3)
    assert sy.goals() == g
    sy.sector(2)                                                         # 腿還給 motion：從 stand 開始算
    time.sleep(0.5)
    assert sy.goals()[12] == STAND[12] + 50 and sy.goals()[5] == STAND[5] + 200


def test_motion_list_and_policy(sy):
    sy.motion()
    sy.sector(3)                                                         # 只動手的清單播放中也不能進場
    assert sy.wait(lambda: sy.last.get("busy"), 2)
    sy.policy(op="on", name="base", seq=9)
    assert sy.wait(lambda: sy.state["seq"] == 9 and sy.state["fail"], 2) and "動作還在播" in sy.state["fail"]
    assert sy.wait(lambda: not sy.last["busy"], 4)
    sy.on()
    base = sy.goals()[5]
    sy.sector(4)                                                         # policy 開著播清單，播到一半關 policy
    time.sleep(0.2)
    sy.off()                                                             # 站穩＋1.5 秒，清單約這時才播完
    assert sy.wait(lambda: not sy.last["busy"], 4)
    time.sleep(0.5)
    g = sy.goals()
    assert near_stand(g, 0) and g[5] == base + 200                       # 清單裡的腿全部沒動，手有動
    sy.sector(2)
    time.sleep(0.5)
    assert sy.goals()[12] == STAND[12] + 50


def test_torque_off_then_on(sy):
    """policy 開著時洩力：腿不在 stand，motion 不能把 stand 送出去。"""
    sy.motion()
    sy.sector(29)
    time.sleep(0.3)
    sy.on()
    sy.torque(0, 0)
    assert sy.wait(lambda: not sy.state["ids"], 2) and all(sy.state["goal"][str(i)] is None for i in jm.LEG_IDS)
    sy.cmd("clearlog")
    time.sleep(0.5)
    assert not [x for x in sy.cmd("log") if x[1] in jm.LEG_IDS and isinstance(x[2], int) and abs(x[2] - x[3]) > 5000]
    p = {i: v[1] for i, v in sy.motors().items()}
    torque_on(sy)
    time.sleep(0.3)
    assert all(abs(sy.goals()[i] - p[i]) <= 2 for i in jm.LEG_IDS)        # 開扭力不跳
    sy.single(12, 20)
    time.sleep(0.3)
    assert abs(sy.goals()[12] - p[12] - 20) <= 2


def test_full_body(sy):
    """policy 控制全身：手、腰也擋下；換成只有腿的 policy、關掉之後，還回來的都要接得上。"""
    sy.motion()
    sy.sector(29)
    time.sleep(0.5)
    sy.sector(1)                                                         # 手先離開 stand
    time.sleep(0.3)
    sy.policy(op="on", name="t_full", seq=1)
    assert sy.wait(lambda: sy.state["ready"], 12), (sy.state, sy.log())
    assert sy.state["ids"] == list(range(1, 22))
    v = []
    for _ in range(45):
        v.append(sy.goals()[1])
        time.sleep(0.1)
    assert 190 <= max(v) - min(v) <= 230 and sy.goals()[9] == STAND[9]    # policy 真的在動手（±10° = ±114）
    sy.sector(1), sy.single(9, 200), sy.sector(29)
    time.sleep(0.5)
    g = sy.goals()
    assert abs(g[5] - STAND[5]) <= 115 and g[9] == STAND[9] and "這些的動作不執行" in sy.text("motionpackage.motionpackage")
    assert "被擋下" not in sy.log()                                       # motion 自己就擋掉了
    sy.sector(3)                                                         # 手的清單播放中，要不要換都不影響：手已經歸 policy
    assert sy.wait(lambda: sy.last.get("busy"), 2) and sy.wait(lambda: not sy.last["busy"], 5)
    sy.policy(op="on", name="base", seq=2)
    assert sy.wait(lambda: sy.state["policy"] == "base" and sy.state["ready"], 12), sy.state
    assert sy.state["ids"] == jm.LEG_IDS and all(sy.goals()[i] == STAND[i] for i in range(1, 10))
    sy.sector(1)                                                         # 手還回來了：從 stand 開始算
    time.sleep(0.5)
    assert sy.goals()[5] == STAND[5] + 100
    sy.policy(op="on", name="t_full", seq=3)
    assert sy.wait(lambda: sy.state["policy"] == "t_full" and sy.state["ready"], 12), sy.state
    sy.policy(op="off", seq=4)
    assert sy.wait(lambda: sy.state["seq"] == 4 and not sy.state["ids"], 10), sy.state
    time.sleep(0.3)
    g = sy.goals()
    assert near_stand(g, 0) and all(g[i] == STAND[i] for i in range(1, 10))
    sy.sector(2)
    time.sleep(0.5)
    assert sy.goals()[5] == STAND[5] + 100 and sy.goals()[12] == STAND[12] + 50


def test_hold_action(sy, api):
    """不走路的動作：開始 → 做完 → 換成 base、關掉，手都停在原地，motion 從那裡接著動。"""
    sy.motion()
    sy.sector(29)
    time.sleep(0.5)
    assert api.policyOn("t_hold") and api.waitPolicyReady(12)
    t = time.monotonic()
    assert not api.waitPolicyDone(0.5)                                   # 還沒叫它開始
    api.sendbodyAuto(1)
    assert api.waitPolicyDone(6) and 1.4 < time.monotonic() - t < 5
    up = {**{i: STAND[i] for i in range(1, 10)}, 1: STAND[1] - 200, 5: STAND[5] + 200}
    seen = []
    assert api.policyOn("base") and sy.wait(lambda: seen.append({i: sy.goals()[i] for i in up}) or sy.state["ready"] and sy.state["policy"] == "base", 12)
    assert all(g == up for g in seen), seen                              # 換的過程手完全沒動
    sy.sector(1)                                                         # 手已經歸 motion
    time.sleep(0.5)
    assert sy.goals()[5] == up[5] + 100 and sy.goals()[1] == up[1]
    api.policyOff()
    assert api.waitStand() and sy.goals()[5] == up[5] + 100
    sy.sector(29)                                                        # 要放下手，策略自己做動作
    time.sleep(0.5)
    assert near_stand(sy.goals(), 0) and sy.goals()[1] == STAND[1]


def test_full_body_refused_while_list(sy):
    """手的清單還在播：控制手的 policy 不能開；已經開著腿的 policy 時換過去也不行，會回到 stand。"""
    ini(os.path.join(sy.home, "ros2_kid_rl/src/strategy/strategy/t/Parameter/sector/5.ini"), 5, 0, [1, 2500] * 3 + [0, 0])
    sy.motion()
    sy.sector(29)
    time.sleep(0.5)
    sy.on()
    sy.sector(5)
    assert sy.wait(lambda: sy.last.get("busy"), 2)
    sy.policy(op="on", name="t_full", seq=2)
    assert sy.wait(lambda: sy.state["fail"] and not sy.state["ids"], 7) and "動作還在播" in sy.state["fail"], sy.state
    assert sy.last["busy"] and near_stand(sy.goals())
    assert sy.wait(lambda: not sy.last["busy"], 9)
    sy.policy(op="on", name="t_full", seq=3)
    assert sy.wait(lambda: sy.state["ready"], 12), sy.state


def test_old_walking(sy):
    sy.motion()
    sy.walking()
    sy.sector(29)
    time.sleep(0.5)
    sy.walk_old(1)
    time.sleep(1.5)
    sy.policy(op="on", name="base", seq=3)                               # 傳統步態走路中：不能進場
    assert sy.wait(lambda: sy.state["seq"] == 3 and "還在動腿" in sy.state["fail"], 2), sy.state
    sy.walk_old(0)
    time.sleep(1.5)
    sy.sector(29)
    time.sleep(1.0)
    sy.on()
    sy.cmd("clearlog")
    sy.walk_old(1)                                                       # policy 開著：傳統步態不能開始走
    time.sleep(1.0)
    assert "不開始傳統步態" in sy.text("walking.walking_node") and "被擋下" not in sy.log()
    sy.off()
    time.sleep(1.0)
    assert near_stand(sy.goals())                                        # 關掉之後也不會自己走起來
    sy.cmd("clearlog")
    sy.walk_old(1)
    time.sleep(1.5)
    n = [x for x in sy.cmd("log") if x[1] in jm.LEG_IDS]
    assert len(n) > 100                                                  # 傳統步態照常能走
    assert all(abs(x[2] - STAND[x[1]]) < 500 for x in n)                 # 錨點是 stand


class Strategy:
    """在另一個執行緒跑的策略，跟平常一樣單執行緒 spin。"""

    def __init__(self):
        self.n = API("my_strategy")
        self.ex = rclpy.executors.SingleThreadedExecutor()
        self.ex.add_node(self.n)
        self.go = True
        self.th = threading.Thread(target=self._spin, daemon=True)
        self.th.start()

    def _spin(self):
        while self.go:
            self.ex.spin_once(timeout_sec=0.05)

    def close(self):
        self.go = False
        self.th.join(2)
        self.n.destroy_node()


@pytest.fixture
def api():
    s = Strategy()
    yield s.n
    s.close()


def test_api(sy, api):
    api.sendVelocity(0.1, 0, 0)                                          # 沒開：不生效
    assert api._policy_pub is None
    api.sendbodyAuto(1)                                                  # 沒開：照舊送給傳統步態
    assert sy.wait(lambda: sy.count.get("in:/ContinousMode_Topic") == 1, 2)
    api.sendbodyAuto(0)
    api.sendBodyAutoCmd(100, 0, 0)
    assert sy.wait(lambda: sy.count.get("in:/ContinousMode_Topic") == 3 and sy.count.get("in:/SendBodyAuto_Topic") == 1, 2)

    t = time.monotonic()
    assert api.policyOn("base") and api.waitPolicyReady()
    assert time.monotonic() - t < 4 and api.policy_state["ready"]
    old = {k: v for k, v in sy.count.items() if k.startswith("in:")}
    api.sendVelocity(0.2, 0, 0)
    api.sendbodyAuto(1)
    api.sendBodyAutoCmd(100, 0, 0)
    api.sendBodyAutoCmd(100, 0, 0, walking_mode=1)
    api.sendContinuousValue(100, 0, 0)
    assert sy.wait(lambda: sy.state["vel"][0] == 0.2 and sy.state["walk"], 2)
    z = sy.zero
    sy.yaw = 170.0
    time.sleep(0.2)
    api.sendSensorReset(True)                                            # 只歸零 yaw，不動硬體，跨 180 度也對
    sy.yaw = -170.0
    time.sleep(0.2)
    assert api.yaw == pytest.approx(20) and api.imu_rpy[2] == pytest.approx(20)
    assert sy.zero == z and {k: v for k, v in sy.count.items() if k.startswith("in:")} == old
    api.sendbodyAuto(0)
    assert sy.wait(api.isPolicyStable, 4)
    api.policyOff()
    assert api.waitStand() and not sy.state["ids"]
    api.sendSensorReset(True)                                            # policy 關了：硬體歸零
    assert sy.wait(lambda: sy.zero == z + 1, 2)
    time.sleep(0.2)
    assert api.yaw == pytest.approx(-170)
    assert api.policyOn("base") and api.waitPolicyReady()                # waitStand 之後馬上再開也可以
    sy.quat = (0.94, 0.342, 0.0, 0.0)                                    # 走到一半自己停掉
    assert sy.wait(lambda: not api.policy_state["ready"] and "傾角" in api.policy_state["fail"], 3)
    n = sy.count["in:/ContinousMode_Topic"]
    api.sendbodyAuto(1)
    time.sleep(0.3)
    assert sy.count["in:/ContinousMode_Topic"] == n                      # 不會變成傳統步態
    sy.quat = (1.0, 0.0, 0.0, 0.0)
    api.policyOff()
    assert api.waitStand()


def test_api_refused(sy, api):
    assert api.policyOff() and api.waitStand()                           # 沒開就關：馬上成功
    t = time.monotonic()
    assert api.policyOn("no_such") and not api.waitPolicyReady() and "找不到" in api.policy_state["fail"]
    sy.torque(12, 0)
    time.sleep(0.3)
    assert api.policyOn() and not api.waitPolicyReady() and "扭力" in api.policy_state["fail"]
    assert time.monotonic() - t < 4                                      # 失敗要馬上知道，不是等到逾時
    sy.torque(12, 1)
    time.sleep(0.3)
    assert api.policyOn() and api.waitPolicyReady()
    sy.torque(0, 0)
    assert sy.wait(lambda: not sy.state["ids"], 2)
    api.policyOff()
    assert not api.waitStand()                                           # 洩力了，腿不在 stand
    sy.policy(op="list")
    lst = []
    sy.create_subscription(String, "/policy/list", lambda m: lst.append(json.loads(m.data)), 10)
    assert sy.wait(lambda: (sy.policy(op="list"), time.sleep(0.2), lst)[2], 3) and "base" in lst[0]


def test_api_without_policy_node(api):
    t = time.monotonic()
    assert not api.policyOn() and time.monotonic() - t < 4
    assert not api.waitPolicyReady(1.0)


def test_rl_test_hold(sy):
    sy.motion()
    sy.sector(29)
    time.sleep(0.5)
    q = sy.node("strategy.rl_test.rl_test", lambda: True, args=["auto", "hold"])
    up = {1: STAND[1] - 200, 5: STAND[5] + 200}
    assert sy.wait(lambda: "== 3." in sy.text("strategy.rl_test.rl_test"), 20), sy.text("strategy.rl_test.rl_test")
    seen = []
    while "== 5." not in sy.text("strategy.rl_test.rl_test") and q.poll() is None:
        seen.append({i: sy.goals()[i] for i in up})
        time.sleep(0.05)
    assert q.wait(15) == 0 and "全部完成" in sy.text("strategy.rl_test.rl_test"), sy.text("strategy.rl_test.rl_test")
    assert len(seen) > 20 and all(g == up for g in seen[:-3]) and near_stand(sy.goals(), 0)


def test_rl_test_strategy(sy):
    """測試策略從頭跑到尾。"""
    sy.motion()
    sy.walking()
    q = sy.node("strategy.rl_test.rl_test", lambda: True, args=["auto", "old"])
    q.wait(60)
    text = sy.text("strategy.rl_test.rl_test")
    assert q.returncode == 0 and "全部完成" in text, (text, sy.log())
    assert near_stand(sy.goals()) and "被擋下" not in sy.log(), sy.log()


def test_strategy_ctrl_c(sy):
    q = sy.node("strategy.rl_test.rl_test", lambda: sy.state["walk"] and sy.state["vel"][0] > 0.05, args=["auto"])
    q.send_signal(2)
    assert sy.wait(lambda: not sy.state["ids"], 6) and near_stand(sy.goals())
    assert sy.state["fail"] == "" and "策略結束" in sy.log()
    q.wait(5)


def test_imu_node_ignores_reset(tmp_path):
    from motionpackage.switch import UnifiedSensorNode
    n = UnifiedSensorNode()
    got = []
    n.imu.zero_here = lambda: got.append(1)
    try:
        n.on_sensor_set(SensorSet(reset=True))
        n.on_policy_state(String(data='{"state": "POLICY"}'))
        n.on_sensor_set(SensorSet(reset=True))
        n.on_policy_state(String(data='{"state": "HOLD"}'))              # policy_node 進場時的歸零要照做
        n.on_sensor_set(SensorSet(reset=True))
        assert len(got) == 2
    finally:
        n.destroy_node()


@pytest.mark.parametrize("text,sign,warn", [
    (None, 1, "沒有"), ("[imu]\npitch_roll_sign = -1   # 小黑\n", -1, ""), ("[imu]\npitch_roll_sign = 1\n", 1, ""), ("[imu]\npitch_roll_sign = 3\n", 1, "只能是"),
    ("[imu]\npitch_roll_sign = abc\n", 1, "看不懂"), ("亂寫\n", 1, "看不懂"), ("[other]\na = 1\n", 1, "看不懂")])
def test_imu_sign(tmp_path, monkeypatch, text, sign, warn):
    from motionpackage import switch
    f = tmp_path / "kid_robot.ini"
    if text:
        f.write_text(text, encoding="utf-8")
    v, why = switch.pitch_roll_sign(str(f))
    assert v == sign and warn in why and bool(why) == bool(warn)
    monkeypatch.setattr(switch, "pitch_roll_sign", lambda: (sign, ""))
    n = switch.UnifiedSensorNode()
    try:
        out = []
        n.imu.latest = lambda: (10.0, 2.0, 3.0)
        n.pub_pkg = type("P", (), {"publish": lambda self, m: out.append(m)})()
        n.on_timer()
        assert (out[0].yaw, out[0].pitch, out[0].roll) == (-10.0, 2.0 * sign, 3.0 * sign)
    finally:
        n.destroy_node()


def test_imu_node_reconnects(tmp_path):
    """IMU 的 USB 斷掉再插回（裝置換一個），switch 要自己接回來（12-26 小黑：一直發同一筆舊資料）。"""
    import pty
    import tty
    from motionpackage.switch import IMUService
    link = str(tmp_path / "IMU")

    def plug():
        a, b = pty.openpty()
        tty.setraw(a), tty.setraw(b)
        if os.path.lexists(link):
            os.remove(link)
        os.symlink(os.ttyname(b), link)
        return a, b

    def feed(fd, yaw, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            os.write(fd, f"#YPR={yaw},0,0\n#ACC=0,0,-1\n".encode())
            time.sleep(0.02)

    a, b = plug()
    s = IMUService(port=link, open_wait_sec=0.0)
    s.start()
    try:
        feed(a, 10.0, 1.0)
        assert s.latest()[0] == 10.0
        os.close(b), os.close(a)
        os.remove(link)
        time.sleep(1.2)
        a, b = plug()
        feed(a, 20.0, 2.0)
        assert s.latest()[0] == 20.0
    finally:
        s.stop()
        os.close(a), os.close(b)


class FakePad:
    def __init__(self):
        self.ok, self.axes, self.down, self.pr = True, (0.0, 0.0, 0.0), set(), []

    def get(self):
        pr, self.pr = self.pr, []
        return (True, *self.axes, set(self.down), pr) if self.ok else (False, 0.0, 0.0, 0.0, set(), [])


@pytest.fixture
def joy(sy):
    from rl_control.joy_node import JoyNode
    pad = FakePad()
    n = JoyNode(pad)
    n.said = []
    n.say = n.said.append
    ex = rclpy.executors.SingleThreadedExecutor()
    ex.add_node(n)
    go = [True]

    def spin():
        while go[0]:
            ex.spin_once(timeout_sec=0.05)
    th = threading.Thread(target=spin, daemon=True)
    th.start()
    n.stop = lambda: (go.__setitem__(0, False), th.join(2))
    assert sy.wait(lambda: n.st and n.torque and n.p_cmd.get_subscription_count(), 5)
    time.sleep(0.5)
    yield n
    n.stop()
    n.destroy_node()


def test_joy_drive(sy, joy):
    pad = joy.pad
    pad.axes = (1.0, 0.0, 0.0)                                           # 沒按 △：推搖桿沒反應
    time.sleep(0.5)
    assert not sy.state["ids"] and not joy.sent
    pad.pr = ["triangle"]                                                # 進場中一直推著：開好後也不能直接衝出去
    assert sy.wait(lambda: sy.state["ready"], 8), (sy.state, joy.said)
    time.sleep(0.6)
    assert not sy.state["walk"] and sy.state["policy"] == "base"
    pad.axes = (0.0, 0.0, 0.0)
    time.sleep(0.5)
    lim = sy.state["limits"]
    pad.pr, pad.axes = ["up", "up"], (1.0, 0.0, 0.0)                     # 100%
    assert sy.wait(lambda: sy.state["walk"] and sy.state["vel"][0] == pytest.approx(lim[1]), 3), sy.state
    pad.axes = (-1.0, 0.0, 1.0)
    assert sy.wait(lambda: sy.state["vel"][0] == pytest.approx(lim[0]) and sy.state["vel"][2] == pytest.approx(lim[3]), 4), sy.state
    pad.axes = (0.0, 0.0, -1.0)
    assert sy.wait(lambda: sy.state["vel"][0] == 0 and sy.state["vel"][2] == pytest.approx(-lim[4]), 4), sy.state
    pad.axes = (0.0, 0.0, 0.0)
    assert sy.wait(lambda: not sy.state["walk"] and sy.state["stable"], 5)
    pad.axes = (0.0, 0.5, 0.0)
    assert sy.wait(lambda: sy.state["vel"][1] > 0.02, 2)
    pad.ok = False                                                       # 搖桿斷線
    assert sy.wait(lambda: not sy.state["walk"], 1)
    pad.ok = True                                                        # 接回來還推著：不動
    time.sleep(0.6)
    assert not sy.state["walk"]
    pad.axes = (0.0, 0.0, 0.0)
    time.sleep(0.5)
    pad.axes = (1.0, 0.0, 0.0)
    assert sy.wait(lambda: sy.state["walk"], 1)
    pad.pr = ["cross"]
    assert sy.wait(lambda: not sy.state["walk"], 1)
    time.sleep(0.5)
    assert not sy.state["walk"]
    pad.axes = (0.0, 0.0, 0.0)
    time.sleep(0.5)
    joy.walk_s, pad.pr = 1.0, ["circle"]                                 # 定時前進，時間到自己停
    assert sy.wait(lambda: sy.state["vel"][0] == pytest.approx(0.2), 1.5)
    assert sy.wait(lambda: not sy.state["walk"], 1.5)
    assert "速度超過" not in sy.log() and "不生效" not in sy.log()
    pad.pr = ["square"]
    assert sy.wait(lambda: not sy.state["ids"], 8) and near_stand(sy.goals()) and joy.mine is None


def test_joy_and_strategy(sy, joy, api):
    pad = joy.pad
    assert api.policyOn("base") and api.waitPolicyReady()
    api.sendVelocity(0.1, 0, 0)
    api.sendbodyAuto(1)
    pad.axes = (0.0, 0.0, 1.0)                                           # 策略在走時誤碰搖桿
    time.sleep(0.6)
    assert sy.state["walk"] and sy.state["vel"][:3] == [0.1, 0.0, 0.0]
    pad.pr = ["cross"]                                                   # × 隨時可以停
    assert sy.wait(lambda: not sy.state["walk"], 1)
    pad.axes = (0.0, 0.0, 0.0)
    pad.pr = ["triangle"]                                                # 接手，不重新進場
    time.sleep(0.6)
    assert joy.mine is not None and sy.state["ready"] and sy.states.count("ENTER") == 1
    pad.axes = (1.0, 0.0, 0.0)
    assert sy.wait(lambda: sy.state["walk"], 1)
    assert "策略結束" not in sy.log()
    api.policyOn("base")                                                 # 策略拿回去：停下，搖桿放掉控制權
    assert api.waitPolicyReady()
    api.sendVelocity(0.05, 0, 0)
    api.sendbodyAuto(1)
    time.sleep(0.8)
    assert joy.mine is None and sy.state["walk"] and sy.state["vel"][0] == pytest.approx(0.05)
    sy.quat = (0.94, 0.342, 0.0, 0.0)
    assert sy.wait(lambda: not sy.state["ids"], 4)


def test_joy_buttons(sy, joy):
    pad = joy.pad
    sy.motion()
    pad.down = {"l1", "r1", "create"}
    assert sy.wait(lambda: not any(sy.last["/torque_state"].data), 3)
    pad.down = {"options"}
    time.sleep(0.5)
    pad.down = set()
    time.sleep(0.5)
    assert not any(sy.last["/torque_state"].data)                        # 沒按滿 1 秒不算
    pad.down = {"options"}
    assert sy.wait(lambda: all(sy.last["/torque_state"].data), 3)
    pad.down = set()
    sy.joints({12: STAND[12] + 200})
    time.sleep(0.5)
    pad.down = {"options"}
    assert sy.wait(lambda: near_stand(sy.goals()), 4), joy.said
    pad.down = set()
    time.sleep(1.0)                                                      # 腿要停 0.3 秒以上才能進場
    pad.pr = ["triangle"]
    assert sy.wait(lambda: sy.state["ready"], 8), (sy.state, joy.said)
    joy.stop()                                                           # 搖桿程式沒了：自動停下、回 stand
    joy.destroy_node()
    assert sy.wait(lambda: not sy.state["ids"], 8) and "策略結束" in sy.log()


def test_joy_node_ctrl_c(sy):
    """真的把 joy_node 當程式跑：沒有搖桿也活著，Ctrl-C 正常結束。"""
    q = sy.node("rl_control.joy_node", lambda: sy.count_publishers("/package/Sector") >= 2)
    time.sleep(1.5)
    assert q.poll() is None
    q.send_signal(2)
    q.wait(5)
    assert "Traceback" not in sy.text("rl_control.joy_node"), sy.text("rl_control.joy_node")
