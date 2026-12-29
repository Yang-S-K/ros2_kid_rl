"""舊策略相容：同一支策略、同樣的輸入，在改版前和改版後各跑一次，比對送出的指令和馬達最後的目標。

    python3 compare_old.py run <old|new> <策略> <輸出資料夾>
    python3 compare_old.py diff <資料夾 A> <資料夾 B>
old 要先 source 用 git HEAD（3917778）編譯的工作區（疊在新的上面，driver 用 driver_node），new 用 policy_node。
輸入是固定的時間表：開關、yaw、/detections、/processed_image、/sp/ball、class_id_topic；接假馬達，不需要相機和機器人。
策略用 sleep 和 timer 計時，同一版跑兩次也不會完全一樣，所以要先看 old 對 old 差多少。
"""
import difflib
import json
import math
import os
import subprocess
import sys
import time

COLORS = ["orange", "yellow", "blue", "green", "black", "red", "white"]
MODULE = {"mar2": "mar.mar2", "lc": "sr.sr", "bm": "sr.sr"}
BLUE, YELLOW, WHITE = (128, 0, 128), (128, 128, 0), (0, 255, 255)     # 色模處理後的顏色（BGR）


def head(h, v, w, hh=None):
    """放在頭部刻度 (h, v) 方向的東西：頭轉過去之後會出現在畫面中央。"""
    return dict(head=(h, v), w=w, h=hh or w)


def box(x, y, w, h):
    return dict(box=[x, y, w, h])


def orbit(t):
    """靶：4 秒轉一圈，每 0.15 秒跳一格。"""
    a = 2 * math.pi * int(t / 0.15) / 27
    x, y = 190 + 20 * math.cos(a), 150 + 20 * math.sin(a)
    return {c: box(round(x - s / 2), round(y - s / 2), s, s) for c, s in (("blue", 60), ("yellow", 40), ("red", 20))}


# 每段：（秒數, 輸入）。沒寫的沿用上一段；obj 整個換掉
SCENES = {
    "bb": [(3, dict(on=0, obj={})), (6, dict(on=1)), (6, dict(obj={"orange": head(2300, 1700, 40)})),
           (6, dict(obj={"orange": head(2100, 1600, 60)})), (14, dict(obj={"orange": head(2060, 1470, 70)})),
           (20, dict(obj={"red": head(1990, 1900, 60, 45)})), (6, dict(on=0, obj={}))],
    "sp": [(2, dict(on=0)), (3, dict(on=1, ball=None)), (6, dict(ball=(160, 90, 600))), (4, dict(ball=(160, 150, 2000), yaw=4.0)),
           (5, dict(ball=(160, 120, 5000), yaw=-4.0)), (5, dict(on=0))],
    "ar": [(5, dict(on=0, obj={})), (4, dict(on=1)), (28, dict(obj=orbit)), (5, dict(on=0, obj={}))],
    "lc": [(3, dict(on=0, img=0)), (5, dict(on=1, img=60)), (3, dict(img=100)), (3, dict(img=130, slope=0.15)), (3, dict(img=130, slope=-0.15)),
           (4, dict(img=170, slope=0)), (12, dict(img=239)), (6, dict(img=100)), (6, dict(on=0))],
    "bm": [(3, dict(on=0, img=0, color=WHITE)), (8, dict(on=1, img=120)), (3, dict(img=120, slope=0.3)), (3, dict(img=60, slope=-0.3)),
           (3, dict(img=200, slope=0, yaw=6.0)), (3, dict(yaw=-3.0)), (5, dict(on=0))],
    "wl": [(3, dict(on=0, obj={})), (8, dict(on=1, obj={"red": box(200, 100, 40, 8)})), (3, dict(obj={"red": box(110, 150, 40, 8)})),
           (3, dict(obj={"red": box(145, 160, 40, 8)}, yaw=4.0)), (32, dict(obj={"red": box(145, 205, 40, 8)}, yaw=0.0)),
           (4, dict(obj={"white": box(20, 100, 280, 20)})), (36, dict(obj={"white": box(20, 205, 280, 20)})), (13, dict(on=0, obj={}))],
    "us": [(3, dict(on=0, obj={})), (7, dict(on=1)), (5, dict(obj={"yellow": head(2300, 1500, 30)})),
           (5, dict(obj={"yellow": head(2060, 1400, 30)})), (5, dict(obj={"yellow": head(2050, 1230, 30)})),
           (6, dict(obj={"yellow": head(2050, 1230, 30), "blue": head(2300, 1500, 70)})),
           (9, dict(obj={"yellow": head(2100, 1270, 30)}, yaw=10.0)), (22, dict(obj={"yellow": head(1900, 1218, 30)}, yaw=20.0)), (5, dict(on=0))],
    "mar2": [(6, dict(on=1, arrow=None)), (3, dict(arrow="right,200,100,500")), (2, dict(arrow="right,320,160,500")), (2, dict(arrow="right,320,160,1500", yaw=0.0)),
             (2, dict(yaw=-40.0)), (3, dict(yaw=-90.0, arrow=None)), (3, dict(yaw=0.0)), (3, dict(arrow="straight,420,200,800")),
             (6, dict(arrow="straight,320,200,1500")), (3, dict(arrow=None))],
    "obs": [(3, dict(on=0, img=0)), (6, dict(on=1)), (4, dict(img=100, span=(0, 90))), (4, dict(img=100, span=(230, 320))),
            (4, dict(img=150, span=(110, 210), yaw=5.0)), (5, dict(yaw=0.0)), (4, dict(img=0)), (5, dict(on=0))],
}


def run(which, name, out):
    os.environ.setdefault("TEST_DOMAIN", str(100 + os.getpid() % 100))
    import test_node as T
    import numpy as np
    import shutil
    from rclpy.qos import QoSProfile
    from sensor_msgs.msg import Image
    from std_msgs.msg import Bool, Int16, String
    from tku_msgs.msg import Dio, DrawImage, HeadPackage, Interface, Parameter, SensorSet, SingleMotorData
    import strategy
    src = os.path.dirname(strategy.__file__)
    shutil.rmtree(out, ignore_errors=True)
    os.makedirs(out)
    T.rclpy.init()
    b = T.Bed(out, "compare")
    try:
        # 動作檔：兩版用同一份（版控裡沒有改過），舊版讀 ~/ros2_kid，新版讀 ~/ros2_kid_rl，都放在暫存的家目錄
        folder = "sr" if name in ("lc", "bm") else "mar" if name == "mar2" else name
        repo = os.path.expanduser("~/ros2_kid_rl/src/strategy/strategy")
        for r in ("ros2_kid", "ros2_kid_rl"):
            d = f"{out}/home/{r}/src/strategy/strategy"
            os.makedirs(d)
            shutil.copytree(repo + "/Parameter", d + "/Parameter")
            if os.path.isdir(f"{repo}/{folder}/Parameter"):
                shutil.copytree(f"{repo}/{folder}/Parameter", f"{d}/{folder}/Parameter")
            open(d + "/strategy.ini", "w").write(folder + "/Parameter")
        env = {**os.environ, "HOME": out + "/home", "PYTHONUNBUFFERED": "1"}
        seq, t0, headpos = {}, time.monotonic(), {1: 2048, 2: 2048}

        def got(t, m):
            k = str(m).split("(", 1)[1]
            if t == "/Head_Topic":
                headpos[m.id] = m.position
                k, t = f"{m.position} {m.speed}", f"{t} {m.id}"
            q = seq.setdefault(t, [])
            if not q or q[-1][1] != k:
                q.append((round(time.monotonic() - t0, 2), k))

        for t, k in (("/SendBodyAuto_Topic", Interface), ("/ContinousMode_Topic", Int16), ("/ChangeContinuousValue_Topic", Interface),
                     ("/Head_Topic", HeadPackage), ("/package/Sector", Int16), ("/package/SingleMotorData", SingleMotorData),
                     ("/package/SingleAbsolutePosition", SingleMotorData), ("/sensorset", SensorSet), ("/walking_params_update", String),
                     ("/strategy/walkparameter", Parameter), ("/drawimage", DrawImage), ("/drawimage/clear", Bool), ("/policy/cmd", String)):
            b.create_subscription(k, t, lambda m, t=t: got(t, m), QoSProfile(depth=2000))
        pub = {t: b.create_publisher(k, t, 10) for t, k in [("/detections/" + c, String) for c in COLORS] + [
            ("/processed_image", Image), ("/package/dioarray", Dio), ("/sp/ball", String), ("/class_id_topic", String)]}
        b.run("motor_control.driver_node" if which == "old" else "rl_control.policy_node", *([] if which == "old" else [f"record_dir:={out}/rec"]))
        T.torque_on(b)
        for m in ("motionpackage.motionpackage", "walking.walking_node", f"strategy.{MODULE.get(name, f'{name}.{name}')}"):
            args = [name] if name in ("lc", "bm") and m.startswith("strategy") else []
            f = open(f"{out}/{m}.log", "w")
            b.procs.append(subprocess.Popen([sys.executable, "-m", m, *args], stdout=f, stderr=subprocess.STDOUT, env=env))
            if m.startswith("walking"):
                time.sleep(2)
                b.p["/package/Sector"].publish(Int16(data=29))
                time.sleep(3)
                assert b.count_subscribers("/package/Sector") and b.count_subscribers("/ContinousMode_Topic")
                seq.clear()
                b.cmd("clearlog")
        prog = b.procs[-1]
        assert b.wait(lambda: b.count_subscribers("/detections/red"), 20), "策略沒有開起來"
        t0, s, stamp = time.monotonic(), dict(on=0, obj={}, img=None, slope=0.0, span=(0, 320), color=BLUE, yaw=0.0), 0
        end = t0
        for sec, change in SCENES[name]:
            s.update(change)
            begin, end = end, end + sec
            if s["img"] is not None:
                im = np.zeros((240, 320, 3), np.uint8)
                for x in range(*s["span"]):
                    y = int(s["img"] + s["slope"] * (x - 160)) if s["img"] else 0
                    im[max(0, y - 90):max(0, y), x] = s["color"]
                image = Image(height=240, width=320, encoding="bgr8", step=960, data=im.tobytes())
            while time.monotonic() < end:
                now = time.monotonic()
                assert prog.poll() is None, "策略結束了"
                b.yaw = s["yaw"]
                pub["/package/dioarray"].publish(Dio(strategy=bool(s["on"])))
                obj = s["obj"](now - begin) if callable(s["obj"]) else s["obj"]
                stamp += 1
                for c in COLORS:
                    o = obj.get(c)
                    if o and "head" in o:                                # 頭部刻度 → 畫面位置
                        x = 160 - (o["head"][0] - headpos[1]) / 2.31
                        y = 120 - (o["head"][1] - headpos[2]) / 1.80
                        o = box(round(x - o["w"] / 2), round(y - o["h"] / 2), o["w"], o["h"]) if 0 < x < 320 and 0 < y < 240 else None
                    d = [dict(bbox=o["box"], area=float(o["box"][2] * o["box"][3]))] if o else []
                    pub["/detections/" + c].publish(String(data=json.dumps(dict(stamp=dict(sec=stamp, nanosec=0), objects=d))))
                if s["img"] is not None and stamp % 2 == 0:
                    pub["/processed_image"].publish(image)
                if "ball" in s:
                    q = s["ball"]
                    pub["/sp/ball"].publish(String(data=json.dumps(dict(found=bool(q), bbox=[0, 0, 1, 1], centroid=q[:2], area=q[2]) if q else dict(found=False))))
                if s.get("arrow"):
                    pub["/class_id_topic"].publish(String(data=s["arrow"]))
                time.sleep(max(0.0, 0.05 - (time.monotonic() - now)))
        prog.send_signal(2)
        time.sleep(2)
        rng = {}
        for x in b.cmd("log"):
            if len(x) > 2 and isinstance(x[2], int):
                a = rng.setdefault(str(x[1]), [x[2], x[2]])
                a[0], a[1] = min(a[0], x[2]), max(a[1], x[2])
        json.dump(dict(which=which, name=name, src=src, seq=seq, goals={str(i): v[0] for i, v in b.motors().items()}, rng=rng),
                  open(out + "/r.json", "w"), ensure_ascii=False)
        print(name, which, {t: len(q) for t, q in seq.items()})
    finally:
        b.close()
        T.rclpy.shutdown()


def diff(a, c):
    a, c = (json.load(open(x + "/r.json")) for x in (a, c))
    r = {}
    for t in sorted(set(a["seq"]) | set(c["seq"])):
        x, y = ([k for _, k in q["seq"].get(t, [])] for q in (a, c))
        r[t] = (len(x), len(y), round(difflib.SequenceMatcher(None, x, y, autojunk=False).ratio(), 3), len(set(x) ^ set(y)))
    g = max(abs(a["goals"][i] - c["goals"][i]) for i in a["goals"])
    w = max((abs(p - q) for i in a["rng"] for p, q in zip(a["rng"][i], c["rng"].get(i, [0, 0]))), default=0)
    print(f"{a['name']} {a['which']}/{c['which']}：最後目標最多差 {g}、過程範圍最多差 {w} 刻度")
    for t, (n, m, s, u) in r.items():
        print(f"   {t:34s} {n:4d} {m:4d}  順序相同 {s * 100:5.1f}%  只有一邊有的內容 {u}")


if __name__ == "__main__":
    dict(run=run, diff=diff)[sys.argv[1]](*sys.argv[2:])
