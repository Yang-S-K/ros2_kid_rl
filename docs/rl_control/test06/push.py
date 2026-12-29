#!/usr/bin/env python3
"""REAL_TEST_06 傳檔：先檢查，加 --go 才真的傳。

    python3 ~/isaac_projects/rl_control/test06/push.py 192.168.1.59          只看
    python3 ~/isaac_projects/rl_control/test06/push.py 192.168.1.59 --go     檢查過了才傳
檢查：(1) 會更新的檔剛好是下面這些；(2) 小黑上的 motionpackage、walking、launch 還是 05 之後的版本（沒有人在小黑上改過）。
"""
import subprocess
import sys
from pathlib import Path

ROOT = Path.home() / "ros2_kid_rl"
R, T, P = "src/rl_control/rl_control/", "src/rl_control/test/", "src/strategy/strategy/Parameter/policy/"
SEND = ["src/rl_control", "src/usb_cam/launch/camera.launch.py", "src/motionpackage/motionpackage/motionpackage.py",
        "src/walking/walking/walking_node.py", "src/strategy/strategy/API.py", P + "base", P + "t_test", P + "t_full", "hurocup_interface/RLWalking.html"]
EXPECT = {R + x for x in ("joy_node.py", "pad.py", "policy_node.py", "state_machine.py", "loader.py", "recorder.py", "safety.py", "robots/parts.py", "adapters/base.py",
                          "tools/sim_run.py", "tools/check_policy.py")} \
    | {T + x for x in ("test_system.py", "test_flow.py", "test_node.py", "sim_motors.py", "sim_system.py")} \
    | {"src/rl_control/setup.py", "src/rl_control/config/kid.yaml", "src/rl_control/POLICY_GUIDE.md", *SEND[1:5], SEND[-1]} \
    | {P + x for x in ("base/model.npz", "base/ref_gait.npz", "base/policy.yaml", "t_full/policy.yaml", "t_full/adapter.py")}
OLD = {"src/motionpackage/motionpackage/motionpackage.py": "af2079fc3828e600d81162e1dd398c8c", "src/walking/walking/walking_node.py": "17e222db9bb156eb80531446c329c35b"}
SSH = ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=6"]


def run(c, **k):
    q = subprocess.run(c, capture_output=True, text=True, cwd=ROOT, **k)
    if q.returncode:
        sys.exit(f"❌ 指令失敗：{' '.join(c[:3])}…\n{q.stderr}")
    return q.stdout


def main():
    host, bad = "iclab@" + sys.argv[1], []
    sync = ["rsync", "-rc", "-R", "--exclude", "__pycache__"]
    out = run(sync + ["-ni"] + SEND + [host + ":ros2_kid_rl/"]).splitlines()
    todo = {x.split(" ", 1)[1].strip() for x in out if x[1:2] == "f"}
    print(f"會更新 {len(todo)} 個檔")
    for x in sorted(todo - EXPECT):
        bad.append(f"多了 {x}（小黑上的跟預期不同）")
    for x in sorted(EXPECT - todo):
        print(f"  已經一樣，不用傳：{x}")
    now = dict(reversed(x.split()) for x in run(SSH + [host, "cd ros2_kid_rl && md5sum " + " ".join(OLD)]).splitlines())
    for f, m in OLD.items():
        if f in todo and now.get(f) != m:
            bad.append(f"小黑的 {f} 有人改過，直接傳會蓋掉")
    launch = SEND[1]
    if launch in todo:
        d = subprocess.run(["diff", "-", launch], input=run(SSH + [host, "cat ros2_kid_rl/" + launch]), capture_output=True, text=True, cwd=ROOT).stdout
        gone = [x for x in d.splitlines() if x.startswith("<")]
        if len(gone) != 1 or "[policy_node, driver_node, walking_node" not in gone[0]:
            bad.append("小黑的 camera.launch.py 有預期外的內容：\n" + "\n".join(gone))
    if bad:
        sys.exit("❌ 先不要傳，把下面給 Claude：\n" + "\n".join(bad))
    print("✅ 檢查過了")
    if "--go" in sys.argv:
        run(["rsync", "-a", "-R", "--exclude", "__pycache__"] + SEND + [host + ":ros2_kid_rl/"])
        run(["rsync", "-a", "--exclude", "__pycache__", str(Path(__file__).parent) + "/", host + ":rl_test06/"])
        left = [x for x in run(sync + ["-ni"] + SEND + [host + ":ros2_kid_rl/"]).splitlines() if x[1:2] == "f"]
        print("❌ 還有沒傳到的：\n" + "\n".join(left) if left else "✅ 傳好了，兩邊一樣")


if __name__ == "__main__":
    main()
