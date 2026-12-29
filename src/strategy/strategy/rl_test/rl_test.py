#!/usr/bin/env python3
# coding=utf-8
"""RL 走路 API 測試，也是寫策略的範例：
走 → 停 → 動手 → 關 policy → 全身動作 →（傳統步態）→ 再開 policy 走。

    ros2 run strategy rl_test                 每一步先按 Enter 才做
    ros2 run strategy rl_test auto            不用按，直接做完
    ros2 run strategy rl_test auto base 0.1   policy 名稱、前進速度 m/s
    ros2 run strategy rl_test old             第 9 步也走傳統步態：先在 Walking 網頁載入平常用的參數，預設參數走不穩
    ros2 run strategy rl_test hold            改測不走路的動作（t_hold）：手抬完停在原地，換 policy、關掉都不放下
機器人要先站在 stand、扭力全開。Ctrl+C：policy 會自己停下、腿回 stand。
"""
import sys
import time

import rclpy

from strategy.API import API

HAND = {1: -200, 5: 200}          # 兩手往前抬約 18°（相對刻度）
HAND_SPEED = 30


class RLTest(API):
    def __init__(self, auto, old, policy, vx):
        super().__init__('rl_test')
        self.auto, self.old, self.policy, self.vx = auto, old, policy, vx

    def wait(self, sec):
        """等 sec 秒，期間照常收 IMU、影像、policy 狀態。"""
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def step(self, text):
        print(f"\n== {text}", flush=True)
        if not self.auto:
            input("   按 Enter 執行，Ctrl+C 結束 ")
            self.wait(0.1)

    def walk(self, vx, vy, wz, sec):
        """走 sec 秒，然後停下、等站穩。policy 自己停掉就回 False。"""
        self.sendVelocity(vx, vy, wz)
        self.sendbodyAuto(1)
        end = time.monotonic() + sec
        while time.monotonic() < end:
            self.wait(0.05)
            if not self.policy_state.get("ready"):
                return False
        self.sendbodyAuto(0)
        self.wait(0.3)
        t0 = time.monotonic()                              # base 停下後偶爾會自己多踏幾步，實機最久 9 秒
        while not self.isPolicyStable() and time.monotonic() - t0 < 15:
            self.wait(0.05)
        ok = self.isPolicyStable()
        print(f"   傾斜 {self.policy_state.get('tilt')}°、yaw {self.yaw:.0f}°、" +
              (f"{time.monotonic() - t0 + 0.3:.1f} 秒站穩" if ok else "15 秒還沒站穩"), flush=True)
        return ok

    def hands(self, sign):
        for i, d in HAND.items():
            self.sendSingleMotor(i, sign * d, HAND_SPEED)
        self.wait(1.5)

    def run(self):
        self.wait(1.0)

        self.step(f"1. 開 policy {self.policy}，腿移到 policy 站姿，約 4 秒")
        if not self.policyOn(self.policy) or not self.waitPolicyReady():
            return False

        self.step("2. 原地踏步 3 秒")
        if not self.walk(0.0, 0.0, 0.0, 3):
            return False

        self.step(f"3. 前進 {self.vx} m/s，5 秒")
        self.sendSensorReset(True)                         # policy 開著，只歸零 yaw
        if not self.walk(self.vx, 0.0, 0.0, 5):
            return False

        self.step("4. 左轉 0.3 rad/s，3 秒")
        if not self.walk(0.0, 0.0, 0.3, 3):
            return False

        self.step("5. policy 站著，兩手往前抬再放下")
        self.hands(1)
        self.hands(-1)

        self.step("6. policy 站著執行 stand 動作：腿要被擋下，機器人繼續站著（會印警告）")
        self.sendBodySector(29)
        self.wait(1.5)
        if not self.policy_state.get("ready"):
            return False

        self.step("7. 關 policy，腿回 stand")
        self.policyOff()
        if not self.waitStand():
            return False

        self.step("8. 執行 stand 動作：這次腿歸 motion，不應該跳動")
        self.sendBodySector(29)
        self.wait(1.5)

        if self.old:
            self.step("9. 傳統步態原地踏步 3 秒")
            self.sendContinuousValue(0, 0, 0)
            self.sendbodyAuto(1)
            self.wait(3)
            self.sendbodyAuto(0)
            self.wait(2)

        self.step(f"10. 再開 policy，前進 {self.vx} m/s，3 秒，直接關")
        if not self.policyOn(self.policy) or not self.waitPolicyReady():
            return False
        self.sendVelocity(self.vx, 0.0, 0.0)
        self.sendbodyAuto(1)
        self.wait(3)
        self.policyOff()                                   # 走路中直接關也可以，會自己先停下
        return self.waitStand()

    def run_hold(self):
        self.wait(1.0)

        self.step("1. 開 t_hold（控制手、腰、腿），約 4 秒")
        if not self.policyOn("t_hold") or not self.waitPolicyReady():
            return False

        self.step("2. 開始動作：兩手往前抬約 18°，抬完停住")
        self.sendbodyAuto(1)
        if not self.waitPolicyDone(10):
            return False
        print("   做完了，手停在前面", flush=True)

        self.step("3. 換成 base：手要停在原地，不能放下")
        if not self.policyOn("base") or not self.waitPolicyReady(25):
            return False

        self.step("4. 關 policy：腿回 stand，手一樣停在原地")
        self.policyOff()
        if not self.waitStand():
            return False

        self.step("5. 執行 stand 動作：手放下來，不應該跳動")
        self.sendBodySector(29)
        self.wait(2.0)
        return True


def main(args=None):
    rclpy.init(args=args)
    a = sys.argv[1:]
    auto, old, hold = "auto" in a, "old" in a, "hold" in a
    a = [x for x in a if x not in ("auto", "old", "hold")]
    node = RLTest(auto, old, a[0] if a else "base", float(a[1]) if len(a) > 1 else 0.1)
    ok = False
    try:
        ok = node.run_hold() if hold else node.run()
        print("\n全部完成" if ok else f"\n中斷：{node.policy_state.get('fail') or '看上面的訊息'}", flush=True)
    except KeyboardInterrupt:
        print("\n結束，policy 會自己停下")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
