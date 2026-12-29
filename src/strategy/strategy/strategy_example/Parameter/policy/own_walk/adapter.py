"""範例一：從頭寫的轉接程式。照抄這支，改成你的模型的觀測和站姿。

這支沒有任何補償（保持航向、被推踏步、安靜站立都沒有）。走路時的輸出跟內建的 deploy_v3 關掉全部補償時一樣，
停下的時機用的是簡化的規則（下面第 2 點），可能差一兩圈。
標 ★ 的地方一定要跟你的訓練設定一致，錯一個就會倒。
"""
import math
import os

import numpy as np

from rl_control.adapters.base import FORWARD, INPLACE, STAND, BaseAdapter, Limits
from rl_control.robots import kid_joints as jm

JOINTS = ["Lhip_jointJoint", "Rhip_jointJoint", "LassJoint", "RassJoint", "LthightJoint", "RthightJoint", "LcalvesJoint",
          "RcalvesJoint", "LankleJoint", "RankleJoint", "Lsoles_of_feetJoint", "Rsoles_of_feetJoint"]     # ★ 模型的關節順序
DT = 0.02                                       # 固定 50 Hz
PERIOD = 0.6                                    # ★ 步態週期（秒）
ACTION_SCALE, ACTION_CLIP, SMOOTH = 0.25, 3.0, 0.5   # ★ 動作比例、限制、平滑
IMU = np.diag([1.0, -1.0, -1.0])                # IMU 裝反的，轉成身體座標（x 前、y 左、z 上）。小人型都一樣，不用改
G0 = np.array([-0.008, 0.0, -1.0])              # ★ 在 policy 站姿時，模擬裡的重力方向（身體座標）
G0 = G0 / np.linalg.norm(G0)


def quat_mat(q):
    w, x, y, z = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


class Adapter(BaseAdapter):
    def __init__(self, folder, model, params):
        """載入時呼叫一次，可以慢。讀模型、決定站姿和速度範圍。這裡出錯，policyOn() 會失敗並顯示原因。"""
        d = np.load(model)
        self.mean, self.std = d["mean"].astype(float), d["std"].astype(float) + 0.01
        self.layers = [(d[f"W{i}"].astype(float), d[f"b{i}"].astype(float)) for i in range(3)]
        z = np.load(os.path.join(folder, params["stance_file"]))
        stand = {str(n): float(v) for n, v in zip(z["joints"], z["q_stand"])}

        self.ids = [jm.SIM_TO_ID[n] for n in JOINTS]                               # 目前只能是 12 顆腿馬達
        self.q0 = np.array([stand[n] for n in JOINTS])                             # ★ 模型的站姿（rad）
        self.stance = {i: round(jm.q_to_tick(i, q)) for i, q in zip(self.ids, self.q0)}   # 進場時腿先移到這裡
        self.limits = Limits(vx_min=-0.3, vx_max=0.4, vy_max=0.1, wz_forward=0.47, wz_inplace=1.1)   # ★ 訓練的速度範圍
        self.reset()

    def reset(self):
        """每次進場呼叫。上一次留下來的東西全部清掉。"""
        self.phase, self.mode, self.prev, self.calm = 0.0, STAND, np.zeros(12), 0.0

    def step(self, s, cmd):
        """每 20 ms 一次。s：感測資料，cmd：要做什麼（模式＋速度，已經夾在範圍內）。"""
        # 1. 感測資料 → 身體座標
        w = IMU @ np.radians(s.gyr)                                                # 角速度 rad/s
        g = IMU @ quat_mat(s.quat).T @ IMU.T @ G0                                  # 重力方向。進場時 IMU 歸零過，所以從站姿的 G0 開始轉
        q = np.array([jm.tick_to_q(i, s.pos[i]) for i in self.ids]) - self.q0      # 關節角，相對站姿
        dq = np.array([jm.vel_raw_to_q_dot(i, s.vel[i]) for i in self.ids])

        # 2. 模式。這個模型只能在腳快著地時停下，所以走路 → 站立要等相位（簡單做法：每半個週期一次）
        self.phase = (self.phase + DT / PERIOD) % 1.0
        if cmd.mode != STAND or self.phase % 0.5 < DT / PERIOD:
            self.mode = cmd.mode
        ref = {STAND: [0, 0, 0], INPLACE: [0, cmd.wz, 0], FORWARD: [cmd.vx, cmd.wz, cmd.vy]}[self.mode]

        # 3. 觀測，順序跟訓練一樣 ★
        a = 2 * math.pi * self.phase
        obs = np.concatenate([w, g, q, dq, [math.sin(a), math.cos(a)], np.eye(3)[self.mode], ref, self.prev])

        # 4. 推論
        x = (obs - self.mean) / self.std
        for k, (W, b) in enumerate(self.layers):
            x = W @ x + b
            if k < 2:
                x = np.maximum(x, 0.0)
        act = np.clip(x, -ACTION_CLIP, ACTION_CLIP)
        out = SMOOTH * act + (1 - SMOOTH) * self.prev
        self.prev = act

        # 5. 站穩了沒：在站立模式，而且傾斜 < 4°、晃動 < 0.2 rad/s，連續 0.5 秒
        ok = self.mode == STAND and float(g @ G0) > math.cos(math.radians(4)) and np.linalg.norm(w[:2]) < 0.2
        self.calm = self.calm + DT if ok else 0.0

        # 6. 目標角度 → 刻度
        return {i: jm.q_to_tick(i, self.q0[k] + ACTION_SCALE * out[k]) for k, i in enumerate(self.ids)}

    def is_stable(self):
        """policyOff() 會等到這裡回 True 才讓腿離開 policy。"""
        return self.calm >= 0.5 - 1e-9
