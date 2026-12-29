"""背景執行緒：印訊息、存紀錄檔。50 Hz 迴圈只把東西丟進來，不等它做完。

存兩種檔（record_dir 底下）：
  v3_<時間>.npz    policy 開著的每一圈：觀測、輸出、模式、傾角、電流…（欄位跟 rl_deploy 的 v3_*.npz 相同，舊的分析程式可以直接讀）
  loop_<時間>.npz  整次執行的迴圈時間（最多 30 分鐘，滿了就停）：t、gap、read、ctl、write、total（ms）、state
"""

from __future__ import annotations

import os
import queue
import threading
import time

import numpy as np

LOOP_COLS = ("t", "gap", "read", "ctl", "write", "pub", "total", "state")
MAX_LOOPS, MAX_REC = 90000, 45000              # 30 分鐘、15 分鐘（50 Hz）


class Recorder:
    def __init__(self, folder: str, log):
        self.folder, self._log = os.path.expanduser(folder), log
        self.q: queue.SimpleQueue = queue.SimpleQueue()
        self.loops, self.n = np.zeros((MAX_LOOPS, len(LOOP_COLS)), np.float64), 0
        self.rec: list = []
        self.th = threading.Thread(target=self._run, daemon=True)
        self.th.start()

    def log(self, level: str, msg: str) -> None:
        self.q.put((level, msg))

    def loop(self, *row) -> None:
        if self.n < MAX_LOOPS:
            self.loops[self.n] = row
            self.n += 1

    def policy(self, row: dict) -> None:
        if len(self.rec) < MAX_REC:
            self.rec.append(row)

    def end_policy(self, name: str) -> None:
        rec, self.rec = self.rec, []
        if rec:
            self.q.put(("save", (name, rec)))

    def close(self) -> None:
        self.end_policy("")
        if self.n:
            self.q.put(("loops", None))
        self.q.put(None)
        self.th.join(timeout=5.0)

    def _run(self) -> None:
        while (x := self.q.get()) is not None:
            try:
                if x[0] == "save":
                    self._save(*x[1])
                elif x[0] == "loops":
                    f = self._path("loop")
                    np.savez(f, data=self.loops[:self.n], cols=np.array(LOOP_COLS))
                    self._log("info", f"迴圈時間紀錄 {self.n} 圈 → {f}")
                else:
                    self._log(*x)
            except Exception as e:                      # 這個執行緒不能死，不然之後的訊息和紀錄全都沒了
                print(f"紀錄失敗：{type(e).__name__}：{e}", flush=True)

    def _path(self, kind: str) -> str:
        os.makedirs(self.folder, exist_ok=True)
        return os.path.join(self.folder, time.strftime(f"{kind}_%m%d-%H%M%S.npz"))

    def _save(self, name: str, rec: list) -> None:
        keys = [k for k in rec[0] if all(k in r for r in rec)]
        d = {}
        for k in keys:
            d[k] = np.array([r[k] for r in rec])
            time.sleep(0.002)                           # 轉換時讓出 CPU 給控制迴圈
        f = self._path("v3")
        np.savez(f, policy=np.array(name), ids=np.array(sorted(rec[0]["order"])), **d)
        self._log("info", f"policy 紀錄 {len(rec)} 圈 → {f}")
