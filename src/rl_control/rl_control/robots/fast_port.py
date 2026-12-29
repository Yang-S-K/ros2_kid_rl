"""讓 dynamixel_sdk 在 U2D2 上夠快。從 kid_rl_ws rl_deploy/fast_port.py 整理過來，實機驗證過的兩件事：

1. SDK 每次送封包前用 tcflush 清輸入緩衝區，在 U2D2 上要 7.4 ms。改成把已經收到的位元組讀掉（微秒級）。
2. SDK 把 USB 延遲寫死成 16 ms，讀不到時一次要等約 37 ms。改用系統實際的 latency_timer（實機設 1 ms，約 7 ms）。
"""

from __future__ import annotations

import os


def _clear_port(self) -> None:
    try:
        n = self.ser.in_waiting
        if n:
            self.ser.read(n)
    except Exception:                          # 任何意外都退回 SDK 原本的做法：慢，但一定正確
        self.ser.reset_input_buffer()


def latency_ms(ports) -> int:
    """這些埠實際的 latency_timer，取最大的。讀不到的不算；全部讀不到就當 1（實機的設定）。"""
    got = []
    for p in ports:
        try:
            with open(f"/sys/bus/usb-serial/devices/{os.path.basename(os.path.realpath(p))}/latency_timer") as f:
                got.append(int(f.read()))
        except (OSError, ValueError):
            pass
    return max(got, default=1)


def apply(ports) -> int:
    from dynamixel_sdk import port_handler as ph
    ph.PortHandler.clearPort = _clear_port
    ph.LATENCY_TIMER = latency_ms(ports)
    return ph.LATENCY_TIMER
