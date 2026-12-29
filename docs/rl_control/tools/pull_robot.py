#!/usr/bin/env python3
"""把機器人上「整合測試」的紀錄拉回 real_logs/，對過 md5 才刪機器人上的（12-27 使用者的 log 規則）。

    python3 ~/isaac_projects/rl_control/tools/pull_robot.py 192.168.1.59 t06_kuro            拉＋對 md5，列出可以刪的（不刪）
    python3 ~/isaac_projects/rl_control/tools/pull_robot.py 192.168.1.59 t06_kuro --delete   同上，再把一樣的刪掉

只碰機器人的 ~/rl_test<兩位數>/ 和 ~/rl_control_logs/，其他一律不碰、不列。
rl_testNN 放到 real_logs/tNN_<機器人>/，rl_control_logs 放到 real_logs/<參數>/records/。這台已經有一樣的檔就不重拉。
policy_node 還在跑時不做（檔案還在寫）。刪的那一刻在機器人上再對一次 md5，不一樣就不刪。
"""
import hashlib
import re
import shlex
import subprocess
import sys
from pathlib import Path

REAL = Path.home() / "isaac_projects/rl_control/real_logs"
SSH = ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=6"]
FIND = (r"cd ~; pgrep -f '[p]olicy_node' >/dev/null && echo RUNNING; "
        r"find . -maxdepth 4 -type f \( -path './rl_test[0-9][0-9]/*' -o -path './rl_control_logs/*' \) ! -path '*/__pycache__/*' -print0 | xargs -0 -r md5sum")


def md5(p):
    return hashlib.md5(p.read_bytes()).hexdigest()


def main():
    a = [x for x in sys.argv[1:] if not x.startswith("-")]
    if len(a) != 2 or not re.fullmatch(r"t\d\d_\w+", a[1]):
        sys.exit(__doc__)
    host, tag, robot = "iclab@" + a[0], a[1], a[1].split("_", 1)[1]
    r = subprocess.run([*SSH, host, FIND], capture_output=True, text=True)
    if r.returncode:
        sys.exit(f"連不上或列不出來：{r.stderr.strip()}")
    lines = r.stdout.splitlines()
    if "RUNNING" in lines:
        sys.exit("policy_node 還在跑，先 Ctrl-C 關掉再拉")
    rem = [(x[:32], x[34:].removeprefix("./")) for x in lines if re.match(r"[0-9a-f]{32}  \./rl_", x)]
    have = {md5(f) for f in REAL.rglob("*") if f.is_file()}
    print(f"機器人上 {len(rem)} 個，這台已經有 {sum(h in have for h, _ in rem)} 個")
    for h, p in rem:
        if h in have:
            continue
        top, rest = p.split("/", 1)
        q = REAL / f"t{top[-2:]}_{robot}" / rest if top.startswith("rl_test") else REAL / tag / "records" / rest
        q.parent.mkdir(parents=True, exist_ok=True)
        i, q0 = 2, q
        while q.exists():                                  # 同名但內容不同：兩個都留
            q, i = q0.with_name(f"{q0.stem}_{i}{q0.suffix}"), i + 1
        subprocess.run(["rsync", "-t", "-e", " ".join(SSH), f"{host}:{p}", str(q)], check=True)
        if md5(q) == h:
            have.add(h)
            print("  拉", p, "→", q.relative_to(REAL))
        else:
            print("  ⚠️ md5 不一樣，這個不刪：", p)
    ok = [(h, p) for h, p in rem if h in have]
    if "--delete" not in sys.argv:
        print(f"可以刪 {len(ok)} 個：")
        for _, p in ok:
            print("  ", p)
        print("看過沒問題，同一行加 --delete 再跑一次")
        return
    sh = "cd ~; n=0\n" + "\n".join(f"echo {shlex.quote(h + '  ' + p)} | md5sum -c --status && rm -- {shlex.quote(p)} && n=$((n+1))" for h, p in ok)
    sh += "\nrmdir rl_test[0-9][0-9]/* rl_test[0-9][0-9] 2>/dev/null; echo 刪了 $n 個"
    print(subprocess.run([*SSH, host, "bash -s"], input=sh, capture_output=True, text=True).stdout.strip(), f"／{len(ok)}")


if __name__ == "__main__":
    main()
