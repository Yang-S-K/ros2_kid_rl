#!/usr/bin/env python3
"""把 ~/ros2_kid_rl 整包＋規劃和測試文件整理成 ~/isaac_projects/ros2_kid_rl_repo，再傳個人 GitHub（**公開**，12-29 使用者定）。

    python3 publish_repo.py check               整理＋檢查，不 commit
    python3 publish_repo.py commit "做了什麼"     整理＋檢查＋commit
    python3 publish_repo.py push                傳到 GitHub
~/ros2_kid_rl 只讀不改；ros2_kid_rl_repo 是產生出來的，不要直接改。首頁 README 的原稿是 rl_control/GITHUB_README.md。
"""
import importlib.util
import re
import shutil
import subprocess
import sys
from pathlib import Path

HOME = Path.home()
SRC, PROJ, REPO = HOME / "ros2_kid_rl", HOME / "isaac_projects/rl_control", HOME / "isaac_projects/ros2_kid_rl_repo"
OWNER, NAME = "Yang-S-K", "ros2_kid_rl"
URL = f"https://{OWNER}@github.com/{OWNER}/{NAME}.git"
# 安裝檔太大；sword… 是誤存的 WiFi 掃描；git_sync.sh 會用實驗室帳號 commit；snap 是拍到人的照片；其他是電腦自己產生的
SKIP_TOP = {"onnxruntime_gpu-1.18.0-cp310-cp310-linux_aarch64.whl", "git_sync.sh", ".fseventsd", "venv", "snap"}
DOCS = ["PLAN.md", "MODEL_REQUIREMENTS.md", "SIM_PHASE*.md", "REAL_TEST_*.md", "run_*.sh", "test0*/*", "tools/*.py", "logs/mujoco/*/README.md"]
# 文件裡的熱點密碼，匯出時換掉，原檔不動
HIDE = {"src/strategy/strategy/docs/source/hotspot_setup.rst":
        re.compile(r'((?:wireless-security\.psk|HOTSPOT_PASSWORD=|[^\n]*\bpassword)\s*)"[^"\n$]+"')}
# 同學和自己的 email，匯出時一律換掉（repo 是公開的）
EMAIL = re.compile(r"[\w.+-]+@gmail\.com")
MAX = 50_000_000                                      # GitHub 超過 50 MB 會警告，100 MB 會拒絕

spec = importlib.util.spec_from_file_location("kid_repo", HOME / "kid_tools/kid_repo.py")
kid_repo = importlib.util.module_from_spec(spec)
spec.loader.exec_module(kid_repo)


def run(*a, cwd=REPO, **k):
    r = subprocess.run(a, cwd=cwd, capture_output=True, text=True, **k)
    if r.returncode:
        sys.exit(f"失敗：{' '.join(map(str, a[:4]))}\n{r.stdout}{r.stderr}")
    return r.stdout


def collect():
    out = {}
    for rel in run("git", "ls-files", "-z", "-c", "-o", "--exclude-standard", cwd=SRC).split("\0"):
        p = SRC / rel
        if not rel or p.is_symlink() or not p.is_file():
            continue
        top = rel.split("/")[0]
        if top in SKIP_TOP or top.startswith("sword") or p.suffix == ".pyc" or p.name == ".DS_Store" or p.name.startswith("._"):
            continue
        out["README_ros2_kid.md" if rel == "README.md" else rel] = p
    for pat in DOCS:
        for p in sorted(PROJ.glob(pat)):
            if p.is_file():
                out[f"docs/rl_control/{p.relative_to(PROJ)}"] = p
    out["README.md"] = PROJ / "GITHUB_README.md"
    return out


def text(dst, p):
    t = p.read_text(errors="ignore")
    if dst in HIDE:
        t = HIDE[dst].sub(r'\1"<熱點密碼>"', t)
    return EMAIL.sub("iclab@todo.todo", t) if p.name in ("package.xml", "setup.py") else t


def check(files):
    bad, big = [], []
    for dst, p in files.items():
        if p.stat().st_size > MAX:
            bad.append(f"太大 {p.stat().st_size / 1e6:.0f} MB：{dst}")
        if p.suffix.lower() not in kid_repo.TEXT | {".rst", ".js", ".css", ".cpp", ".h", ".ino"}:
            continue
        t = text(dst, p)
        if kid_repo.MAC.search(t):
            bad.append(f"有網卡／藍牙位址：{dst}")
        if p.stat().st_size > 2_000_000:              # 第三方打包的大檔，逐行比太慢
            big.append(dst)
            continue
        for i, line in enumerate(t.splitlines(), 1):
            if len(line) < 5000 and "<熱點密碼>" not in line and kid_repo.SECRET.search(line):
                bad.append(f"像密碼／token：{dst}:{i}")
    if big:
        print("超過 2 MB 的文字檔沒有逐行掃：", *big)
    if bad:
        sys.exit("擋下，沒有寫入：\n  " + "\n  ".join(bad))


def build():
    files = collect()
    check(files)
    REPO.mkdir(exist_ok=True)
    if not (REPO / ".git").is_dir():
        run("git", "init", "-b", "main")
        run("git", "config", "user.name", "YskEDF")
        run("git", "remote", "add", "origin", URL)
    for p in REPO.iterdir():
        if p.name != ".git":
            shutil.rmtree(p) if p.is_dir() else p.unlink()
    for dst, p in files.items():
        (REPO / dst).parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(p, REPO / dst)
        if dst in HIDE or p.name in ("package.xml", "setup.py"):
            (REPO / dst).write_text(text(dst, p))
    run("git", "config", "user.email", "64305492+Yang-S-K@users.noreply.github.com")   # GitHub 給的代用信箱，不公開真的
    run("git", "add", "-A", "-f")
    print(f"{len(files)} 個檔，{sum(p.stat().st_size for p in files.values()) / 1e6:.0f} MB，沒有密碼或 token")
    print(run("git", "diff", "--cached", "--shortstat").strip() or "跟上次一樣")


def push():
    sys.exit(subprocess.run(["git", "push", "-u", "origin", "main"], cwd=REPO).returncode)


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else ""
    if cmd == "check":
        build()
    elif cmd == "commit" and len(sys.argv) > 2:
        build()
        if run("git", "diff", "--cached", "--name-only"):
            run("git", "commit", "-m", f"{sys.argv[2]}\n\nCo-Authored-By: Claude Opus 5.6 <noreply@anthropic.com>")
        print(run("git", "log", "--oneline", "-1").strip())
    elif cmd == "push":
        push()
    else:
        sys.exit(__doc__)
