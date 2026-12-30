#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""STM32 烧录 TUI（Ventuno Q / STM32H5，SWD 由 MPU 位翻转驱动）

用法:
    ./flash_tui.py              # 交互界面
    ./flash_tui.py --dry-run    # 只打印将执行的 openocd 命令
    ./flash_tui.py --dir ~/fw   # 指定扫描目录

按键:
    ↑/↓ 选择     Tab 切换面板     ←/→ 或 空格 切换枚举值
    e 编辑当前项  r 重新扫描      l 查看本次烧录日志
    s 保存配置    t 切换深/浅配色   Enter 烧录（回车即开始）
    Esc 返回上级页面；在主界面时退出程序
    每次烧录自动把 openocd 输出存到 logs/ 下的 flash_<时间>_<固件>.log

配色: 不设任何背景色，沿用终端默认前景/背景；auto 时先看 --theme，
      再看 $COLORFGBG，最后用 OSC 11 查询终端背景亮度自动选深/浅。
"""

import argparse
import curses
import json
import os
import queue
import re
import select
import subprocess
import sys
import termios
import threading
import time
import tty
import unicodedata
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
CONFIG_PATH = SCRIPT_DIR / "flash_tui.json"
FW_EXT = {".bin", ".elf", ".hex"}

DEFAULTS = {
    "firmware": "",
    "address": "0x08000000",
    "verify": True,
    "reset_mode": "复位并运行",
    "openocd_bin": "/opt/openocd/bin/openocd",
    "openocd_cfg": "/opt/openocd/openocd_gpiod.cfg",
    "extra_cmd": "",
    "scan_dir": str(SCRIPT_DIR),
    "log_dir": str(SCRIPT_DIR / "logs"),
}

RESET_MODES = ["复位并运行", "不复位", "软复位(SYSRESETREQ)"]
RESET_CMDS = {
    "复位并运行": ["reset halt", "resume"],
    "不复位": [],
    "软复位(SYSRESETREQ)": ["reset halt", "mww 0xE000ED0C 0x05FA0004"],
}

# Arduino/Zephyr bootloader 所在区域，覆盖它会破坏 app-cli 部署能力
BOOTLOADER_END = 0x08050000


def dwidth(s: str) -> int:
    return sum(2 if unicodedata.east_asian_width(c) in "WF" else 1 for c in s)


def fit(s: str, width: int) -> str:
    out, used = "", 0
    for c in s:
        w = 2 if unicodedata.east_asian_width(c) in "WF" else 1
        if used + w > width:
            break
        out += c
        used += w
    return out


def pad(s: str, width: int) -> str:
    s = fit(s, width)
    return s + " " * (width - dwidth(s))


def human_size(n: int) -> str:
    for unit in ("B", "KB", "MB"):
        if n < 1024 or unit == "MB":
            return f"{n:.0f}{unit}" if unit == "B" else f"{n:.1f}{unit}"
        n /= 1024.0
    return f"{n:.1f}MB"


def load_config() -> dict:
    cfg = dict(DEFAULTS)
    try:
        cfg.update(json.loads(CONFIG_PATH.read_text(encoding="utf-8")))
    except Exception:
        pass
    return cfg


def save_config(cfg: dict) -> None:
    CONFIG_PATH.write_text(json.dumps(cfg, ensure_ascii=False, indent=2),
                           encoding="utf-8")


def scan_firmware(directory: str):
    items = []
    try:
        for p in sorted(Path(directory).iterdir()):
            if p.is_file() and p.suffix.lower() in FW_EXT:
                st = p.stat()
                items.append({"path": p, "size": st.st_size, "mtime": st.st_mtime})
    except Exception:
        pass
    items.sort(key=lambda i: i["mtime"], reverse=True)
    return items


def parse_addr(text: str):
    try:
        return int(text, 0)
    except Exception:
        return None


def build_commands(cfg: dict):
    """返回 (openocd 参数列表, 警告文本)"""
    fw = cfg["firmware"]
    path = Path(fw) if fw else None
    if not path or not path.is_file():
        raise ValueError("未选择有效的固件文件")

    ext = path.suffix.lower()
    quoted = "{" + str(path) + "}"
    cmds = ["init", "reset halt"]

    if ext == ".bin":
        addr = parse_addr(cfg["address"])
        if addr is None:
            raise ValueError(f"地址格式错误: {cfg['address']}")
        img = f"flash write_image erase {quoted} {cfg['address']} bin"
        ver = f"verify_image {quoted} {cfg['address']} bin"
    else:
        img = f"flash write_image erase {quoted}"
        ver = f"verify_image {quoted}"
        addr = None

    cmds.append(img)
    if cfg["verify"]:
        cmds.append(ver)
    cmds += RESET_CMDS.get(cfg["reset_mode"], [])
    cmds.append("shutdown")

    extra = cfg["extra_cmd"].strip()
    if extra:
        cmds.insert(0, extra)

    warn = ""
    if ext == ".bin" and addr is not None and addr < BOOTLOADER_END:
        warn = "将覆盖 0x08000000 的 Arduino bootloader，arduino-app-cli 会失效"
    elif ext != ".bin" and addr is None:
        warn = ""

    args = [cfg["openocd_bin"], "-f", cfg["openocd_cfg"]]
    for c in cmds:
        args += ["-c", c]
    return args, warn


def open_log(cfg: dict, fw_path: Path, args):
    """为本次烧录创建日志文件，返回 (路径, 文件对象)。失败返回 (None, None)"""
    try:
        log_dir = Path(cfg["log_dir"]).expanduser()
        log_dir.mkdir(parents=True, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        stem = re.sub(r"[^0-9A-Za-z._-]+", "_", fw_path.stem)[:40] or "fw"
        path = log_dir / f"flash_{stamp}_{stem}.log"
        f = open(path, "w", encoding="utf-8", errors="replace")
        size = fw_path.stat().st_size if fw_path.is_file() else 0
        f.write("# STM32 烧录日志\n")
        f.write(f"时间: {time.strftime('%Y-%m-%d %H:%M:%S')}\n")
        f.write(f"固件: {fw_path}\n")
        f.write(f"大小: {human_size(size)}\n")
        f.write(f"地址: {cfg.get('address', '')}\n")
        f.write(f"校验: {'是' if cfg.get('verify') else '否'}\n")
        f.write(f"复位: {cfg.get('reset_mode', '')}\n")
        f.write("命令: " + " ".join(args) + "\n")
        f.write("-" * 60 + "\n")
        f.flush()
        return path, f
    except Exception:
        return None, None


class FlashRunner:
    def __init__(self, args, log_file=None, log_path=None):
        self.args = args
        self.lines = []
        self.q = queue.Queue()
        self.proc = None
        self.done = False
        self.ok = False
        self.started = 0.0
        self.log_file = log_file
        self.log_path = log_path

    def start(self):
        self.started = time.time()
        self.proc = subprocess.Popen(
            self.args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, bufsize=1, errors="replace")
        threading.Thread(target=self._reader, daemon=True).start()

    def _log(self, text):
        if self.log_file:
            try:
                self.log_file.write(text + "\n")
                self.log_file.flush()
            except Exception:
                self.log_file = None

    def close_log(self, status=""):
        if self.log_file:
            try:
                self._log("-" * 60)
                self._log(f"结束: {status}  耗时 {self.elapsed():.1f}s"
                          + (f"  退出码 {self.proc.returncode}" if self.proc else ""))
                self.log_file.close()
            except Exception:
                pass
            self.log_file = None

    def _reader(self):
        try:
            for line in self.proc.stdout:
                line = line.rstrip("\n")
                self._log(line)
                self.q.put(line)
        finally:
            self.proc.wait()
            self.q.put(None)

    def poll(self):
        while True:
            try:
                line = self.q.get_nowait()
            except queue.Empty:
                break
            if line is None:
                continue
            self.lines.append(line)
        if self.proc and self.proc.poll() is not None:
            self.done = True
            lines = [l.strip() for l in self.lines]
            wrote = any(l.startswith("wrote ") and "bytes from file" in l for l in lines)
            verified = any(l.startswith("verified ") and "bytes in" in l for l in lines) \
                or any("** Verified OK **" in l for l in lines)
            failed = any(("** Programming Failed **" in l) or ("** Verify Failed **" in l)
                         or ("verification failed" in l.lower()) for l in lines)
            self.ok = wrote and verified and not failed
            self.close_log("成功" if self.ok else "失败")
        return self.done

    def status_line(self):
        for line in reversed(self.lines[-6:]):
            if line.strip():
                return line.strip()
        return "启动中..."

    def elapsed(self):
        return time.time() - self.started


def _osc11_luminance(timeout=0.18):
    """向终端查询背景色 (OSC 11)，返回 0..1 亮度；不支持时返回 None"""
    try:
        fd = os.open("/dev/tty", os.O_RDWR | os.O_NOCTTY)
    except OSError:
        return None
    buf = b""
    try:
        old = termios.tcgetattr(fd)
        try:
            tty.setraw(fd)
            os.write(fd, b"\x1b]11;?\x07")
            end = time.time() + timeout
            while time.time() < end:
                r, _, _ = select.select([fd], [], [], max(0.0, end - time.time()))
                if not r:
                    break
                chunk = os.read(fd, 64)
                if not chunk:
                    break
                buf += chunk
                if b"\x07" in buf or b"\x1b\\" in buf:
                    break
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)
    except Exception:
        return None
    finally:
        try:
            os.close(fd)
        except Exception:
            pass
    m = re.search(rb"rgb:([0-9a-fA-F]{1,4})/([0-9a-fA-F]{1,4})/([0-9a-fA-F]{1,4})", buf)
    if not m:
        return None
    rgb = []
    for g in m.groups():
        v = int(g, 16)
        rgb.append(v / (65535.0 if len(g) == 4 else 255.0))
    r, g, b = rgb
    return 0.2126 * r + 0.7152 * g + 0.0722 * b


def detect_theme(preferred="auto"):
    """跟随 shell 主题：auto 时依次看 --theme / COLORFGBG / OSC11"""
    if preferred in ("dark", "light", "neutral"):
        return preferred
    env = os.environ.get("COLORFGBG", "")
    if ";" in env:
        try:
            bg = int(env.rsplit(";", 1)[1])
            return "dark" if bg in (0, 1, 2, 3, 4, 5, 6, 8) else "light"
        except ValueError:
            pass
    lum = _osc11_luminance()
    if lum is not None:
        return "dark" if lum < 0.5 else "light"
    return "neutral"


class App:
    def __init__(self, stdscr, cfg, theme="dark"):
        self.scr = stdscr
        self.cfg = cfg
        self.theme = theme
        self._apply_theme()
        self.items = scan_firmware(cfg["scan_dir"])
        self.sel = self._index_of(cfg["firmware"])
        self.focus = "list"
        self.param_sel = 0
        self.editing = False
        self.edit_buf = ""
        self.runner = None
        self.view = "config"
        self.log_top = 0
        self.follow = True
        self.message = ""
        self.message_attr = 0
        self.dirty = False
        self.spin = 0
        self.log_path = None

    def _apply_theme(self):
        """不设置任何背景色，背景完全沿用终端；按深浅只调整字体属性"""
        self.a_bar = curses.A_REVERSE
        if self.theme == "light":
            self.a_dim = curses.A_NORMAL              # 浅色下 DIM 太淡
            self.a_head = curses.A_BOLD | curses.A_UNDERLINE
            self.a_sel = curses.A_REVERSE | curses.A_BOLD
        elif self.theme == "neutral":                 # 探测不出版本：两边都安全
            self.a_dim = curses.A_NORMAL
            self.a_head = curses.A_BOLD
            self.a_sel = curses.A_REVERSE | curses.A_BOLD
        else:                                          # dark
            self.a_dim = curses.A_DIM
            self.a_head = curses.A_BOLD
            self.a_sel = curses.A_REVERSE

    # ---------- 数据 ----------
    def _index_of(self, name):
        for i, it in enumerate(self.items):
            if Path(name).name == it["path"].name:
                return i
        return 0

    def _autofill_addr(self):
        """文件名里带 0xXXXXXXXX 时自动填入地址"""
        fw = self.current()
        if not fw:
            return
        m = re.search(r"0x([0-9A-Fa-f]{8})", fw["path"].name)
        if m:
            addr = int(m.group(1), 16)
            if addr != parse_addr(self.cfg["address"]):
                self.cfg["address"] = f"0x{addr:08X}"
                self.dirty = True

    def current(self):
        if not self.items:
            return None
        self.sel = max(0, min(self.sel, len(self.items) - 1))
        return self.items[self.sel]

    def params(self):
        fw = self.current()
        return [
            ("固件文件", fw["path"].name if fw else "(无)", "info"),
            ("写入地址", self.cfg["address"], "edit"),
            ("烧录后校验", "是" if self.cfg["verify"] else "否", "bool"),
            ("烧录后复位", self.cfg["reset_mode"], "enum"),
            ("OpenOCD", self.cfg["openocd_bin"], "edit"),
            ("OpenOCD 配置", self.cfg["openocd_cfg"], "edit"),
            ("附加命令", self.cfg["extra_cmd"] or "(空)", "edit"),
            ("扫描目录", self.cfg["scan_dir"], "edit"),
            ("日志目录", self.cfg["log_dir"], "edit"),
        ]

    def set_param(self, idx, delta=0, text=None):
        keys = ["-", "address", "verify", "reset_mode", "openocd_bin",
                "openocd_cfg", "extra_cmd", "scan_dir", "log_dir"]
        key = keys[idx]
        if key == "-":
            return
        if text is not None:
            if key == "verify":
                self.cfg["verify"] = text.lower() in ("y", "yes", "1", "true", "是")
            elif key == "address":
                self.cfg["address"] = text.strip() or DEFAULTS["address"]
            else:
                self.cfg[key] = text.strip()
                if key == "log_dir" and not self.cfg[key]:
                    self.cfg[key] = DEFAULTS["log_dir"]
        else:
            if key == "verify":
                self.cfg["verify"] = not self.cfg["verify"]
            elif key == "reset_mode":
                i = RESET_MODES.index(self.cfg["reset_mode"]) if self.cfg["reset_mode"] in RESET_MODES else 0
                self.cfg["reset_mode"] = RESET_MODES[(i + delta) % len(RESET_MODES)]
        self.dirty = True

    # ---------- 绘制 ----------
    def put(self, y, x, text, attr=0, width=None):
        h, w = self.scr.getmaxyx()
        if y < 0 or y >= h or x >= w:
            return
        if width is not None:
            text = pad(text, width)
        text = text[: max(0, w - x - 1)]
        try:
            self.scr.addstr(y, x, text, attr)
        except curses.error:
            pass

    def draw_title(self):
        h, w = self.scr.getmaxyx()
        title = " STM32 烧录器 · Ventuno Q / STM32H5 (SWD over MPU) "
        self.put(0, 0, pad(title, w), self.a_bar | curses.A_BOLD)

    def draw_list(self, y, h):
        w = self.scr.getmaxyx()[1]
        box_w = max(38, w // 2)
        self.put(y, 0, pad(" 固件文件 (扫描目录)", box_w), self.a_head)
        body = h - 1
        if not self.items:
            self.put(y + 1, 1, "目录内没有 .bin/.elf/.hex 文件", self.a_dim)
            return box_w
        start = 0
        if self.sel >= body:
            start = self.sel - body + 1
        for row, i in enumerate(range(start, min(len(self.items), start + body))):
            it = self.items[i]
            name = it["path"].name
            meta = f"{human_size(it['size'])}  {time.strftime('%m-%d %H:%M', time.localtime(it['mtime']))}"
            line = " " + pad(fit(name, box_w - 2), box_w - 2)
            attr = curses.A_NORMAL
            if i == self.sel:
                attr = self.a_sel if self.focus == "list" else curses.A_UNDERLINE
                line = "> " + pad(fit(name + "  " + meta, box_w - 4), box_w - 2)
            self.put(y + 1 + row, 0, line, attr)
        return box_w

    def draw_params(self, y, h, x0):
        w = self.scr.getmaxyx()[1] - x0
        self.put(y, x0, pad(" 烧录参数", w), self.a_head)
        params = self.params()
        for i, (label, value, kind) in enumerate(params):
            row = y + 1 + i
            if row >= y + h:
                break
            sel = (self.focus == "params" and i == self.param_sel)
            attr = self.a_sel if sel else curses.A_NORMAL
            text = " " + pad(f"{label}: {value}", w - 1)
            if self.editing and sel:
                text = " " + pad(f"{label}: {self.edit_buf}▏", w - 1)
            self.put(row, x0, text, attr)
        # 提示
        row = y + 1 + len(params)
        fw = self.current()
        if fw:
            est = fw["size"] / 26000.0 + 4
            self.put(row, x0, f" 预计耗时 ≈ {est:.0f}s（SWD 位翻转约 26KB/s）", self.a_dim)

    def draw_status(self):
        h, w = self.scr.getmaxyx()
        hint = (f" ↑↓选择  Tab 切面板  ←→/空格 改值  e 编辑  r 重扫  Enter 烧录"
                f"  s 保存  l 日志  t 主题({self.theme})  Esc 退出 ")
        self.put(h - 2, 0, pad(hint, w), self.a_bar)
        msg_attr = self.message_attr or curses.A_NORMAL
        self.put(h - 1, 0, pad(" " + self.message, w), msg_attr)

    def draw(self):
        self.scr.erase()
        h, w = self.scr.getmaxyx()
        self.draw_title()
        if self.view == "log":
            self.draw_log()
            return
        top = 1
        body_h = h - top - 2
        box_w = self.draw_list(top, body_h)
        self.draw_params(top, body_h, box_w + 1)
        self.draw_status()

    def draw_log(self):
        h, w = self.scr.getmaxyx()
        runner = self.runner
        lines = runner.lines if runner else []
        head = f" 烧录日志  ({len(lines)} 行)"
        if runner:
            head += f"   {runner.elapsed():.1f}s" + ("   ✔ 完成" if runner.done else "   ⏳ 进行中")
        head += "   跟随中 ↓" if self.follow else "   已暂停(End 恢复)"
        if runner and runner.log_path:
            head += f"   → {runner.log_path}"
        self.put(1, 0, pad(head, w), self.a_head)
        view_h = h - 4
        total = len(lines)
        max_top = max(0, total - view_h)
        if self.follow:
            self.log_top = max_top
        else:
            self.log_top = min(self.log_top, max_top)
        for i in range(view_h):
            idx = self.log_top + i
            if idx >= total:
                break
            line = lines[idx].rstrip()
            attr = self.a_dim
            if "Error" in line or "error" in line or "fail" in line.lower():
                attr = curses.A_BOLD
            elif "Warn" in line:
                attr = curses.A_NORMAL
            self.put(2 + i, 0, " " + line, attr)
        hint = " ↑↓/PgUp/PgDn 滚动(暂停跟随)   End/f 跟随   Esc 返回 "
        self.put(h - 2, 0, pad(hint, w), self.a_bar)
        self.put(h - 1, 0, pad(" " + self.message, w))

    # ---------- 逻辑 ----------
    def flash(self):
        fw = self.current()
        if not fw:
            self.message = "没有可烧录的固件"
            return
        self.cfg["firmware"] = str(fw["path"])
        try:
            args, warn = build_commands(self.cfg)
        except ValueError as e:
            self.message = str(e)
            return
        if not Path(self.cfg["openocd_bin"]).is_file():
            self.message = f"找不到 openocd: {self.cfg['openocd_bin']}"
            return
        if warn and not self._confirm(warn):
            self.message = "已取消"
            return
        log_path, log_file = open_log(self.cfg, fw["path"], args)
        self.log_path = log_path
        self.runner = FlashRunner(args, log_file, log_path)
        self.runner.start()
        self.view = "log"
        self.log_top = 0
        self.follow = True
        self.message = "烧录中，请勿断电...（完成后若串口未恢复，请给板子断电重启）"
        if log_path:
            self.message += f"  日志: {log_path}"
        else:
            self.message += "  (日志文件创建失败)"
        self.message_attr = curses.A_NORMAL

    def _confirm(self, text):
        h, w = self.scr.getmaxyx()
        y = h // 2
        hint = " [Enter 继续 / Esc 取消] "
        line2 = pad("  " + hint, min(w - 2, dwidth(hint) + 4))
        box = pad("  " + text, min(w - 2, dwidth(text) + 4))
        self.put(y, 2, box, self.a_sel)
        self.put(y + 1, 2, line2, self.a_bar)
        self.scr.refresh()
        while True:
            c = self.scr.getch()
            if c in (10, 13, curses.KEY_ENTER, ord("y"), ord("Y")):
                return True
            if c in (27, ord("n"), ord("N")):
                return False

    def handle(self, c):
        if self.view == "log":
            if self.runner and not self.runner.done and c not in (-1,):
                return
            if c in (27, curses.KEY_LEFT):
                self.view = "config"
                if self.runner and self.runner.done:
                    text = "\n".join(self.runner.lines)
                    self.message = "烧录成功" if self.runner.ok else "烧录失败，见日志"
                    self.message_attr = self.a_bar
            elif c == curses.KEY_UP:
                self.follow = False
                self.log_top = max(0, self.log_top - 1)
            elif c == curses.KEY_DOWN:
                self.follow = False
                self.log_top += 1
            elif c == curses.KEY_PPAGE:
                self.follow = False
                self.log_top = max(0, self.log_top - 10)
            elif c == curses.KEY_NPAGE:
                self.follow = False
                self.log_top += 10
            elif c in (curses.KEY_END, ord("f"), ord("F")):
                self.follow = True
                self.message = "已恢复自动跟随"
            return

        if self.editing:
            if c in (10, 13, curses.KEY_ENTER):
                self.set_param(self.param_sel, text=self.edit_buf)
                self.editing = False
                self.message = "已修改（按 s 保存到配置文件）"
            elif c == 27:
                self.editing = False
                self.message = "已取消编辑"
            elif c in (curses.KEY_BACKSPACE, 127, 8):
                self.edit_buf = self.edit_buf[:-1]
            elif c == curses.KEY_DC:
                self.edit_buf = ""
            elif 32 <= c < 127:
                self.edit_buf += chr(c)
            return

        if c in (ord("q"), ord("Q"), 27):     # Esc: 已在最上层 → 退出
            raise SystemExit(0)
        if c == ord("l"):
            if self.runner and self.runner.lines:
                self.view = "log"
                self.follow = True
                self.log_top = 0
                self.message = "查看本次烧录日志（Esc 返回）"
            else:
                self.message = "还没有烧录日志"
            return
        if c == ord("t"):
            order = ["dark", "light", "neutral"]
            self.theme = order[(order.index(self.theme) + 1) % len(order)]
            self._apply_theme()
            self.message = f"主题已切换为 {self.theme}（不保存，可用 --theme 固定）"
            return
        if c == 9:  # Tab
            self.focus = "params" if self.focus == "list" else "list"
            return
        if c == curses.KEY_UP:
            if self.focus == "list":
                self.sel = max(0, self.sel - 1)
                self._autofill_addr()
            else:
                self.param_sel = max(0, self.param_sel - 1)
        elif c == curses.KEY_DOWN:
            if self.focus == "list":
                self.sel = min(len(self.items) - 1, self.sel + 1) if self.items else 0
                self._autofill_addr()
            else:
                self.param_sel = min(len(self.params()) - 1, self.param_sel + 1)
        elif c in (curses.KEY_LEFT, curses.KEY_RIGHT, ord(" ")):
            if self.focus == "params":
                self.set_param(self.param_sel, delta=1 if c in (curses.KEY_RIGHT,) else -1)
        elif c == ord("r"):
            self.items = scan_firmware(self.cfg["scan_dir"])
            self.sel = self._index_of(self.cfg["firmware"])
            self.message = f"已重新扫描，共 {len(self.items)} 个文件"
        elif c == ord("e"):
            if self.focus == "params":
                label, value, kind = self.params()[self.param_sel]
                if kind == "edit":
                    self.editing = True
                    self.edit_buf = "" if value == "(空)" else value
                    self.message = "输入后回车确认，Esc 取消"
        elif c in (10, 13, curses.KEY_ENTER, curses.KEY_F5):
            self.flash()
        elif c == ord("s"):
            save_config(self.cfg)
            self.dirty = False
            self.message = f"配置已保存到 {CONFIG_PATH.name}"

    def loop(self):
        self.scr.timeout(50)
        self.scr.keypad(True)
        curses.curs_set(0)
        try:
            curses.set_escdelay(60)      # 让 Esc 立即响应，不必等 1 秒
        except (AttributeError, curses.error):
            pass
        try:
            curses.use_default_colors()   # 背景沿用终端默认色
        except curses.error:
            pass
        try:
            self._loop()
        finally:
            if self.runner:
                self.runner.close_log("中断")

    def _loop(self):
        while True:
            if self.runner and not self.runner.done:
                self.runner.poll()
                if self.runner.done:
                    self.message = "烧录完成" if self.runner.ok else "烧录失败（按 l 看日志）"
                    if self.runner.log_path:
                        self.message += f"  日志: {self.runner.log_path}"
                    self.view = "config"          # 烧录结束自动回退上级页面
                    self.message_attr = self.a_bar if self.runner.ok else 0
            self.draw()
            try:
                c = self.scr.getch()
            except KeyboardInterrupt:
                break
            if c == -1:
                continue
            self.handle(c)


def main():
    ap = argparse.ArgumentParser(description="STM32 烧录 TUI")
    ap.add_argument("--dry-run", action="store_true", help="只打印 openocd 命令")
    ap.add_argument("--dir", help="扫描固件目录")
    ap.add_argument("--file", help="直接指定固件")
    ap.add_argument("--address", help="写入地址（.bin 用）")
    ap.add_argument("--reset-mode", choices=RESET_MODES)
    ap.add_argument("--extra", help="附加 openocd 命令")
    ap.add_argument("--theme", choices=("auto", "dark", "light", "neutral"), default="auto",
                    help="配色跟随 shell 主题（默认 auto 探测背景色）")
    args = ap.parse_args()

    cfg = load_config()
    if args.dir:
        cfg["scan_dir"] = str(Path(args.dir).expanduser())
    if args.file:
        cfg["firmware"] = str(Path(args.file).expanduser())
    if args.address:
        cfg["address"] = args.address
    if args.reset_mode:
        cfg["reset_mode"] = args.reset_mode
    if args.extra is not None:
        cfg["extra_cmd"] = args.extra

    if args.dry_run:
        if not cfg["firmware"]:
            items = scan_firmware(cfg["scan_dir"])
            if not items:
                print(f"{cfg['scan_dir']} 下没有 .bin/.elf/.hex", file=sys.stderr)
                return 2
            cfg["firmware"] = str(items[0]["path"])
        try:
            cmd, warn = build_commands(cfg)
        except ValueError as e:
            print(e, file=sys.stderr)
            return 2
        if warn:
            print(f"警告: {warn}", file=sys.stderr)
        print(" ".join(repr(c) if " " in c else c for c in cmd))
        return 0

    theme = detect_theme(args.theme)
    curses.wrapper(lambda scr: App(scr, cfg, theme).loop())
    return 0


if __name__ == "__main__":
    sys.exit(main())
