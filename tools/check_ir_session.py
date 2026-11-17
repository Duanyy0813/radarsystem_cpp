#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""红外会话周期回归验证（不依赖真机）。

用 tools/ir_mock_dll.cpp 编译一个仿真 SDK DLL，严格模拟手册 §4 语义：
closestream 之后若没有 exit，下一次 openstream 必然失败。
再用 tools/ir_probe_reopen.cpp 在同一进程内跑 3 轮开流/关流，对比两种策略：

  keep  策略（只 initial 一次 + 只 closestream）：第 2 轮起失败 —— 复现现场故障
  cycle 策略（每轮 initial ... closestream -> exit）：3 轮全出帧 —— 修复后行为

运行：python tools/check_ir_session.py
编译器路径可用环境变量 MSYS2_GXX 覆盖。
"""
import os
import pathlib
import shutil
import subprocess
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parent.parent


def find_compiler():
    override = os.environ.get("MSYS2_GXX")
    if override:
        return override
    for candidate in (
        "C:/msys64/ucrt64/bin/g++.exe",
        "C:/msys64/mingw64/bin/g++.exe",
    ):
        if pathlib.Path(candidate).is_file():
            return candidate
    return "g++"  # 交给 PATH


GXX = find_compiler()


def run(probe, mode, cwd):
    p = subprocess.run(
        [str(probe), mode, "1", "3"], cwd=str(cwd),
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        text=True, errors="replace", timeout=60,
    )
    return p.returncode, p.stdout


def main():
    tmp = pathlib.Path(tempfile.mkdtemp(prefix="irsession_"))
    try:
        dll = tmp / "GuideUSB2LiveStream.dll"
        probe = tmp / "ir_probe_reopen.exe"

        r = subprocess.run(
            [GXX, "-shared", "-O2", "-o", str(dll),
             str(ROOT / "tools" / "ir_mock_dll.cpp"),
             "-static-libgcc", "-static-libstdc++"],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        )
        if r.returncode != 0:
            print("编译仿真 DLL 失败:\n" + r.stdout)
            return 2

        r = subprocess.run(
            [GXX, "-O2", "-static", "-o", str(probe),
             str(ROOT / "tools" / "ir_probe_reopen.cpp")],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        )
        if r.returncode != 0:
            print("编译探针失败:\n" + r.stdout)
            return 2

        keep_rc, keep_out = run(probe, "keep", tmp)
        cycle_rc, cycle_out = run(probe, "cycle", tmp)

        print("===== KEEP（修复前：只 initial 一次、不 exit）=====")
        print(keep_out.strip())
        print("\n===== CYCLE（修复后：每轮完整会话周期）=====")
        print(cycle_out.strip())

        checks = [
            ("keep 第 1 轮能出帧", "R1 frames=" in keep_out and "R1 frames=0" not in keep_out),
            ("keep 第 2 轮 openstream 失败（复现故障）", "R2 openstream=-1" in keep_out),
            ("keep 整体判 FAIL", "RESULT: FAIL" in keep_out and keep_rc == 4),
            ("cycle 三轮均出帧", all(f"R{i} frames=" in cycle_out and f"R{i} frames=0" not in cycle_out
                                     for i in (1, 2, 3))),
            ("cycle 每轮都有 exit", cycle_out.count("exit=0") == 3),
            ("cycle 整体判 PASS", "RESULT: PASS" in cycle_out and cycle_rc == 0),
        ]
        print("\n===== 断言 =====")
        for name, ok in checks:
            print("  [%s] %s" % ("PASS" if ok else "FAIL", name))
        all_ok = all(ok for _, ok in checks)
        print("\n结论: %s" % ("PASS —— 修复策略支持同进程重复开关" if all_ok
                              else "FAIL —— 会话周期仍有问题"))
        return 0 if all_ok else 1
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    sys.exit(main())
