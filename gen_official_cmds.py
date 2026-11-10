"""从 LogFile_2026_11_10_19_29_24.txt 生成 commond/commond_official.txt：
- 42 条命令帧按官方顺序逐帧提取
- 在官方等待 ~125ms 的位置插入 #delay 125 标注
- 加阶段注释，便于人工核对
"""
import re

LOG = r"D:\work\huawei_mmwave_radar\radarsystem_cpp\LogFile_2026_11_10_19_29_24.txt"
OUT = r"D:\work\huawei_mmwave_radar\radarsystem_cpp\commond\commond_official.txt"

FRAME_RE = re.compile(r'^FD FC FB FA((?: [0-9A-F]{2})+) 04 03 02 01\s*$')

frames = []
prev_is_send = False
with open(LOG, encoding='utf-8', errors='replace') as f:
    for line in f:
        m = FRAME_RE.search(line)
        if m and prev_is_send:
            frames.append('FD FC FB FA' + m.group(1) + ' 04 03 02 01')
        prev_is_send = ('_Send:' in line) or ('Send:' in line)
assert len(frames) == 42, len(frames)

NAMES = [
    ("阶段 1/7: 进入命令模式", ["OpenCmdMode 进入命令模式"]),
    ("阶段 2/7: 芯片与接口初始化", [
        "SetChipCount 芯片数量", "SetChipAddress 芯片地址", "SetInterfaceType 接口类型",
        "SetI2CBaudrate I2C 波特率", "SetCascadingMode 级联模式", "SetMCUDSRate MCU 数据速率",
        "SetRegisterBitType 寄存器位宽", "EnableMCUDataWrapper 使能数据包装",
        "SetSPIProtocolMode SPI 协议模式", "SetSPIChannels SPI 通道", "SetLVDSChannels LVDS 通道"]),
    ("阶段 3/7: 通道与设备信息", [
        "SetRxChannelBit RX 通道掩码(此雷达固件固定返回错误码 0001, 官方同样失败, 不影响)",
        "ReadVersion 读版本", "ReadSerialNumber 读序列号(固件不支持, 返回 0001)",
        "ReadModuleName 读模块名"]),
    ("阶段 4/7: 芯片环境寄存器(两遍: 0x26 初值 / 0x24 修正值)", [
        "SetRegisterSegmentInfo seg=0 count=62", "ChipEnv pass1 (0x26)",
        "SetRegisterSegmentInfo seg=0 count=62", "ChipEnv pass2 (0x24)"]),
    ("阶段 5/7: 调制校准寄存器(两遍, 官方在每次写完后等 125ms)", [
        "SetRegisterSegmentInfo seg=16 count=60", "ModCal pass1 (0x26)  --> 写完后官方等 125ms",
        "SetRegisterSegmentInfo seg=16 count=60", "ModCal pass2 (0x24)  --> 写完后官方等 125ms"]),
    ("阶段 6/7: 停止与配置寄存器(各两遍)", [
        "SetRegisterSegmentInfo seg=1 count=9", "Stop pass1 (0x26)",
        "SetRegisterSegmentInfo seg=1 count=9", "Stop pass2 (0x24)",
        "SetRegisterSegmentInfo seg=2 count=143", "Config pass1 (0x26) 分块1/3",
        "Config pass1 (0x26) 分块2/3", "Config pass1 (0x26) 分块3/3",
        "SetRegisterSegmentInfo seg=2 count=143", "Config pass2 (0x24) 分块1/3",
        "Config pass2 (0x24) 分块2/3", "Config pass2 (0x24) 分块3/3"]),
    ("阶段 7/7: 数据传输准备 + 启动寄存器 + 退出命令模式", [
        "PrepareDataTransfer 准备数据传输",
        "SetRegisterSegmentInfo seg=3 count=8", "Start pass1 (0x26)",
        "SetRegisterSegmentInfo seg=3 count=8", "Start pass2 (0x24)",
        "CloseCmdMode 退出命令模式, 雷达开始推流"]),
]

# 官方 125ms 等待出现在 ModCal pass1 ACK 之后(下一条=ModCal-info 第2次) 和
# ModCal pass2 ACK 之后(下一条=Stop-info)。命令索引(0 起):
DELAY_BEFORE = {22: 125, 24: 125}   # #23 与 #25（1 起算）

lines = []
lines.append("# 雷达完整配置序列 —— 逐帧提取自官方上位机 LogFile_2026_11_10_19_29_24.txt")
lines.append("# 来源会话: COM15 @ 256000, 雷达 M1_D.6.4_P / AD05(C), 2026-11-10 19:29:30")
lines.append("# 与 commond.txt 的区别: 去掉重复的 OpenCmdMode; 增加 #delay 时序标注")
lines.append("# 发送方式: 锁步 —— 发一条 -> 等该条 ACK(超时重发, 错误码重试) -> 下一条")
lines.append("# 特殊行:")
lines.append("#   #delay <ms>   下一条命令发送前等待 <ms> 毫秒(雷达寄存器生效时间)")
lines.append("#   其余以 # 开头的行是注释, 行内 # 后的内容也会被忽略")
lines.append("")

idx = 0
for phase_title, items in NAMES:
    lines.append(f"# ===== {phase_title} =====")
    for name in items:
        if idx in DELAY_BEFORE:
            lines.append(f"#delay {DELAY_BEFORE[idx]}")
        lines.append(f"{frames[idx]}  # [{idx+1:02d}] {name}")
        idx += 1
    lines.append("")

assert idx == 42, idx
with open(OUT, 'w', encoding='utf-8', newline='\n') as f:
    f.write('\n'.join(lines))
print(f"written {OUT}: {idx} commands, {len([l for l in lines if l.startswith('#delay')])} delay markers")
