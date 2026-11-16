# Mars 红外热像（GUIDE mini212 / Mars，VID_04B4&PID_F7F7）驱动一键安装
# 手册 docs/ir_camera_handover.md §2.2 的两步 + 自检，含踩坑处理。
# 由 安装红外驱动.bat 以管理员权限调用；也可手动管理员 PowerShell 运行。
param([switch]$NoProbe)   # -NoProbe 跳过自检（外部命令被安全软件拦截时用）
$ErrorActionPreference = 'Stop'
$here = Split-Path -Parent $MyInvocation.MyCommand.Path

function Info($m) { Write-Host $m -ForegroundColor Cyan }
function Ok($m)   { Write-Host $m -ForegroundColor Green }
function Warn($m) { Write-Host $m -ForegroundColor Yellow }
function Fail($m) { Write-Host $m -ForegroundColor Red; throw $m }

Info "===== Mars 红外热像驱动安装 ====="

# 0) 管理员检查
$principal = New-Object Security.Principal.WindowsPrincipal([Security.Principal.WindowsIdentity]::GetCurrent())
if (-not $principal.IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)) {
    Fail "请以管理员身份运行（右键 安装红外驱动.bat -> 以管理员身份运行）。"
}

$cer = Join-Path $here 'mars.cer'
$inf = Join-Path $here 'mars_libusb0.inf'
$cat = Join-Path $here 'mars_libusb0.cat'
$sys = Join-Path $here 'libusb0.sys'
foreach ($f in @($cer, $inf, $cat, $sys)) {
    if (-not (Test-Path $f)) { Fail "缺少驱动文件: $f（请确认整个 红外驱动 目录完整拷贝）" }
}

# 1) 信任自签名证书（公钥即可，无需私钥）
#    装到 Root + TrustedPublisher；重复导入无副作用。
Info "[1/3] 导入驱动签名证书到受信任发布者..."
foreach ($store in @('Root', 'TrustedPublisher')) {
    try {
        Import-Certificate -FilePath $cer -CertStoreLocation "Cert:\LocalMachine\$store" | Out-Null
        Ok "  已导入 Cert:\LocalMachine\$store"
    } catch {
        Warn "  导入 $store 失败: $($_.Exception.Message)"
    }
}

# 2) 安装驱动包
#    INF 里 AddService=libusb0mars（不是 libusb0，避开服务标记删除的坑）。
Info "[2/3] 安装驱动包（pnputil /add-driver）..."
$out = & pnputil /add-driver $inf /install 2>&1
$outText = ($out | Out-String)
$out | ForEach-Object { Write-Host "  $_" }
# pnputil 在「驱动已存在 / 已是最新」时也返回非 0（实测 259 NO_MORE_ITEMS），
# 那是幂等成功，不是失败。只有既非 0、输出里又没有成功/最新标记才算真失败。
$idempotent = ($LASTEXITCODE -eq 0) -or ($LASTEXITCODE -eq 259) -or
              ($outText -match '已成功添加|successfully added|最新的|up to date|已安装驱动程序包')
if (-not $idempotent) {
    Fail "pnputil 安装失败（退出码 $LASTEXITCODE）。若提示服务已标记删除，请重启电脑后重试一次。"
}
Ok "  驱动包已安装（本次为新增或已存在，均正常）"

# 3) 自检：内核服务 RUNNING + 设备状态 OK。
#    自检是 best-effort：任何外部命令失败（被安全软件拦截、权限、cmdlet 缺失）
#    都只警告，不能让已经成功的安装前两步前功尽弃。用 -NoProbe 整体跳过。
Info "[3/3] 自检..."
if ($NoProbe) {
    Warn "  已指定 -NoProbe，跳过自检。请插上摄像头后点「打开红外」确认。"
} else {
    try {
        $svc = sc.exe query libusb0mars 2>&1 | Out-String
        if ($svc -match 'RUNNING') {
            Ok "  内核服务 libusb0mars: RUNNING"
        } else {
            Warn "  内核服务 libusb0mars 未运行（插上摄像头后通常会自动启动）"
        }
    } catch {
        Warn "  查询内核服务失败（可能被安全软件拦截）: $($_.Exception.Message)"
    }

    # 设备是否枚举到（硬件 ID 含 VID_04B4&PID_F7F7），含 ProblemCode
    try {
        $devs = @(Get-PnpDevice -PresentOnly -ErrorAction SilentlyContinue |
                  Where-Object { $_.InstanceId -like 'USB\VID_04B4&PID_F7F7*' })
        if ($devs.Count -gt 0) {
            foreach ($d in $devs) {
                $pc = ($d | Get-PnpDeviceProperty -KeyName 'DEVPKEY_Device_ProblemCode' -ErrorAction SilentlyContinue).Data
                if ($d.Status -eq 'OK' -and ($null -eq $pc -or $pc -eq 0)) {
                    Ok "  设备已就绪: $($d.FriendlyName) ($($d.InstanceId))"
                } else {
                    Warn "  设备异常: $($d.FriendlyName) 状态=$($d.Status) ProblemCode=$pc —— 重启电脑或换 USB 口再试"
                }
            }
        } else {
            Warn "  当前未检测到摄像头（VID_04B4&PID_F7F7）。请先插上摄像头，再重跑本脚本自检。"
        }
    } catch {
        Warn "  查询设备状态失败: $($_.Exception.Message)"
    }
}

Write-Host ""
Ok "===== 安装完成 ====="
Info "现在打开 RadarSystem Lite，点「打开红外」即可出图。"
Info "若左右方向相反，运行时设环境变量 RADAR_IR_MIRROR=0 后重启程序。"
