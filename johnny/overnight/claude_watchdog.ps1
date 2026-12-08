# Overnight watchdog: restarts Claude work after a usage-limit stop (docs/OVERNIGHT.md "Checkpoints and resume").
# Task Scheduler runs this every 15 min. If the role's heartbeat file is older than -StaleMin minutes and no resume
# run is alive, it starts one headless `claude -p` run with johnny/overnight/resume_<role>.md as the prompt. While
# Claude is at its usage limit that run fails quickly; the next check retries, so work resumes soon after the reset.
#   install:  powershell -ExecutionPolicy Bypass -File johnny\overnight\claude_watchdog.ps1 -Role desktop -Install
#   remove:   schtasks /Delete /TN "ETE4851 Claude watchdog desktop" /F
param(
    [ValidateSet('desktop', 'laptop')][string]$Role = 'desktop',
    [int]$StaleMin = 30,
    [string]$Until = '2026-12-08 14:00',
    [switch]$Install
)
$ErrorActionPreference = 'Stop'
$repo = (Resolve-Path "$PSScriptRoot\..\..").Path
$scratch = Join-Path $env:USERPROFILE 'Projects\_scratch\overnight'
New-Item -ItemType Directory -Force $scratch | Out-Null
$beat = Join-Path $scratch "heartbeat_$Role.txt"
$pidFile = Join-Path $scratch "resume_$Role.pid"
$log = Join-Path $scratch "watchdog_$Role.log"
function Write-Log($m) { Add-Content -Path $log -Value "$(Get-Date -Format 'yyyy-MM-dd HH:mm:ss') $m" }

if ($Install) {
    $cmd = "powershell -NoProfile -ExecutionPolicy Bypass -WindowStyle Hidden -File `"$PSCommandPath`" -Role $Role"
    schtasks /Create /TN "ETE4851 Claude watchdog $Role" /SC MINUTE /MO 15 /TR $cmd /F | Out-Null
    Write-Log "installed (every 15 min, stale after $StaleMin min, until $Until)"
    "installed task 'ETE4851 Claude watchdog $Role'; log $log"
    exit 0
}
if ((Get-Date) -gt [datetime]$Until) { Write-Log 'past the end time: nothing to do'; exit 0 }
if (Test-Path $pidFile) {
    $old = Get-Content $pidFile -ErrorAction SilentlyContinue
    if ($old -and (Get-Process -Id $old -ErrorAction SilentlyContinue)) { exit 0 }   # a resume run is working
}
$age = if (Test-Path $beat) { ((Get-Date) - (Get-Item $beat).LastWriteTime).TotalMinutes } else { 1e9 }
if ($age -lt $StaleMin) { exit 0 }
$claude = (Get-Command claude -ErrorAction SilentlyContinue).Source
if (-not $claude) { $claude = Join-Path $env:USERPROFILE '.local\bin\claude.exe' }
$prompt = Join-Path $repo "johnny\overnight\resume_$Role.md"
$out = Join-Path $scratch ("resume_{0}_{1}.log" -f $Role, (Get-Date -Format 'MMdd_HHmm'))
Write-Log ("heartbeat {0:N0} min old: starting a resume run -> {1}" -f $age, $out)
$p = Start-Process -PassThru -WindowStyle Hidden -FilePath 'cmd.exe' -WorkingDirectory $repo `
    -ArgumentList '/c', "type `"$prompt`" | `"$claude`" -p --permission-mode auto > `"$out`" 2>&1"
Set-Content -Path $pidFile -Value $p.Id
