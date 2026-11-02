# windows_setup.ps1: Windows side of the laptop setup (WSL2 + mirrored networking).
# Safe to re-run: it only changes what is missing, and prints what it finds.
#
# Run in PowerShell **as Administrator**:
#   Set-ExecutionPolicy -Scope Process Bypass
#   & "C:\Users\caven\Documents\Robot dog challenge\lite3_ws\tools\laptop\windows_setup.ps1"
#
# Then in WSL: bash tools/laptop/setup_wsl_humble.sh --copy-key

$ErrorActionPreference = 'Stop'
function Say($m) { Write-Host "==> $m" -ForegroundColor Cyan }

$admin = ([Security.Principal.WindowsPrincipal][Security.Principal.WindowsIdentity]::GetCurrent()).IsInRole(
    [Security.Principal.WindowsBuiltInRole]::Administrator)
if (-not $admin) { Write-Host 'Run this in PowerShell as Administrator.' -ForegroundColor Red; exit 1 }

# 1. Ubuntu 22.04 under WSL2
Say 'WSL distro'
$distros = (wsl.exe -l -q) -replace "`0", '' | Where-Object { $_ -ne '' }
if ($distros -notcontains 'Ubuntu-22.04') {
    Write-Host '    installing Ubuntu-22.04 (reboot and finish the Ubuntu user setup, then re-run this script)'
    wsl.exe --install -d Ubuntu-22.04
    exit 0
}
Write-Host '    Ubuntu-22.04 present'
wsl.exe --set-version Ubuntu-22.04 2 2>$null | Out-Null

# 2. Mirrored networking: WSL shares the laptop's Wi-Fi address, so ROS 2 discovery reaches the robot
Say '.wslconfig'
$cfg = Join-Path $env:USERPROFILE '.wslconfig'
$text = if (Test-Path $cfg) { Get-Content $cfg -Raw } else { '' }
$changed = $false
if ($text -notmatch '(?m)^\s*\[wsl2\]') { $text = "[wsl2]`r`n" + $text; $changed = $true }
if ($text -notmatch '(?m)^\s*networkingMode\s*=\s*mirrored') {
    $text = $text -replace '(?m)^\s*networkingMode\s*=.*\r?\n?', ''
    $text = $text -replace '(?m)^(\s*\[wsl2\]\s*\r?\n)', "`$1networkingMode=mirrored`r`n"
    $changed = $true
}
if ($changed) { Set-Content -Path $cfg -Value $text -Encoding ascii; Write-Host "    updated $cfg" }
else { Write-Host '    networkingMode=mirrored already set' }

# 3. Hyper-V firewall: let inbound traffic (DDS from the robot) reach WSL
Say 'Hyper-V firewall for WSL'
$wslVm = '{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}'
try {
    Set-NetFirewallHyperVVMSetting -Name $wslVm -DefaultInboundAction Allow
    Write-Host '    inbound allowed'
} catch {
    Write-Host "    could not set it ($($_.Exception.Message)). Needs Windows 11 22H2+ with WSL 2.0+: run 'wsl --update'." -ForegroundColor Yellow
}

# 4. Report the network the laptop is on
Say 'network'
Get-NetConnectionProfile | ForEach-Object { Write-Host ("    {0}: {1} ({2})" -f $_.InterfaceAlias, $_.Name, $_.NetworkCategory) }
Write-Host '    If talker/listener fails on RI_network, set that network to Private in Windows Settings.'

if ($changed) {
    Say 'restarting WSL so the new networking applies'
    wsl.exe --shutdown
}
Write-Host ''
Write-Host 'Next, in WSL:  bash tools/laptop/setup_wsl_humble.sh --copy-key' -ForegroundColor Green
Write-Host "Every time you change Wi-Fi: run 'wsl --shutdown' and reopen WSL." -ForegroundColor Green
