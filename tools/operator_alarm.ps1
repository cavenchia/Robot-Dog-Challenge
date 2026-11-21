# Operator alarm for the laptop (Windows PowerShell): beeps when the dog needs a person.
#
#   powershell -ExecutionPolicy Bypass -File tools\operator_alarm.ps1
#   powershell -ExecutionPolicy Bypass -File tools\operator_alarm.ps1 -VcHost user@192.168.10.84   # on RI_network
#   powershell -ExecutionPolicy Bypass -File tools\operator_alarm.ps1 -Test                        # just beep
#
# It logs into the VC over ssh (you type the VC password once) and watches /mission/state.
# When the state says the dog is waiting for a person (WAITING_OPERATOR today; HANDOVER / LOST
# once the position check is built) it beeps loudly until you press Enter, then keeps watching.
# Ctrl+C stops it. It only reads one small text topic, so it costs nothing on the link.

param(
    [string]$VcHost = 'user@192.168.1.84',
    [string]$Workspace = '~/ros2_ws',
    [int]$Domain = 14,
    [string]$Pattern = 'WAITING_OPERATOR|HANDOVER|LOST',
    [switch]$Test
)

function Invoke-Alarm([string]$why) {
    Write-Host ''
    Write-Host ("=" * 70) -ForegroundColor Red
    Write-Host ("  DOG NEEDS YOU: $why") -ForegroundColor Red
    Write-Host ("  $(Get-Date -Format 'HH:mm:ss')  take the remote; press Enter to silence") -ForegroundColor Red
    Write-Host ("=" * 70) -ForegroundColor Red
    while ($true) {
        foreach ($f in 1500, 1000, 1500, 1000) { [Console]::Beep($f, 180) }
        $until = (Get-Date).AddMilliseconds(600)
        while ((Get-Date) -lt $until) {
            if ([Console]::KeyAvailable) {
                $k = [Console]::ReadKey($true)
                if ($k.Key -eq 'Enter') { Write-Host 'silenced, still watching' -ForegroundColor Yellow; return }
            }
            Start-Sleep -Milliseconds 50
        }
    }
}

if ($Test) { Invoke-Alarm 'test'; exit 0 }

$remote = "bash -lc 'export ROS_DOMAIN_ID=$Domain; source /opt/ros/humble/setup.bash; " +
          "source $Workspace/install/setup.bash 2>/dev/null; " +
          "ros2 topic echo --qos-durability transient_local --qos-reliability reliable " +
          "--field data /mission/state std_msgs/msg/String'"
Write-Host "watching /mission/state on $VcHost (domain $Domain) for: $Pattern"
Write-Host 'type the VC password if asked; Ctrl+C to stop'

$last = ''
ssh -o ServerAliveInterval=5 $VcHost $remote | ForEach-Object {
    $line = "$_".Trim()
    if ($line -eq '' -or $line -eq '---') { return }
    if ($line -ne $last) { Write-Host "$(Get-Date -Format 'HH:mm:ss')  state: $line" }
    # alarm once per change into a waiting state, not on every repeat of the same message
    if ($line -match $Pattern -and $last -notmatch $Pattern) { Invoke-Alarm $line }
    $last = $line
}
Write-Host 'ssh ended (VC unreachable or launch stopped); run me again' -ForegroundColor Yellow
Invoke-Alarm 'lost the connection to the VC'
