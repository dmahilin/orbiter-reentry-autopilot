# Fly one scenario in Orbiter, unattended, and score it.
#
#   powershell -ExecutionPolicy Bypass -File scripts\fly.ps1 `
#       -Scenario "DeorbMFD\Deorbit from 400 km, five minutes to ignition" `
#       -Name qcurve -Warp 100
#
# Everything here is something that has already gone wrong once by hand.
#
#   * The flight recorder truncates its file on engagement, so a previous
#     recording is parked under a name before the run rather than lost to it.
#   * Orbiter rewrites Orbiter.cfg and Orbiter_NG.cfg on exit, and a kill in the
#     middle of that once destroyed the ACTIVE_MODULES block and left the module
#     silently not loading. Both are copied aside first, and the run is ended
#     with CloseMainWindow, never with Stop-Process.
#   * Orbiter_ng.exe is a launcher: it spawns Modules\Server\Orbiter.exe and
#     exits immediately, so waiting on the process it started returns at once.
#     This waits on the child, found by name.
#   * The scenario argument takes no .scn extension. Adding one produces
#     "Scenario not found" and a modal critical-error dialog that blocks the run
#     until somebody clicks it.
#
# The run ends itself when the vehicle reaches wheel stop, or when the timeout
# expires, whichever comes first.

param(
  [Parameter(Mandatory = $true)][string]$Scenario,
  [string]$Name = "run",
  [int]$Warp = 100,
  [int]$TimeoutMinutes = 30,
  [string]$OrbiterRoot = "C:\Orbiter2024",
  [switch]$NoScore
)

$ErrorActionPreference = "Stop"

$exe = Join-Path $OrbiterRoot "Orbiter_ng.exe"
if (-not (Test-Path $exe)) { throw "no Orbiter_ng.exe at $exe" }

$scn = Join-Path $OrbiterRoot ("Scenarios\" + $Scenario + ".scn")
if (-not (Test-Path $scn)) { throw "no scenario at $scn" }

$running = Get-Process -Name Orbiter -ErrorAction SilentlyContinue
if ($running) { throw "Orbiter is already running (pid $($running.Id)); close it first" }

# Configuration, copied aside before anything can rewrite it.
$backup = Join-Path $OrbiterRoot "_deorb_backup"
if (-not (Test-Path $backup)) { New-Item -ItemType Directory -Path $backup | Out-Null }
foreach ($cfg in @("Orbiter.cfg", "Orbiter_NG.cfg")) {
  $src = Join-Path $OrbiterRoot $cfg
  if (Test-Path $src) { Copy-Item $src (Join-Path $backup $cfg) -Force }
}

# The previous recording, parked rather than overwritten.
$live = Join-Path $OrbiterRoot "deorb_flight_DeltaGlider.csv"
if (Test-Path $live) {
  $stamp = (Get-Item $live).LastWriteTime.ToString("MMdd-HHmm")
  Move-Item $live (Join-Path $OrbiterRoot "deorb_flight_prev_$stamp.csv") -Force
}

$env:DEORB_AUTOENGAGE = "1"
if ($Warp -gt 1) { $env:DEORB_TIMEWARP = "$Warp" } else { Remove-Item Env:\DEORB_TIMEWARP -ErrorAction SilentlyContinue }

Write-Output "flying '$Scenario', warp ceiling $Warp, timeout $TimeoutMinutes min"
Start-Process -FilePath $exe -ArgumentList '-s', "`"$Scenario`"" -WorkingDirectory $OrbiterRoot

# The child, not the launcher.
$deadline = (Get-Date).AddMinutes($TimeoutMinutes)
$child = $null
while ((Get-Date) -lt $deadline -and $null -eq $child) {
  Start-Sleep -Seconds 2
  $child = Get-Process -Name Orbiter -ErrorAction SilentlyContinue | Select-Object -First 1
}
if ($null -eq $child) { throw "Orbiter never started" }
Write-Output "  running as pid $($child.Id)"

# Wheel stop is the end of the flight. The leg column is the 27th.
$stopped = $false
while ((Get-Date) -lt $deadline) {
  Start-Sleep -Seconds 10
  if ($child.HasExited) { Write-Output "  Orbiter exited on its own"; break }
  if (-not (Test-Path $live)) { continue }
  $last = Get-Content $live -Tail 1 -ErrorAction SilentlyContinue
  if ($null -eq $last) { continue }
  $fields = $last -split ","
  if ($fields.Count -gt 27 -and $fields[26] -eq "STOPPED") {
    Write-Output "  wheel stop"
    $stopped = $true
    Start-Sleep -Seconds 5   # let the recorder flush the rollout
    break
  }
}
if (-not $stopped -and -not $child.HasExited) { Write-Output "  timeout, closing anyway" }

# Clean shutdown. CloseMainWindow posts WM_CLOSE, which is what lets Orbiter
# write its configuration back properly. A Stop-Process here is what destroyed
# the plugin list once.
if (-not $child.HasExited) {
  $child.CloseMainWindow() | Out-Null
  if (-not $child.WaitForExit(60000)) {
    Write-Output "  WARNING: Orbiter did not close within 60 s. NOT killing it."
    Write-Output "  Close it by hand; killing it can destroy ACTIVE_MODULES."
  }
}

# Keep the recording under the run's own name.
if (Test-Path $live) {
  $kept = Join-Path $OrbiterRoot "deorb_flight_$Name.csv"
  Copy-Item $live $kept -Force
  Write-Output "  recording: $kept"
  if (-not $NoScore) {
    $score = Join-Path $PSScriptRoot "..\tools\score.py"
    if (Test-Path $score) { & python $score $kept }
  }
}

# Anything the module complained about is in the log and nowhere else.
$log = Join-Path $OrbiterRoot "Orbiter.log"
if (Test-Path $log) {
  Write-Output ""
  Write-Output "Orbiter.log, module lines:"
  Select-String -Path $log -Pattern "DeorbMFD" | Select-Object -Last 12 |
    ForEach-Object { "  " + $_.Line }
}
