<#
.SYNOPSIS
  Acceptance check for one UNITE brain in PoRobotTrain: does this app's own runtime load it unchanged, and does the
  R1 twin stay up with it?

.DESCRIPTION
  Used by PoPunkouterSoftware/scripts/global/unite_pipeline.py after a brain becomes portable (consumer
  "PoRobotTrain"), and by hand:
    pwsh -File scripts/accept_brain.ps1 -Brain <path to .onnx> [-Seconds 30]
  1. Runs RobotControl/execution/unite_play.py on the ground twin (mjcf/scene_ground.xml, 29.000 kg): the deploy path,
     not the trainer. role_interface.for_policy checks the sidecar against contracts.lock.json and refuses a
     mismatch (R14); the brain stands for -Seconds with a 0.5 m/s base push every 5 s.
  2. The same on the calibrated twin (--realistic: sim_calibration.yaml armature, friction, latency, noise).
  3. verify_policy.py --verify-sidecar --require-portable (R41), inside unite_play.py.
  4. Rehearses every bring-up stage the brain's posture allows through the robot's own loop (PolicyRunner +
     SafetyGuard) on the calibrated twin: RobotControl/tools/rehearse_brain.py, the same margins as
     tests/test_deployed_brains.py (no trip, the guard steps in on <= 1% of ticks, torque <= 80% of rated effort).
     Needs policy.training.json next to the brain; -SkipRehearsal leaves it out (reported, never accepted silently).
  5. Prints ONE JSON line (the verdict the pipeline reads):
     {"app":"PoRobotTrain","accepted":bool,"refused":null|"<reason>","portable":bool,"twin":{falls,...},
      "twin_realistic":{falls,...},"brain":"<path>","evidence":"<folder>"}
  accepted = loaded unchanged, portable, no fall on the ground twin, and every rehearsed stage passed. Falls on the calibrated twin are reported,
  not judged, until sim_calibration.yaml has last_calibrated_at (docs/unite_r1_robot_path.md step 3).

  Posture brains (UNITE v3.2, R49-R50; the sidecar says "posture": gantry | supine) are accepted on their own
  posture, never as free-standing brains: unite_play.py runs them with --require-posture <posture> on the twin's
  gantry / supine start (postures.json), feeds the skill command (the middle of its trained range) and the cycle
  clock, and checks verify_policy.py --verify-sidecar --require-posture <posture> (posture_portable) instead of
  --require-portable. An "end" is the posture's termination (pelvis pulled off the gantry anchor, rolled or sat up).
    pwsh -File scripts/accept_brain.ps1 -Brain <onnx> -RequirePosture supine   # refuse anything but a supine brain
  -RequirePosture standing refuses every posture brain; without it the sidecar's own posture is used.
  Accepted is not robot-ready: the robot needs tier robot and the R43 gates (scripts/robot_gate.py).
  Exit code: 0 accepted, 1 not accepted, 2 could not run.
#>
param(
    [Parameter(Mandatory = $true)][string]$Brain,
    [double]$Seconds = 30,
    [ValidateSet('', 'standing', 'gantry', 'supine')][string]$RequirePosture = '',
    [switch]$SkipRehearsal
)
$ErrorActionPreference = 'Stop'
$Root = Split-Path $PSScriptRoot -Parent
$Py = Join-Path $Root '.venv\Scripts\python.exe'
if (-not (Test-Path $Py) -and $env:POROBOT_PYTHON -and (Test-Path $env:POROBOT_PYTHON)) {
    $Py = $env:POROBOT_PYTHON
}
$BrainPath = (Resolve-Path $Brain).Path

function Write-Verdict($obj, [int]$code) {
    Write-Output ($obj | ConvertTo-Json -Compress -Depth 6)
    exit $code
}

if (-not (Test-Path $Py)) {
    Write-Verdict ([ordered]@{ app = 'PoRobotTrain'; accepted = $false; refused = $null; error = "no $Py (create .venv as in README)"; brain = $BrainPath }) 2
}

# the brain's posture (R50): from its sidecar; a standing brain has none
$Sidecar = [System.IO.Path]::ChangeExtension($BrainPath, '.json')
$Posture = 'standing'
if (Test-Path $Sidecar) {
    try { $sc = Get-Content $Sidecar -Raw | ConvertFrom-Json; if ($sc.posture) { $Posture = [string]$sc.posture } } catch { }
}
if ($RequirePosture -and $RequirePosture -ne $Posture) {
    Write-Verdict ([ordered]@{ app = 'PoRobotTrain'; accepted = $false; refused = "brain is for the $Posture posture, -RequirePosture $RequirePosture (R50)"; posture = $Posture; brain = $BrainPath }) 1
}
$PostureArgs = if ($Posture -ne 'standing') { @('--require-posture', $Posture) } else { @() }

$sha = (Get-FileHash -Algorithm SHA256 $BrainPath).Hash.ToLower()
$Evidence = Join-Path $Root "logs\unite\accept\$($sha.Substring(0, 16))"
New-Item -ItemType Directory -Force $Evidence | Out-Null

function Invoke-Play([string]$name, [string[]]$extra) {
    $json = Join-Path $Evidence "$name.json"
    $errFile = Join-Path $Evidence "$name.stderr.txt"
    Push-Location $Root
    try {
        & $Py -m RobotControl.execution.unite_play $BrainPath --seconds $Seconds --json $json @PostureArgs @extra 2> $errFile | Out-Null
        $code = $LASTEXITCODE
    } finally { Pop-Location }
    $err = if (Test-Path $errFile) { (Get-Content $errFile -Raw) } else { '' }
    $res = if (Test-Path $json) { Get-Content $json -Raw | ConvertFrom-Json } else { $null }
    return [pscustomobject]@{ code = $code; res = $res; err = $err }
}

$nominal = Invoke-Play 'twin' @()
if ($nominal.code -eq 2 -or ($nominal.err -match 'REFUSED')) {
    $why = ([regex]::Match($nominal.err, 'REFUSED [^:]+: (.+)')).Groups[1].Value
    Write-Verdict ([ordered]@{ app = 'PoRobotTrain'; accepted = $false; refused = $(if ($why) { $why.Trim() } else { 'refused' }); brain = $BrainPath; evidence = $Evidence }) 1
}
if ($null -eq $nominal.res) {
    Write-Verdict ([ordered]@{ app = 'PoRobotTrain'; accepted = $false; refused = $null; error = "unite_play.py wrote no result (exit $($nominal.code)): $($nominal.err.Trim())"; brain = $BrainPath; evidence = $Evidence }) 2
}
$realistic = Invoke-Play 'twin_realistic' @('--realistic')

function Get-Summary($r) {
    if ($null -eq $r) { return $null }
    [ordered]@{ falls = $r.falls; standing_at_end = $r.standing_at_end; worst_tilt_deg = $r.worst_tilt_deg; drift_m = $r.drift_m; scene = $r.scene; track_rms_rad = $r.track_rms_rad }
}
# the robot's own loop, stage by stage, on the calibrated twin (rehearse_brain.py prints one JSON line)
$Rehearsal = $null
if (-not $SkipRehearsal) {
    $rehErr = Join-Path $Evidence 'rehearsal.stderr.txt'
    Push-Location $Root
    try {
        $rehLine = & $Py -m robotcontrol.tools.rehearse_brain (Split-Path $BrainPath -Parent) --json (Join-Path $Evidence 'rehearsal.json') 2> $rehErr
    } finally { Pop-Location }
    try { $Rehearsal = ($rehLine | Select-Object -Last 1) | ConvertFrom-Json } catch { $Rehearsal = [pscustomobject]@{ ok = $false; error = "no rehearsal result: $rehLine" } }
}
$rehearsalOk = $SkipRehearsal -or ($null -ne $Rehearsal -and $Rehearsal.ok -eq $true)
$portable = ($nominal.res.verify_portable.exit -eq 0)
$accepted = $portable -and ($nominal.res.falls -eq 0) -and (-not $nominal.res.foreign) -and $rehearsalOk
$verdict = [ordered]@{
    app            = 'PoRobotTrain'
    accepted       = $accepted
    refused        = $null
    portable       = $(if ($Posture -eq 'standing') { $portable } else { $false })
    posture        = $Posture
    posture_portable = $(if ($Posture -eq 'standing') { $null } else { $portable })
    command        = @($nominal.res.command)
    portable_check = @($nominal.res.verify_portable.output)
    policy_sha256  = $nominal.res.policy_sha256
    trained_for    = $nominal.res.trained_for
    seconds        = $Seconds
    twin           = Get-Summary $nominal.res
    twin_realistic = Get-Summary $realistic.res
    rehearsal      = $(if ($SkipRehearsal) { 'skipped' } else { $Rehearsal })
    brain          = $BrainPath
    evidence       = $Evidence
}
$verdict | ConvertTo-Json -Depth 6 | Set-Content -Encoding utf8 (Join-Path $Evidence 'verdict.json')
Write-Verdict $verdict ($(if ($accepted) { 0 } else { 1 }))
