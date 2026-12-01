<#
.SYNOPSIS
    Runs the browser tier (tests/PoRobotTrain.E2EUI) against the Release publish of the Blazor control UI.

.DESCRIPTION
    1. dotnet publish src/PoRobotTrain.Api -c Release into a temp folder: the trimmed Release WebAssembly build.
    2. Starts a fresh behaviour service (python -m robotcontrol.behaviours.service, simulation only; it never
       moves a robot) on a free port, using the repo .venv's Python (or PYTHON). -ServicePort reuses a running one.
    3. Starts the published app on a free port (or -Port) and waits until its /api/diag reaches the service.
    Windows PowerShell 5.1 and pwsh on Linux (CI) both work.
    4. Runs tests/PoRobotTrain.E2EUI (Release, headless unless -Headed); installs the Playwright Chromium if missing.
    5. Stops the app and the service it started. Exit code = the test run's.

.EXAMPLE
    powershell -ExecutionPolicy Bypass -File scripts\run-e2eui.ps1
#>
[CmdletBinding()]
param(
    [switch]$Headed,
    [string]$Filter,
    [int]$Port = 0,        # 0 = a free port, so it never collides with a dev session on 5080
    [int]$ServicePort = 0  # 0 = a free port and a fresh behaviour service; give one to reuse a running service
)

$ErrorActionPreference = 'Stop'
$onWindows = $env:OS -eq 'Windows_NT'  # also true in Windows PowerShell 5.1, where $IsWindows does not exist
$repoRoot = Split-Path -Parent $PSScriptRoot
$publishDir = Join-Path ([IO.Path]::GetTempPath()) 'porobottrain-e2eui-publish'

function Test-Port([int]$port) {
    $client = [Net.Sockets.TcpClient]::new()
    try { $client.ConnectAsync('127.0.0.1', $port).Wait(1000) -and $client.Connected } catch { $false } finally { $client.Dispose() }
}

function Get-FreePort {
    $l = [Net.Sockets.TcpListener]::new([Net.IPAddress]::Loopback, 0)
    try { $l.Start(); $l.LocalEndpoint.Port } finally { $l.Stop() }
}

if ($Port -eq 0) { $Port = Get-FreePort }
if ($ServicePort -eq 0) { $ServicePort = Get-FreePort }
$baseUrl = "http://127.0.0.1:$Port"
Write-Host "App port $Port, behaviour service port $ServicePort"

if (Test-Port $Port) { throw "Something already listens on $Port. Stop it or pass -Port: this script starts its own app there." }

Write-Host "Publishing Release to $publishDir"
if (Test-Path $publishDir) { Remove-Item $publishDir -Recurse -Force }
dotnet publish (Join-Path $repoRoot 'src/PoRobotTrain.Api') -c Release -o $publishDir --nologo -v q
if ($LASTEXITCODE -ne 0) { throw 'dotnet publish failed' }

$service = $null
if (-not (Test-Port $ServicePort)) {
    $python = if ($env:PYTHON) { $env:PYTHON } elseif ($onWindows) { Join-Path $repoRoot '.venv\Scripts\python.exe' } else { Join-Path $repoRoot '.venv/bin/python' }
    if (-not (Test-Path $python)) { throw "No Python at ${python}: create .venv (README) or set PYTHON" }
    Write-Host "Starting the behaviour service with $python"
    $service = Start-Process $python -ArgumentList '-m', 'robotcontrol.behaviours.service', '--port', $ServicePort -WorkingDirectory $repoRoot `
        -PassThru -NoNewWindow -RedirectStandardOutput (Join-Path $publishDir 'service.log') -RedirectStandardError (Join-Path $publishDir 'service.err.log')
}

$env:ASPNETCORE_URLS = $baseUrl
$env:ASPNETCORE_ENVIRONMENT = 'Production'
$env:RobotControl__BaseUrl = "http://127.0.0.1:$ServicePort"
$app = Start-Process dotnet -ArgumentList (Join-Path $publishDir 'PoRobotTrain.Api.dll') -WorkingDirectory $publishDir -PassThru -NoNewWindow `
    -RedirectStandardOutput (Join-Path $publishDir 'app.log') -RedirectStandardError (Join-Path $publishDir 'app.err.log')
$exit = 1
try {
    $up = $false
    foreach ($i in 1..60) {
        if ($app.HasExited) { throw "The app exited during startup; see $(Join-Path $publishDir app.log)" }
        # ready = the published app answers AND reaches the behaviour service (its /api/diag says so)
        try { if ((Invoke-WebRequest "$baseUrl/api/diag" -UseBasicParsing -TimeoutSec 10).Content -match '"upstreamReachable":true') { $up = $true; break } } catch { }
        Start-Sleep -Seconds 1
    }
    if (-not $up) { throw "The app or the behaviour service did not come up within 60 s; see $publishDir" }
    Write-Host "App (Release publish) is up at $baseUrl"

    $testProject = Join-Path $repoRoot 'tests/PoRobotTrain.E2EUI'
    dotnet build $testProject -c Release --nologo -v q
    if ($LASTEXITCODE -ne 0) { throw 'E2EUI build failed' }
    $playwright = Join-Path $testProject 'bin/Release/net10.0/playwright.ps1'
    # Linux runners also need Chromium's system libraries
    if ($onWindows) { & $playwright install chromium | Out-Null } else { & $playwright install --with-deps chromium | Out-Null }

    $env:BASE_URL = $baseUrl
    if (-not $env:SHOT_DIR) { $env:SHOT_DIR = Join-Path $repoRoot 'logs/e2eui' }  # screenshots + gpu.txt
    $env:HEADLESS = if ($Headed) { '0' } else { '1' }
    $testArgs = @('test', $testProject, '-c', 'Release', '--no-build')
    if ($Filter) { $testArgs += @('--filter', $Filter) }
    dotnet @testArgs
    $exit = $LASTEXITCODE
}
finally {
    if (-not $app.HasExited) { Stop-Process -Id $app.Id -Force }
    if ($service -and -not $service.HasExited) {
        # on Windows the venv python.exe is a launcher with a child interpreter: stop the whole tree
        if ($onWindows) { taskkill /T /F /PID $service.Id | Out-Null } else { Stop-Process -Id $service.Id -Force }
    }
}
exit $exit
