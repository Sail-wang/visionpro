#requires -Version 5.1
# 启动 photonvision+：只起 server，由它拉起 core / slam（见 docs/architecture/60-engineering.md §6）。
# 用法：.\run.ps1 [-Port 8080] [-Listen 0.0.0.0] [-ZenohConnect tcp/192.168.1.10:7447] [-NoSpawn] [额外 server 参数...]
param(
    [int]$Port = 8080,
    [string]$Listen = "0.0.0.0",
    [string]$ZenohConnect = "",
    [switch]$NoSpawn,
    [Parameter(ValueFromRemainingArguments = $true)]
    [string[]]$ExtraArgs
)

$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $MyInvocation.MyCommand.Path
Set-Location $root

$server = Join-Path $root "execute\photonvision_server.exe"
if (-not (Test-Path $server)) {
    throw "找不到 $server；先构建：cmake --build build --config Release"
}

# execute/ 里只有 exe，运行期 DLL 在 vcpkg 与 zenoh-c 的 bin 目录，必须进 PATH
$dllDirs = @(
    (Join-Path $root "vcpkg_installed\x64-windows\bin"),
    "D:\3rd-lib\zenoh-c\bin"
)
if ($env:PV_ZENOH_ROOT) { $dllDirs += (Join-Path $env:PV_ZENOH_ROOT "bin") }
$env:Path = (($dllDirs | Where-Object { Test-Path $_ }) -join ";") + ";" + $env:Path

$serverArgs = @(
    "--config", (Join-Path $root "config\photonvision.yaml"),
    "--web-root", (Join-Path $root "web"),
    "--listen", $Listen,
    "--port", "$Port"
)
if ($ZenohConnect) { $serverArgs += @("--zenoh-connect", $ZenohConnect) }
if ($NoSpawn) { $serverArgs += "--no-spawn" }
$serverArgs += $ExtraArgs

& $server @serverArgs
exit $LASTEXITCODE
