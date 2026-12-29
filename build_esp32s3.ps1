# ESP32-S3 build / flash / serial-capture driver.
# NOTE: keep this script body pure ASCII. Windows PowerShell 5 parses a UTF-8
# no-BOM script as GBK, so any Chinese literal here would be mojibake and would
# break string parsing. All user-facing Chinese text belongs in the C sources.
param(
    [ValidateSet('tx', 'rx', 'both')]
    [string]$Target = 'both',
    [ValidateSet('Debug', 'Release')]
    [string]$Configuration = 'Debug',
    [switch]$Flash,
    [string]$TxPort = '',
    [string]$RxPort = '',
    [int]$CaptureSeconds = 0
)

# Do not use 'Stop' here: python writes normal progress to stderr, and under
# PowerShell 5 + Stop that surfaces as NativeCommandError and aborts the script.
$ErrorActionPreference = 'Continue'
$env:IDF_PATH = Join-Path $env:USERPROFILE '.local\share\esp-idf\5.5.3'
$env:IDF_TOOLS_PATH = Join-Path $env:USERPROFILE '.local\share\esp-idf-tools'
$exportScript = Join-Path $env:IDF_PATH 'export.ps1'

if (-not (Test-Path $exportScript)) {
    throw "ESP-IDF export script not found: $exportScript"
}
. $exportScript

# Port auto-detection by USB VID/PID:
#   TX: native USB-Serial/JTAG, VID_303A&PID_1001
#   RX: TinyUSB composite (UAC1 + HID + CDC-ACM), VID_303A&PID_4A01, CDC on MI_03
function Find-BoardPort {
    param([string]$PidPattern)
    $devs = Get-PnpDevice -Class Ports -Status OK -ErrorAction SilentlyContinue
    foreach ($d in $devs) {
        if ($d.InstanceId -match $PidPattern -and $d.FriendlyName -match '\((COM\d+)\)') {
            return $Matches[1]
        }
    }
    return ''
}

$detectedTx = Find-BoardPort 'VID_303A&PID_1001'
$detectedRx = Find-BoardPort 'VID_303A&PID_4A01'
if ($TxPort -eq '') { $TxPort = $detectedTx }
if ($RxPort -eq '') { $RxPort = $detectedRx }
Write-Host "[port] TX=$TxPort (auto=$detectedTx)  RX=$RxPort (auto=$detectedRx)"

function Invoke-Flash {
    param([string]$Name, [string]$Port, [string]$Configuration)
    if ($Port -eq '') {
        Write-Host "[flash] skip ${Name}: no port detected" -ForegroundColor Yellow
        return $false
    }
    $project = Join-Path $PSScriptRoot $Name
    if ($Configuration -eq 'Release') {
        $buildDir = Join-Path $project 'build-release'
    } else {
        $buildDir = Join-Path $project 'build'
    }
    if (-not (Test-Path (Join-Path $buildDir 'flash_args'))) {
        Write-Host "[flash] skip ${Name}: no flash_args in $buildDir" -ForegroundColor Yellow
        return $false
    }
    Write-Host "[flash] $Name -> $Port ($Configuration)"
    Push-Location $buildDir
    try {
        python -m esptool --chip esp32s3 -p $Port -b 460800 --before default_reset --after hard_reset write_flash '@flash_args'
        $code = $LASTEXITCODE
    } finally {
        Pop-Location
    }
    if ($code -ne 0) { throw "flash failed: $Name ($Port)" }
    Write-Host "[flash] $Name OK" -ForegroundColor Green
    return $true
}

function Invoke-Capture {
    param([string]$Name, [string]$Port, [int]$Seconds)
    if ($Port -eq '' -or $Seconds -le 0) { return }
    $out = Join-Path $env:TEMP ("capture_{0}_{1}.log" -f $Name, (Get-Date -Format 'yyyyMMddHHmmss'))
    Write-Host "[capture] $Name $Port -> $out seconds=$Seconds"
    $sp = New-Object System.IO.Ports.SerialPort $Port, 115200, 'None', 8, 'One'
    $sp.ReadTimeout = 500
    # USB-Serial/JTAG exposes DTR/RTS as GPIO0/EN controls. Start idle and
    # explicitly return to the normal-boot idle state before closing the port;
    # otherwise Close() may leave the board reset or in ROM download mode.
    $sp.DtrEnable = $false
    $sp.RtsEnable = $false
    $sb = New-Object System.Text.StringBuilder
    try {
        $sp.Open()
        $deadline = (Get-Date).AddSeconds($Seconds)
        while ((Get-Date) -lt $deadline) {
            try {
                $line = $sp.ReadLine()
                [void]$sb.AppendLine($line)
            } catch [TimeoutException] { }
        }
    } catch {
        [void]$sb.AppendLine("[capture-error] " + $_.Exception.Message)
    } finally {
        if ($sp.IsOpen) {
            try {
                $sp.RtsEnable = $false
                $sp.DtrEnable = $false
                $sp.RtsEnable = $false
            } catch { }
            $sp.Close()
        }
    }
    Set-Content -LiteralPath $out -Value $sb.ToString() -Encoding UTF8
    Write-Host ($sb.ToString())
}

if ($Target -eq 'both') {
    $projects = @('tx', 'rx')
} else {
    $projects = @($Target)
}

foreach ($name in $projects) {
    $project = Join-Path $PSScriptRoot $name
    if (-not (Test-Path (Join-Path $project 'sdkconfig'))) {
        idf.py -C $project set-target esp32s3
        if ($LASTEXITCODE -ne 0) {
            throw "set-target esp32s3 failed for $name"
        }
    }
    if ($Configuration -eq 'Release') {
        if ($name -ne 'rx') {
            throw 'Release independent configuration is currently defined only for RX'
        }
        $releaseSdkconfig = Join-Path $project 'sdkconfig.release'
        $releaseDefaults = "$(Join-Path $project 'sdkconfig.defaults');$(Join-Path $project 'sdkconfig.release.defaults')"
        idf.py --no-ccache -C $project -B (Join-Path $project 'build-release') "-DSDKCONFIG=$releaseSdkconfig" "-DSDKCONFIG_DEFAULTS=$releaseDefaults" build
    } else {
        idf.py --no-ccache -C $project build
    }
    if ($LASTEXITCODE -ne 0) {
        throw "build failed for $name ($Configuration)"
    }
    if ($Flash) {
        if ($name -eq 'tx') { $port = $TxPort } else { $port = $RxPort }
        if (Invoke-Flash -Name $name -Port $port -Configuration $Configuration) {
            Invoke-Capture -Name $name -Port $port -Seconds $CaptureSeconds
        }
    }
}
