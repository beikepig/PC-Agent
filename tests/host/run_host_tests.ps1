param(
    [ValidateSet('Debug', 'Release')][string]$Configuration = 'Debug'
)

$ErrorActionPreference = 'Stop'

$firmwareRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$toolPython = Join-Path $env:TEMP 'esp32-agent-host-tools\Scripts\python.exe'
$buildDir = Join-Path $env:TEMP 'esp32-agent-host-tests'
$testBinary = Join-Path $buildDir 'agent_core_tests.exe'

if (-not (Test-Path $toolPython)) {
    throw "Host compiler not found: $toolPython"
}
New-Item -ItemType Directory -Force -Path $buildDir | Out-Null

$includes = @(
    (Join-Path $firmwareRoot 'tests\host\shim'),
    (Join-Path $firmwareRoot 'rx\managed_components\espressif__tinyusb\src'),
    (Join-Path $firmwareRoot 'rx\managed_components\espressif__usb_device_uac\tusb_uac'),
    (Join-Path $firmwareRoot 'components\agent_protocol\include'),
    (Join-Path $firmwareRoot 'components\boot_gesture\include'),
    (Join-Path $firmwareRoot 'components\rx_audio\include'),
    (Join-Path $firmwareRoot 'components\rx_session\include'),
    (Join-Path $firmwareRoot 'components\rx_usb\include'),
    (Join-Path $firmwareRoot 'components\rx_link\include'),
    (Join-Path $firmwareRoot 'components\rx_pair\include'),
    (Join-Path $firmwareRoot 'components\tx_core\include'),
    (Join-Path $firmwareRoot 'components\tx_bsp\include')
)
$sources = @(
    (Join-Path $PSScriptRoot 'test_agent_core.c'),
    (Join-Path $firmwareRoot 'components\agent_protocol\src\agent_protocol.c'),
    (Join-Path $firmwareRoot 'components\boot_gesture\src\boot_gesture.c'),
    (Join-Path $firmwareRoot 'components\rx_audio\src\rx_audio.c'),
    (Join-Path $firmwareRoot 'components\rx_session\src\rx_session.c'),
    (Join-Path $firmwareRoot 'components\rx_usb\src\rx_hid.c'),
    (Join-Path $firmwareRoot 'components\rx_usb\src\rx_usb_descriptors.c'),
    (Join-Path $firmwareRoot 'components\rx_link\src\rx_link.c'),
    (Join-Path $firmwareRoot 'components\rx_pair\src\rx_pair.c'),
    (Join-Path $firmwareRoot 'components\tx_core\src\tx_common.c'),
    (Join-Path $firmwareRoot 'components\tx_core\src\tx_bond.c'),
    (Join-Path $firmwareRoot 'components\tx_core\src\tx_link.c'),
    (Join-Path $firmwareRoot 'components\tx_core\src\tx_pair.c'),
    (Join-Path $firmwareRoot 'components\tx_core\src\tx_input.c'),
    (Join-Path $firmwareRoot 'components\tx_core\src\tx_audio.c'),
    (Join-Path $firmwareRoot 'components\tx_core\src\tx_power.c'),
    (Join-Path $firmwareRoot 'components\tx_bsp\src\tx_ui_simple.c')
)
$debugValue = if ($Configuration -eq 'Debug') { '1' } else { '0' }
$arguments = @('-m', 'ziglang', 'cc', '-std=c11', '-Wall', '-Wextra', '-Werror', "-DCONFIG_APP_DEBUG_ENABLE=$debugValue")
foreach ($include in $includes) {
    $arguments += @('-I', $include)
}
$arguments += $sources
$arguments += @('-o', $testBinary)

& $toolPython @arguments
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}
Write-Output "Configuration: $Configuration"
& $testBinary
exit $LASTEXITCODE
