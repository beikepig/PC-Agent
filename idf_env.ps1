# ESP-IDF environment loader: set IDF_TOOLS_PATH then dot-source export.ps1.
# Usage: . "$PSScriptRoot\idf_env.ps1"
# Keep this file pure ASCII (PowerShell 5 reads UTF-8 no-BOM as GBK).
$ErrorActionPreference = 'Stop'
$idfRoot = Join-Path $env:USERPROFILE '.local\share\esp-idf\5.5.3'
$toolsRoot = Join-Path $env:USERPROFILE '.local\share\esp-idf-tools'
if (-not (Test-Path -LiteralPath $idfRoot)) { throw "ESP-IDF not found: $idfRoot" }
$env:IDF_PATH = $idfRoot
$env:IDF_TOOLS_PATH = $toolsRoot
$env:IDF_PYTHON_ENV_PATH = Join-Path $toolsRoot 'python_env\idf5.5_py3.12_env'
$export = Join-Path $idfRoot 'export.ps1'
. $export | Out-Null
$ErrorActionPreference = 'Continue'
