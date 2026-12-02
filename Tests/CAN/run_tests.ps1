param([string]$Compiler = 'g++')
$ErrorActionPreference = 'Stop'
$projectRoot = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../..')).Path
$output = Join-Path $projectRoot '.test-output/can'
New-Item -ItemType Directory -Path $output -Force | Out-Null
$driver = Join-Path $projectRoot 'LIB/BSP_Driver'
$binary = Join-Path $output 'test_can.exe'
& $Compiler '-std=c++11' '-Wall' '-Wextra' '-Werror' '-pedantic' '-O2' `
    "-I$PSScriptRoot/Mock" "-I$driver/Inc" `
    "$driver/Src/BSP_CAN.cpp" "$driver/Src/BSP_CAN_Callbacks.cpp" `
    "$PSScriptRoot/test_can.cpp" '-o' $binary
if ($LASTEXITCODE -ne 0) { throw 'CAN host test compilation failed' }
& $binary
if ($LASTEXITCODE -ne 0) { throw 'CAN host tests failed' }
