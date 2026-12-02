param([string]$Toolchain = 'D:\Keil5\Core\ARM\ARMCLANG\Bin')
$ErrorActionPreference = 'Stop'
$projectRoot = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../..')).Path
$output = Join-Path $projectRoot '.test-output/can/arm'
New-Item -ItemType Directory -Path $output -Force | Out-Null
$compiler = Join-Path $Toolchain 'armclang.exe'
$linker = Join-Path $Toolchain 'armlink.exe'
# Match the existing Keil target ABI (short enums and 16-bit wchar_t).
$common = @('--target=arm-arm-none-eabi', '-mcpu=cortex-m4',
    '-mfpu=fpv4-sp-d16', '-mfloat-abi=hard', '-fshort-enums', '-fshort-wchar',
    '-DSTM32F427xx', '-DUSE_HAL_DRIVER', '-Wall', '-Wextra', '-Werror',
    '-O1', '-finput-charset=UTF-8')
foreach ($directory in @('Core/Inc', 'Drivers/STM32F4xx_HAL_Driver/Inc',
    'Drivers/STM32F4xx_HAL_Driver/Inc/Legacy',
    'Drivers/CMSIS/Device/ST/STM32F4xx/Include', 'Drivers/CMSIS/Include',
    'LIB/BSP_Driver/Inc')) {
    $common += '-I' + (Join-Path $projectRoot $directory)
}
foreach ($file in @('LIB/BSP_Driver/Src/BSP_CAN.cpp',
    'LIB/BSP_Driver/Src/BSP_CAN_Callbacks.cpp', 'LIB/BSP_Driver/Examples/CAN_Usage.cpp',
    'Core/Src/can.c', 'Core/Src/stm32f4xx_it.c')) {
    $language = @(if ($file.EndsWith('.cpp')) {
        '-std=c++11'; '-fno-exceptions'; '-fno-rtti'
    } else { '-std=c99' })
    $object = Join-Path $output (([IO.Path]::GetFileNameWithoutExtension($file)) + '.o')
    & $compiler @common @language '-c' (Join-Path $projectRoot $file) '-o' $object
    if ($LASTEXITCODE -ne 0) { throw "ARM compilation failed: $file" }
    Write-Output "ARM compile OK: $file"
}

# Incremental link with the project's existing objects, replacing modified C
# objects and adding the library. Leave the user's normal .axf/.map untouched.
# The example is compile-checked above but intentionally excluded from firmware.
$mdk = Join-Path $projectRoot 'MDK-ARM'
$existingResponse = Join-Path $mdk 'Crawling_robot/Crawling_robot.lnp'
if (!(Test-Path -LiteralPath $existingResponse)) {
    throw 'Build once in Keil to produce existing objects and the .lnp file.'
}
$lines = foreach ($line in Get-Content -LiteralPath $existingResponse) {
    if ($line -match '^"crawling_robot\\(can|stm32f4xx_it)\.o"$') {
        '"' + (Join-Path $output ($Matches[1] + '.o')) + '"'
    } elseif ($line -match '^"crawling_robot\\bsp_can(_callbacks)?\.o"$') {
        # A newer Keil build may already list these; append our fresh objects below.
        continue
    } elseif ($line -match '^--list ') {
        '--list "' + (Join-Path $output 'firmware.map') + '" -o "' +
            (Join-Path $output 'firmware.axf') + '"'
    } else { $line }
}
$lines += '"' + (Join-Path $output 'BSP_CAN.o') + '"'
$lines += '"' + (Join-Path $output 'BSP_CAN_Callbacks.o') + '"'
$response = Join-Path $output 'firmware.lnp'
[IO.File]::WriteAllLines($response, [string[]]$lines)
Push-Location -LiteralPath $mdk
try {
    & $linker '--via' $response
    if ($LASTEXITCODE -ne 0) { throw 'Incremental ARM firmware link failed' }
} finally { Pop-Location }
Write-Output 'ARM incremental firmware link OK (existing unmodified project objects).'
