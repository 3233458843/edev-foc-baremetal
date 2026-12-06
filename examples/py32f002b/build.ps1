param(
    [Parameter(Mandatory)] [string] $SdkRoot,
    [string] $ToolchainBin,
    [string] $OutDir = (Join-Path $PSScriptRoot '../../build-py32f002b')
)

$ErrorActionPreference = 'Stop'
$root = (Resolve-Path "$PSScriptRoot/../..").Path
$sdk = (Resolve-Path -LiteralPath $SdkRoot).Path
$out = (New-Item -ItemType Directory -Force -Path $OutDir).FullName
if (!$ToolchainBin) {
    $ToolchainBin = Split-Path (Get-Command arm-none-eabi-gcc -CommandType Application | Select-Object -First 1).Source
}
$gcc = Join-Path $ToolchainBin 'arm-none-eabi-gcc'
$objcopy = Join-Path $ToolchainBin 'arm-none-eabi-objcopy'
$cmsis = "$sdk/Drivers/CMSIS"
# OpenPuya/PY32F002B_Firmware at 394627d99085c5eae72142503b0405b84428bb20
$project = "$sdk/Templates/PY32F002Bxx_Templates_LL"
$sources = @(
    "$PSScriptRoot/main.c", "$PSScriptRoot/bridge.c", "$PSScriptRoot/adc.c",
    "$root/src/edev_foc.c", "$root/src/edev_foc_topology.c", "$root/src/edev_foc_protection.c",
    "$project/Src/system_py32f002b.c", "$project/EIDE/startup_py32f002bxx.s"
)
$flags = @(
    '-mcpu=cortex-m0plus', '-mthumb', '-mfloat-abi=soft', '-Os', '-std=c99',
    '-Wall', '-Wextra', '-Werror', '-flto', '-ffunction-sections', '-fdata-sections',
    '-DEDEV_FOC_SINGLE_HALL_ONLY=1', '-DPY32F002Bx5',
    "-I$root/include", "-I$cmsis/Include", "-I$cmsis/Device/PY32F0xx/Include"
)
$elf = "$out/py32f002b.elf"
& $gcc @flags @sources "-T$project/EIDE/py32f002bx5.ld" '--specs=nano.specs' '--specs=nosys.specs' `
    "-Wl,--gc-sections,--print-memory-usage,-Map=$out/py32f002b.map" '-lm' '-o' $elf
if ($LASTEXITCODE -ne 0) { throw 'PY32F002B firmware link failed' }
& $objcopy '-O' 'binary' $elf "$out/py32f002b.bin"
if ($LASTEXITCODE -ne 0) { throw 'PY32F002B binary generation failed' }
Write-Output "Firmware: $out/py32f002b.bin"
