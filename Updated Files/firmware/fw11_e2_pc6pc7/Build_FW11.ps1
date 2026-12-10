$ErrorActionPreference = 'Continue'  # PS 5.1: gcc warnings on stderr must not abort; every step checks $LASTEXITCODE
Set-StrictMode -Version Latest
$projectRoot = Split-Path (Split-Path $PSScriptRoot -Parent) -Parent
$baseBuild = Join-Path $projectRoot 'outputs\vehicle_drive\Vehicle_Drive_ert_rtw'
$compilerRoot = 'C:\ProgramData\MATLAB\R2026a\stm32b\3P.instrset\gnuarm-stm32.instrset\win\bin'
$gcc = Join-Path $compilerRoot 'arm-none-eabi-gcc.exe'
$gpp = Join-Path $compilerRoot 'arm-none-eabi-g++.exe'
$objcopy = Join-Path $compilerRoot 'arm-none-eabi-objcopy.exe'
$size = Join-Path $compilerRoot 'arm-none-eabi-size.exe'
$buildDir = Join-Path $PSScriptRoot 'build'
New-Item -ItemType Directory -Path $buildDir -Force | Out-Null
$flags = @('-mcpu=cortex-m7','-mthumb','-mlittle-endian','-mfpu=fpv5-d16','-mfloat-abi=hard',
    '-ffp-contract=off','-ffunction-sections','-fdata-sections','-O2','-Wall','-Wextra',
    '-DSTM32F767xx','-DUSE_FULL_LL_DRIVER','-DUSE_HAL_DRIVER','-D__FPU_USED=1U',
    '-D__MW_TARGET_USE_HARDWARE_RESOURCES_H__','-DMW_TIMEBASESOURCE=TIM6',
    '-DMODEL=Vehicle_Drive','-DNUMST=1','-DNCSTATES=0','-DHAVESTDIO','-DRT',
    '-DMW_GPIO_BIT_SHIFT=0','-DIO_AUTOGEN_DIGITAL_PORT=1','-DDIGITAL_PORT_REGISTER_OFFSET=1024',
    '-DTID01EQ=0','-DCLASSIC_INTERFACE=0','-DALLOCATIONFCN=0','-DTERMFCN=1',
    '-DONESTEPFCN=1','-DMAT_FILE=0','-DMULTI_INSTANCE_CODE=0','-DINTEGER_CODE=0','-DMT=0',
    "-I$PSScriptRoot", "@$baseBuild\Vehicle_Drive_comp.rsp")
$replacements = @{
    'Vehicle_Drive.c.o' = 'Vehicle_Drive_generated.c'
    'Vehicle_Drive_data.c.o' = 'Vehicle_Drive_data.c'
    'vehicle_io.c.o' = 'vehicle_io.c'
    'current_ina219.c.o' = 'current_ina219.c'
}
foreach ($source in $replacements.Values) {
    & $gcc @flags -c (Join-Path $PSScriptRoot $source) -o (Join-Path $buildDir "$source.o")
    if ($LASTEXITCODE -ne 0) { throw "Compilation failed: $source" }
}
$objects = @()
foreach ($object in Get-Content -LiteralPath (Join-Path $baseBuild 'Vehicle_Drive.rsp')) {
    $object = $object.Trim()
    if (-not $object) { continue }
    if ($replacements.ContainsKey($object)) {
        $objectPath = Join-Path $buildDir ($replacements[$object] + '.o')
    } else { $objectPath = Join-Path $baseBuild $object }
    if (-not (Test-Path -LiteralPath $objectPath)) { throw "Missing support object: $objectPath" }
    $objects += $objectPath
}
$linker = Join-Path $projectRoot 'outputs\pi_motor_imu\hardware\STM32CubeIDE\STM32F767ZITX_FLASH.ld'
$elf = Join-Path $PSScriptRoot 'Vehicle_FW11.elf'
& $gpp '-mcpu=cortex-m7' '-mthumb' '-mlittle-endian' '-mfpu=fpv5-d16' '-mfloat-abi=hard' `
    '--entry=Reset_Handler' '--specs=nosys.specs' '--specs=nano.specs' '-Wl,--gc-sections' `
    "-Wl,-Map=$buildDir\Vehicle_FW11.map" '-T' $linker '-o' $elf @objects '-lm'
if ($LASTEXITCODE -ne 0) { throw 'Link failed.' }
& $objcopy '-O' 'binary' $elf (Join-Path $PSScriptRoot 'Vehicle_FW11.bin')
if ($LASTEXITCODE -ne 0) { throw 'Binary conversion failed.' }
& $objcopy '-O' 'ihex' $elf (Join-Path $PSScriptRoot 'Vehicle_FW11.hex')
if ($LASTEXITCODE -ne 0) { throw 'HEX conversion failed.' }
& $size $elf
Get-FileHash -LiteralPath (Join-Path $PSScriptRoot 'Vehicle_FW11.bin') -Algorithm SHA256
Write-Host 'FW11 (FW10 + E2 on PC6/PC7) BUILD PASSED. Flashing is a separate step.'
