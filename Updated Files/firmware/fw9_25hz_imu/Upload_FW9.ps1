param([string]$ProbeSerial = '0671FF575251717867104619')
$ErrorActionPreference = 'Stop'
$cli = 'C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe'
$image = Join-Path $PSScriptRoot 'Vehicle_FW9.bin'
$verification = Get-Content -LiteralPath (Join-Path $PSScriptRoot 'build_verification.json') -Raw | ConvertFrom-Json
$actual = (Get-FileHash -LiteralPath $image -Algorithm SHA256).Hash.ToLowerInvariant()
if ($actual -ne $verification.sha256) { throw 'Firmware hash differs from the verified build. Run verify_sources.py after rebuilding.' }
Write-Host 'Keep motor power disconnected. Flashing FW9 to the specified NUCLEO-F767ZI.'
& $cli -c port=SWD "sn=$ProbeSerial" mode=UR -d $image 0x08000000 -v -rst
if ($LASTEXITCODE -ne 0) { throw 'Flash or readback verification failed.' }
Write-Host 'FW9 flash verified. Allow IMU startup, then verify telemetry and mounting before driving.'
