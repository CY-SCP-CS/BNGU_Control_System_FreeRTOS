param([string]$Compiler = "gcc")
$ErrorActionPreference = "Stop"
$root = (Resolve-Path "$PSScriptRoot/../..").Path
$binary = Join-Path $env:TEMP ("bngu_contract_" + [guid]::NewGuid() + ".exe")
$paths = @("Self_core/App/Contracts", "Self_core/App/Config", "Self_core/App/Modules/can", "Self_core/App/Modules/can/internal", "Self_core/App/Vehicles/Sentry/internal", "Self_core/Drv/Drv_referee", "Self_core/Drv/Drv_motor", "Self_core/Drv/Drv_power_measure", "Self_core/Lib/Lib_Typedef", "Self_core/Lib/Lib_math", "Self_core")
$includes = $paths | ForEach-Object { "-I" + (Join-Path $root $_) }
$sources = @("tests/host/test_contracts.c", "Self_core/App/Vehicles/Sentry/Communication/app_sentry_can.c", "Self_core/App/Modules/can/app_vehicle_can.c", "Self_core/App/Modules/can/app_core_protocol.c", "Self_core/Drv/Drv_referee/drv_referee.c", "Self_core/Drv/Drv_motor/drv_motor.c", "Self_core/Drv/Drv_power_measure/drv_power_measure.c", "Self_core/Lib/Lib_math/lib_math.c") | ForEach-Object { Join-Path $root $_ }
try {
    & $Compiler -std=c11 -mno-ms-bitfields -Wall -DCURRENT_ROBOT=ROBOT_SENTRY -DCURRENT_BOARD=BOARD_GIMBAL @includes @sources -lm -o $binary
    if ($LASTEXITCODE -ne 0) { throw "Host compile failed" }
    & $binary
    if ($LASTEXITCODE -ne 0) { throw "Host regression failed" }
} finally {
    if (Test-Path -LiteralPath $binary) { Remove-Item -LiteralPath $binary }
}
