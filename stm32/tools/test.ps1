param([string]$Compiler = '', [string]$Python = '')
$ErrorActionPreference = 'Stop'
. (Join-Path $PSScriptRoot 'common.ps1')
$compilerExe = Resolve-HostCompiler $Compiler
$pythonExe = Resolve-Python $Python
$outputDir = Join-Path $script:ProjectRoot 'build/host-tests'
$logDir = Join-Path $script:ProjectRoot 'build/logs'
New-Item -ItemType Directory -Force -Path $outputDir, $logDir | Out-Null
Push-Location -LiteralPath $script:ProjectRoot
$previousCache = $env:PYTHONPYCACHEPREFIX
try {
    $env:PYTHONPYCACHEPREFIX = Join-Path $script:ProjectRoot 'build/python-cache'
    & {
        & $compilerExe -std=c11 -Wall -Wextra -Werror -D__MAIN_H -include tests/host/fake_hal.h `
            -I App/Inc -I Core/Inc App/Src/board_test.c tests/host/test_board_test.c -o "$outputDir/test_board_test.exe"
        if ($LASTEXITCODE -ne 0) { throw 'Board test compilation failed.' }
        & "$outputDir/test_board_test.exe"
        if ($LASTEXITCODE -ne 0) { throw 'Board tests failed.' }
        # Match ARM float rounding on 32-bit MinGW hosts (legacy x87 differs).
        & $compilerExe -std=c11 -msse2 -mfpmath=sse -Wall -Wextra -Werror -I App/Inc -I Core/Inc `
            App/Src/robot_pid.c App/Src/robot_core.c App/Src/robot_protocol.c `
            App/Src/byte_ring.c tests/host/test_robot.c -lm -o "$outputDir/test_robot.exe"
        if ($LASTEXITCODE -ne 0) { throw 'Robot test compilation failed.' }
        & "$outputDir/test_robot.exe"
        if ($LASTEXITCODE -ne 0) { throw 'Robot tests failed.' }
        & $compilerExe -std=c11 -msse2 -mfpmath=sse -Wall -Wextra -Werror -I App/Inc `
            App/Src/robot_imu.c tests/host/test_imu.c -lm -o "$outputDir/test_imu.exe"
        if ($LASTEXITCODE -ne 0) { throw 'IMU test compilation failed.' }
        & "$outputDir/test_imu.exe"
        if ($LASTEXITCODE -ne 0) { throw 'IMU tests failed.' }
        & $compilerExe -std=c11 -msse2 -mfpmath=sse -Wall -Wextra -Werror -D__MAIN_H `
            -include tests/host/fake_app_hal.h -I App/Inc -I Core/Inc `
            App/Src/robot_mpu.c App/Src/robot_imu.c tests/host/test_mpu.c -lm -o "$outputDir/test_mpu.exe"
        if ($LASTEXITCODE -ne 0) { throw 'MPU adapter test compilation failed.' }
        & "$outputDir/test_mpu.exe"
        if ($LASTEXITCODE -ne 0) { throw 'MPU adapter tests failed.' }
        & $compilerExe -std=c11 -msse2 -mfpmath=sse -Wall -Wextra -Werror -D__MAIN_H `
            -include tests/host/fake_app_hal.h -I App/Inc -I Core/Inc App/Src/robot_app.c `
            App/Src/robot_pid.c App/Src/robot_core.c App/Src/robot_protocol.c `
            App/Src/byte_ring.c App/Src/robot_mpu.c App/Src/robot_imu.c `
            tests/host/test_robot_app.c -lm -o "$outputDir/test_robot_app.exe"
        if ($LASTEXITCODE -ne 0) { throw 'App adapter test compilation failed.' }
        & "$outputDir/test_robot_app.exe"
        if ($LASTEXITCODE -ne 0) { throw 'App adapter tests failed.' }
        & $pythonExe -m unittest discover -s tests/python -p 'test_*.py' -v
        if ($LASTEXITCODE -ne 0) { throw 'Python protocol/workflow tests failed.' }
    } 2>&1 | Tee-Object -FilePath (Join-Path $logDir 'host-tests.log')
} finally {
    $env:PYTHONPYCACHEPREFIX = $previousCache
    Pop-Location
}
