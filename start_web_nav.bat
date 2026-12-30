@echo off
setlocal EnableExtensions
set "keyboard="
set "sim="
set "drift="
set "link="
set "observe="
set "gateway="
set "avoid="
rem Double-click uses the tested live demo profile; options below remain explicit.
if "%~1"=="" (
    set "avoid=--auto-avoid"
    set "link=--record-link"
    goto launch
)
:parse
if "%~1"=="" goto launch
if /i "%~1"=="/sim" (
    set "sim=1"
) else if /i "%~1"=="/drift" (
    set "drift=--record-localization"
) else if /i "%~1"=="/link" (
    set "link=--record-link"
) else if /i "%~1"=="/link-idle" (
    set "link=--record-link"
    set "observe=--observe-seconds 45"
) else if /i "%~1"=="/gateway-pair" (
    set "link=--record-link"
    set "observe=--observe-seconds 135"
    set "gateway=--record-esp-gateway"
) else if /i "%~1"=="/avoid" (
    set "avoid=--auto-avoid"
) else if /i "%~1"=="/manual" (
    set "keyboard=--manual"
) else if /i "%~1"=="/auto" (
    set "keyboard=--auto-only"
) else (
    echo Usage: %~nx0 [/sim ^| /drift ^| /link ^| /link-idle ^| /gateway-pair] [/manual ^| /auto] [/avoid]
    exit /b 2
)
rem Keep %0 intact so %~dp0 still points to this launcher.
shift /1
goto parse
:launch
if defined sim (
    if defined link (
        echo Link recording is available only for the real car.
        exit /b 2
    )
    if defined drift (
        echo /drift is available only for online mapping on the real car.
        exit /b 2
    )
    python -B "%~dp0test\esp32_ros_lidar_static\tools\click_nav\run_web_sim.py" %keyboard% %avoid%
) else if defined observe (
    if defined avoid (
        echo /avoid requires navigation mode.
        exit /b 2
    )
    if defined keyboard (
        echo Observe-only mode does not accept keyboard options.
        exit /b 2
    )
    python -B "%~dp0test\esp32_ros_lidar_static\tools\click_nav\run_live.py" %observe% %link% %gateway%
) else (
    python -B "%~dp0test\esp32_ros_lidar_static\tools\click_nav\run_live.py" --confirm-demo-image --web %keyboard% %drift% %link% %avoid%
)
set "status=%errorlevel%"
if not "%status%"=="0" pause
exit /b %status%
