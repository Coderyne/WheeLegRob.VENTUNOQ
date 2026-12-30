param([switch]$Legacy)
$ErrorActionPreference = 'Stop'
Push-Location (Split-Path -Parent $PSScriptRoot)
try {
    $dir = "build/control-tests-$PID"
    New-Item -ItemType Directory -Force $dir | Out-Null
    $flags = @('-std=c11','-O2','-Wall','-Wextra','-Werror','-IUser/Devices/Xbox','-IUser/Config','-IUser/Control','-IUser/Protocol','-IUser/Devices/DM_IMU','-IUser/Devices/Unitree')
    function Invoke-ControlTest([string]$Name,[string[]]$Sources) {
        & gcc @flags @Sources -o "$dir/$Name.exe" -lm
        if ($LASTEXITCODE) { throw "$Name compile failed" }
        & "./$dir/$Name.exe"
        if ($LASTEXITCODE) { throw "$Name failed" }
    }
    Invoke-ControlTest led_irq @('-DENABLE_WS2812=1','-ITests/fakes','-IUser/BSP','Tests/test_led_irq.c','User/BSP/ws2812.c')
    Invoke-ControlTest led @('-DENABLE_WS2812=1','-DROS2_CDC','-IUser/App','-IUser/BSP','Tests/test_led.c','User/App/app_led.c')
    Invoke-ControlTest imu @('User/Protocol/vofa_protocol.c','Tests/test_dm_imu.c','User/Devices/DM_IMU/dm_imu.c')
    Invoke-ControlTest protocol @('User/Protocol/vofa_protocol.c','Tests/test_unitree.c','User/Devices/DM_IMU/dm_imu.c','User/Devices/Unitree/unitree.c')
    Invoke-ControlTest motor_bus @('-DMOTOR_POLL','-ITests/fakes','-IUser/BSP','Tests/test_motor_bus.c',
        'User/BSP/motor_bus.c','User/BSP/uart_callbacks.c','User/Devices/Unitree/unitree.c')
    $vofaSources = @('-DENABLE_VOFA','-ITests/fakes','-ITests','-IUser/App','-IUser/BSP','Tests/test_vofa.c',
        'User/App/app_vofa.c','User/Protocol/vofa_protocol.c')
    Invoke-ControlTest vofa (@('-DMOTOR_POLL') + $vofaSources)
    Invoke-ControlTest vofa_zero (@('-DMOTOR_POLL','-DMOTOR_ZERO_ONLY') + $vofaSources)
    Invoke-ControlTest vofa_probe (@('-DIMU_PROBE') + $vofaSources)
    Invoke-ControlTest vofa_loopback (@('-DUART5_LOOPBACK') + $vofaSources)
    $rosSources = @('Tests/test_ros2.c','User/Protocol/ros2_protocol.c','User/Control/control_source.c','User/Devices/Xbox/xbox_receiver.c','User/Control/xbox.c','User/Control/chassis.c','User/Control/balance.c')
    Invoke-ControlTest ros2 $rosSources
    Invoke-ControlTest chassis @('User/Protocol/vofa_protocol.c','Tests/test_chassis.c','User/Devices/Xbox/xbox_receiver.c','User/Control/xbox.c','User/Control/chassis.c','User/Control/balance.c','User/Devices/Unitree/unitree.c')
    if (!$Legacy) { return }
    $old = '../old/STM32H723.WheeLeg.Unitree/User'
    # 提取旧版协议结构和编解码函数，避开 FreeRTOS 与 HAL 依赖。
    $legacyHeader = Get-Content -Raw -Encoding utf8 "$old/APP/ROS/ros2_task.h"
    $legacySource = Get-Content -Raw -Encoding utf8 "$old/APP/ROS/ros2_task.c"
    $codec = [regex]::Matches($legacySource,'(?ms)^static (?:uint16_t|void) (?:CRC16_CCITT|ROS2_UnpackCommand|ROS2_PackTelemetry)\(.*?^\}')
    if ($codec.Count -ne 3) { throw 'Original H723 ROS2 codec missing' }
    ($legacyHeader -replace '(?m)^#include.*$', '') | Set-Content "$dir/legacy_ros2.h" -Encoding utf8
    $codec.Value | Add-Content "$dir/legacy_ros2.h" -Encoding utf8
    Invoke-ControlTest ros2_legacy (@("-I$dir",'-DTEST_LEGACY') + $rosSources)
    '#include <stdint.h>','#include <math.h>','#define arm_sin_f32 sinf','#define arm_cos_f32 cosf' | Set-Content "$dir/main.h" -Encoding ascii
    '#include "dm_imu.h"' | Set-Content "$dir/INS_task.h" -Encoding ascii
    $source = Get-Content -Raw -Encoding utf8 "$old/APP/chassisR_task.c"
    $coef = [regex]::Match($source,'(?s)float Poly_Coefficient\[12\]\[4\].*?};').Value
    if (!$coef) { throw 'Original H723 coefficients missing' }
    $coef | Set-Content "$dir/legacy_gain.h" -Encoding ascii
    Invoke-ControlTest legacy @("-I$dir","-I$old","-I$old/Algorithm/VMC",'Tests/test_legacy_balance.c',"$old/Algorithm/VMC/VMC_calc.c")
} finally {
    Pop-Location
}
