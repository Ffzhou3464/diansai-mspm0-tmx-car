$ErrorActionPreference = 'Stop'
$base = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$project = (Resolve-Path (Join-Path $base '..\..')).Path
$tests = @(
    @{Name='calibration'; Defines=@('IMU_CAL_PROTOCOL_TEST','IMU660RB_HOST_TEST'); Sources=@('imu660rb.c','imu660rb_calibration_protocol.c','tests/test_calibration.c')},
    @{Name='queue'; Defines=@('IMU_CAL_PROTOCOL_TEST'); Sources=@('imu660rb_uart_tx_queue.c','tests/test_uart_tx_queue.c')},
    @{Name='motor-store'; Defines=@('MOTOR_STORE_HOST_TEST'); Sources=@((Join-Path $project 'hardware/motor_store.c'),(Join-Path $project 'hardware/tests/test_motor_store.c'))},
    @{Name='motor-protocol-input'; Defines=@('MOTOR_PROTOCOL_HOST_TEST','MOTOR_STORE_HOST_TEST','ZDT_X42S_HOST_TEST'); Sources=@((Join-Path $project 'motor_test_protocol.c'),(Join-Path $project 'hardware/motion.c'),(Join-Path $project 'hardware/line_track.c'),(Join-Path $project 'hardware/motor_store.c'),(Join-Path $project 'hardware/ball_balance.c'),(Join-Path $project 'hardware/zdt_x42s.c'),(Join-Path $project 'hardware/tests/test_motor_protocol_input.c'))},
    @{Name='motor-heading'; Defines=@('MOTOR_HEADING_HOST_TEST'); Sources=@((Join-Path $project 'hardware/motor.c'),(Join-Path $project 'hardware/motion.c'),(Join-Path $project 'hardware/line_track.c'),(Join-Path $project 'hardware/tests/test_motor_heading.c'))},
    @{Name='motor-dz-probe'; Defines=@('MOTOR_DZ_PROBE_HOST_TEST'); Sources=@((Join-Path $project 'hardware/motor.c'),(Join-Path $project 'hardware/motion.c'),(Join-Path $project 'hardware/line_track.c'),(Join-Path $project 'hardware/tests/test_motor_dz_probe.c'))},
    @{Name='motor-step-id'; Defines=@('MOTOR_STEP_ID_HOST_TEST'); Sources=@((Join-Path $project 'hardware/motor.c'),(Join-Path $project 'hardware/motion.c'),(Join-Path $project 'hardware/line_track.c'),(Join-Path $project 'hardware/tests/test_motor_step_id.c'))},
    @{Name='motor-turn-probe'; Defines=@('MOTOR_TURN_PROBE_HOST_TEST'); Sources=@((Join-Path $project 'hardware/motor.c'),(Join-Path $project 'hardware/motion.c'),(Join-Path $project 'hardware/line_track.c'),(Join-Path $project 'hardware/tests/test_motor_turn_probe.c'))},
    @{Name='line-track'; Defines=@('LINE_TRACK_HOST_TEST'); Sources=@((Join-Path $project 'hardware/line_track.c'),(Join-Path $project 'hardware/tests/test_line_track.c'))},
    @{Name='encoder'; Defines=@('ENCODER_HOST_TEST'); Sources=@((Join-Path $project 'hardware/encoder.c'),(Join-Path $project 'hardware/tests/test_encoder.c'))},
    @{Name='motion'; Defines=@('MOTION_HOST_TEST'); Sources=@((Join-Path $project 'hardware/motion.c'),(Join-Path $project 'hardware/line_track.c'),(Join-Path $project 'hardware/tests/test_motion.c'))},
    @{Name='board-keys'; Defines=@('BOARD_KEYS_HOST_TEST'); Sources=@((Join-Path $project 'hardware/board_keys.c'),(Join-Path $project 'hardware/tests/test_board_keys.c'))},
    @{Name='board-indicator'; Defines=@('BOARD_INDICATOR_HOST_TEST'); Sources=@((Join-Path $project 'hardware/board_indicator.c'),(Join-Path $project 'hardware/tests/test_board_indicator.c'))},
    @{Name='zdt-x42s'; Defines=@('ZDT_X42S_HOST_TEST'); Sources=@((Join-Path $project 'hardware/zdt_x42s.c'),(Join-Path $project 'hardware/tests/test_zdt_x42s.c'))},
    @{Name='vision-uart'; Defines=@('VISION_UART_HOST_TEST'); Sources=@((Join-Path $project 'hardware/vision_uart.c'),(Join-Path $project 'hardware/tests/test_vision_uart.c'))},
    @{Name='ball-balance'; Defines=@('BALL_BALANCE_HOST_TEST'); Sources=@((Join-Path $project 'hardware/ball_balance.c'),(Join-Path $project 'hardware/tests/test_ball_balance.c'))},
    @{Name='h24-mission'; Defines=@('H24_MISSION_HOST_TEST'); Sources=@((Join-Path $project 'hardware/h24_mission.c'),(Join-Path $project 'hardware/tests/test_h24_mission.c'))},
    @{Name='oled-ssd1306'; Defines=@('OLED_SSD1306_HOST_TEST'); Sources=@((Join-Path $project 'hardware/oled_ssd1306.c'),(Join-Path $project 'hardware/tests/test_oled_ssd1306.c'))}
)
foreach ($test in $tests) {
    $args = @('-std=c11','-Wall','-Wextra','-Wshadow','-Werror','-I',$base,'-I',$project,'-I',(Join-Path $project 'hardware'),'-I',(Join-Path $project 'hardware/tests'))
    foreach ($define in $test.Defines) { $args += "-D$define" }
    foreach ($source in $test.Sources) {
        if ([System.IO.Path]::IsPathRooted($source)) { $args += $source }
        else { $args += (Join-Path $base $source) }
    }
    $exe = Join-Path $env:TEMP ('mspm0_tmx_' + $test.Name + '_test.exe')
    & gcc @args -lm -o $exe
    if ($LASTEXITCODE -ne 0) { throw "Compile failed: $($test.Name)" }
    & $exe
    if ($LASTEXITCODE -ne 0) { throw "Test failed: $($test.Name)" }
}
