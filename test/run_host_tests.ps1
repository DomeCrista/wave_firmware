$ErrorActionPreference = 'Stop'
$projectDir = Split-Path -Parent $PSScriptRoot
Push-Location $projectDir
try {
    & (Join-Path $PSScriptRoot 'run_driving_tests.ps1')
    & (Join-Path $PSScriptRoot 'run_can_tests.ps1')
    New-Item -ItemType Directory -Force -Path .pio | Out-Null
    & g++ -std=c++11 -Wall -Wextra -Werror -pthread -DHOST_LOG_CAPTURE -DHOST_LOG_CAPTURE_FORMATTED -I test/host -I include -I lib/nanopb -I lib/TelemetryProto/src test/mqtt_queue_psram_test.cpp src/mqtt_publisher.cpp src/mqtt_config.cpp src/status_led_service.cpp lib/TelemetryProto/src/telemetry.pb.c lib/TelemetryProto/src/mobile_network.pb.c lib/TelemetryProto/src/device_health.pb.c lib/nanopb/pb_encode.c lib/nanopb/pb_decode.c lib/nanopb/pb_common.c -o .pio/mqtt_queue_psram_test.exe
    if ($LASTEXITCODE -ne 0) { throw 'Compilazione test queue PSRAM fallita' }
    & .pio/mqtt_queue_psram_test.exe
    if ($LASTEXITCODE -ne 0) { throw 'Test queue PSRAM fallito' }
    & g++ -std=c++11 -Wall -Wextra -Werror -I include test/manual_protocol_test.cpp -o .pio/protocol_test.exe
    if ($LASTEXITCODE -ne 0) { throw 'Compilazione del test del protocollo fallita' }
    & .pio/protocol_test.exe
    if ($LASTEXITCODE -ne 0) { throw 'Test del protocollo fallito' }
    & (Join-Path $PSScriptRoot 'run_status_led_tests.ps1')
    & g++ -std=c++11 -Wall -Wextra -Werror -DHOST_LOG_CAPTURE -DHOST_LOG_CAPTURE_FORMATTED -I test/host -I include -I lib/nanopb -I lib/TelemetryProto/src test/qcrdy_storm_test.cpp src/diagnostic_logger.cpp src/modem_manager.cpp src/gnss_service.cpp src/gnss_time.cpp src/i2c_diagnostics.cpp src/mqtt_config.cpp src/mqtt_publisher.cpp src/mqtt_service.cpp src/status_led_service.cpp lib/TelemetryProto/src/telemetry.pb.c lib/TelemetryProto/src/mobile_network.pb.c lib/TelemetryProto/src/device_health.pb.c lib/nanopb/pb_encode.c lib/nanopb/pb_decode.c lib/nanopb/pb_common.c -o .pio/qcrdy_storm_test.exe
    if ($LASTEXITCODE -ne 0) { throw 'Compilazione test QCRDY storm fallita' }
    & .pio/qcrdy_storm_test.exe
    if ($LASTEXITCODE -ne 0) { throw 'Test QCRDY storm fallito' }
    foreach ($debugLogs in 0, 1) {
        foreach ($suite in 'modem_manager_test', 'modem_robustness_test', 'modem_startup_test', 'mobile_network_test') {
            $source = Join-Path test ($suite + '.cpp')
            $binary = Join-Path $projectDir ('.pio/{0}_debug{1}.exe' -f $suite, $debugLogs)
            Write-Host "$suite (APP_DEBUG_LOGS=$debugLogs)"
            & g++ -std=c++11 -Wall -Wextra -Werror "-DAPP_DEBUG_LOGS=$debugLogs" -I test/host -I include -I lib/nanopb -I lib/TelemetryProto/src $source src/modem_manager.cpp src/gnss_service.cpp src/gnss_time.cpp src/i2c_diagnostics.cpp src/mqtt_config.cpp src/mqtt_publisher.cpp src/mqtt_service.cpp src/status_led_service.cpp lib/TelemetryProto/src/telemetry.pb.c lib/TelemetryProto/src/mobile_network.pb.c lib/TelemetryProto/src/device_health.pb.c lib/nanopb/pb_encode.c lib/nanopb/pb_decode.c lib/nanopb/pb_common.c -o $binary
            if ($LASTEXITCODE -ne 0) { throw "Compilazione di $suite fallita (Debug=$debugLogs)" }
            & $binary
            if ($LASTEXITCODE -ne 0) { throw "$suite fallito (Debug=$debugLogs)" }
        }
    }
    foreach ($i2cEnabled in 0, 1) {
        $i2cBinary = Join-Path $projectDir ('.pio/i2c_diagnostics_test_{0}.exe' -f $i2cEnabled)
        & g++ -std=c++11 -Wall -Wextra -Werror "-DI2C_DIAG_ENABLED=$i2cEnabled" -DHOST_LOG_CAPTURE -I test/host -I include test/i2c_diagnostics_test.cpp src/i2c_diagnostics.cpp -o $i2cBinary
        if ($LASTEXITCODE -ne 0) { throw 'Compilazione test I2C fallita' }
        & $i2cBinary
        if ($LASTEXITCODE -ne 0) { throw 'Test I2C fallito' }
    }
    & g++ -std=c++11 -Wall -Wextra -Werror -DI2C_DIAG_ENABLED=1 -DBOARD_STATUS_LED_PIN=15 -DHOST_LOG_CAPTURE -I test/host -I include test/i2c_diagnostics_test.cpp src/i2c_diagnostics.cpp -o .pio/i2c_conflict_test.exe
    if ($LASTEXITCODE -ne 0) { throw 'Compilazione test conflitto GPIO fallita' }
    & .pio/i2c_conflict_test.exe
    if ($LASTEXITCODE -ne 0) { throw 'Test conflitto GPIO fallito' }
    & g++ -std=c++11 -Wall -Wextra -Werror -pthread -DHOST_LOG_CAPTURE -I test/host -I include -I lib/nanopb -I lib/TelemetryProto/src test/gnss_service_test.cpp src/gnss_service.cpp src/gnss_time.cpp src/telemetry_gnss.cpp lib/TelemetryProto/src/telemetry.pb.c lib/TelemetryProto/src/mobile_network.pb.c lib/TelemetryProto/src/device_health.pb.c lib/nanopb/pb_encode.c lib/nanopb/pb_decode.c lib/nanopb/pb_common.c -o .pio/gnss_service_test.exe
    if ($LASTEXITCODE -ne 0) { throw 'Compilazione GNSS fallita' }
    & .pio/gnss_service_test.exe
    if ($LASTEXITCODE -ne 0) { throw 'Test GNSS falliti' }
    & g++ -std=c++11 -Wall -Wextra -Werror -pthread -DHOST_LOG_CAPTURE -DHOST_LOG_CAPTURE_FORMATTED -I test/host -I include -I lib/nanopb -I lib/TelemetryProto/src test/mqtt_service_test.cpp src/modem_manager.cpp src/gnss_service.cpp src/gnss_time.cpp src/i2c_diagnostics.cpp src/mqtt_config.cpp src/mqtt_publisher.cpp src/mqtt_service.cpp src/status_led_service.cpp lib/TelemetryProto/src/telemetry.pb.c lib/TelemetryProto/src/mobile_network.pb.c lib/TelemetryProto/src/device_health.pb.c lib/nanopb/pb_encode.c lib/nanopb/pb_decode.c lib/nanopb/pb_common.c -o .pio/mqtt_service_test.exe
    if ($LASTEXITCODE -ne 0) { throw 'Compilazione MQTT fallita' }
    & .pio/mqtt_service_test.exe
    if ($LASTEXITCODE -ne 0) { throw 'Test MQTT falliti' }
    foreach ($logLevel in 0, 1, 2) {
        $binary = Join-Path $projectDir ('.pio/diagnostic_logger_test_{0}.exe' -f $logLevel)
        & g++ -std=c++11 -Wall -Wextra -Werror -pthread "-DAPP_LOG_LEVEL=$logLevel" -DHOST_LOG_CAPTURE -DHOST_LOG_CAPTURE_FORMATTED -I test/host -I include -I lib/nanopb -I lib/TelemetryProto/src test/diagnostic_logger_test.cpp src/diagnostic_logger.cpp src/gnss_service.cpp src/gnss_time.cpp src/mqtt_config.cpp src/mqtt_service.cpp src/status_led_service.cpp src/mqtt_publisher.cpp lib/TelemetryProto/src/telemetry.pb.c lib/TelemetryProto/src/mobile_network.pb.c lib/TelemetryProto/src/device_health.pb.c lib/nanopb/pb_encode.c lib/nanopb/pb_decode.c lib/nanopb/pb_common.c -o $binary
        if ($LASTEXITCODE -ne 0) { throw "Compilazione diagnostics fallita (level=$logLevel)" }
        & $binary
        if ($LASTEXITCODE -ne 0) { throw "Diagnostics falliti (level=$logLevel)" }
    }
    & python -B test/test_driving_partitions.py
    if ($LASTEXITCODE -ne 0) { throw 'Original partition layout validation failed' }
    & python -B test/test_loop_stack_budget.py
    if ($LASTEXITCODE -ne 0) { throw 'Target loop stack frame regression' }
} finally {
    Pop-Location
}
