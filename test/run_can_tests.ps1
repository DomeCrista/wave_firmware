$ErrorActionPreference = 'Stop'
$projectDir = Split-Path -Parent $PSScriptRoot
Push-Location $projectDir
try {
    New-Item -ItemType Directory -Force -Path .pio | Out-Null
    foreach ($tickMs in 1, 10) {
    foreach ($interrupt in 0, 1) {
        foreach ($level in 0, 1) {
            $binary = ".pio/can_test_tick${tickMs}_int${interrupt}_log${level}.exe"
            & g++ -std=c++11 -Wall -Wextra -Werror -pthread "-DHOST_CAN_TICK_MS=$tickMs" "-DCAN_USE_INTERRUPT=$interrupt" "-DAPP_LOG_LEVEL=$level" "-DCAN_RX_LOG_FRAMES=$level" -DHOST_LOG_CAPTURE -DHOST_LOG_CAPTURE_FORMATTED -I test/can_host -I test/host -I include test/mcp2515_service_test.cpp src/can_raw_store.cpp -o $binary
            if ($LASTEXITCODE -ne 0) { throw 'Compilazione test CAN fallita' }
            & $binary
            if ($LASTEXITCODE -ne 0) { throw 'Test CAN fallito' }
        }
    }
    }
    # A second pin proves that matrix reads/masks/diagnostics follow the config,
    # instead of merely replacing scattered GPIO8 literals with GPIO9 literals.
    & g++ -std=c++11 -Wall -Wextra -Werror -pthread -DWAVECAR_CAN_INT_GPIO=GPIO_NUM_10 -DHOST_CAN_TICK_MS=1 -DCAN_USE_INTERRUPT=1 -DAPP_LOG_LEVEL=1 -DCAN_RX_LOG_FRAMES=1 -DHOST_LOG_CAPTURE -DHOST_LOG_CAPTURE_FORMATTED -I test/can_host -I test/host -I include test/mcp2515_service_test.cpp src/can_raw_store.cpp -o .pio/can_pin_override.exe
    if ($LASTEXITCODE -ne 0) { throw 'Compilazione pin INT configurabile fallita' }
    & .pio/can_pin_override.exe
    if ($LASTEXITCODE -ne 0) { throw 'Test pin INT configurabile fallito' }
    & g++ -std=c++11 -Wall -Wextra -Werror -pthread -DWAVECAR_CAN_INT_DIAGNOSTIC=1 -DHOST_CAN_INT_DIAGNOSTIC -I test/can_int_host -I test/can_host -I test/host -I include test/can_int_diagnostic_test.cpp -o .pio/can_int_diagnostic_test.exe
    if ($LASTEXITCODE -ne 0) { throw 'Compilazione diagnostica isolata CAN INT fallita' }
    & .pio/can_int_diagnostic_test.exe
    if ($LASTEXITCODE -ne 0) { throw 'Test diagnostica isolata CAN INT fallito' }
    foreach ($capacity in 2304, 32) {
        $buckets = if ($capacity -eq 32) { 64 } else { 8192 }
        & g++ -std=c++11 -Wall -Wextra -Werror -pthread "-DCAN_RAW_CAPACITY=$capacity" "-DCAN_RAW_HASH_BUCKETS=$buckets" -DHOST_LOG_CAPTURE -DHOST_LOG_CAPTURE_FORMATTED -I test/host -I include -I lib/nanopb -I lib/TelemetryProto/src test/can_telemetry_test.cpp src/can_raw_store.cpp src/telemetry_can.cpp src/telemetry_gnss.cpp src/gnss_service.cpp src/gnss_time.cpp src/mqtt_publisher.cpp src/mqtt_config.cpp src/status_led_service.cpp lib/TelemetryProto/src/telemetry.pb.c lib/TelemetryProto/src/mobile_network.pb.c lib/TelemetryProto/src/device_health.pb.c lib/nanopb/pb_encode.c lib/nanopb/pb_decode.c lib/nanopb/pb_common.c -o .pio/can_telemetry_test.exe
        if ($LASTEXITCODE -ne 0) { throw 'Compilazione test CAN telemetry fallita' }
        & .pio/can_telemetry_test.exe
        if ($LASTEXITCODE -ne 0) { throw 'Test CAN telemetry fallito' }
    }
} finally {
    Pop-Location
}
