$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
Push-Location $root
try {
    New-Item -ItemType Directory -Force .pio | Out-Null
    # Driving Maneuvers v3: engine, arbiter, codec and outbox (host, no FreeRTOS).
    $engine = @('src/driving/config.cpp', 'src/driving/signal_bank.cpp', 'src/driving/detector.cpp',
        'src/driving/aggregator.cpp', 'src/driving/engine.cpp', 'src/driving/codec.cpp', 'src/driving/outbox.cpp',
        'lib/TelemetryProto/src/driving_v3.pb.c', 'lib/nanopb/pb_common.c', 'lib/nanopb/pb_encode.c', 'lib/nanopb/pb_decode.c')
    & g++ -std=c++11 -Wall -Wextra -Werror -O1 -I include -I lib/nanopb -I lib/TelemetryProto/src test/driving_engine_test.cpp @engine -o .pio/driving_engine_test.exe
    if ($LASTEXITCODE -ne 0) { throw 'Driving v3 engine compilation failed' }
    & .pio/driving_engine_test.exe
    if ($LASTEXITCODE -ne 0) { throw 'Driving v3 engine tests failed' }
    & g++ -std=c++11 -Wall -Wextra -Werror -pthread -I test/host -I include -I lib/nanopb -I lib/TelemetryProto/src test/driving_queue_test.cpp src/mqtt_publisher.cpp src/mqtt_config.cpp src/status_led_service.cpp lib/TelemetryProto/src/telemetry.pb.c lib/TelemetryProto/src/mobile_network.pb.c lib/TelemetryProto/src/device_health.pb.c lib/nanopb/pb_common.c lib/nanopb/pb_encode.c -o .pio/driving_queue_test.exe
    if ($LASTEXITCODE -ne 0) { throw 'Driving RAM queue compilation failed' }
    & .pio/driving_queue_test.exe
    if ($LASTEXITCODE -ne 0) { throw 'Driving RAM queue tests failed' }
} finally {
    Pop-Location
}
