$ErrorActionPreference = 'Stop'
$projectDir = Split-Path -Parent $PSScriptRoot
Push-Location $projectDir
try {
    New-Item -ItemType Directory -Force -Path .pio | Out-Null
    $neoPixelDir = Join-Path $projectDir '.pio/libdeps/esp32-s3-devkitc-1/Adafruit NeoPixel'
    if (-not (Test-Path -LiteralPath (Join-Path $neoPixelDir 'Adafruit_NeoPixel.cpp'))) {
        throw 'Adafruit NeoPixel non installato: eseguire prima platformio run.'
    }
    # Compile the real dependency. Host tests inspect its transmit buffer, not a mock packing algorithm.
    & g++ -std=c++11 -Wall -Wextra -Wno-unused-variable -Wno-unused-parameter -DARDUINO=10812 -DESP32 -I test/led_host -I $neoPixelDir -c (Join-Path $neoPixelDir 'Adafruit_NeoPixel.cpp') -o .pio/led_neopixel_host.o
    if ($LASTEXITCODE -ne 0) { throw 'Compilazione NeoPixel host fallita' }
    & g++ -std=c++11 -Wall -Wextra -Werror -DARDUINO=10812 -DESP32 -I test/led_host -I include -I $neoPixelDir test/status_led_driver_test.cpp .pio/led_neopixel_host.o -o .pio/status_led_driver_test.exe
    if ($LASTEXITCODE -ne 0) { throw 'Compilazione test driver LED fallita' }
    & .pio/status_led_driver_test.exe
    if ($LASTEXITCODE -ne 0) { throw 'Test driver LED fallito' }
    foreach ($colorTest in 0, 1) {
        & g++ -std=c++11 -Wall -Wextra -Werror -DARDUINO=10812 -DESP32 "-DSTATUS_LED_COLOR_TEST=$colorTest" -I test/led_host -I test/host -I include -I $neoPixelDir -c src/status_led_driver.cpp -o ".pio/led_driver_host_$colorTest.o"
        if ($LASTEXITCODE -ne 0) { throw "Compilazione driver LED fallita (COLOR_TEST=$colorTest)" }
    }
    & g++ -std=c++11 -Wall -Wextra -Werror -pthread -I test/host -I include -I lib/nanopb -I lib/TelemetryProto/src test/status_led_service_test.cpp src/status_led_service.cpp -o .pio/status_led_service_test.exe
    if ($LASTEXITCODE -ne 0) { throw 'Compilazione test servizio LED fallita' }
    & .pio/status_led_service_test.exe
    if ($LASTEXITCODE -ne 0) { throw 'Test servizio LED fallito' }
} finally {
    Pop-Location
}
