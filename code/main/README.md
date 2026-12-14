# ESP32 room monitor

## Build

Target ESP32 DevKit V1 with Arduino-ESP32 3.3.5, ESP32Servo 6.0.0 and
PubSubClient 2.8.0. Add the Espressif board manager index before installing
the core. Run from the repository root.

```sh
arduino-cli core update-index --additional-urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli core install esp32:esp32@3.3.5 --additional-urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli lib install ESP32Servo@6.0.0 PubSubClient@2.8.0
arduino-cli compile --fqbn esp32:esp32:esp32 code/main
```

Copy `config.example.h` to `config.local.h` in this folder before flashing.
Set the Wi-Fi credentials, broker hostname and port. The example compiles
without credentials and leaves networking disabled. Keep local credentials
and compiled firmware out of Git. The default relay is active LOW, matching
the original sketch. Check the module before changing RELAY_ACTIVE_LOW.

For an authenticated broker, set MQTT_USER and MQTT_PASSWORD in the local
header. The default transport is plain TCP for a private demo network.
For TLS define MQTT_CA_CERT as a PEM string macro in the same header and
use the broker's certificate hostname and TLS port. Check certificate and
time requirements on the deployed network.

## MQTT contract

Use a single board per topic namespace. Client IDs vary with the MAC address
but topics are shared. Send exact, non-retained command strings. Clear old
retained commands on the broker before deployment to avoid replay on startup.

| Topic | From | Payload | Retained |
|---|---|---|---|
| esp32/radar | ESP32 | JSON with scan_id and objects containing angle (degrees) and distance (cm) | No |
| esp32/mq135 | ESP32 | JSON with value (raw ADC, sampled every 2 s) | No |
| esp32/relay/cmd | Dashboard via backend | ON or OFF | No |
| esp32/relay/state | ESP32 | ON or OFF | Yes |
| esp32/buzzer/cmd | Dashboard via backend | ON or OFF | No |
| esp32/buzzer/state | ESP32 | ON or OFF | Yes |
| esp32/relay/status | ESP32 or broker will | online or offline for the whole board | Yes |

Use state messages as software acknowledgments. There is no independent
physical feedback. Do not feed state messages back into command topics.
Both telemetry messages include boot_id (random hex per boot) and age_ms
(elapsed time from sampling or sweep completion to serialization). A scan ID
restarts after reboot. One sweep can have several points for a single object.

The network task consumes the latest sample of each kind. Samples can be
skipped during congestion or outages. Reconnection discards pending samples.
The device does not provide a durable offline history. On the backend, store
the receive timestamp and use unique database keys. Subtract age_ms for
approximate capture time, allowing for network latency.

ID3 runs locally. The LED stays lit for five seconds after the last loud
sample. ID6–ID9 and the web UI belong to Node-RED and are outside this sketch.

## Host regression tests

From the repository root with a C++17 compiler, run the following commands
in a temporary build directory of your choice by adjusting the output path.

```sh
g++ -std=c++17 -Wall -Wextra -Werror -Itests/firmware/fakes tests/firmware/test.cpp -o firmware-test
./firmware-test
```

The fakes simulate GPIO, time, queues and MQTT synchronously. They do not
validate real timing, FreeRTOS scheduling, driver behavior or broker delivery.
On the board, verify relay polarity, servo and buzzer PWM together, the LED
during broker downtime, state recovery and sensor thresholds. Use 115200 baud.
