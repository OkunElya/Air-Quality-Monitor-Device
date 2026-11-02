# Firmware

Build with `pio run -e esp32dev`; upload with `pio run -e esp32dev -t upload`.
The Espressif platform and direct external libraries are pinned to tested
versions in `platformio.ini`. FastLED is not required by this firmware.
The serial monitor runs at 115200 baud. Pin assignments and timing constants
are in `src/config.h`.
`SCD_ALTITUDE_METERS` defaults to `-1`, preserving the SCD30's stored altitude.
Set it to a known altitude in meters (0–65535) to update compensation at boot.
The compiler rejects other values. BMP pressure is no longer used to guess
altitude, because weather can change that estimate without moving the device.
Sensor initialization operations retry up to three times. A persistent failure
stays visible on the OLED for 30 seconds while the task yields, then the device
reboots to retry initialization. It recovers automatically once wiring or power
is restored.

## Modules

| File | Responsibility |
| --- | --- |
| `main.cpp` | Initialize modules and run their update functions |
| `config.h` | Pins, sensor settings, display timeout, and BLE UUIDs |
| `sensors.h` / `sensors.cpp` | BMP180, SCD30, and PMSA003 initialization and polling |
| `display_handling.hpp` / `display_handling.cpp` | OLED screens, navigation, and local calibration wizard |
| `button.hpp` / `button.cpp` | Three buttons, timer-based debounce, and queued press durations |
| `bluetooth_handling.hpp` / `bluetooth_handling.cpp` | Environmental sensing service and authenticated control service |
| `hmac.hpp` / `hmac.cpp` | Reusable HMAC-SHA256 context, salt generation, and verification |
| `control_protocol.h` | Command decoding and argument validation |
| `calibration_flow.h` | Nonblocking local calibration state machine |
| `ble_encoding.h` | Standard temperature and humidity byte encoding |
| `sensor_health.h` / `sensor_validation.h` | Sample freshness and shared calibration limits |

Button debounce and HMAC signing are adapted from
[Hardly-Working](https://github.com/OkunElya/Hardly-Working/tree/0910145381b08fea481a1fbfb828af579e7299dd/code/src).
Each button restarts its one-shot debounce timer on every edge. Timer callbacks
queue completed press durations; display and sensor operations run in the main
loop. Each button can buffer eight completed presses. A button held at startup
must be released before it can produce an event.

The HMAC port preserves the reference's payload-first wire format, streams the
payload and salt without a packet-sized allocation, checks crypto errors, and
compares every signature byte. Successful verification rotates the salt to
reject replayed packets. Unlike the reference's BLE parser, this parser reads
the payload from the start of the packet and updates the salt characteristic.

## Local controls

* Up: previous screen; hold longer than one second and release to open calibration.
* Down: next screen.
* Center: home screen; hold at least one second and release to toggle always-on display.
* In calibration: Up/Down select an item, Center selects, and holding Center
  longer than three seconds exits. The force-calibration wizard retains its
  digit entry and a 120-second stabilization countdown. It advances one step per
  main-loop tick, so sensor polling and BLE updates continue in every phase.
  Hold Center while entering the final digit to submit. References outside
  400–2000 ppm are rejected before the countdown.

All three buttons wake the display. Without always-on mode, it turns off after
15 seconds of inactivity. Display settings reset on reboot.

## Enable authenticated BLE controls

1. Copy `src/secrets.example.h` to `src/secrets.h`.
2. Set `BLE_SECRET_KEY` to a private random string shared with your client.
   For example, generate one with `python3 -c 'import secrets; print(secrets.token_hex(32))'`.
3. Build and flash the firmware. `src/secrets.h` is ignored by Git.

An absent or empty key disables remote controls. Sensor reads and physical
buttons remain available. There is no public default key or option to accept
unsigned control writes.

## BLE protocol

The existing environmental sensing service (`181A`) and sensor characteristic
UUIDs are retained. Temperature (`2A6E`) and humidity (`2A6F`) use two-byte
little-endian hundredths, signed for temperature and unsigned for humidity.
Invalid readings use their standard unknown values (`0x8000` and `0xFFFF`).
All exposed sensor characteristics support subscriptions through a `2902`
descriptor and notify subscribed clients at the ten-second update interval.
The environmental service also exposes read/notify sensor status at
`b0d539a2-d598-4b47-bf4b-1076940e6180`: one byte, with bits 0/1/2 indicating a
fresh BMP/SCD/PMS sample. No samples are valid at boot. A failed read clears its
bit immediately; samples also expire after 6/45/30 seconds, respectively.
The OLED shows `--` or `unavailable` for invalid data. BLE temperature, humidity,
CO2, and pressure use unknown sentinels when invalid. Legacy BMP temperature and
particle characteristics retain their last published values without further
notifications until recovery; clients must consult sensor status when reading
them. Status changes reach BLE clients at the next ten-second update.
Discover the separate control service after
connecting to **Air Quality Monitor**:

| Item | UUID | Properties |
| --- | --- | --- |
| Control service | `b0d539a0-d598-4b47-bf4b-1076940e6180` | Service |
| Salt | `8e87024a-52fd-4d54-9891-27b248a6a0d8` | Read, notify |
| Command/result | `b0d539a1-d598-4b47-bf4b-1076940e6180` | Read, write, notify |

Negotiate an ATT MTU of at least 38 so a command fits in a single write.
The server configures a local MTU of 64; controls stay disabled if this fails.
Subscribe to command results before sending a command. Salt notifications also
require an MTU large enough for 32 bytes; long reads can retrieve the salt.

Read the current 32-byte salt and build a binary packet:

```text
payload || HMAC-SHA256(key, payload || salt)
```

The signature is 32 raw bytes, not hex or Base64. The key is the UTF-8 encoding
of the exact string configured in `BLE_SECRET_KEY`; a generated hex string is
used as text, not decoded into bytes. For example:

```python
import hashlib
import hmac

# key: configured secret encoded as UTF-8
# salt: 32 bytes read from the salt characteristic
payload = bytes([1, 1])  # Enable always-on display
packet = payload + hmac.new(key, payload + salt, hashlib.sha256).digest()
# Write packet to the command characteristic with a write response.
```

| Opcode | Payload bytes | Action |
| --- | --- | --- |
| `1` | `01 enabled` | Always-on display; enabled is `0` or `1` |
| `2` | `02 enabled` | SCD30 automatic self-calibration; enabled is `0` or `1` |
| `3` | `03 ppm_low ppm_high` | Force SCD30 calibration to 400–2000 ppm, unsigned little-endian |
| `4` | `04 screen` | Select home (`0`), BMP/SCD (`1`), or particles (`2`) and wake the display |

For example, a 420 ppm reference is payload `03 a4 01`. Forced calibration is
applied immediately when processed: use it only after the running sensor has
stabilized in a known reference atmosphere. Boot still includes the existing
SCD30 warmup. Remote controls return Busy while the local calibration wizard
is active, including during its countdown.

Command results are two bytes: `[opcode, result]`. A BLE write acknowledgement
only confirms transport; wait for the application result before sending the
next command. Results can also be read from the characteristic.

| Result | Meaning |
| --- | --- |
| `0` | Applied successfully |
| `1` | Unknown opcode, invalid argument, or wrong packet length |
| `2` | HMAC authentication failed, including replay |
| `3` | Busy: command queue full or local calibration active; retry with a fresh salt |
| `4` | Sensor rejected the operation or an I²C operation failed |
| `5` | Controls disabled because no key is configured or initialization failed |

The salt rotates after successful authentication, including when a subsequent
queue or device operation fails. Read the latest salt before every request;
send one request at a time. Malformed and unauthenticated packets do not
rotate it. Only authenticated, validated commands enter the four-item queue;
the main loop performs all sensor and display changes.

## Tests

```sh
python3 tests/run_native.py
pio run -e esp32dev
```

Native tests need a C++11 compiler, Python 3, a native Mbed TLS 2.x
`libmbedcrypto` library, and the Mbed TLS headers installed with the ESP32
Arduino PlatformIO framework. `MBEDTLS_INCLUDE_DIR` can point to a separate
Mbed TLS 2.x include directory; `CXX` selects the compiler.

The tests compile the production button, HMAC, and sensor sources, and exercise
the production calibration state machine and BLE encoding helpers. Sensor tests
inject initialization and read failures and check retry backoff, freshness,
expiry, and recovery. Calibration tests cover timing across rollover, single
application, cancellation, and valid/invalid reference boundaries. Encoding
tests cover rounding, negative temperatures, range limits, and unknown values.
Button GPIO,
interrupts, timers, and queues are simulated. HMAC tests use the real host
Mbed TLS library with independently generated packet fixtures and a simulated
RNG, plus an injected crypto failure. They cover bounce, startup-held buttons,
queued clicks, long presses, timer rollover, malformed packets, modified
signatures, replay, and every 16-bit calibration argument.

These checks do not exercise a physical OLED, sensors, button timing under
interrupt contention, or a live BLE connection.
