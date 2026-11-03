# AirMon Home Assistant setup and AQI card

This component uses built-in MQTT/template entities and built-in dashboard
cards. It requires Home Assistant 2026.10 or newer and its MQTT integration;
there are no HACS dependencies. Existing AirMon MQTT sensors can remain installed.

## General BLE–MQTT setup

AirMon readings reach Home Assistant through
[BLE-MQTT-Proxy](https://github.com/OkunElya/BLE-MQTT-Proxy):

```text
AirMon → Bluetooth → BLE-MQTT Proxy → MQTT broker → Home Assistant
```

1. Follow the proxy repository's
   [Quick Start](https://github.com/OkunElya/BLE-MQTT-Proxy#quick-start) and
   [installation and configuration guide](https://github.com/OkunElya/BLE-MQTT-Proxy/blob/main/DOCUMENTATION.md#installation--setup)
   to install it on a host with Bluetooth access and configure its MQTT broker
   connection. Configure Home Assistant's MQTT integration to use the same broker.
2. Use [BLE-MQTT-proxy-conf.json](BLE-MQTT-proxy-conf.json) as the AirMon proxy
   configuration. Copy it to the proxy's `config.json`, set
   `devices.AQMon1.address` to your AirMon's Bluetooth address, and add your
   `mqtt.serverAddress`, `mqtt.username`, and `mqtt.password` as needed. If the
   proxy already serves other devices, merge the AirMon device and MQTT topic
   entries into its existing configuration. Restart the proxy after saving.
3. Confirm the broker receives `sensors/airQuality/data` messages containing
   `SensorStatus`, `PM2_5`, and `PM10_0`. Connection changes publish to
   `sensors/airQuality/status/AQMon1`. Keep these topic names and the `AQMon1`
   device key consistent with the supplied Home Assistant packages.
4. Copy [mqtt-sensors.yaml](mqtt-sensors.yaml) to
   `/config/airquality/mqtt-sensors.yaml` for the general AirMon sensor entities.
   Include it as the `airquality` package shown below. The AQI package and card
   add hourly calculations and a dashboard component to this setup.

| File in this directory | Where it is used |
| --- | --- |
| [BLE-MQTT-proxy-conf.json](BLE-MQTT-proxy-conf.json) | BLE–MQTT proxy device and topic configuration |
| [mqtt-sensors.yaml](mqtt-sensors.yaml) | Home Assistant package for the 14 environmental readings |
| [airmon-aqi-package.yaml](airmon-aqi-package.yaml) | Home Assistant package for AQI calculations and health-aware PM readings |
| [airmon-aqi-card.yaml](airmon-aqi-card.yaml) | One card for an existing dashboard section |

## Install the calculation package

1. Deploy `BLE-MQTT-proxy-conf.json` from this directory to your BLE–MQTT proxy and
   restart the proxy. The new `SensorStatus` field carries the firmware health
   bits; bit 2 marks a valid PMS sample. AirMon data now publishes every five
   seconds while connected, independently of CO₂ changes. Existing firmware
   already exposes this characteristic; no firmware changes are required.
2. Copy `airmon-aqi-package.yaml` beside your existing AirMon MQTT package:

   ```text
   /config/airquality/mqtt-sensors.yaml
   /config/airquality/airmon-aqi-package.yaml
   ```

3. Add a package entry to your existing `configuration.yaml` mapping:

   ```yaml
   homeassistant:
     packages:
       airquality: !include airquality/mqtt-sensors.yaml
       airquality_aqi: !include airquality/airmon-aqi-package.yaml
   ```

   Merge this with the existing `homeassistant:` key. If you already use
   `!include_dir_named packages`, put the AQI package in that directory instead.
4. Run Home Assistant's configuration check, then restart Home Assistant.

The package creates these predictable entity IDs on first installation:

| Entity | Purpose |
| --- | --- |
| `sensor.airmon_european_aqi` | Category and completed-hour detail |
| `sensor.airmon_european_aqi_level` | Internal category rank 1–6 for the gauge |
| `sensor.airmon_aqi_live_pm25` / `sensor.airmon_aqi_live_pm10` | Valid live PM values |
| `sensor.airmon_aqi_hourly_pm25` / `sensor.airmon_aqi_hourly_pm10` | Qualified completed-hour means |
| `binary_sensor.airmon_aqi_pms_valid` | Current particle sensor health |
| `sensor.airmon_aqi_accumulator` | Restored integrals and coverage bookkeeping |

Keep these entity IDs unchanged or update every reference in the package and
card. A conflicting existing entity ID may cause Home Assistant to append a
suffix; check Developer Tools → States if an entity cannot be found. You can
assign the AirMon device and the new helper entities to your existing HA area
in Settings → Devices & services. Dashboard placement is independent of area
assignment.

## Add the card to an existing area or section

For a UI-managed dashboard, edit the existing dashboard section, choose **Add
card → Manual**, and paste the complete contents of `airmon-aqi-card.yaml`.
Do not paste the backend package there. UI-managed dashboard editors do not
process filesystem `!include` directives.

For a YAML dashboard, copy `airmon-aqi-card.yaml` to
`/config/airquality/airmon-aqi-card.yaml` and include it under the existing
section's `cards:` list:

```yaml
cards:
  # Other cards in the existing area/section remain here.
  - !include airquality/airmon-aqi-card.yaml
```

The file is a single `vertical-stack` card, not a whole view or dashboard. It
works in an existing Sections or masonry view. It includes the hourly category,
six-band gauge, reporting interval, concentrations, coverage, live readings,
health, and 24-hour history. CO₂ and other environmental measurements can stay
on your existing cards; they are not inputs to this index.

## Calculation and data quality

The [current EEA methodology](https://airindex.eea.europa.eu/AQI/) uses hourly
concentrations and the worst pollutant category. Its 2025 PM band upper bounds
are `[5, 15, 50, 90, 140]` for PM2.5 and `[15, 45, 120, 195, 270]` for PM10,
in µg/m³. The labels are Good, Fair, Moderate, Poor, Very poor, and Extremely
poor. This component compares unrounded means directly against those upper
bounds. It labels the output a **PM-based estimate** because AirMon does not
measure NO₂, O₃, or SO₂. It does not produce a regulatory compliance assessment.

The implementation accumulates time-weighted, step-held measurements in UTC
clock-hour bins, including splitting valid intervals at hour boundaries. Both
pollutants need at least 2700 valid seconds (45 minutes). This 75% coverage rule
is our local quality policy, not an EEA requirement. Each qualified individual
mean remains available when the other pollutant fails the coverage check; the
combined category then reads `Insufficient data`.

Only numeric, nonnegative PM values with PMS health bit 2 set are accepted.
The latest MQTT snapshot is valid for at most 30 seconds. Disconnection or
invalid status stops integration when observed; periodic duplicate messages
do not add extra weight. MQTT payloads without `SensorStatus` are rejected,
so using the old proxy config cannot silently produce a good score.

The proxy observes firmware health on its ten-second BLE update cycle; failures
are therefore reflected after transport/polling delay, rather than instantly at
the physical sensor. This is a consumer optical sensor estimate, not a reference
monitor measurement.

The accumulator is restored by the trigger-based template integration. On the
Home Assistant start event, elapsed downtime is not integrated and cached PM
values are cleared until a new snapshot arrives. A delayed timer also suspends
integration rather than treating an event-loop stall as valid sampling. Restored
or new data can contribute to the rest of the current hour. A missed completed
hour becomes `Insufficient data`; an older good hour is not silently substituted.
Unexpected backward wall-clock movement resets the active accumulator.

The main result initially says `Waiting for first hour`. At the next UTC hour
boundary it reports the completed bin; a partial startup hour may have
insufficient coverage. Reporting intervals display in HA's configured timezone.
Current readings remain visible during warmup. The accumulator is excluded from
Recorder to avoid storing a large internal state every ten seconds; the derived
AQI and live PM history are recorded normally. Do not retain the MQTT data topic
at the broker: replaying an old snapshot gives it a new reception time.

## Verification

Run `python3 tests/test_ha_aqi.py` from the repository root. Tests render the
production YAML templates using Jinja's sandbox and exercise thresholds,
time-weighting, clock-hour splits, coverage, failures, expiry, restart recovery,
and component references. Test dependencies are PyYAML and Jinja2.

Local tests do not replace the configuration check in your installed Home
Assistant or live broker/dashboard testing.

## Troubleshooting missing gauge entities

The AQI level entity should exist immediately after the package loads, with
state `unavailable` until an hour qualifies. A dashboard warning that the entity
is unknown means it was not loaded, is disabled, or has a different entity ID;
waiting for measurements will not fix a missing entity.

If only the live MQTT entities and accumulator exist, update the package to
this corrected version. Earlier versions used a raw list for the
`missing_pollutants` template attribute, which Home Assistant rejects. The
valid form is a template string returning the list:

```yaml
missing_pollutants: "{{ ['NO2', 'O3', 'SO2'] }}"
```

Earlier versions also set `suggested_display_precision: 2` on the hourly
template sensors. Remove those two options: they are supported by MQTT sensor
configuration, but not by the template sensor YAML schema. The card already
formats hourly means to two decimal places; the calculation keeps full precision.

After copying the corrected package, check the configuration and reload Template
entities in Developer Tools → YAML, or restart Home Assistant. The existing
accumulator can be restored; do not delete its entity or create a manual
placeholder for the missing AQI level entity. Check Settings → System → Logs
for template configuration errors if any of the four derived AQI sensors are
still absent.

References: [template entities](https://www.home-assistant.io/integrations/template/),
[MQTT sensors](https://www.home-assistant.io/integrations/sensor.mqtt/),
[vertical-stack cards](https://www.home-assistant.io/dashboards/vertical-stack/),
[YAML dashboards](https://www.home-assistant.io/dashboards/dashboards/).
