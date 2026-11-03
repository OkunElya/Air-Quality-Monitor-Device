#!/usr/bin/env python3
"""Exercise the production Home Assistant YAML without a broker or HA server."""
import ast
from copy import deepcopy
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace
import json
import unittest

import yaml
from jinja2 import StrictUndefined
from jinja2.sandbox import SandboxedEnvironment

ROOT = Path(__file__).resolve().parent.parent
PACKAGE = yaml.safe_load((ROOT / "home-assistant/airmon-aqi-package.yaml").read_text())
CARD = yaml.safe_load((ROOT / "home-assistant/airmon-aqi-card.yaml").read_text())
ACCUMULATOR = PACKAGE["template"][0]["sensor"][0]
ACCUMULATOR_ID = ACCUMULATOR["default_entity_id"]


class Simulation:
    def __init__(self, restored=None):
        self.t = 0
        self.window = deepcopy(restored)
        self.env = SandboxedEnvironment(undefined=StrictUndefined)
        self.env.globals.update(
            now=lambda: datetime.fromtimestamp(self.t, timezone.utc),
            as_timestamp=lambda dt: dt.timestamp(),
            state_attr=self.state_attr,
            states=lambda entity: "Moderate",
            is_state=lambda entity, state: state == "on",
        )
        self.env.filters["timestamp_custom"] = (
            lambda value, fmt, local=True: datetime.fromtimestamp(
                value, timezone.utc
            ).strftime(fmt)
        )
        self.calculate = self.env.from_string(ACCUMULATOR["variables"]["result"])

    def state_attr(self, entity, attr):
        if entity == ACCUMULATOR_ID and attr == "window":
            return self.window
        if attr == "completed":
            return self.window.get("completed") if self.window else None
        return None

    def feed(self, at, kind="tick", payload=None):
        self.t = at
        trigger = {"id": kind}
        if payload is not None:
            trigger["payload_json"] = payload
        self.window = ast.literal_eval(self.calculate.render(trigger=trigger).strip())
        return self.window

    def data(self, at, pm25=12, pm10=60, status=7):
        return self.feed(at, "data", {
            "SensorStatus": status, "PM2_5": pm25, "PM10_0": pm10,
        })

    def constant_hour(self, pm25=12, pm10=60, start=0):
        for t in range(start, 3600, 10):
            self.data(t, pm25, pm10)
        return self.feed(3600)["completed"]


def final_interval(pm25, pm10, seconds=3590):
    """A restored integral with the final ten seconds still to account for."""
    return dict(version=1, hour=0, at=3590, until=3600,
                pm25=pm25, pm10=pm10, sum25=pm25 * seconds,
                sum10=pm10 * seconds, seconds25=seconds,
                seconds10=seconds, completed=None)


class AQITest(unittest.TestCase):
    def test_constant_hour_and_worst_pollutant(self):
        c = Simulation().constant_hour()
        self.assertEqual((c["pm25"], c["pm10"]), (12, 60))
        self.assertEqual((c["seconds25"], c["seconds10"]), (3600, 3600))
        self.assertEqual((c["rank"], c["category"], c["dominant"]),
                         (3, "Moderate", "PM10"))

    def test_all_threshold_edges_without_display_rounding(self):
        for channel, limits in [("pm25", [5, 15, 50, 90, 140]),
                                ("pm10", [15, 45, 120, 195, 270])]:
            for rank, limit in enumerate(limits, 1):
                for value, expected in [(limit - 0.001, rank),
                                        (limit, rank), (limit + 0.001, rank + 1)]:
                    with self.subTest(channel=channel, value=value):
                        v25, v10 = (value, 0) if channel == "pm25" else (0, value)
                        c = Simulation(final_interval(v25, v10)).feed(3600)["completed"]
                        self.assertEqual(c["rank25" if channel == "pm25" else "rank10"], expected)

    def test_zero_and_both_dominant(self):
        c = Simulation(final_interval(0, 0)).feed(3600)["completed"]
        self.assertEqual((c["rank"], c["dominant"]), (1, "Both"))

    def test_time_weighting_not_message_weighting(self):
        s = Simulation()
        s.data(0, 10, 20)
        s.data(5, 10, 20)  # Duplicate radio/proxy sample has no extra weight.
        s.data(10, 30, 40)
        w = s.feed(30)
        self.assertEqual(w["sum25"], 10 * 10 + 30 * 20)
        self.assertEqual(w["seconds25"], 30)

    def test_freshness_cap_and_invalid_status(self):
        s = Simulation()
        s.data(0)
        s.feed(10)
        s.feed(20)
        s.feed(30)
        self.assertEqual(s.feed(40)["seconds25"], 30)
        s.data(45, status=3)  # BMP + SCD valid, PMS invalid.
        self.assertEqual(s.feed(55)["seconds25"], 30)
        s.data(60)
        self.assertEqual(s.feed(70)["seconds25"], 40)

    def test_missing_health_and_malformed_messages(self):
        for payload in [{"PM2_5": 0, "PM10_0": 0}, {}, [],
                        {"SensorStatus": None}, {"SensorStatus": 255}]:
            s = Simulation()
            s.feed(0, "data", payload)
            self.assertEqual(s.feed(10)["seconds25"], 0)

    def test_invalid_values_do_not_become_zero(self):
        for value in [None, "bad", -1, 65536, float("nan"), float("inf")]:
            s = Simulation()
            s.data(0, value, 10)
            w = s.feed(10)
            self.assertEqual(w["seconds25"], 0)
            self.assertEqual(w["seconds10"], 10)

    def test_disconnect_stops_integration_until_new_data(self):
        s = Simulation()
        s.data(0)
        s.feed(7, "link", {"connected": False})
        self.assertEqual(s.feed(20)["seconds25"], 7)
        s.feed(25, "link", {"connected": True})
        self.assertEqual(s.feed(30)["seconds25"], 7)

    def test_splits_interval_at_hour_boundary(self):
        s = Simulation()
        s.data(3595, 10, 20)
        w = s.feed(3605)
        self.assertEqual(w["completed"]["seconds25"], 5)
        self.assertEqual(w["seconds25"], 5)
        self.assertEqual(w["sum25"], 50)
        self.assertEqual((w["completed"]["start"], w["completed"]["end"]), (0, 3600))

    def test_coverage_exact_boundary_and_partial_channel(self):
        for seconds, expected in [(2689.9, None), (2690, 2)]:
            c = Simulation(final_interval(12, 60, seconds)).feed(3600)["completed"]
            self.assertEqual(c["rank25"], expected)  # Adds last ten seconds.
        restored = final_interval(12, 60)
        restored.update(seconds10=0, sum10=0, pm10=None)
        c = Simulation(restored).feed(3600)["completed"]
        self.assertEqual(c["rank25"], 2)
        self.assertIsNone(c["rank"])
        self.assertEqual(c["category"], "Insufficient data")

    def test_boot_preserves_integral_but_does_not_bridge_downtime(self):
        s = Simulation()
        s.data(0)
        s.feed(10)
        restarted = Simulation(s.window)
        w = restarted.feed(20, "boot")
        self.assertEqual(w["seconds25"], 10)
        self.assertIsNone(w["pm25"])
        self.assertEqual(restarted.feed(30)["seconds25"], 10)
        restarted.data(35)
        self.assertEqual(restarted.feed(45)["seconds25"], 20)

    def test_long_outage_and_clock_backwards(self):
        s = Simulation(final_interval(12, 60))
        c = s.feed(10800, "boot")["completed"]
        self.assertEqual((c["start"], c["end"], c["seconds25"]), (7200, 10800, 0))
        self.assertIsNone(c["rank"])
        w = s.data(100)
        self.assertEqual((w["hour"], w["seconds25"]), (0, 0))

    def test_delayed_timer_does_not_count_stall(self):
        s = Simulation()
        s.data(0)
        self.assertEqual(s.feed(40)["seconds25"], 0)

    def test_reporting_sensors_and_card_render(self):
        s = Simulation(final_interval(12, 60))
        s.feed(3600)
        for sensor in PACKAGE["template"][1]["sensor"]:
            output = s.env.from_string(sensor["state"]).render().strip()
            self.assertTrue(output)
            if "availability" in sensor:
                self.assertEqual(s.env.from_string(sensor["availability"]).render().strip(), "True")
        for completed in [s.window["completed"], None,
                          dict(s.window["completed"], rank=None, category="Insufficient data")]:
            s.window["completed"] = completed
            text = s.env.from_string(CARD["cards"][0]["content"]).render()
            self.assertIn("PM-based estimate", text)
            self.assertIn("unmeasured", text)

    def test_template_attribute_values_match_ha_schema(self):
        # HA's template entity schema validates each attribute with cv.template,
        # which rejects raw lists and dicts. PyYAML alone cannot detect this.
        s = Simulation()
        for block in PACKAGE["template"]:
            for sensor in block["sensor"]:
                for name, value in sensor.get("attributes", {}).items():
                    with self.subTest(sensor=sensor["name"], attribute=name):
                        self.assertIsInstance(value, str)
                        s.env.from_string(value)  # Also check Jinja syntax.
        sensor = PACKAGE["template"][1]["sensor"][0]
        rendered = s.env.from_string(sensor["attributes"]["missing_pollutants"]).render()
        self.assertEqual(ast.literal_eval(rendered), ["NO2", "O3", "SO2"])

    def test_template_sensor_options_match_ha_schema(self):
        # External contract: HA Core 2026.10.4 template/sensor.py's
        # SENSOR_YAML_SCHEMA plus template/schemas.py's common schema.
        # MQTT sensors accept suggested_display_precision, but YAML
        # template sensors do not accept every SensorEntity property.
        allowed = {
            "state", "device_class", "state_class", "unit_of_measurement",
            "last_reset", "availability", "default_entity_id", "icon",
            "name", "picture", "unique_id", "variables", "conditions",
            "attributes",
        }
        for block in PACKAGE["template"]:
            for sensor in block["sensor"]:
                with self.subTest(sensor=sensor["name"]):
                    self.assertFalse(set(sensor) - allowed,
                                     f"Unsupported template sensor keys: {set(sensor) - allowed}")
                    self.assertIn("state", sensor)

    def test_reporting_sensors_have_states_before_first_complete_hour(self):
        s = Simulation()
        s.feed(100, "boot")
        sensors = PACKAGE["template"][1]["sensor"]
        self.assertEqual(s.env.from_string(sensors[0]["state"]).render().strip(),
                         "Waiting for first hour")
        for sensor in sensors[1:]:
            with self.subTest(sensor=sensor["name"]):
                self.assertEqual(s.env.from_string(sensor["availability"]).render().strip(),
                                 "False")
                self.assertEqual(s.env.from_string(sensor["state"]).render().strip(),
                                 "None")

    def test_new_proxy_status_and_periodic_publication(self):
        proxy = json.loads((ROOT / "home-assistant/BLE-MQTT-proxy-conf.json").read_text())
        status = proxy["devices"]["AQMon1"]["services"]["EnviromentalSensing"]["characteristics"]["sensorStatus"]
        fmt = SimpleNamespace(unpack=SimpleNamespace(byte=lambda value: value[0]))
        decode = eval("lambda " + status["readAs"], {"fmt": fmt})
        self.assertEqual(decode(b"\x07"), 7)
        self.assertIsNone(decode(b""))
        topic = proxy["mqtt"]["topics"]["toSendTo"]["sensors/airQuality/data"]
        self.assertIn("'SensorStatus'", topic["payload"])
        self.assertEqual(topic["sendOn"][0]["interval"], 5)
        self.assertNotIn("onUpdate", topic["sendOn"][0])

    def test_live_templates_and_references(self):
        s = Simulation()
        known = {ACCUMULATOR_ID}
        known.update(sensor["default_entity_id"] for sensor in PACKAGE["template"][1]["sensor"])
        known.update(sensor["default_entity_id"] for sensor in PACKAGE["mqtt"]["sensor"])
        known.update(sensor["default_entity_id"] for sensor in PACKAGE["mqtt"]["binary_sensor"])
        for sensor in PACKAGE["mqtt"]["sensor"]:
            template = s.env.from_string(sensor["value_template"])
            for payload, expected in [({"SensorStatus": 7, "PM2_5": 0, "PM10_0": 0}, "0"),
                                      ({"SensorStatus": 3, "PM2_5": 10, "PM10_0": 20}, "None"),
                                      ({}, "None")]:
                self.assertEqual(template.render(value_json=payload).strip(), expected)
        def visit(value):
            if isinstance(value, dict):
                if isinstance(value.get("entity"), str):
                    self.assertIn(value["entity"], known)
                for child in value.values():
                    visit(child)
            elif isinstance(value, list):
                for child in value:
                    visit(child)
        visit(CARD)


if __name__ == "__main__":
    unittest.main()
