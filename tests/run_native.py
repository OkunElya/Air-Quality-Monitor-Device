#!/usr/bin/env python3
"""Build host tests against the firmware sources and real Mbed TLS 2.x."""
import ctypes
import ctypes.util
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parent.parent
TESTS = ROOT / "tests"
NATIVE = TESTS / "native"


def main():
    library = ctypes.util.find_library("mbedcrypto")
    if not library:
        raise SystemExit("Install a native Mbed TLS 2.x libmbedcrypto library to run HMAC tests.")
    crypto = ctypes.CDLL(library)
    if crypto.mbedtls_version_get_number() >> 24 != 2:
        raise SystemExit("These host tests require Mbed TLS 2.x, matching the ESP32 Arduino SDK.")
    include = os.environ.get("MBEDTLS_INCLUDE_DIR")
    if include:
        include = Path(include)
    else:
        core = Path(os.environ.get("PLATFORMIO_CORE_DIR", Path.home() / ".platformio"))
        include = core / "packages/framework-arduinoespressif32/tools/sdk/esp32/include/mbedtls/mbedtls/include"
    if not (include / "mbedtls/md.h").is_file():
        raise SystemExit("Set MBEDTLS_INCLUDE_DIR to your Mbed TLS 2.x headers, or install the ESP32 Arduino platform.")

    suites = [
        ("sensors", [ROOT / "src/sensors.cpp"], []),
        ("ble_encoding", [], []),
        ("calibration", [], []),
        ("control_protocol", [], []),
        ("buttons", [ROOT / "src/button.cpp"], []),
        ("hmac", [ROOT / "src/hmac.cpp"], [
            "-I" + str(include), '-DMBEDTLS_CONFIG_FILE="mbedtls_config.h"',
            "-Wl,--wrap=mbedtls_md_hmac_finish", "-l:" + library,
        ]),
    ]
    env = dict(os.environ, CCACHE_DISABLE="1")
    with tempfile.TemporaryDirectory(prefix="aqm-native-") as directory:
        for name, sources, flags in suites:
            output = str(Path(directory) / name)
            subprocess.run([
                os.environ.get("CXX", "c++"), "-std=c++11", "-Wall", "-Wextra", "-Werror",
                "-I" + str(ROOT / "src"), "-I" + str(NATIVE),
                str(TESTS / ("test_" + name + ".cpp")), *map(str, sources),
                *flags, "-o", output,
            ], check=True, env=env)
            subprocess.run([output], check=True)


if __name__ == "__main__":
    main()
