# PlatformIO pre-script for the *-ota envs: passes OTA_PASSWORD from include/config.h to
# espota, and uses OTA_HOST from there as the upload port unless one is given
# (upload_port in platformio.ini, or --upload-port), so per-device details stay in config.h.
import os
import re

Import("env")  # noqa: F821  (provided by PlatformIO)

config = os.path.join(env.subst("$PROJECT_DIR"), "include", "config.h")  # noqa: F821
try:
    text = open(config).read()
except OSError:
    text = ""


def define(name):
    m = re.search(r'^\s*#define\s+' + name + r'\s+"([^"]*)"', text, re.M)
    return m.group(1) if m else ""


if "upload" not in COMMAND_LINE_TARGETS:  # noqa: F821  (a plain build needs neither)
    Return()  # noqa: F821

password = define("OTA_PASSWORD")
if not password:
    raise SystemExit("ota_auth.py: set OTA_PASSWORD in include/config.h (and flash once by USB) to use OTA")
env.Append(UPLOAD_FLAGS=["--auth=" + password])  # noqa: F821

if not env.subst("$UPLOAD_PORT"):  # noqa: F821
    host = define("OTA_HOST")
    if not host:
        raise SystemExit("ota_auth.py: set OTA_HOST in include/config.h to the camera's IP, or pass --upload-port")
    env.Replace(UPLOAD_PORT=host)  # noqa: F821
