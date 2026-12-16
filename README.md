# esp32cam-ai

Motion-triggered ESP32-CAM (AI-Thinker) recorder: keeps a ring buffer of
frames, writes an AVI when motion is detected and uploads it. Clips go to the
SD card, or into PSRAM on a camera without a working card. The cameras do no
analysis: [trailcam-review](https://github.com/koyli/trailcam-review) on the
server reviews the clips and sends the alerts.

Motion is checked on VGA frames, 2 a second. A clip switches the sensor up while
it records, at 5 frames a second (`CLIP_FPS`): trailcam-review samples only 2 a
second, so detail is worth more than smoothness.

Frames damaged between the sensor and the board don't count as motion. The
`status` line in `/log` says how many there were in the last 10 seconds
(`damaged`): now and then one is normal, but a camera that shows them all the
time sees nothing, so check its camera ribbon and power supply.

| Board | Environment | Clip size (`CLIP_FRAMESIZE`) |
|---|---|---|
| AI-Thinker ESP32-CAM (OV2640) | `esp32cam` | XGA, 1024x768 |
| Seeed XIAO ESP32S3 Sense (OV5640) | `xiao-esp32s3` | HD, 1280x720 |

An XGA clip still starts with the VGA frames from before the trigger. The AVI
header gives their size and each JPEG its own, which ffmpeg follows; a plain
conversion to mp4 comes out at VGA, the first frame's size. HD is a different
shape, and so a different view, so HD clips start at the trigger.

## Setup

Copy `include/config.h.in` to `include/config.h`, fill in your credentials,
then `pio run -t upload`. After that, updates can go over Wi-Fi (see
[Over-the-air updates](#over-the-air-updates)).

The build uses the [pioarduino](https://github.com/pioarduino/platform-espressif32)
platform (Arduino-ESP32 3.x on ESP-IDF 5.x), which needs PlatformIO running on
Python 3.10–3.14. If your `pio` uses a newer Python, run it through uv:
`uvx --python 3.14 --from platformio pio run -t upload`.

## Wi-Fi

Wi-Fi networks are kept in the camera's flash, up to 5, and set from a phone or
browser rather than compiled in. They survive OTA updates (and USB flashing,
unless the flash is erased). On the first boot with this firmware, the networks
in `config.h`'s `WIFI_CREDS` are copied into flash; after that the list is
ignored.

At each connection the camera scans and joins the strongest saved network it can
hear, falling back to the others.

**Setup mode.** If no saved network connects at boot (it tries three times, 10 s
apart, when networks are saved), the white LED flashes five times and the camera opens an access point named `<hostname>-setup` (e.g.
`esp32cam-1a2b-setup`; the hostname is in the serial log). Join it from a phone:
the sign-in page should open by itself (otherwise browse to `http://4.3.2.1/`).
Pick a network and enter its password; the camera saves it and restarts. The
first time, it also asks you to choose a camera password (see below); after
that, adding a network here needs that password. It
doesn't record in setup mode. With no networks saved it waits there; otherwise
it gives up after 5 minutes with nobody connected (a router slow to come back
after a power cut, say), records offline, and retries Wi-Fi every 5 minutes.

The access point is open unless `SETUP_AP_PASSWORD` is set in `config.h`. Its
address is 4.3.2.1 rather than a private 192.168.x.x one, because Android won't
show the sign-in page when its connectivity check resolves to a private
address, and its DHCP server hands out the camera as the DNS server so that
every name resolves to the setup page.

While online, `http://<ip>/wifi` does the same: add a network (saves and
restarts) or forget one. `http://<ip>/` shows status (network, signal, free
memory, firmware build, SD card space and clips waiting to upload) and
`/status` the same as JSON, and `/log` the recent log. These pages are
served only while the camera is idle, not while it records or uploads.

**Camera password.** Set on the camera, not in `config.h`: the setup page asks
for one with the first network, and a camera set up before this has a "Camera
password" form on `/wifi` (open until a password is set). It's stored as a salted
hash. Once set, `/wifi`, adding or forgetting a network, "Check for update now"
and `/snap` need it: the browser asks (any user name), or
`curl -u :<password> ...`. In setup mode it's a field on the form instead. The
status pages stay open. It goes over plain HTTP, so it's fine on your own
network but not across the internet. A wrong password costs a second.

To clear it, forget the last saved network and tick "Also clear the camera
password": the camera is then back to new, and the setup page asks for a network
and a new password. If you've forgotten it, erase the flash over USB
(`esptool.py erase_flash`, which also wipes the saved networks), then flash
again: an ordinary flash keeps it.

**Camera name.** `/wifi` has a "Camera name" field (also in the setup page's
form), e.g. `back garden`. Uploads carry it, and the upload server files each
camera's clips in `motion/esp32cam/<id>/` with the name in `.name` there, which
trailcam-review shows in its reports and alerts in place of the id. `/status`
shows it as `name`.

**Restart.** The status page's "Restart camera" button (password-protected
like the rest) powers the camera sensor down for a second and restarts through a
short deep sleep, the nearest firmware gets to pressing the reset button.
`/status` shows `reset_reason` (e.g. `brownout`) and `frame_age_s`, the seconds
since the camera's last frame. If the camera fails to start or stops giving
frames, the board stays online, retries it every minute, and after 90 s without
frames restarts the same way (up to 3 times in a row, then every 30 minutes; never
while a new build is on trial). Before each camera start it also clocks the
camera's control bus free, in case a restart caught the sensor mid-transfer.

**Snapshot.** `http://<ip>/snap` answers with a frame at the clip size as a
JPEG, then records `SNAP_SECONDS` (5) of video and uploads it as `<id>_<time>_snap.avi`.
Without an SD card it skips the clip while another is waiting to upload (the
`X-Snap-Clip` response header says which). It's off until a camera password is
set.

## Over-the-air updates

With `OTA_PASSWORD` set in `config.h`, the camera accepts firmware over Wi-Fi:

```bash
pio run -e esp32cam-ota -t upload            # or: -e esp32cam-trailcam-ota
```

`ota_auth.py` passes the password from `config.h`, and the camera's address from
`OTA_HOST` there (or give `--upload-port <ip>`). There's no mDNS, so use the IP
address; give the camera a fixed one in your router. The camera takes updates
only while it's idle: if it's recording, uploading or collecting from trail
cameras, the upload times out, so try again.

Switching from the old single-app partition table to the OTA one
(`partitions.csv`, two 1.9 MB slots) needs one USB flash. Saved settings are
kept. If an update leaves the camera unable to join any network, it opens the
setup access point.

### Updates from the upload server

Cameras that aren't on your LAN (or that you'd rather not update one by one)
fetch updates themselves. Publish a build to the upload server:

```bash
pio run -e esp32cam -t publish            # or: -e esp32cam-trailcam
```

This builds and signs the firmware and copies it over ssh to `OTA_PUBLISH_SSH`
(from `config.h`, e.g. `nodroid:/home/ubuntu/esp32cam-firmware`), into a folder
per environment, then points that folder's `latest` file at it. The three newest
builds are kept. nginx serves the folder at `https://<UPLOAD_HOST>/firmware/` to
anyone with the upload token (see `server/`).

About a minute after boot, and then every `OTA_CHECK_HOURS` (default 6; 0 turns
it off), the camera asks for `latest` of its own environment; the **Check for
update now** button on its status page (`http://<ip>/`) asks straight away. If it names a
different build from the one running, the camera downloads it (motion detection
pauses meanwhile), checks the signature, and restarts into it. Builds are told
apart by the SHA-256 of their ELF, which `/status` shows as `build`; it's not a
version number, so whatever is published is what the cameras run, older or newer.
A network failure is retried after 30 minutes.

Every camera following an environment gets the same image, including the
settings compiled in from `config.h` (such as the upload token). With
several cameras that need different settings, publish only from a config that
suits them all.

**Rollback.** A new build, pushed or pulled, starts on trial. It's marked good
once it has Wi-Fi and has reached the upload server (or has run for 30 minutes
with Wi-Fi if the server is down). If it crashes or restarts before then, the
bootloader returns to the previous build, which then refuses to install that
build again: publish a fixed one. A power cut during the trial counts too; the
camera then stays on the old build until the next publish.

On the server, create the folder before restarting the containers, or Docker
creates it owned by root and publishing can't write to it:

```bash
mkdir -p ~/esp32cam-firmware && docker compose up -d nginx
```

### Signed firmware

The camera accepts an update, pushed or pulled, only if it is signed with the project's private key
(ECDSA P-256), so a leaked binary or OTA password can't be used to run other code
on it. The password only gates who may try.

- **Private key:** `~/.config/esp32cam-ai/ota_signing_key.pem` on the machine
  you build on (or the path in `ESP32CAM_SIGNING_KEY`). It is not in the repo
  and must never be. **Back it up.** If it's lost, cameras can only be updated
  over USB, with firmware built against a new key.
- **Public key:** `include/ota_public_key.h`, committed and compiled in.
- `ota_sign.py` signs `firmware.bin` just before each OTA upload (into
  `firmware_signed.bin`) and refuses to upload if the private key doesn't match
  the public key in the header.
- A rejected image shows in the upload log as `Unexpected response from device:
  'Signature Verification Failed'`, but espota only warns, so the command still
  ends in SUCCESS. The camera keeps its old firmware; a real update restarts it
  (`uptime_s` on `/status` resets and `firmware` shows the new build time).
- USB flashing isn't checked: anyone with the camera in hand can reflash it.

New key pair, for a fresh setup (refuses to overwrite an existing key):

```bash
~/.platformio/penv/bin/python ota_sign.py --generate
```

Then flash every camera once by USB with the new public key built in.

## Poor connections

Clips wait in `/recordings/pending` on the SD card until the server confirms
them, then move up to `/recordings`. Motion detection stops during an upload,
so files go one at a time. After a failure the camera waits 5 minutes before
trying again, doubling up to an hour, and a new clip waits its turn. Partial
uploads aren't resumed, so a clip needs a link that can finish it: about
14 KB/s for a 2.6 MB clip. Trail-camera files stay queued too, and are retried
at the next collection.

The oldest uploaded files are deleted when the card has less than
`SD_MIN_FREE_MB` free. Files still waiting to upload are never deleted, so a
very long outage can fill the card.

## Wi-Fi extender (optional)

Define `EXTENDER_SSID` and `EXTENDER_PASS` in `config.h` and the camera also
runs an access point whose clients are NATed onto the upstream network, so it
works as a small range extender while it watches for motion.

- The AP runs on the upstream network's channel (a single-radio limitation);
  clients briefly drop when the camera reconnects upstream.
- Its subnet, `EXTENDER_IP`/24 (default 192.168.71.0/24), must not overlap
  the upstream network. Clients get the upstream DNS server via DHCP.
- Throughput is modest: a few Mbit/s, shared with the camera's own uploads
  and dropping while it records or does TLS. Fine for an IoT device or a
  phone's light browsing, not for streaming.
- The serial status line shows the number of connected AP clients.
- Range is that of the board's antenna: tens of metres indoors with the PCB
  antenna, noticeably more with an external antenna on the IPEX connector
  (move the 0 Ω resistor next to it to select it).

## Trail cameras (optional)

Define `TRAILCAM_WIFI_PASS` and `TRAILCAM_BLE_MATCH` in `config.h` (see
`config.h.in`) and build the `esp32cam-trailcam` environment:
`pio run -e esp32cam-trailcam -t upload`. At each hour in `TRAILCAM_HOURS` (UTC,
default 00/06/12/18) and once at boot, the camera:

1. scans Bluetooth for trail cameras whose name or address starts with a
   `TRAILCAM_BLE_MATCH` entry and wakes each one (the E7 and E8 wake-ups from
   [koyli/trailcam](https://github.com/koyli/trailcam));
2. joins the camera's `CAM...` Wi-Fi and copies new photos and videos to
   `/trailcam` on the SD card as `<camera>_<YYYYMMDDHHMMSS>_<id>.JPG|MP4`, up to
   `TRAILCAM_BATCH_MB` (default 100 MB) at a time;
3. reconnects upstream and uploads the batch to the server, which saves it in
   `~/capture/trailcam` for trailcam-review, moving each file to
   `/trailcam/sent` once the server has it;
4. goes back to the camera, deletes the files the server now has and copies
   the next batch, until nothing is left.

A file is deleted from the trail camera only when `/trailcam/sent` holds a file
of the same name (camera, time, id and type) and size, checked against a fresh
listing seconds before the delete. So another collector working on the same
camera, such as a second ESP32 or the Linux client, can't make it delete the
wrong file: if the file has already gone, nothing is deleted. A failed upload
ends the run with the rest still on the camera, and so does `TRAILCAM_MAX_MIN`
(default 30 minutes), so motion capture isn't paused for hours; the next run
carries on.

Motion capture pauses while this runs, and the upstream link (and any extender
clients) drops. The separate environment exists because Bluetooth doesn't fit
in IRAM next to Wi-Fi and the camera with the prebuilt libraries; it rebuilds
them to let IRAM spill into SRAM1 and with a BLE-only Bluetooth controller, and
its first build takes a few minutes. On the server, `~/capture/trailcam` must be writable by the
upload_server container's user (1001).
