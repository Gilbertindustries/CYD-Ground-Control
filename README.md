# mavcyd — CYD Ground Control Station

A **complete, handheld, battery-powered ground control station** — not a firmware
sample. Three boards, a LoRa radio, a GPS and a 1S Li-ion cell, assembled into one
device you switch on and fly with.

It speaks **CRSF** (the ELRS TX backpack, over WiFi), **MAVLink** (UDP or TCP, to
ArduPilot/PX4) and **MSP**; renders a live artificial-horizon HUD on a 2.8"
touchscreen; walks the vehicle's parameter table; carries a second, long-range
link over a **LoRa mesh** (Meshtastic); and reports its own battery, position and
health throughout.

    ┌───────────────────────────┐
    │  CYD — ESP32-2432S028R    │  2.8" 240x320 ST7789 + resistive touch
    │  the GCS UI               │  HUD · map · params · commands · mesh
    │  WiFi + telemetry uplink  │
    └────────────┬──────────────┘
                 │  UART 115200  (the input link)
    ┌────────────┴──────────────┐        ┌──────────────────────┐
    │  GCSio — ESP32-S3         │──UART──│  CT62 — ESP32-C3FN4  │
    │  every control, every rail│        │      + SX1262 LoRa   │
    │  encoder · switches       │        └──────────────────────┘
    │  battery · chargers       │
    │  +5 V rail · LEDs         │
    │  buzzer · GPS (u-blox M6) │
    └───────────────────────────┘

            ~ ~ ~  WiFi (UDP 14550)  ~ ~ ~
            ELRS TX Backpack  →  CRSF telemetry

*Hardware designed by humans. Software mostly by an AI, under supervision.*

## The device

Two processors do the work, one does the radio, one does the timing.

| board | chip | what it owns |
|---|---|---|
| **CYD** | ESP32 (2432S028R) | the screen and the UI, and the **WiFi uplink** — the only radio here that carries telemetry |
| **GCSio** | ESP32-S3-WROOM-1 | every physical control and every power rail: rotary encoder + push switch, SW2, battery (INA219, ADC fallback) and both chargers, the **switchable +5 V rail**, two LED outputs, a buzzer, the GPS, and the CT62 link. Also the debug console |
| **CT62** | ESP32-C3FN4 + SX1262 | the **LoRa radio** — Meshtastic, or RocketView's own RX firmware |
| **GPS** | u-blox M6 Neo | position, on the S3's UART0 |

The split is deliberate. The CYD's resistive touch is poor and its free GPIOs are
scarce, so no physical control lives there — the encoder and switches are on the
GCSio, which also owns the power path. That board can therefore cut the CYD's 5 V
rail, measure the pack, and keep talking to the radio with the screen dark.

### What it does

* **Live flight HUD** — artificial horizon, speed/altitude/vario, GPS, link and
  battery, drawn from real telemetry rather than a mock.
* **Three vehicle protocols** — CRSF, MAVLink and MSP, auto-detected and
  switchable; UDP, TCP, or UDP pinned to one host IP.
* **Parameter table** — walks and caches the FC's full parameter list, with
  search, groups and set-by-name.
* **Commands** — arm/disarm, modes, and a generic `COMMAND_LONG` from the screen.
* **Map** — live vehicle position over a geography it refuses to draw wrongly.
* **LoRa mesh** — the Meshtastic node list, node detail with hops/battery/sensor
  telemetry, and two-way messaging, as a second link with no WiFi at all.
* **Its own vitals** — pack voltage and current, charge state, internal
  resistance, GPS fix, and a power page showing what the INA219 actually sees.
* **Controls** — a rotary encoder with push, a second button, two LED outputs and
  a buzzer, all on the IO board; plus touch where it helps.
* **MicroSD / MSC** — the CYD can present itself as a mass-storage device.

## Firmware

Five build environments, one per processor. Only the first two are the GCS
itself; the rest are the radio's own MCUs.

| Environment | Board | Source | Role |
|---|---|---|---|
| `esp32-cyd` | ESP32-CYD | `src/main.cpp`, `mesh_ui.cpp`, `crsf.h`, `mavlink.h`, `horizon.h` | the GCS UI, WiFi and telemetry |
| `esp32-s3-gcsio` | ESP32-S3 | `src/gcsio-fw/gcsio_main.cpp` | controls, power, battery, GPS, console |
| `esp32-c3-ct62` | ESP32-C3 | `src/rocketview/ct62-rx/` | RocketView's LoRa RX firmware |
| `esp32-c3-ct62-launcher` | ESP32-C3 | `src/rocketview/ct62-launcher/` | picks Meshtastic or RocketView at boot |
| `rp2040-pico` | RP2040 | `src/pico_main.cpp` | **superseded** by the GCSio; kept for the original build |

The CYD↔GCSio UART protocol is specified in `src/input_link.h`. Start with
[Build & flash](#build--flash) if you just want it running, or
[The device](#the-device) onward for how it is put together.

## GCS HUD (CYD)

The main screen is a live flight HUD driven by telemetry from the ELRS TX
backpack:

* **Artificial horizon** — sky/ground, pitch ladder, bank pointer, fixed
  aircraft symbol. Pitch from CRSF attitude (0x1E). Every primitive is clipped
  to the widget rectangle (Liang–Barsky), so no bank/pitch combination can paint
  over the surrounding panels; `tools/horizon_test.py` sweeps the whole attitude
  envelope to prove it.
* **Data panel** — four big readouts (**ALT · SPD · VS · HDG**, climb and
  heading included) over a two-column grid of 14 small cells:
  `BAT` volts · `%` · `AMP` · `W` (power) · `mAh` · `THR` · `SAT` · `HDOP` ·
  `LQ` · `RSSI` · `SNR` · `ASP` · `HOME` distance · `BRG` home bearing.
  Values colour themselves (green good / amber marginal / red bad / dim = no
  data). Heading falls back to attitude yaw when there is no GPS course;
  climb comes from CRSF/MSP vario or MAVLink `VFR_HUD`; `HOME` uses MAVLink
  `HOME_POSITION`, or latches the first solid fix if the vehicle sends none.
  Under the horizon: `P` / `R` / `Y`, and across the bottom an **ARMED / SAFE**
  banner with the flight-mode string.
* **Status bar** — connected SSID, Pico link dot, `WiFi` + `TLM` indicators
  (TLM goes green when frames arrived within the last 2 s) plus a **GCS battery
  icon** top-right fed by the Pico's `bat:<volts>` messages, with a ⚡ bolt while
  `bat:charging_started` is active, and a **satellite fix icon** — a premade
  16×16 bitmap (panels, dish antenna, signal ticks) left of `TLM` that is
  **blue while locked and turns red the moment the fix drops** (or goes stale
  past 3.5 s). It reflects the GCS's own `gps:` reports.
* **FC status alerts (Mission Planner style)** — MAVLink `STATUSTEXT` frames
  (arming failures, failsafes, EKF warnings, `PreArm: ...`) pop up over the HUD
  in big type on an opaque black panel: **ERROR / CRITICAL / ALERT / EMERGENCY**
  in red for 12 s, **WARNING** in amber for 7 s, up to three messages stacked
  newest-first. `NOTICE` / `INFO` / `DEBUG` never pop up (they would cover the
  HUD constantly), and a rapidly repeated identical message only re-arms the
  timer instead of stacking. Click/tap dismisses the banner (instead of opening
  the menu); it also auto-clears when the timer runs out.
* **IO board crash alert** — if the GCSio S3 resets from a crash, its *next* boot
  reports it in that same banner, **on whatever screen you are on** (the HUD
  paints it inside its frame; every other screen gets it as a global overlay with
  a slow repair tick, so a repaint underneath can't hide it). It sends up to
  three lines, newest first:

  ```
  IO board PANIC, core 0
  Stack canary watchpoint triggered (IDLE0)
  reset x1 - see its console
  ```

  The middle line is the **real exception**: a second ROM console channel tees
  the panic text into RTC memory, so the chip's own words survive the reset.
  If the tee caught nothing it falls back to the reset reason. `x3` means three
  crashes in a row — a boot loop, not a one-off. `alert <text>` on the S3 console
  fires a test pop-up; the register dump + backtrace still go to the S3's own
  console.
  The banner is repaint-gated like every other region: it is painted when its
  text changes, when the screen was cleared, or when a HUD region underneath it
  actually repainted that frame — **never once per frame** (an early version
  invalidated every cached region each frame, which made the whole screen
  strobe at the 8 Hz refresh rate). `tools/alert_test.py` simulates the frame
  loop and asserts exactly that.
* **Dark mode** — `Menu → Settings → Dark mode: ON/OFF` flips every screen between the
  dark theme (default) and a light one; the choice is stored in NVS and comes
  back after a power cycle. The horizon gauge keeps its branding in both themes,
  and the splash uses fixed colours of its own (below) so it looks the same
  either way.
* **Boot splash** — two phases, half a second each: the name and version, then
  the **Open Source Hardware** mark. The mark is a real bitmap
  (`src/oshw_logo.h`, generated from the OSHW artwork by `genoshw.ps1`, which
  crops to the artwork's alpha bounding box and emits XBM) — **not** drawn from
  shapes. Both phases use fixed colours rather than the theme, because a splash
  written with the theme-swapped `TFT_WHITE`/`TFT_BLACK` came out black-on-navy
  and unreadable whenever light mode was the saved theme.
  The backlight is raised **before** the first phase — `ledcAttach()` leaves
  `TFT_BL` at duty 0, so anything drawn before `applyBrightness()` runs is drawn
  in the dark and only the *last* frame is ever seen.
* **Brightness / auto-dim** — `Settings → Brightness` edits the backlight live
  (rotate ±5 %, click saves, hold cancels; stored in NVS). `Settings →
  Auto-dim (2 min)` (also saved) drops the screen to 8 % after two minutes
  without input; any touch or encoder action wakes it instantly. MSC mode never
  dims.
* **Flicker-free rendering** — every screen region is dirty-gated: the status
  bar, HUD data rows, armed banner, hints and the map footer each cache their
  state and only repaint when their data actually changed (a generation counter
  forces one repaint after any full-screen clear). A static HUD pushes zero
  pixels per frame; the artificial horizon repaints only when the attitude
  moves; the map footer only when its text changes. Interactive screens never
  clear their body either — every menu row, list row and key cell paints its
  own background, the keyboard/numpad repaint only the old + new cursor cell
  per detent, and changing texts (password field, counters, hints) clear just
  their own strip, so spinning the encoder can't strobe the screen.

### Connect to the ELRS TX backpack (and remember it)

The backpack forwards CRSF telemetry as **UDP broadcast on port 14550** once
you set **ELRS Lua → Backpack → Telemetry → WiFi** (backpack firmware ≥ 1.5.7).
Two ways to get the CYD on its network:

* **Direct AP** — the backpack broadcasts `ExpressLRS TX Backpack XXXXXX`,
  password **`expresslrs`**, gateway `10.0.0.1`. Pick it from the WiFi list and
  type the password (it's in the list as a normal network).
* **Home / hotspot** — flash a *Home Wi-Fi SSID + password* into the backpack so
  it joins the same network as the CYD. Then the CYD joins that network instead.

On the CYD: the **WiFi screen** scans, lists networks (RSSI bars + lock/open),
and joining one prompts for a password on an on-screen keyboard. Up to **8
networks are remembered in NVS**: remembered ones show a ✓ in the list and a
tap joins them directly without the keyboard, while on boot the GCS walks the
remembered list (most recently joined first) until one connects. The menu
(short-click on the HUD) lets you change/rescan/forget all networks.

### Telemetry setup — Menu → Telemetry

The **Telemetry** screen configures the whole link; every setting is saved in
NVS and survives a power cycle. A live status line at the bottom shows
`listening / receiving data / tcp connected / waiting for host` (repainted
only when the text changes):

| Row | What it does |
|---|---|
| **Protocol** | cycles the parser: **CRSF** → **MSP** → **MAVLink** |
| **Transport** | cycles **UDP** → **UDP+IP** → **TCP** |
| **Port** | opens the numeric keypad (1–65535, default **14550**) |
| **Host** | numeric keypad for a dotted IP — used by UDP+IP and TCP, greyed while plain UDP is selected |
| **Back** | return to the Menu |

**Protocol** (what the bytes mean):

| Source | Use with | Notes |
|---|---|---|
| **CRSF** | iNav / Betaflight over ELRS | default; what the backpack forwards out of the box |
| **MSP** | iNav / Betaflight direct | `src/msp.h`; attitude, GPS, battery, altitude, status |
| **MAVLink** | ArduPilot | `src/mavlink.h`; v1 + v2, attitude, SYS_STATUS, GPS, position, heartbeat/armed/mode |

**Transport** (where the bytes come from):

| Transport | Behaviour |
|---|---|
| **UDP** | listen on the port, accept **any** sender — the ELRS backpack's broadcast (default) |
| **UDP+IP** | listen on the port but accept **only** from the configured Host IP; that IP is also the uplink target — i.e. receive MAVLink from a *specified address* |
| **TCP** | connect as a client to Host:Port (mavlink-router, serial-TCP bridges…), auto-reconnect every 4 s; commands and GCS heartbeats go out over the same socket |

> **iNav note:** over the backpack's default (CRSF) mode an iNav model already
> shows up as CRSF — pick **CRSF** for that. Choose **MSP** only if your setup
> actually emits MSP over the link. For ArduPilot, set the backpack's
> *Link Mode* to **MAVLink** and select **MAVLink** here.

The **numeric keypad** works with the encoder (rotate = move, click = press,
hold = back) or by touch. `.` is disabled in the port editor; `OK` validates
(port must be 1–65535, host must be a dotted quad like `10.0.0.12`) and
restarts the socket immediately.

### Parameters — Menu → Parameters

Mission Planner–style, two pages under one tab (MAVLink link only):

* **Basic tuning** — the curated quick-edit table (cruise speed, system IDs,
  …) with min/max/step clamping. Tap a row to edit, tap it again to write
  (`PARAM_SET`), hold to cancel; values refresh on a generation diff.
* **Full parameter list** — asks the vehicle for **every** parameter (up to 1536
  stored — the store lives *outside* the telemetry snapshot so the UI stack
  stays small) and shows them in a scrollable list with a `matches/total`
  counter. The **Search** row opens the keyboard for a case-insensitive
  substring filter (e.g. `ATC_`, `LOITER`). Tap a row to edit the raw value —
  encoder steps by 1 for integer types and 0.1 for reals — tap again to write,
  hold to cancel. Redraws are throttled to 4 Hz while the parameter burst is
  streaming in.

  **How the download works** (this is the part that failed four times): the
  direction matters on an ELRS link. The **uplink** (GCS → FC) is the scarce
  direction — the TX backpack only buffers 16 messages, and anything sent
  faster than the radio drains it is simply lost. Measured here: 20 requests/s
  moved 2000 frames uplink and produced 80 answers — roughly **0.8 frames/s**
  each way. That number is the whole design constraint: the table cannot arrive
  faster than about one frame per second, so the only thing the firmware
  controls is **how many frames it wastes**.

  Two hard-won facts:

  1. `PARAM_REQUEST_LIST` does **not** produce a stream on this rig. One request
     returns a couple of `PARAM_VALUE`s and then silence — which is exactly the
     "only `BARO1_GND_PRESS` and `STAT_RUNTIME` load" report, those being the
     first two indices. A purely passive receiver can therefore never fill the
     table, however long it waits.
  2. `PARAM_REQUEST_READ` **by index** is answered reliably.

  So the pump walks the table by index, with four mitigations:

  * The request is sent in its **16-byte truncated form**. `PARAM_REQUEST_READ`
    is 32 bytes but its last 16 (`param_id`) are all zero, and MAVLink2 defines
    a frame as truncated when it merely omits trailing zeros — so half the
    uplink cost disappears for free.
  * Requests are **ack-clocked**: a new one goes out only when a reply has
    actually been stored, so the natural rate equals the vehicle's own answer
    rate and the downlink can never be overrun.
  * The minimum gap between requests is **AIMD**: any request that times out
    means the radio ate a frame, so the gap widens ×1.5; a clean 1.5 s window
    narrows it by 5%. The walk therefore *finds* this link's real capacity
    instead of using a rate guessed in advance. (A controller that chased the
    measured reply rate instead runs away — a slower pace produces fewer
    replies, which "justify" an even slower pace — which is why it isn't used.)
  * The **GCS heartbeat backs off to 0.2 Hz while a download runs**. A MAVLink2
    `HEARTBEAT` is a 21-byte frame; at 1 Hz that is ~21 B/s, which on its own
    exceeds the ~13 B/s this uplink measured — our own heartbeat was starving
    the walk. It returns to 1 Hz when the walk finishes.

  **`param_count` is treated as a hint, never as the truth.** The download used
  to end the moment every index below the reported count was stored, so one
  under-reported (or missing) count stopped it *permanently* — that is what
  produced the "only 13 parameters" stall, and an earlier "only 2". Now the
  frontier advances past every index that is answered **or abandoned**, and the
  table is only declared finished after **6 consecutive probes past it come back
  unanswered**. An index that never answers goes into a small skip ring instead
  of being re-picked forever, and a 25 s stall watchdog recovers a jammed walk.
  Simulated: a vehicle claiming 13 while holding 500 now fetches all 500, a
  vehicle reporting no count at all still completes, and a vehicle with three
  permanently dead indices still fetches every other one.

  Simulated against the measured ~30 B/s uplink with a 1002-entry ArduPilot
  table: **all 1002 arrive in ~825 s at 1.21 params/s**, using 19 B/s of uplink
  with 0 congested replies. Slow, but it is the link's own rate — and unlike
  every earlier version, it finishes.

  While fetching, a 3 px bar runs under the search row and the title shows
  `343/1002`; a dim line above the footer carries `tx 41 rx 38 1.2/s` (requests
  sent, replies accepted, rate). The list populates **live, Mission Planner
  style** — you watch parameters appear top-to-bottom instead of staring at a
  spinner. `rx` is also the answer to "why is nothing loading": it counts
  `PARAM_VALUE` frames that passed CRC and were stored, so if it climbs, the
  store genuinely has them.

* **Groups, with search** — the page is a two-level browser. Opening it shows a
  **scrollable list of groups** built from the ArduPilot prefix before the first
  `_` (`ATC`, `BATT`, `EK3`, `SERVO1`, …), each row carrying its parameter count
  and a `>` chevron, with `ALL` on top (up to 40 sorted groups). Clicking a group
  drills into just that group's parameters; **hold** steps back out to the group
  list, and holding again leaves for the Parameters menu — so you never fall off
  the page by accident. A scrollbar on the right edge shows there is more below.

  The **Search** row is always the first row: it opens the keyboard and filters
  **globally**, ignoring whichever group is being browsed (typing `RAT` finds
  every matching parameter in the table, not just the current group's), and a
  live `matches/total` counter sits above the footer. Search and groups are
  mutually exclusive by design — a search flattens the table — so holding back
  from a search clears the filter and returns you to the group list. Rows
  highlight the selection, show the value right-aligned, and the whole page
  repaints diff-wise, so values refresh at 4 Hz without flicker.

### Commands — Menu → Commands

Four rows: **Arm**, **Disarm**, **Return to launch**, **Test link**, **Back**.
Each one queues a `COMMAND_LONG` (Arm/Disarm = `MAV_CMD_COMPONENT_ARM_DISARM` 400
with param1 1/0, RTL = `MAV_CMD_NAV_RETURN_TO_LAUNCH` 20) addressed to the
vehicle system/component learned from its `HEARTBEAT`.

**Test link** sends `MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES` (520) — read-only,
always ACKed by ArduPilot, and it touches neither arm state nor flight mode, so
**no RC switch, switch position or failsafe can suppress or veto it**. That is
what makes it the decisive separator:

| Test link | Arm | conclusion |
|---|---|---|
| `uplink OK - FC answers commands` | `DENIED`/`FAILED` | uplink fine — **the FC is refusing to arm** (RC switch, pre-arm, safety switch) |
| `uplink OK - FC answers commands` | `no ACK in 8 tries` | commands arrive but arming specifically is unanswered — check `ARMING_CHECK`, safety switch, and RC arm switch |
| `no ACK in 8 tries` | `no ACK in 8 tries` | **nothing reaches the FC at all** — link or `SYSID_MYGCS` |
| `uplink OK` | works | all good |

### The RC transmitter can override the GCS — but it still ACKs

A physical switch really does take priority over the GCS in ArduPilot, in two
ways:

* **`RCn_OPTION` = 41 (`ArmDisarm`)** makes an RC switch the authority on arm
  state. If that switch is in the *disarm* position, an arm command from the GCS
  is either refused or undone on the next loop — the vehicle will not stay armed
  no matter how many times you send it.
* **`FLTMODE_CH`** makes an RC switch the authority on flight mode. ArduPilot
  continuously applies the switch position, so a GCS mode change (e.g. RTL) is
  reverted immediately — it can look like the command "did nothing".

Crucially, **both of those still produce a `COMMAND_ACK`** (`DENIED` /
`TEMP_REJECTED`, or `ACCEPTED` followed by an instant disarm). The vehicle
complains; it does not go silent. So a page showing `no ACK in 8 tries` is *not*
RC override — it means the frame never got there. The distinction is the whole
point of the `acks` counter:

* `acks` climbing → commands are reaching the FC, so any refusal is the
  vehicle's choice (RC switch, pre-arm, `ARMING_CHECK`). Read the `MAV_RESULT`
  and the `PreArm:` text on the page.
* `acks 0` → the FC never spoke. Nothing about switches or arming matters yet.

One more way ArduPilot silently ignores a GCS: **`SYSID_MYGCS`** is the sysid the
autopilot accepts commands from (default **255**). This GCS sends `255`, so the
default works — but if that parameter has been changed, every command is dropped
**without any ACK or error**, which looks identical to a dead uplink. Check it
alongside the `SYSID_THISMAV` the heartbeat reports.

**Commands are resent until the vehicle answers.** MAVLink expects a GCS to
repeat `COMMAND_LONG` with an incrementing `confirmation` field until a
`COMMAND_ACK` comes back; the page used to fire exactly one frame and hope.
On an ELRS uplink that delivers ~1 frame/s that is a coin flip, and the failure
mode was invisible: the vehicle never received it, so it never complained — the
page simply "did nothing". Now it retries every 1.2 s up to **8 attempts**
(`CMD_RETRY_MS` / `CMD_MAX_TRIES`), stops the moment a **matching** ACK arrives
(it compares the ACK's command id, so an unrelated ACK can't cancel the wait),
and keeps waiting through `MAV_RESULT_IN_PROGRESS` (5) because ArduPilot sends
the final verdict afterwards.

The strip under the mode line always says which of these happened:

| strip text | meaning |
|---|---|
| `cmd 400 sent, waiting ack 2/8` | on the wire, being retried |
| `cmd 400: ACCEPTED` / `DENIED` / `FAILED` … | the vehicle's own `MAV_RESULT` |
| `cmd 400: no ACK in 8 tries` | all frames left, nothing ever came back |
| `cmd 400: TX failed (socket)` | `beginPacket`/`write`/`endPacket` failed |
| `cmd 400 NOT sent - no uplink` | refused locally, `mavReady()` was false |

A permanent diagnostic line above the footer reads:

```
tgt 192.168.4.1:14550  tx 12/0  acks 0
```
where `tx OK/failed` counts frames the socket actually accepted (this used to be
unchecked — a failed send was reported as delivered) and `acks` counts **every**
`COMMAND_ACK` ever parsed, whatever it was for. That line separates the two
cases that look identical on screen:

* `tx` climbing, `acks 0` → frames leave the GCS and the vehicle never answers.
  A one-way (downlink-only) link, or the FC ignoring the frames — no amount of
  retrying fixes this, and it is a *radio/vehicle* problem, not a GCS one.
* `acks` climbing but the command never resolves → the ACK is arriving and not
  being matched, i.e. a software problem on this side.
* `tgt` showing `0.0.0.0` → no uplink target was ever learned; nothing is sent.

If the telemetry source is not MAVLink the page says so instead of showing a
mode: `CRSF: set Telemetry>MAVLink`. That is the most common reason the page
appears dead — `tlmSource` defaults to CRSF, and with a non-MAVLink source there
is no uplink to send anything on. A **negative result is information**: `DENIED`
or `FAILED` means the command arrived and the flight controller refused it, and
the reason appears on the HUD as a `STATUSTEXT` banner and on this page above
the diagnostics line (e.g. `PreArm: Hardware safety switch`). Arming a real
vehicle also needs its pre-arm checks to pass — GPS/EKF/home, throttle low,
safety switch — which is a vehicle condition, not a GCS one.

### Map screen (Menu → Map)

A u-center-style **world map**: black ocean with white coastline outline,
equirectangular (full −180…180 lon / 90…−90 lat), 320×160, centred below the
status bar. Two positions are plotted:

* **own** — the GCS operator position from the Pico's GPS (`gps:` messages):
  a **blue ring + dot while locked**; if the satellite drops, the last known
  position stays on the map but turns **red** (it disappears only if no
  position was ever received),
* **veh** — the vehicle from telemetry GPS (≥4 sats, fresh), a red circle with
  an amber crosshair.

The two-line footer shows a **GPS heartbeat dot** plus own lat/lon + sats/hdop
on top — the dot **pulses while `gps:` messages are arriving** and sits solid
dim once the beat stops — and the vehicle position with **great-circle range
and bearing** below (e.g. `veh 51.51000N 0.12900W  3.2km 25deg`). The base map
is blitted once on entry and every refresh after that is diff-driven: pins
repaint only when they moved or changed colour and each footer line only when
its own text changed — nothing is cleared on a timer, so there is no flicker
(2 Hz polling). Missing positions read `own: no GPS fix` /
`veh: no telemetry fix`.

The land mask lives in `src/worldmap.h` — 1 bit/pixel, 6.4 KB of flash — and is
generated from Natural Earth 110 m coastline data (public domain):

```sh
# needs Python 3 and ne_land.geojson in the repo root
python genmap.py
```

`genmap.py` rasterises the GeoJSON onto the grid with an even-odd scanline fill
(it owns the lat/lon→pixel mapping, so the projection is exact) and
**self-validates before writing**: latitude range, a land-pixel budget, and 12
known land/ocean points — it refuses to emit a geographically wrong map.

## Controls (Pico encoder/button OR touch)

The Pico sends **absolute** positions (`rt:1`, `rt:2`, …) which the CYD turns
into deltas; short/long click map to select/back. The resistive touch works too
(drag = scroll lists, tap = select). Per screen:

| Screen | Rotate | Short click | Long click (600 ms) |
|---|---|---|---|
| **HUD** | — | dismiss alert banner, else open Menu | open WiFi screen |
| **WiFi list** | move selection | join network (open / password) | HUD if connected, else Network menu |
| **Known networks** | move selection | join with stored password (no scan needed) | back to Network menu |
| **Settings** | move / adjust | enter row (or brightness edit) | exit edit, then back to Menu |
| **MSC mode** | — | — | unmount + exit, back to Settings |
| **Info** | — | — | back to Settings |
| **Password keys** | move cursor | type char / DEL / SPC / ESC / OK | back (cancel) |
| **Menu** | move selection | activate item | back to HUD |
| **Network** | move selection | Wi-Fi / rescan / forget / back | back to Menu |
| **Telemetry** | move selection | cycle protocol/transport · edit port/host · back | back to Menu |
| **Numeric keypad** | move cursor | press key (OK commits) | cancel → Telemetry |
| **LEDs** | move selection | toggle red / green / back | back to Menu |
| **Parameters** | move selection | Basic tuning / full list / back | back to Menu |
| **Basic tuning** | move row / adjust value | enter edit → save value | cancel edit → Parameters |
| **Full list** | move / scroll (adjust while editing) | search row / open group / edit → save | cancel edit → group list → Parameters |
| **Commands** | move selection | Arm / Disarm / RTL / back | back to Menu |
| **Map** | back to Menu | back to Menu | back to Menu |
| **Meshtastic** | scroll the node DB | refresh (re-read the radio) | back to Menu |

Menu items: Resume HUD · **Telemetry ›** (protocol, transport UDP / UDP+IP /
TCP, port + host IP on a numeric keypad) · **Parameters ›** (basic tuning +
searchable full list) · **Commands ›** · **Map ›** · **Settings ›**
(**Network ›** · **LEDs ›** · brightness · dark mode · auto-dim · MSC mode ·
**Info ›**) · **Meshtastic ›** (boot stage, basic info + node DB).

## MSC mode - microSD over UART

`Settings → MSC mode` mounts the card and switches UART0 (GPIO1 TX / GPIO0 RX)
to **921600 baud**; long-press exits and restores the 115200 debug console. The
SD slot shares the display's SPI pins physically but is driven from the ESP32's
second SPI host (HSPI re-matrixed onto the card's wires), so the screen and
touch stay fully alive during transfers. Core-0 log prints are muted in this
mode so they cannot corrupt the stream.

Run the PC-side tool (Python 3, `pip install pyserial`):

    python tools/msc_gui.py

Pick the serial port → **Connect** (expect the `mavcyd-msc/1 sd=ok` PONG) →
browse, double-click folders, upload / download / delete / make directories.
Framed protocol (`0xAA 0x55` sync, xor checksum) is documented in
`src/msc_link.h`; wiring: adapter RX ← GPIO1,
TX → GPIO0, GND ↔ GND.

## Protocol (UART 115200, newline-terminated ASCII)

Active MicroPython dialect:

| Line | Meaning |
|---|---|
| `rp_ok` | Pico booted |
| `rt:3` / `rt:-2` | absolute encoder position |
| `rt_max` / `rt_min` | encoder ran past ±20 (counter reset) |
| `rt_click` | button short press |
| `rt_long_click` | button held ≥ 600 ms |
| `bat:4.12` | GCS battery voltage (every 5 s) → header icon |
| `bat:charging_started` / `bat:charge_stopped` | charger state → ⚡ bolt |
| `gps:51.5074,-0.1278,9,0.9` | GCS GPS fix: lat, lon, sats, hdop (1 Hz) → map "own" pin |
| `gps:nofix` | GPS module has no fix |
| `hb` | optional heartbeat — see below |
| `led1:on` / `led1:off` / `led1:pulse` | **CYD → Pico** — red LED (`Menu → LEDs`; handled by `pico_fw.py handle_cmd`) |
| `led2:on` / `led2:off` / `led2:pulse` | **CYD → Pico** — green LED |

**Bundles:** messages are queued ~20 ms and flushed as one `|`-separated
line, e.g. `rt:3|rt_click|gps:51.5074,-0.1278,9,0.9`. The CYD splits on `|`
before dispatching (the receive buffer is 256 bytes; a longer line is dropped
whole rather than processed corrupt).

**GPS:** the Pico reads NMEA `GPGGA`/`GNGGA` on **UART1 (GP8 TX / GP9 RX,
9600 baud)**, verifies the checksum, and reports at 1 Hz. The CYD keeps the
last fix for 3.5 s (missed reports) before treating it as absent.

The legacy Arduino dialect (`E:<n>`, `S`, `B:1..3`, `HB`, `PICO:BOOT` from
`src/pico_main.cpp`) is still parsed, so both firmwares work.

### Optional: heartbeat for live link status

With the GPS firmware, `gps:` status arrives every second (and `bat:` every
5 s), so the CYD's link dot stays green on real traffic alone — no heartbeat
needed. If you strip those, add this to your MicroPython loop to keep the dot
honest (green = heard from within 3 s, grey otherwise):

```python
# near the top, after last_key_state = 1:
last_hb = time.ticks_ms()

# at the end of the while True: loop (before time.sleep_ms(2)):
if time.ticks_diff(time.ticks_ms(), last_hb) >= 1000:
    uart.write(b"hb\n")
    last_hb = time.ticks_ms()
```

With `hb` flowing, the dot shows green = heard from within 3 s, grey otherwise.

## Wiring

| Pico | CYD 2432S028R |
|---|---|
| GP0 (TX) | GPIO22 (RX, free header pin) |
| GP1 (RX) | GPIO27 (TX, free header pin) |
| GND | GND |

Both are 3.3 V logic — connect directly. **Common ground is mandatory.**
Power the Pico from its own USB (recommended: also gives debug serial).

| Pico | Device |
|---|---|
| GP2 / GP3 / GP4 | encoder CLK / DT / SW |
| GP5 / GP6 / GP7 | buttons 1 / 2 / 3 |
| GP25 | onboard LED — blinks on every event (Pico W: set `PIN_LED` to -1) |

Encoder and buttons: other side to **GND** (internal pull-ups are enabled).
If your encoder module has separate `+` pins for the switch, leave them
unconnected — only the switched pins matter.

Pins, debounce and direction (`ENC_INVERT`) are constants at the top of
`src/pico_main.cpp`; CYD-side pins are in `src/input_link.h`.

### GCSio I/O board (ESP32-S3)

`hardware/GCSio.net` is a custom PCB that replaces the Pico: an
**ESP32-S3-WROOM-1** (`U7`) runs `src/gcsio-fw/gcsio_main.cpp` and speaks the same
`input_link.h` protocol, so the CYD firmware is unchanged.

| GCSio | Signal | Notes |
|---|---|---|
| GPIO17 / GPIO18 | link TX / RX | → CYD (header `UART3`, 3.3 V) — the input link |
| GPIO39 / GPIO40 | GPS TX / RX | header `UART2` (5 V), 9600 8N1 NMEA |
| GPIO21 / GPIO1 / GPIO2 | encoder A / B / SW | CLK / DT / KEY |
| GPIO13 | SW2 | wired as a dedicated "back" (`B:1`) button |
| GPIO48 / GPIO47 | LED1 / LED2 | see the swap note below |
| GPIO12 | `D4 "TEST"` | blinks on every event |
| GPIO4 | battery ADC | `R9` 27k / `R11` 100k → **×1.27** |
| GPIO8 / GPIO9 | I2C | INA219 @ `0x40` (0.1 Ω shunt) is preferred for `bat:` |
| GPIO6 | charger `/CHRG` | LTC4054, **active low** |
| GPIO5 / GPIO41 | charger PROG | 10 k → ~100 mA each; drive high to shut a charger off |
| GPIO39 / GPIO40 | `UART0` | the GPS — RX / TX, via the GPIO matrix (see below) |
| GPIO43 / GPIO44 | — | the old `DEBUG2` header; **now unused** (UART0 moved to the GPS) |

Two hardware traps the ported firmware works around:

* **The battery divider rails at full charge.** ×1.27 puts 3.31 V on the ADC pin
  at 4.2 V, the very top of the S3's range, so `bat:` comes from the INA219 when
  it answers and only falls back to the ADC.
* **`/CHRG` polarity is inverted** vs `pico_fw.py`: the LTC4054 output is
  open-drain and goes LOW while charging.

`/enable5V` (GPIO11) is **not** a trap — it drives `Q4`→`Q5` and must be taken
HIGH or the switched +5 V rail (`5VOUT1` / `UART2.1` / `USB1.1` / `D3`) never
comes up at all. `R16` is an optional bypass jumper and is **not fitted**.

### Battery internal resistance (DCIR)

`Q5` switches the whole +5 V load, so it doubles as a clean, software-controlled
**load step** — which is exactly the stimulus a DCIR measurement wants. The S3
and the boost run from the boost output *ahead* of `Q5`, so this MCU survives
the toggling.

It **runs automatically 4 s after boot** (`DCIR_AT_BOOT_MS`), or on demand: hold
**SW2** for 1.5 s, type `dcir` on the J1 USB console, or send it over
the link. The firmware steps +5 V off/on
`DCIR_CYCLES` times, settles `DCIR_SETTLE_MS` each way, and averages `V`/`I` from
the INA219 (configured for 128× averaging during the measurement) to give
`R = dVbat/dI`. It also emits `res:<mΩ>` on the link, which the CYD ignores.

Read the number with these caveats:

* it is **pack + path, not the cell**: `cell(s) + FS8205A + SW1 + wiring`, so
  expect **~100–160 mΩ**, not the 15–25 mΩ of the bare 18650s. Because
  `inaRead()` adds the shunt drop back, the 0.1 Ω `R4` is *not* in the answer —
  forget that step and you would over-read by exactly 100 mΩ.
* it needs a **real load on the switched rail**. With nothing in `5VOUT1`/`USB1`
  the step is only `D3` plus leakage and you get "no usable step".
* it runs whether or not the pack is charging — the shunt sees only the load
  current, and a *constant* charger current **cancels out** of `dV/dI`
  (`Vbat = OCV − (I_shunt − I_chg)·R_int`). It only skews once the LTC4054 leaves
  CC for the CV taper, and that case is flagged in the output. This matters
  because **`J1` feeds `PWRIN`**, so simply plugging a PC into the USB port is
  enough to start the chargers.

  Because of that boot run, the display will blink through 4 power cycles at
  boot if the CYD is powered from `5VOUT1` — set `DCIR_AT_BOOT_MS 0` to stop it.
* toggling +5 V **power-cycles anything on `5VOUT1`** — including the CYD if that
  is how it is powered. The measurement still completes and reaches the console.

### Debug console (USB only)

Plugging the **J1** USB header into a PC gives a 115200 serial console. `Serial`
is the USB port (GPIO19/20, USB-Serial-JTAG). USB writes are skipped while no
host is attached, so a bare board never stalls on a full FIFO.

**There is no `DEBUG2` mirror any more.** The S3 has three UARTs and this board
wants four ports, so exactly one has to be software — and the GPS, a continuous
9600 stream with no framing slack, was the worst possible choice for that (the
console is the best). UART0 now drives the GPS on GPIO39/40 through the GPIO
matrix, which leaves the `DEBUG2` header (GPIO43/44) **silent**. If you were
using that header to watch the log, use the J1 USB port.

Verbose logging is **on by default**: a status line every 2 s plus a trace of
every line sent to the CYD. `verbose off` silences it. `help` lists everything:

| Command | What it does |
|---|---|
| `help` / `?` | list the commands |
| `verbose [on\|off]` | periodic status line (default on) |
| `status` | uptime, heap, encoder, rail, charger, battery, last CYD message |
| `bat` | battery volts / current / power, plus the ADC cross-check |
| `amps` | battery current only |
| `chg` | charger state + charge-current picture |
| `pwr [on\|off\|cycle]` | drive the +5 V rail (`Q5`) by hand; no arg reports state |
| `dcir` | battery internal resistance |
| `ina` | INA219 raw + decoded registers, incl. the overflow flag |
| `i2c` | scan the bus (`0x40` INA219, `0x50` EEPROM, baro header) |
| `enc` | encoder position + switch levels |
| `gps [on\|off]` | hand UART0 to the GPS / release it |
| `gps raw` | dump the raw NMEA for 5 s |
| `gps raw hex` | the same dump in hex — separates a baud mismatch from dropped bytes |
| `gps baud <rate>` | set the UART baud live (4800..115200) — no rebuild |
| `gps psm [on\|off]` | re-send / disable the u-blox power-save config |
| `led1` / `led2 on\|off\|pulse[:n]` | the LED connectors |
| `buzz [ms] [freq]` | buzzer test — passive part, LEDC square wave (default 150 ms @ 2731 Hz) |
| (buttons) | every press of the encoder switch or SW2 ticks the buzzer @ 4096 Hz, 28 ms |
| `ct62 ...` | talk to the HT-CT62's ESP32-C3 — see below |

The verb is separated by the first `:` or space, so `pwr off`, `pwr:off` and the
CYD's own `led1:on` all parse the same way, and the same commands are accepted
over the CYD link (which only suppresses "unknown command" replies).

**Charging current is not directly measurable on this board.** Both the cell and
the two LTC4054 outputs meet at `/BAT+`, which is *upstream* of the 0.1 Ω shunt —
so `R4` sees the **load** current, not the charge current. `chg` therefore reports
the *programmed* value (1000 V / `R_PROG`; `R34`/`R36` are 10 k → 100 mA each)
and infers the battery current from it. To measure it properly the charger
outputs would have to be routed *through* the shunt, or get a second shunt.

### HT-CT62 (ESP32-C3) link

The S3 reaches the CT62's C3 over **UART2** (`GPIO16` RX / `GPIO15` TX, 8N1) and
owns its `EN` (`GPIO38`) and `BOOT` (`GPIO7`) straps, so the module can be tested
and reset straight from the console:

| Command | What it does |
|---|---|
| `ct62 status` | link counters, last-heard age, EN / BOOT state |
| `ct62 ping [n]` | comms test — prints each round-trip in ms plus a verdict |
| `ct62 id` / `ct62 raw <text>` | ask it to identify itself / send raw text |
| `ct62 nodedb` | dump the mesh node DB (patched Meshtastic only) — see below |
| `ct62 proto [sec]` | test the Meshtastic PROTO api over the app link (patched image only) — see below |
| `ct62 mon [on\|off]` | mirror CT62 traffic on this console |
| `ct62 reset` | pulse `EN` so the C3 re-runs its firmware |
| `ct62 boot` | `BOOT` low + `EN` pulse → the C3's ROM downloader |
| `ct62 hold` / `release` | hold the C3 in reset / let it run again |
| `ct62 mesh` | boot Meshtastic via the launcher, watching the pack and holding the C3 if the rail collapses |
| `ct62 mode <slot>` | boot `meshtastic` \| `rocketview` \| `launcher` via the launcher |
| `ct62 menu` | show the C3 launcher's `[SELECT APP]` menu |
| `ct62 launcher` | request `[SELECT APP]` from Meshtastic (`BOOT` strap; patched image only) |

Example, with both boards flashed:

```
ct62 status
ct62 ping 5          ->  C3 ping: 5/5 replied  -- link OK
ct62 id              ->  C3 says: ct62 v0.2 ESP32-C3 A1B2C3D4E5F6
ct62 blink 5         ->  the MODEM LED pulses five times as a visual ack
ct62 mon on          ->  live view of both directions
```

`ct62 nodedb` asks a **patched** Meshtastic
(`src/rocketview/meshtastic/MavCydLink.h`) to dump its mesh node DB, one line
per node — the quickest way to see who the radio has actually heard:

```
ct62 nodedb
  C3< nodedb 3
  C3< node 433abcd1 A1B2 My Node          snr=-7.2 hop=0 fav=1 self age=?
  C3< node 9e88c0f3 C0F3 Base Station     snr=-11.4 hop=1 fav=0 age=42s
  C3< node 7a10de22 DE22 Relay            snr=4.8 hop=2 fav=0 mqtt age=310s
  C3< nodedb end
```

`age` is seconds since that node was last heard and needs a synced clock (GPS
or net); without one it prints `?`. A **stock** image ignores `nodedb`, so the
console reports no reply.

`ct62 proto` tests the **Meshtastic client API** that shares the app link. The
link carries framed protobuf as well as the ASCII verbs
(`94 C3 <len16 BE> <payload>`, Meshtastic's stream API), so this sends the real
`want_config_id` handshake and reports the `FromRadio` stream — a full protocol
round-trip, not just a link check:

```
ct62 proto
  C3 proto test - window 6s
  proto: -> ToRadio.want_config_id=1   (frame 94 C3 00 02 18 01)
  proto< node_info        len=25
  proto< my_info          len=14
  proto< config           len=6
  proto< moduleConfig     len=6
  proto< channel          len=4
  proto< metadata         len=12
  proto< config_complete  len=4
  proto: 7 frame(s)  my_info=yes my_node=0x433ABCD1 nodedb=3  node=1 chan=1 cfg=1 mod=1 log=0 other=1
  proto: COMPLETE (config_complete_id seen) - proto path OK
```

`ct62 proto listen` does the same but sends nothing, so it shows only what the
node emits on its own. If nothing comes back, the command says so and points at
`ct62 mesh` / `ct62 ping` and the proto-on-Serial1 image.

The C3's firmware is `src/rocketview/ct62-rx/ct62_main.cpp`; it answers
`ping` / `id` / `echo` / `blink` / `led`, and sends `ct62:hb` every 5 s
unprompted so the S3 can see it is alive without asking. Its 2 s verbose line
shows the C3's age (`C3:3s`, or `C3:--` if never heard).

### Meshtastic tab — Menu → Meshtastic

**Starting it.** The C3 is held in reset at power-up (its bring-up browns out
the rail), so nothing is read from it until you ask. Opening the tab shows a
prompt — `Start Meshtastic?` / `click:yes  hold:no`. **Yes** hands straight to a
**boot console**: the CYD sends `ct62 mon on` → `ct62 mesh` → (once the radio
answers) `ct62 mon off`, and while that runs the S3's own console is mirrored
onto the screen — 14 lines, newest at the bottom, the whole bring-up exactly as
it appears in a PC terminal. When the node answers, the console pane hands over
to the node list by itself. `hold` at the prompt just backs out.

A read-only view of the radio on the CT62, fed entirely by the S3 over the
input link (`msh:` lines) — the CYD never talks to the radio itself.

* **Boot stage** — what the S3 is doing: `launcher [SELECT APP]` →
  `booting meshtastic ...` → `opening the proto link ...` → `reading config ...`
  → `ready` (green), or `no answer - check the link` (red). If the C3 is still
  held in reset the line reads `radio is held in reset` — and **clicking starts
  it**.
* **Node list** — the app's `NODES n` strip with our own node number and the
  radio's firmware, then one row per node it has heard. Rows are **names, not
  ids**: `<long name> <short> <snr> dB <hops>h`, `*` = favourite, `>` marks our
  own. The hex node id is deliberately kept off the list — it is identity, and
  identity belongs on the detail screen. The encoder scrolls and the footer shows
  the window (`1-9/12`).
* **Node detail** (click a row) — the full id the way Meshtastic writes it
  (`!a1b2c3d4`), the short name, SNR and role; **how far away it is**
  (`direct` = 0 hops, heard by our own radio); battery % and volts when the node
  reports `DeviceMetrics`; and a fourth line of **sensor telemetry** —
  temperature, humidity, pressure — for any node that broadcasts
  `EnvironmentMetrics`.

Telemetry is decoded on the S3 from two different places, because Meshtastic
splits them: `DeviceMetrics` rides along in `NodeInfo` (and again live in a
`TELEMETRY_APP` packet), while `EnvironmentMetrics` **never appears in `NodeInfo`
at all** and only arrives in that packet. The CYD shows what it has and hides
the rest — a node with no sensor simply shows three lines instead of four.

The numbers come from the S3 running the Meshtastic **proto** handshake
(`ct62 proto`, above), decoding `my_info` / `metadata` / `node_info` and
forwarding them as `msh:` lines. It runs automatically at the end of
`ct62 mesh`, and on **click** (which sends `msh` back over the link). That
request also **releases the C3 if it is held in reset**, and is rate-limited to
one handshake every 3 s — so hammering the button can't flood the link (that
used to crash the S3). **Hold** returns to the Menu.

### Messaging

The tab is a small pager. From the node list, **click a node** to open its
detail page — node number, SNR, hops and favourite flag — with four actions:

| action | what it does |
|---|---|
| `Send message` | opens the on-screen keyboard (same one the Wi-Fi password uses) and sends a **TEXT_MESSAGE_APP** to that node |
| `Messages` | that node's thread, newest at the bottom; `>` = sent, `<` = received |
| `Refresh radio` | re-reads the node DB and polls for queued messages |
| `Back` | back to the node list |

Inbound messages appear on the list as an unread counter (`+2`) next to the
node and a total in the `NODES` strip. Opening a thread clears that node's
count. Up to 24 messages are kept in RAM, newest first.

Wire path (the CYD still never touches the radio):

```
CYD  --msgsend:<hex>,<text>-->  S3  --ToRadio.packet-->  CT62
CYD  <--msg:<hex>,<text>-------  S3  <--FromRadio.packet--  CT62
CYD  <--msgsent:<hex>,ok|err---  S3  <--Routing (ack)-----
```

The S3 builds `MeshPacket{ to, channel, decoded = Data{ portnum = 1, payload },
id, want_ack }` by hand (the same protobuf walkers used for the handshake, just
writing instead of reading) and reads `FromRadio.packet` back, forwarding
text messages as `msg:` and delivery acks (portnum 5, `Routing.error_reason`)
as `msgsent:`. It opens a PhoneAPI client session first if it does not have
one, since the radio only accepts `ToRadio.packet` once a client has completed
`want_config`. A heartbeat keeps that session alive while polling.

### The IO board's button, and why the encoder is polled

The IO board's physical button (SW2) is **context-sensitive**:

| where you are | what the button does |
|---|---|
| a keyboard is open (Wi-Fi password, param search, mesh compose) | **CAPS LOCK** |
| the Meshtastic tab (list / node detail / thread) | **refresh the radio** (`msh` + `mshpoll`) |
| anywhere else | **back** |

The encoder is **polled, not interrupt-driven**. It used to be a `CHANGE`
interrupt, and that was the cause of the `MMU entry fault` /
`Stack canary watchpoint triggered (IDLE0)` crashes: a mechanical encoder
bounces, so turning it produced bursts of interrupts, and an interrupt landing
while core 0 sat in its IDLE task ran on IDLE0's small stack. The main loop now
free-runs at kHz (see below), so polling decodes a hand-turned encoder easily.

### The radio work runs on core 0

`c3Proto` / the `ct62 mesh` boot walk / message send+receive block for **seconds**
and spin on the C3 UART. That used to run inside the Arduino `loopTask`, so every
encoder detent, console byte and status tick queued behind it. It now runs in a
dedicated task on **core 0** (`src/gcsio-fw/msh_task.h`) — the loop only *posts* a
job and moves on, and while the task is busy the loop keeps off the C3 UART
altogether. `Serial1` goes out from two cores now, so `sendLine()` takes a mutex.

Outbound messages are shown immediately (optimistic local copy) and the
`msgsent:` ack updates the record.

**Leaving and re-entering the tab does not restart the radio** — if it is
already up you land straight back on the node list (and a poll is sent to pick
up anything that arrived while you were away). The **last row of the node list
is `-- Shut down radio --`**: select it with the encoder (or tap it) to stop
Meshtastic and hold the C3 in reset, which is what brings the `Start
Meshtastic?` prompt back.

**The keyboard has a CAPS key.** The old layout spelled out a second set of rows
in capitals, making it seven rows tall; a CAPS lock replaces that, so there are
five rows (fewer, taller keys) plus a symbol row, and the function row is
`DEL · SPC · CAPS · ESC · OK`. CAPS lights orange while it is locked and only
affects letters. It resets each time the keyboard opens.

**Source layout:** the whole tab (node list, boot console, splash, detail,
thread) lives in **`src/mesh_ui.cpp`** — declared in `src/mesh_ui.h` — so
`main.cpp` stops growing. Geometry, the theme palette and the `Screen` enum are
shared through **`src/cyd_ui.h`**; `main.cpp` lends the module a few services
(`uiGoScreen`, `uiDrawStatus`, `uiSendLink`, `uiCurrentScreen`, `uiComposeOpen`)
and otherwise only dispatches.

**The S3 only has three UARTs** — UART0, UART1 (the CYD link) and UART2 (the
CT62) — and this board wants four serial ports, so exactly one has to be software,
and *which* one matters:

| port | baud | if it drops a byte | verdict |
|---|---|---|---|
| CT62 app link | 115200 | mid-frame, no framing slack | must be hardware |
| CYD link | 115200 | UI-critical, bidirectional | must be hardware |
| console | 115200 | human-paced, cosmetic | *could* be software |
| GPS | 9600 | **continuous stream, no slack** | must be hardware |

The GPS had been given the software UART, which is the worst possible choice for
it — a continuous 9600 stream with zero framing tolerance, sampled by a
busy-waiting task on **core 0**, the same core as the radio and telemetry tasks.
It showed: the output came back as line-shaped garbage.

**UART0 now drives the GPS** (`gpsOn()`), routed onto `GPIO40` RX / `GPIO39` TX
through the **GPIO matrix**. A UART is not tied to its default pins, so the pins
were never the constraint — the *peripheral* was. That costs the `DEBUG2` header
(`GPIO43/44`), which is now silent; the console is the J1 USB port. `gps on` /
`gps off` create and destroy the port at runtime, and it is **enabled at boot**
(`GCSIO_GPS 1`).

### GPS power saving

The module is a **u-blox M6 Neo**, so at `gps on` the firmware *configures* it
over the same two wires (`GPIO39`, the UART0 TX) and puts it into power save:

| UBX frame | effect |
|---|---|
| `CFG-RATE` | measRate = 1000 ms — 1 Hz instead of several |
| `CFG-PMS` | Power Save Mode, cyclic tracking (period 1 s, on-time 200 ms) |
| `CFG-CFG` | save the config, so it survives a power cycle |

It is applied **before** any NMEA is expected, so the config TX cannot collide
with the receiver. `gps psm` re-sends the config and
`gps psm off` disables it at runtime; set `GPS_UBX_PSM 0` to remove it at build
time (a non-u-blox module simply ignores the frames, so leaving it on is safe).
`gps raw` dumps what the module is producing.

**`CFG-CFG` must be twelve bytes** — `clearMask` / `saveMask` / `loadMask`. It
used to be sent with a length of **0**, which is a malformed message: a u-blox
parser takes the length field at face value, so a frame whose length disagrees
with its id can desync the parser mid-stream, and the bytes that get eaten as the
next payload can leave the receiver on a *different port configuration*. The
symptom of exactly that is bytes arriving that are not NMEA — i.e. line-shaped
garbage in `gps raw`.

**The baud is a runtime value, not a compile-time one.** `gps on` listens at
`gpsBaud` (9600 by default) and `gps baud <rate>` changes it live through
`Serial0.updateBaudRate()` — nothing is rebuilt, or even restarted:

    gps baud 38400
    gps raw

Sweep `4800 / 9600 / 19200 / 38400 / 57600 / 115200`. `gps raw` already tells you
which case you are in: **no bytes** is wiring or power, **bytes with no `$`** is
the wrong baud, and real `$..GGA` lines mean the receiver is fine and simply
wants sky.

`gps raw hex` dumps the same stream as hex, which tells the failure modes apart:
a **baud mismatch** never produces `24 47` (`$G`) anywhere, whereas **dropped
bytes** show the right letters with `24 47` missing in places. A clean stream
shows `24 47 50 47 47 41` (`$GPGGA`) repeating.

`ct62 boot` saves the jumper work, but the C3's ROM loader only listens on **its
own UART0 and USB**, never on this link. So flashing still goes through headers
**`USB1`** or **`DEBUG1`**: run `ct62 boot`, plug USB into `USB1`, then
`pio run -e esp32-c3-ct62 -t upload`.

Also worth knowing: the schematic nets and the connector labels are swapped —
net `/LED1` (GPIO47) drives the **LED2** connector via `R5`, and `/LED2`
(GPIO48) drives **LED1** via `R32`. `led1:`/`led2:` from the CYD follow the
*connector* labels.

`U1` is an HT-CT62 LoRa module (RocketView / Meshtastic) and is deliberately
**not** driven by this firmware.

## Build & flash

```powershell
pio run -e esp32-cyd              # build CYD
pio run -e esp32-cyd -t upload    # flash CYD (plug in USB)
pio run -e rp2040-pico            # build Pico (first run downloads toolchain)
pio run -e rp2040-pico -t upload  # flash Pico (hold BOOTSEL while plugging in)
pio run -e esp32-s3-gcsio            # build the GCSio I/O board (ESP32-S3)
pio run -e esp32-s3-gcsio -t upload  # flash GCSio (J1 = its USB header)
pio device monitor -e esp32-cyd   # serial monitor
```

No BOOTSEL dance? Flash `.pio/build/rp2040-pico/firmware.uf2` onto the
`RPI-RP2` drive instead.

Dependencies install automatically: `bodmer/TFT_eSPI` (configured via build
flags — no library files to edit) and `XPT2046_Touchscreen` vendored in `lib/`
(the registry copy is outdated and lacks `begin(SPIClass&)`).

## Display troubleshooting (2432S028R)

* White screen → your batch may have the ILI9341 panel: swap
  `-D ST7789_DRIVER=1` ↔ `-D ILI9341_2_DRIVER=1` in `platformio.ini`
* Inverted / washed-out colours → add `-D TFT_INVERSION_ON=1`
* Red/blue swapped → add `-D TFT_RGB_ORDER=TFT_BGR`
* Touch taps offset → adjust `TS_MINX/TS_MAXX/TS_MINY/TS_MAXY` in `src/main.cpp`

## Pico link troubleshooting

* Link dot stays grey → TX/RX crossed? (CYD GPIO27 must reach Pico GP1 and
  CYD GPIO22 to Pico GP0), check common ground, check both sides are flashed
* Pico LED never blinks → open Pico USB serial @115200: you should see
  `PICO:BOOT` and `HB` every second
* Events arrive but the cursor goes the wrong way → set `ENC_INVERT 1`
* Every event doubles → debounce too low for your encoder:
  raise `ENC_DEBOUNCE_US` in `src/pico_main.cpp`

## Telemetry troubleshooting (MAVLink)

The status line under **Menu → Telemetry** is the diagnostic: `status: pkts N ok
N bad N`. `pkts` counts UDP datagrams, `ok` counts frames whose CRC validated,
`bad` counts frames of a *known* message id that failed CRC (unknown ids are
skipped silently).

* `pkts 0` -> nothing on the socket: wrong port, PC/board not on the
  backpack's WiFi, or the backpack is not broadcasting (Link Mode -> MAVLink).
* `pkts N ok 0 bad N` -> the frames are arriving but the CRC rejects them.
  Capture and classify the real bytes:

  ```powershell
  python tools/udpdump.py        # 10 s of raw datagrams -> tools/capture.bin
  python tools/analyze_cap.py    # protocol + CRC-coverage verdict
  python tools/mav_selftest.py   # golden-vector regression test of src/mavlink.h
  ```

  (`tools/capture.bin` is gitignored; close any other listener on 14550 first.)

A real capture looks like `fd 09 00 00 d4 01 01 00 00 00 ...`: MAVLink v2, a
9-byte HEARTBEAT payload, sysid/compid 1/1. Its CRC only validates when the six
header bytes *after* the magic byte are included - a fixed bug used to hash
payload + msgid + `crc_extra` only, which rejected every frame a real vehicle
sends (`ok 0 / bad N`) *and* made ArduPilot silently drop our uplink commands,
so Arm/Disarm/RTL never worked.

Two more wire details the parser now handles: heartbeats from a connected GCS
(`sysid 255`, `MAV_TYPE_GCS`, `MAV_AUTOPILOT_INVALID`) are ignored so they
cannot override the vehicle mode or steal the uplink target, and MAVLink2
truncates trailing zero bytes - a `GPS_RAW_INT` without a fix arrives as 24
bytes instead of 30, so each field group is bounds-checked separately.

### Telemetry arrives but commands/params do nothing

Telemetry is the **downlink**; commands and parameter fetches need the
**uplink** (GCS → vehicle), and on many ELRS setups only the downlink is
actually wired up. Use **Commands → Test link** first (see above): it is
read-only and no switch can veto it, so it isolates the uplink from everything
else in one tap.

The Commands page also prints:

```
tgt 192.168.4.1:14550  tx 12/0  acks 0
```

* `acks 0` with `tx` climbing means the frames are leaving the GCS and **nothing
  ever answers**. That is a one-way link (or an FC that ignores the frames), not
  a GCS bug — retrying cannot help.
* `tgt 0.0.0.0` means no uplink target was ever learned (no packet received).
* `acks` climbing while the command never resolves means the ACK arrives but is
  not matched — a matching/software problem on this side.

Check the ELRS side for bidirectional MAVLink:

| where | what to check |
|---|---|
| ELRS Lua → **Backpack** → Link Mode | must be **MAVLink**, not CRSF passthrough |
| ELRS Lua → **Backpack** → Telemetry | **WiFi** |
| vehicle serial port the RX is wired to | MAVLink **1/2 protocol set**, `SERIALn_PROTOCOL` = 2 (MAVLink2), baud matching, and *not* a port that is RX-only |
| `MAV_RADIO`/`SERIALn_OPTIONS` | the port feeding the RX must not be an RC-input port - the RX's "MAVLink" pin has to reach an actual telemetry port |

A quick independent check that the uplink works at all: send a
`PARAM_REQUEST_LIST` from a laptop on the same WiFi (`tools/udpdump.py` shows
the downlink, and any MAVLink GCS on 14550 will do) — if that also stops after
two parameters, the uplink is the problem and it is not this firmware.

`tools/uplink_test.py` automates that control experiment and needs no CYD at
all. Close the CYD (and any other GCS) first — only one process can receive the
backpack's broadcast on 14550:

```powershell
py -m pip install pymavlink
py tools/uplink_test.py                 # auto-learns the vehicle + sysid
py tools/uplink_test.py --no-command    # read-only probes only
py tools/uplink_test.py --index 40      # which parameter index to read
```

It sends the same three probes the firmware does — `PARAM_REQUEST_READ` by
index, `PARAM_REQUEST_LIST`, and `COMMAND_LONG` — printing every reply and
ending in a verdict. If a **PC** sending perfect MAVLink also gets no answer,
the uplink is broken and no firmware change can help; if the PC is answered, the
radio is fine and the fault is in the CYD. That is what makes it a control
experiment rather than another guess.

## Roadmap (GCS)

1. ✅ WiFi scanner + Pico encoder/button input
2. ✅ Network selection / connection screen (encoder credential entry, NVS save)
3. ✅ Telemetry link — CRSF parsing from ELRS backpack (UDP 14550)
4. ✅ GCS dashboard — artificial horizon, battery, mode, arming, GPS, link
5. ✅ World map screen — coastline outline + GPS pin (Menu → Map); waypoint mission planning still open
6. ✅ Telemetry source switch — CRSF / MSP / MAVLink parsers (iNav + ArduPilot)
7. ✅ MAVLink uplink — Commands page (arm / disarm / RTL) + Parameters (basic tuning table + full parameter list with search, fetched by an adaptive `PARAM_REQUEST_READ` index walk)
8. ✅ GCS battery icon + charging bolt (Pico `bat:` messages)
9. ✅ Telemetry setup screen — protocol + transport (UDP / UDP+IP / TCP) + port/host via a numeric keypad, all in NVS
10. ✅ LED control — Menu → LEDs toggles the Pico's red / green LEDs (`led1:` / `led2:` commands)
11. ⬜ Battery sag alarms, waypoint missions