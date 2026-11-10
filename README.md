# Intercom detector (ESPHome)

**Acoustic** detector for an Aiphone GT-1D intercom. It does not touch the
unit or its wiring. An M5Stack ATOM Echo listens in the kitchen and sends alerts over three
independent channels. In the studio, an ESP32 sounds a buzzer or vibration motor.

```
 KITCHEN                                                 STUDIO
┌──────────────────────────────┐   ESP-NOW (encrypted)  ┌───────────────────────┐
│ ATOM Echo                    │ ─────────────────────► │ ESP32 receiver        │
│  PDM mic → tone_detector     │   broadcast every 3 s  │  buzzer/motor + LED   │
│  LED blue/green/red          │   + on change          │  mute button          │
└──────┬───────────────┬───────┘                        └───────────────────────┘
       │ native API    │ HTTPS POST
       ▼               ▼
 Home Assistant      ntfy.sh → phone app
```

## Layout

```
atom-echo.yaml             transmitter (ATOM Echo)
receiver.yaml              receiver (generic ESP32), YAML only
secrets.yaml.example       secrets template
components/tone_detector/  external component in C++
  __init__.py              YAML schema + codegen
  tone_detector.h/.cpp     ESPHome integration (microphone, entities, flash)
  tone_dsp.h/.cpp          pure algorithm (FFT, tonality, noise, voting), no ESPHome
tests/test_dsp.cpp         host-side tests of the algorithm
```

Tested with **ESPHome 2026.10.2**: `esphome config` and `esphome compile` for both devices.

---

## 1. Installation and flashing

```bash
python3 -m venv .venv && .venv/bin/pip install esphome   # or: uv venv && uv pip install esphome
cp secrets.yaml.example secrets.yaml                     # then fill it in
```

Generate the keys with `openssl rand -base64 32` (API) and `openssl rand -hex 16` (ESP-NOW).
Both YAML files read the **same** `secrets.yaml`, so the ESP-NOW key always matches.

**ATOM Echo** (USB-C):
```bash
.venv/bin/esphome run atom-echo.yaml        # USB the first time; OTA (WiFi) afterwards
.venv/bin/esphome logs atom-echo.yaml       # logs over WiFi
```

**Receiver** (USB). It has no WiFi, so flashing and logs always go over the cable:
```bash
.venv/bin/esphome run receiver.yaml
```

Before flashing the receiver, set `wifi_channel` in its `substitutions:` (see §4). Change the
pins too if your board is different.

### Receiver wiring

| Function        | Pin (default) | Notes |
|-----------------|---------------|-------|
| Buzzer / motor  | GPIO25        | GPIO → 1 kΩ resistor → base of an NPN (2N2222, S8050). Collector to the buzzer's or motor's negative lead; positive lead to 5 V. **For a motor, add a diode (1N4148) in anti-parallel with it.** |
| Status LED      | GPIO2         | The onboard LED on most DevKits. |
| Mute button     | GPIO0         | The board's BOOT button (internal pull-up). |

Use an **active** buzzer, which sounds on plain DC. A passive one would need PWM (`ledc` +
`rtttl`).

---

## 2. Calibration

1. Flash the ATOM and open the logs (`esphome logs atom-echo.yaml`).
2. On first boot there is no stored frequency, so it starts in **learning mode** (blue LED).
3. Ring the intercom, or ask someone to ring it. While it rings you will see lines like:
   ```
   [D][tone_detector] peak= 1046.9 Hz  tonality=0.82  rms=0.01234  noise=0.00051 (x24.2)  HIT
   ```
4. With 8 hits at the same frequency (±40 Hz) within 1.5 s, the frequency is saved to flash
   and the log shows `LEARNED frequency: 1046.9 Hz`. The LED turns **dim green**
   (listening).
5. Ring again. The LED turns **red**, HA shows "Intercom" as ON, the receiver sounds and the
   ntfy notification arrives.

To learn again, press the ATOM's button (press the top of the case) or the "Learn"
button in HA. If nothing rings within **120 s**, it goes back to the previous
frequency on its own, in case you pressed it by accident.

### What to tune (`number` entities in HA, "Configuration" section)

Changes apply instantly and are saved to flash. The entities are "Minimum tonality",
"Volume factor over noise", "Frequency tolerance" and "Hits required".

| Symptom in the logs | Adjustment |
|---|---|
| The doorbell never shows up as "strong" (no log line while it rings) | Lower **volume factor** (4 → 2.5). Check that the `(xNN)` in the log is above the factor. |
| It shows up, but without `HIT`, with tonality around 0.2–0.3 | Lower **minimum tonality** (0.35 → 0.25). This happens when the tone mixes two pitches or has strong harmonics. |
| Intermittent `HIT`: the peak jumps by ±50 Hz | Raise **frequency tolerance** (40 → 60 Hz). |
| Slow to detect, or the ring is short (< 1 s) | Lower **hits required** (8 → 5). Each hit is 64 ms. |
| False positives (microwave, kettle, TV) | Raise **minimum tonality** or **hits required**; lower the **tolerance**. Check the false positive's frequency in the log: if it is far from the learned one, the tolerance rejects it. |

If the `rms=` values stay very low (< 0.0005) even while it rings, raise `gain_factor` in
`atom-echo.yaml`. Once calibrated, you can set `logger: level: INFO` for fewer logs. A
`DSP: N blocks, X us avg` line appears every minute. It is
the real cost of the FFT on the ESP32 and should be a few ms at most.

---

## 3. How it works

### Algorithm (`tone_dsp.cpp`)

For each block of 1024 samples at 16 kHz (64 ms, 15.6 Hz per bin):

1. **Subtract the mean (DC)** and compute the **RMS** (actual loudness, before windowing).
2. Apply a **Hamming window**. Without it, a tone that falls between two bins "smears"
   across the spectrum and its tonality drops.
3. Compute the **FFT** and the power |X[k]|².
4. Find the **peak between 300 and 4000 Hz**. Refine it with **parabolic interpolation**
   (~1 Hz error instead of ±7.8 Hz). This is an addition to your sketch: it makes the
   learned frequency more stable.
5. Compute **tonality** = energy(peak ±2 bins) / energy of the whole range. A pure tone
   gives ~1; white noise gives ~0.05.
6. A block is **"strong"** if RMS > noise × factor. The **noise floor** (0.95/0.05 moving
   average) is updated **only from non-strong blocks**; otherwise the doorbell itself
   would raise the floor.
7. A block is a **hit** if it is strong, tonal and (when a frequency has been learned)
   |peak − learned| ≤ tolerance.
8. **Voting**: a circular buffer of 24 blocks (1.5 s) stores each hit's frequency. When ≥ 8
   hits fall within ±tolerance of the same frequency (the *dominant* one), learning mode
   saves it and listening mode raises an alert. The buffer is then cleared.

Also:
- The first 16 blocks (~1 s) are a **warm-up**: the PDM mic produces transients at startup.
- A **minimum noise floor** (-100 dBFS) stops digital silence from making every sound
  "strong".

### Why a custom FFT instead of esp-dsp?

A 1024-point radix-2 FFT is 5120 butterflies: ~1–2 ms on a 240 MHz ESP32 with its FPU. A
new block arrives every 64 ms, so that is < 3 % of the CPU. esp-dsp is ~4× faster thanks to
its Xtensa assembly, but that gain does not matter here. It would also add an IDF Component
Manager dependency that shifts between ESPHome versions. The custom one is ~40 lines, has
no dependencies, and is checked on the host against a direct DFT (`tests/test_dsp.cpp`).

### Threads: why the FFT runs in `loop()` and not in the callback

The microphone delivers audio from its own FreeRTOS task (`mic_task`, priority 23) in 16 ms
chunks:

- **The callback only copies bytes** into an 8 KB `RingBuffer` (thread-safe, no mutex). It
  does no processing, no logging and touches no entities. Running the FFT there could drop
  I2S audio.
- **`loop()` takes 1024-sample blocks** and processes them, at most 2 per pass. All
  entities are therefore published from the main thread, as ESPHome expects, and the loop
  is never hogged.
- The microphone is started on the first `loop()`, not in `setup()`. `start()` takes a
  semaphore that the microphone creates in *its own* `setup()`, so this avoids depending on
  component setup order.

### The three alert channels

The "Intercom" binary_sensor goes ON for `hold_time` (5 s) and then back to OFF. There is a
**30 s cooldown** between alerts. It is enforced in the component, so it applies to all
three channels at once.

| Channel | Mechanism | Works without HA? | Without internet? | Without router? |
|---|---|---|---|---|
| a) Home Assistant | native `api:` | — | yes (LAN) | no |
| b) Receiver | ESP-NOW broadcast, encrypted `packet_transport` | **yes** | **yes** | partially (see below) |
| c) ntfy | `http_request.post` with `timeout: 2s` | **yes** | no | no |

- **Without HA**: `api: reboot_timeout: 0s` stops the ATOM from rebooting while it waits
  for HA. `wifi: reboot_timeout: 0s` does the same when WiFi drops.
- **ntfy never delays the others**: `http_request` is *synchronous*, so it blocks `loop()`
  until it finishes. That is why it runs in a `script` that starts with `delay: 300ms`. By
  then, `packet_transport` and the API have already sent their alerts. It is also only
  attempted when WiFi is connected. Without internet, the worst case is losing ~2 s of
  audio, which falls inside the cooldown anyway (the log shows
  `Dropped N audio chunks`).
- **ESP-NOW**:
  - **Encryption and replay protection**: XXTEA encryption with a shared key, plus
    `rolling_code_enable`. A recorded packet cannot be replayed.
  - **Periodic resend**: it uses *broadcast*, so the receiver's MAC is not needed. Broadcasts
    have no ACK or retries, so `packet_transport` resends the state every 3 s. Since ON
    lasts 5 s, it goes out at least twice.
  - **Heartbeat**: the ATOM also shares its `uptime`. The receiver ignores the value: every
    arrival counts as a heartbeat.
- **Without router (partial ESP-NOW)**: if the router goes down, the ATOM's WiFi scans
  channels looking for it. While it scans, ESP-NOW goes out on whatever channel it is on,
  so the link becomes intermittent. This is a limit of WiFi and ESP-NOW sharing one radio.

### "No link" on the receiver

`packet_transport` has a `type: status` binary_sensor, but it requires ping-pong. It also
only declares the link down after 2 × `ping_pong_recycle_time` (20 min by default).
Lowering that time adds traffic and windows where data is dropped while keys rotate. So
this project uses its **own heartbeat**:

- Every valid packet from the ATOM, meaning the right key and a fresh rolling code,
  publishes the remote `heartbeat` sensor, and the receiver records `millis()`.
- After more than 10 s without packets, the receiver enters **NO LINK** (slow LED blink).
  The intercom state is also forced to OFF, so the next ON triggers the alarm again.
- A mistyped key looks exactly like a lost link, which makes it a useful diagnostic.

---

## 4. The WiFi channel issue

ESP-NOW requires the transmitter and receiver to be on **the same radio channel**. The ATOM
is connected to WiFi, so the **router** decides its channel; you cannot choose it.

| Option | Pros | Cons |
|---|---|---|
| **A. Fixed channel on the router + receiver without WiFi, using `channel:`** *(recommended)* | The receiver depends on neither the router nor HA. It links immediately at boot. | You lose the router's automatic channel selection. The receiver is updated over USB (no OTA). |
| B. The receiver also joins the WiFi | The channel always matches, without touching the router. OTA and logs over WiFi. | If the router goes down, **both** devices scan channels and ESP-NOW fails just when it is the only channel left. With mesh or repeaters, each device may end up on a node with a different channel. |
| C. Receiver without WiFi that scans channels until it finds the transmitter | No router changes needed. | If the router changes channel (automatic routers do so on reboot), the receiver is deaf for up to ~90 s. |

**What is implemented is A, with C as a fallback**:

1. On the router, set the 2.4 GHz channel to **1, 6 or 11**. Put the same value in
   `wifi_channel` in `receiver.yaml`.
2. If the receiver stops hearing the transmitter, it scans channels 1→13, 7 s on each (two
   heartbeats), until it hears it. The channel where it links is **saved to flash**, and
   it starts there at the next boot.

So if the router ever goes back to automatic channel selection, or you change it, the
system recovers on its own within ≤ 90 s without reflashing. With a fixed channel, scanning
is never needed. To disable it, set `scan_channels: "false"`.

You can confirm the ATOM's channel in its boot logs (`[espnow] ... Wi-Fi channel: 6`) or on
the router.

---

## 5. Host-side algorithm tests

```bash
c++ -std=c++17 -O2 -I components/tone_detector \
    tests/test_dsp.cpp components/tone_detector/tone_dsp.cpp -o /tmp/test_dsp && /tmp/test_dsp
```

The tests check the FFT against a direct DFT, the tonality of a pure tone versus noise, and
the peak interpolation (1234 Hz between bins → 1234.0 Hz). They also simulate the full
sequence: learn, detect, ignore a different frequency, ignore noise.

## 6. Small departures from the specification

- **Parabolic peak interpolation**: better resolution at the same cost.
- **Learning timeout (120 s)**: "Learn" clears the frequency in RAM only. If
  nothing rings within 120 s, or power is lost, the previous one comes back. Set it to `0s`
  to disable. On first boot, with no previous frequency, it stays in learning mode
  indefinitely.
- **~1 s warm-up** when the microphone starts.
- **Own heartbeat** instead of `packet_transport`'s `status` sensor (see §3).
- **OTA encrypted with the API key** instead of `password:`, which ESPHome 2026
  discourages.

## Known limitations

- If the intercom rings with two alternating tones (ding-dong), one of them must last
  ≥ 8 blocks within 1.5 s. If it does not, lower **hits required**.
- A loud, continuous noise (vacuum cleaner) does **not** raise the noise floor, because it
  counts as "strong". The tonality and frequency filters still protect against false
  alerts, but sensitivity to the doorbell drops while the noise lasts.
- The ATOM's speaker is unused (it would make a good local audible confirmation).
