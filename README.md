# ESP32-CAM UDP Stream — smooth video without freezes

🇷🇺 [Русская версия](README.ru.md)

Smooth, low-latency video from an **ESP32-CAM (AI-Thinker)** to your PC over Wi-Fi using **UDP**. The board sends frames without waiting for acknowledgements: if a frame is lost, it is skipped and the next one is shown right away. There are none of the "3-second freezes" you get with the usual MJPEG-over-HTTP browser stream.

Have you tried lots of examples from GitHub and YouTube that "work" for everyone else, while your video keeps lagging and freezing? This project is for you. Below you'll find the code and the **hardware reasons** an ESP32-CAM stutters (spoiler: it's usually the power supply).

## Features

- 📡 UDP streaming: low latency, no retransmission of stale data
- 🔍 Auto-discovery: the PC tells the board where to send video, so you don't hardcode the PC's IP
- ⚖️ Paced packets with retry when the board's Wi-Fi buffer is full, so frames aren't dropped inside the board
- 🌗 Tuned exposure and gain: brighter picture without heavy noise
- 🖥️ Python + OpenCV receiver: denoise, brightening, gamma, frame saving
- 📊 Detailed status in the Serial Monitor: signal, FPS, frame size, losses

## What you need

| | |
|---|---|
| Board | ESP32-CAM AI-Thinker (OV2640) |
| Power | **5 V, 1–2 A** (wall adapter or power bank) |
| Capacitor | **470–1000 µF / 16 V electrolytic** (+ a 100 nF ceramic recommended) |
| Programmer | USB-TTL adapter or ESP32-CAM-MB board |
| PC | Python 3.9+ |

## ⚡ First things first: the power capacitor

**This fixes most ESP32-CAM problems.** While transmitting over Wi-Fi, the board draws current spikes of 300–500 mA. If the supply can't keep up, the voltage dips. Then the camera glitches, the video freezes, and the on-board regulator makes a **crackling or ticking noise**.

Solder the capacitor directly across the **5V and GND** pins of the ESP32-CAM, as close to the board as possible:

```
   ESP32-CAM
   ┌─────────┐
   │      5V ●──┬────────┬──── + 5 V supply
   │         │  │+       │
   │         │ ═══ 1000  ═══ 100 nF
   │         │  │  µF    │     (marked "104")
   │     GND ●──┴────────┴──── − supply
   └─────────┘
```

- ⚠️ **Electrolytic polarity:** the long leg (+) goes to **5V**, and the striped side (−) to **GND**. If you reverse it, the capacitor can bulge or pop.
- Pick a voltage rating **with headroom**: 16 V is better than 10 V, and 6.3 V is cutting it close.
- Feed 5 V into the **5V** pin, not 3.3V.
- Use short, thick power wires. Long, thin wires and jumper ("Dupont") wires cause voltage drops.

## Flashing the board

1. Install the **Arduino IDE** and the **esp32** board package by Espressif (Boards Manager).
2. Open `firmware/ESP32CAM_UDP/ESP32CAM_UDP.ino` and enter your network:
   ```cpp
   const char* WIFI_SSID = "YOUR_WIFI_SSID";
   const char* WIFI_PASS = "YOUR_WIFI_PASSWORD";
   ```
   The ESP32 supports **2.4 GHz Wi-Fi only**.
3. Board: **AI Thinker ESP32-CAM**, PSRAM: **Enabled**.
4. Connect **GPIO0 to GND**, press **RST** and upload.
5. **Remove the GPIO0 jumper** and press **RST** again.
6. Open the Serial Monitor at **115200** baud to see the board's IP and status.

## Running the receiver on your PC

```bash
cd receiver
pip install -r requirements.txt
python udp_receiver.py
```

The receiver finds the board via broadcast. If your router blocks broadcasts, pass the board's IP from the Serial Monitor:

```bash
python udp_receiver.py 192.168.1.57
```

> **Windows:** on first run, allow Python through the firewall (private network), otherwise packets won't arrive.

### Keys

| Key | Action |
|---|---|
| `n` | toggle noise reduction |
| `b` | toggle software brightening (CLAHE) |
| `+` / `-` | gamma: brighter / darker |
| `s` | save the current frame as JPG |
| `q` / `Esc` | quit |

## Sketch settings

All settings are at the top of `ESP32CAM_UDP.ino`:

| Setting | Default | Description |
|---|---|---|
| `FRAME_SIZE` | `FRAMESIZE_VGA` | resolution (640×480). For a weak signal: `FRAMESIZE_CIF` / `FRAMESIZE_QVGA` |
| `JPEG_QUALITY` | `14` | 0–63, higher means stronger compression and less traffic |
| `MAX_FPS` | `15` | frame rate cap |
| `PACKET_GAP_US` | `700` | gap between packets (µs) for a steady stream |
| `SEND_RETRIES` | `15` | packet retries when the Wi-Fi buffer is full |
| `CAM_GAINCEILING` | `GAINCEILING_4X` | max sensor gain. **The main source of noise!** |
| `CAM_BRIGHTNESS` / `CAM_CONTRAST` / `CAM_SATURATION` | `1 / 0 / 0` | −2…2 |
| `CAM_AE_LEVEL` | `0` | auto-exposure compensation −2…2 |
| `CAM_VFLIP` / `CAM_HMIRROR` | `0` | flip or mirror the image |

Rule of thumb: **VGA, 15–20 FPS, quality 12–15** is the stable sweet spot for an ESP32-CAM.

## How it works

```
 PC (udp_receiver.py)                      ESP32-CAM
        │ ── "HELLO" every second ───────▶ │  remembers PC IP:port
        │                                  │  captures a JPEG frame
        │ ◀── chunk 0/N ─────────────────  │  splits into 1400-byte chunks
        │ ◀── chunk 1/N ─────────────────  │  sends a steady stream,
        │ ◀── ...                          │  no acknowledgements
        │  reassembles, shows the newest frame
```

**Packet format:** `[frame_id: 2 bytes LE][chunk index: 1 byte][chunk count: 1 byte][JPEG data]`

If no HELLO arrives for 5 seconds, the board stops sending.

## 🛠 Troubleshooting

| Symptom | Cause | Fix |
|---|---|---|
| Board **crackles**, video freezes | supply voltage dips | 470–1000 µF cap on 5V/GND, 5 V ≥1 A supply, short wires |
| Log shows `boot:0x23 (DOWNLOAD_BOOT ...)` and `waiting for download` | GPIO0 tied to GND, so the board is in flashing mode | remove the GPIO0 jumper and press RST. With an MB board, press RST **on the ESP32-CAM itself** after opening the Serial Monitor |
| `Brownout detector was triggered`, reboots | not enough power | see the first row |
| Camera error `0x105` / `0x20001` | camera not detected | reseat the ribbon cable and close the latch |
| Won't connect to Wi-Fi | 5 GHz network or wrong password | use a 2.4 GHz network |
| External antenna doesn't help, signal worse than −75 dBm | antenna-select resistor not moved | move the 0 Ω resistor next to the U.FL connector to the external-antenna position |
| "Кадров брошено" (frames dropped) keeps growing, video stutters | the board can't transmit that much data | lower `MAX_FPS`, raise `JPEG_QUALITY`, reduce `FRAME_SIZE`, set your router to channel 1/6/11 |
| Heavy **noise** | high gain in low light | add light, keep `CAM_GAINCEILING` at 4X–8X, enable denoise (`n`) |
| Image too **dark** | not enough light | more light, `GAINCEILING_8X`, `CAM_AE_LEVEL 1`, or brighten in the receiver (`+`, `b`) |
| Window shows `Waiting for ESP32-CAM...` | firewall, or broadcasts are blocked | allow Python in the firewall, run with the board's IP |
| Garbled Serial Monitor output | wrong baud rate | set 115200 |

### Why does it "work for them" but lag for you?

- Most examples stream **MJPEG over HTTP (TCP)**. TCP retransmits every lost piece, so the slightest interference freezes the video while old data catches up.
- Examples push frames as fast as possible. The board's own Wi-Fi TX queue overflows, and packets are dropped **before** they reach the radio. This is almost always mistaken for "bad Wi-Fi".
- The video author may simply have a good power supply and a bright room. In low light the sensor raises its gain, frames become noisy and heavy, and transmission can't keep up.

## Reading the Serial Monitor status

The firmware prints its status in Russian. Here's what the key lines mean:

```
========== СТАТУС ESP32-CAM (UDP) ==========
Сигнал       : -45 dBm          ← signal: better than −65 is great, worse than −75 is poor
FPS          : 15.0, кадр 22000 байт   ← frame size in bytes
Самый долгий : 40 мс            ← slowest frame send time
Пакетов      : ..., повторов: ..., не отправлено: ...   ← packets, retries, failed
Кадров брошено: 0               ← frames dropped, should barely grow
```

Any number of retries ("повторов") is fine: the board is just waiting for its buffer to free up. If **failed** ("не отправлено") and **frames dropped** ("Кадров брошено") keep growing, reduce the data rate.

## License

[MIT](LICENSE): use it, change it, share it.
