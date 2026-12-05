## Zero-Touch Raspberry Pi 5 Image Builder (Wi-Fi AP + HC-05 Bluetooth)

The `tools/build_pidbot_image.sh` script builds a 100% offline, ready-to-flash **Raspberry Pi OS Lite (64-bit, Trixie)** image configured as a standalone Wi-Fi Access Point (`10.42.0.1`) running the PIDBot real-time telemetry and control server.

### Features

* **Standalone Wi-Fi Access Point:** Creates a WPA2-PSK hotspot (`2.4 GHz` or `5 GHz`) on `wlan0` at `10.42.0.1` with automatic DHCP.
* **Zero-Touch HC-05 Bluetooth Auto-Pairing:** Includes a persistent background pairing agent (`pidbot-bt-agent.service`) and BlueZ compatibility mode (`bluetoothd -C`) to automatically discover, pair using a legacy PIN, trust, and bind an HC-05 module to `/dev/rfcomm0`.
* **Auto-Detect Serial / Simulation:** Automatically connects `read_com_live.py` to `/dev/ttyUSB*`, `/dev/ttyACM*`, or `/dev/rfcomm*` (or falls back to `--sim` mode if no hardware is attached).

### Quick Start

1. **Download and run the image builder** on a Linux host (or Raspberry Pi) with `curl`, `xz`, `losetup`, and `python3` installed:

   ```bash
   curl -fsSL https://raw.githubusercontent.com/pc-64/PIDBot/refs/heads/main/tools/build_pidbot_image.sh -o build_pidbot_image.sh
   chmod +x build_pidbot_image.sh

   sudo ./build_pidbot_image.sh \
       --ssid "PIDBot-AP" \
       --pass "Super199" \
       --band 5 \
       --baud 115200 \
       --bt-mac 00:23:00:01:08:F4 \
       --bt-pin 1234 \
       --out ./pidbot-rpi5-ap.img
   ```

2. **Flash the generated `.img` file** onto a microSD card using Raspberry Pi Imager, BalenaEtcher, or `dd`.
3. **Power on your HC-05 module first** (LED blinking rapidly), then boot the Raspberry Pi 5.
4. **Wait ~1–2 minutes** on first boot for `cloud-init` to complete offline setup and pair with the HC-05.
5. **Connect to the Wi-Fi Access Point** and open the telemetry dashboard in your browser:
   * **Web UI:** `http://10.42.0.1:8000`
   * **SSH:** `ssh pi@10.42.0.1`

### CLI Options

| Flag | Description | Default |
| :--- | :--- | :--- |
| `-s, --ssid <name>` | Wi-Fi Access Point SSID (1–32 chars) | `ksusha199` |
| `-p, --pass <password>` | Wi-Fi AP & `pi` SSH password (8–63 chars) | `Super199` |
| `-b, --baud <rate>` | Serial baud rate (`9600` for stock HC-05, `115200` if configured) | `115200` |
| `-w, --web-port <port>` | HTTP telemetry server port | `8000` |
| `-c, --country <code>` | 2-letter uppercase ISO Wi-Fi country code | `RU` |
| `--band <2.4\|5>` | Wi-Fi AP frequency band (`2.4` or `5` GHz) | `2.4` |
| `--channel <num>` | Wi-Fi AP channel (`6` for 2.4 GHz, `36` for 5 GHz) | Auto |
| `--bt-mac <addr>` | Bind Bluetooth `/dev/rfcomm0` to HC-05 MAC address | Disabled |
| `--bt-channel <num>` | Bluetooth RFCOMM channel | `1` |
| `--bt-pin <pin>` | Legacy Bluetooth PIN code for automatic pairing | `1234` |
| `--sim` | Force physics simulation mode even if serial hardware is present | `false` |
| `-o, --out <file.img>` | Output `.img` file path | `./pidbot-rpi5-ap.img` |

> **Note on HC-05 vs. BLE:** The HC-05 uses **Bluetooth Classic (SPP/RFCOMM)** and does not support Bluetooth Low Energy (BLE). Ensure your HC-05 UART baud rate (`AT+UART=...`) matches the `--baud` argument passed to the builder.
