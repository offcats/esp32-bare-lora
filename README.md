# esp32-bare-lora

**A bidirectional 2.4 GHz LoRa CSS transceiver running on a bare `$3` ESP32-S3 — with zero LoRa silicon (no SX1262, no SX1280) and zero external SDR.**

Two stock ESP32-S3 boards modulate, transmit, capture, and demodulate LoRa Chirp Spread Spectrum (CSS) frames directly through their built-in 2.4 GHz Wi-Fi DAC/ADC RF SRAM (`0x3fcd0000`) — across **156 MHz of live over-the-air tuning (`2325–2481 MHz`)**, including off-Wi-Fi frequencies in the **13 cm amateur band** and official **2.4 GHz LoRaWAN (`WW2G4`)** channels.

![Real USRP B200mini capture of bare ESP32-S3 transmitting 2.479 GHz LoRa CSS](assets/spectrogram_2479mhz.svg)

---

## Why this exists

ESP32-S3 chips contain a full 2.4 GHz direct-conversion I/Q radio with a 64 KiB internal RF SRAM bank (`0x3fcd0000–0x3fce0000`) connected straight to the DAC (`40 / 80 Msps`) and ADC (`16 / 40 / 80 Msps`). Building on the register-level RF SRAM paths uncovered by [ESPARGOS/esp-sdr](https://github.com/ESPARGOS/esp-sdr) and [whstudio123/esp32-iq-tx](https://github.com/whstudio123/esp32-iq-tx), `esp32-bare-lora` turns that Wi-Fi radio into a self-contained LoRa CSS transceiver in ~650 lines of C:

- **TX path:** Synthesizes a 24-symbol `SF5 / BW 2.0 MHz` LoRa CSS waveform (`4` preamble upchirps + `2` SFD downchirps + `18` whitened data symbols carrying 9 bytes + CRC-16 = **`384.0 µs`** = `15,360` packed IQ10 samples at `40 Msps`, 256-sample aligned) directly into `0x3fcd0000`, disables the internal Wi-Fi NCO tone generators (`0x60006040/44/4c[18]`), nudges the PLL to any frequency via `set_rf_freq_offset()`, and triggers hardware SRAM playback (`0x60033d64`).
- **RX path:** Tunes the receiver PLL, captures `16,380` raw IQ10 samples at `16 Msps` (`1,023.75 µs` — nearly 3 full LoRa packets per snapshot) via `0x60033d5c`, decimates `8×` to `2.0 Msps` (`32` samples/symbol), and runs an on-chip LUT-accelerated 32-point DFT dechirper with SFD downchirp lock, CFO compensation, whitening reversal, and CRC-16 verification.

---

## Live Over-the-Air Hardware Proof

All measurements below were captured over the air between two stock ESP32-S3 boards (**Node A** and **Node B**) using exclusively their built-in 2.4 GHz Wi-Fi radio and internal RF SRAM — zero external LoRa chips, zero SDR in the link. Zero simulation.

### 1. Bare ESP32-S3 ↔ Bare ESP32-S3 (Zero SDR, Zero LoRa Chip)

![Verified 156 MHz tuning span across 13 cm Ham and 2.4 GHz ISM](assets/frequency_map.svg)

| Direction | Frequency | Band | On-Chip Decoded Payload (CRC-16 OK) | Symbol SNR | Hits |
|---|---:|---|---|---:|---:|
| **Node A → Node B** | `2472 MHz` | Wi-Fi Ch 13 | `NO_SX1262` | `+15.8 dB` | `1/20` |
| **Node A → Node B** | `2479 MHz` | **LoRaWAN WW2G4 Ch 3** (off-Wi-Fi) | `WW2G4_A>B` | `+16.3 dB` | `3/20` |
| **Node B → Node A** | `2472 MHz` | Wi-Fi Ch 13 | `BARE_PONG` | `+18.2 dB` | `1/20` |
| **Node B → Node A** | `2479 MHz` | **LoRaWAN WW2G4 Ch 3** (off-Wi-Fi) | `WW2G4_B>A` | `+17.7 dB` | `7/20` |
| **Node B → Node A** | `2325 MHz` | **13 cm Amateur** (`-87 MHz` below Wi-Fi) | `13cm_2325` | `+16.0 dB` | `3/18` |
| **Node B → Node A** | `2380 MHz` | **13 cm Amateur** (`-32 MHz` below Wi-Fi) | `13cm_2380` | `+15.9 dB` | `4/18` |
| **Node B → Node A** | `2403 MHz` | **LoRaWAN WW2G4 Ch 1** (off-Wi-Fi) | `WW2G4_C1!` | `+17.7 dB` | `2/18` |
| **Node B → Node A** | `2481 MHz` | Upper 2.4 GHz ISM (`+9 MHz` above Ch 13) | `ISM_2481!` | `+18.9 dB` | `2/18` |

```text
>>> Node B (TX 2479 MHz bo=40 msg='WW2G4_B>A') ===> Node A (RX 2479 MHz gain=35) <<<
  [RX] BARE_LORA_RX_OK snap=0 pos=134  snr=17.7 dB msg='WW2G4_B>A' hex=57573247345F423E41
  [RX] BARE_LORA_RX_OK snap=1 pos=482  snr=16.6 dB msg='WW2G4_B>A' hex=57573247345F423E41
  [RX] BARE_LORA_RX_OK snap=5 pos=562  snr=17.5 dB msg='WW2G4_B>A' hex=57573247345F423E41
  [RX] BARE_LORA_RX_OK snap=8 pos=178  snr=17.5 dB msg='WW2G4_B>A' hex=57573247345F423E41
  [RX] RX_DONE hits=7/20
```

### 2. Independent SDR Cross-Verification (Ettus USRP B200mini)

- **Bare ESP32-S3 TX → USRP B200mini `RX2` (`4 Msps`, `gain 25 dB`, `0.0%` ADC clip):**
  - `2472 MHz` → `OFFCATS!!` (`+14.8 dB`, periodicity `r = 0.9060` @ exact `384.0 µs`, CRC-16 OK)
  - `2479 MHz` (WW2G4 Ch 3) → `WW2G4_CH3` (`+15.0 dB`, periodicity `r = 0.9061` @ exact `384.0 µs`, CRC-16 OK)
  - `2403 MHz` (WW2G4 Ch 1) → `WW2G4_CH1` (`+15.7 dB`, periodicity `r = 0.8542` @ exact `384.0 µs`, CRC-16 OK)
- **USRP B200mini TX → Bare ESP32-S3 On-Chip RX (`2472 MHz`):**
  - ADC sample-rate calibration: `+200 kHz → -192.5 kHz (+29.4 dB)`, `+600 kHz → -592.1 kHz (+24.6 dB)` (exact `16.000 Msps`, `3.1 ppm` crystal offset).
  - Live on-chip decode (`rx 2472 15 65`): **`9/15` snapshots decoded `HI BARE!!`** (up to `+17.1 dB` SNR, CRC-16 OK).

---

## Waveform & Memory Budget

| Parameter | Value | Why |
|---|---|---|
| Modulation | LoRa CSS (`SF5`, `M = 32`, `BW = 2.0 MHz`) | `T_sym = 16 µs`; fits cleanly in 64 KiB RF SRAM |
| Frame structure | `4` Preamble + `2` SFD downchirps + `18` Data = `24` syms | `384.0 µs` total (`9 B` payload + `CRC-16-CCITT`) |
| TX SRAM buffer | `15,360` IQ10 words @ `40 Msps` (`60 KiB` at `0x3fcd0000`) | Exact multiple of 256-sample hardware loop alignment |
| RX SRAM capture | `16,380` IQ10 words @ `16 Msps` (`1,023.75 µs`) | Guarantees ≥ 1 complete frame inside every burst snapshot |
| Reserved SRAM | `SOC_RESERVE_MEMORY_REGION(0x3fcd0000, 0x3fce0000)` | Prevents ESP-IDF heap/BSS overlap with RF DMA bank |

---

## Quick Start

### 1. Build & Flash (PlatformIO + ESP-IDF 5.4)

```bash
git clone https://github.com/offcats/esp32-bare-lora.git
cd esp32-bare-lora
pio run -t upload --upload-port /dev/cu.usbserial-XXXX
```

> Uses ESP-IDF 5.4 (`CONFIG_ESP_PHY_ENABLE_CERT_TEST=y`, `240 MHz`, `16 KB` main stack). Works on any standard 8 MB ESP32-S3 board (ESP32-S3-DevKitC, WROOM modules, etc.).

### 2. Serial CLI (`115200 8N1`)

| Command | Example | Description |
|---|---|---|
| `tx <mhz> <dur_ms> <msg> [bo]` | `tx 2479 3500 WW2G4_OK! 40` | Loop 384 µs LoRa CSS packet from RF SRAM (`bo` = backoff in 0.25 dB) |
| `rx <mhz> <snaps> <gain>` | `rx 2479 20 40` | Capture `snaps` × 1.024 ms IQ bursts and demodulate on-chip |
| `dump <mhz> <gain>` | `dump 2472 55` | Dump `2,047` decimated `2.0 Msps` I/Q samples over UART |
| `sramtone <mhz> <dur_ms> [bo]` | `sramtone 2472 2000 40` | Play a pure `+500 kHz` complex tone from RF SRAM for RF verification |
| `reboot` | `reboot` | Clean software reset before switching a board from RX to virgin-boot TX |

### 3. Run the Two-Board Over-the-Air Test (No SDR Required)

```bash
python3 tools/test_esp_to_esp.py \
  --port-a /dev/cu.usbserial-A5069RR4 \
  --port-b /dev/cu.usbserial-0001 \
  --freqs 2472 2479
```

For independent verification against a USRP B200/B200mini, see [tools/verify_bare_lora_usrp.py](tools/verify_bare_lora_usrp.py).

---

## Honest Limitations & Regulatory Note

- **Burst-sized frames only:** ESP32-S3 RF SRAM holds `16,128` TX samples (`403.2 µs` @ `40 Msps`) and `16,380` RX samples (`1,024 µs` @ `16 Msps`). This is ideal for short `SF5 / BW 2.0 MHz` frames, experiments, and end-to-end physical-layer research — not a drop-in replacement for long SX1280/LoRaWAN packets or continuous multi-millisecond streams.
- **Virgin-boot TX bring-up:** Switching a single board from RX promiscuous mode to RF-test TX requires a clean `reboot` (~1 s) so `esp_phy_rftest_init()` calibrates the PA properly.
- **Frequency limits:** The ESP32-S3 PLL tunes directly over roughly `2210–2650 MHz` (Sub-GHz `433 / 868 / 915 MHz` and `5 GHz` are outside the ESP32-S3 VCO envelope).
- **RF compliance:** Only transmit inside frequencies and power levels permitted in your jurisdiction (e.g., low-power bench testing in the 2.4 GHz ISM band `2400–2483.5 MHz`, or amateur radio bands such as 13 cm `2320–2450 MHz` with an appropriate license). Use high `backoff` values (e.g. `40–80`) for close-range desk tests.

---

## Credits & Related Work

- **[ESPARGOS/esp-sdr](https://github.com/ESPARGOS/esp-sdr)** — ESP32-S3 `adctrig` / `0x60033d5c` 16 Msps RX SRAM capture and `set_rf_freq_offset()` off-channel PLL tuning.
- **[whstudio123/esp32-iq-tx](https://github.com/whstudio123/esp32-iq-tx)** — ESP32-S3 `0x60033d64` RF SRAM IQ10 playback bring-up and the essential 3-register NCO disable (`0x60006040/44/4c[18]`).
- **[offcats/esp32-neurolora](https://github.com/offcats/esp32-neurolora)** — Our companion `3.43 KB int8` 1D-CNN FEC & blind multi-frame soft combiner for stock Sub-GHz SX1262 LoRa.

## License

GPL-3.0-or-later — see [LICENSE](LICENSE).
