#!/usr/bin/env python3
"""Over-the-air USRP verification for esp32-bare-lora (Bare ESP32-S3 2.4 GHz LoRa CSS):
  1. Bare ESP32-S3 TX -> USRP RX2 demodulation (CRC-16 verified)
  2. USRP TX -> Bare ESP32-S3 on-chip C demodulation (CRC-16 verified)
"""
import argparse
import os
import shutil
import subprocess
import tempfile
import time
import numpy as np
import serial

WHITEN = [13, 27, 5, 19, 2, 30, 11, 22, 9, 17, 29, 4, 15, 25, 7, 21, 10, 18]
M = 32
N_PRE, N_SFD, N_DATA = 4, 2, 18


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF
    return crc


def encode_msg9(msg9: bytes) -> list[int]:
    assert len(msg9) == 9
    c = crc16_ccitt(msg9)
    buf = msg9 + bytes([c >> 8, c & 0xFF])
    syms = []
    for s in range(N_DATA):
        v = 0
        for b in range(5):
            idx = s * 5 + b
            bit = (buf[idx >> 3] >> (7 - (idx & 7))) & 1 if idx < 88 else 0
            v = (v << 1) | bit
        syms.append((v ^ WHITEN[s]) & 31)
    return syms


def decode_syms18(syms: list[int]) -> bytes | None:
    buf = bytearray(11)
    for s in range(N_DATA):
        v = (syms[s] ^ WHITEN[s]) & 31
        for b in range(5):
            idx = s * 5 + b
            if idx < 88 and ((v >> (4 - b)) & 1):
                buf[idx >> 3] |= 1 << (7 - (idx & 7))
    rx_crc = (buf[9] << 8) | buf[10]
    if crc16_ccitt(bytes(buf[:9])) == rx_crc:
        return bytes(buf[:9])
    return None


def modulate_sf5_bw2m(msg9: bytes, fs: float = 4_000_000.0) -> np.ndarray:
    """Modulate identical 24-symbol SF5/BW2MHz LoRa CSS packet at fs (4 Msps -> 64 samp/sym)."""
    bw = 2_000_000.0
    sps = int(round(fs * (M / bw)))
    syms = encode_msg9(msg9)
    ph = 0.0
    out = []
    for i in range(N_PRE + N_SFD + N_DATA):
        is_down = N_PRE <= i < N_PRE + N_SFD
        s_val = 0 if i < N_PRE + N_SFD else syms[i - N_PRE - N_SFD]
        u = np.arange(sps, dtype=np.float64) / sps
        if is_down:
            f_inst = bw * (0.5 - u)
        else:
            f_inst = bw * (((u + s_val / M) % 1.0) - 0.5)
        dph = 2.0 * np.pi * f_inst / fs
        cph = ph + np.cumsum(dph)
        ph = float(cph[-1] % (2.0 * np.pi))
        out.append(np.exp(1j * cph).astype(np.complex64))
    return np.concatenate(out)


def demodulate_usrp_capture(fc32_path: str, fs: float = 4_000_000.0):
    iq = np.fromfile(fc32_path, dtype=np.complex64)
    blk = iq[: (len(iq) // 40000) * 40000].reshape(-1, 40000)
    bp = 10 * np.log10(np.mean(np.abs(blk) ** 2, axis=1) + 1e-15)
    best_b = int(np.argmax(bp))
    seg = iq[best_b * 40000 : best_b * 40000 + 24000]
    seg = seg - np.mean(seg)

    u = np.arange(M, dtype=np.float64) / M
    up_ref = np.exp(1j * np.cumsum(2 * np.pi * (u - 0.5))).astype(np.complex64)
    dn_ref = np.exp(1j * np.cumsum(2 * np.pi * (0.5 - u))).astype(np.complex64)

    candidates = [
        ("box0", 0.5 * (seg[0::2] + seg[1::2])),
        ("box1", 0.5 * (seg[1:-1:2] + seg[2::2])),
        ("p0", seg[0::2]),
        ("p1", seg[1::2]),
    ]
    for mode, x in candidates:
        for iq_name, sig in [(mode, x), (mode + "_conj", np.conj(x))]:
            best_sc, best_pos = 0.0, -1
            for pos in range(4 * M, len(sig) - (N_SFD + N_DATA) * M - 4, 1):
                e0 = np.abs(np.fft.fft(sig[pos : pos + M] * up_ref)) ** 2
                e1 = np.abs(np.fft.fft(sig[pos + M : pos + 2 * M] * up_ref)) ** 2
                sc = float(np.max(e0) / (np.mean(e0) + 1e-9) + np.max(e1) / (np.mean(e1) + 1e-9))
                if sc > best_sc:
                    best_sc, best_pos = sc, pos
            if best_pos < 0:
                continue
            for delta in range(-3, 4):
                sp = best_pos + delta
                if sp < 4 * M or sp + (N_SFD + N_DATA) * M >= len(sig):
                    continue
                ds = sp + N_SFD * M
                raw_bins, snrs = [], []
                for s in range(N_DATA):
                    spec = np.abs(np.fft.fft(sig[ds + s * M : ds + (s + 1) * M] * dn_ref)) ** 2
                    bk = int(np.argmax(spec))
                    raw_bins.append(bk)
                    snrs.append(10 * np.log10(float(spec[bk]) / (float((np.sum(spec) - spec[bk]) / 31.0) + 1e-12)))
                for off in range(M):
                    dec = decode_syms18([(b + off) & 31 for b in raw_bins])
                    if dec is not None:
                        return dec, float(np.mean(snrs)), iq_name
    return None, 0.0, "none"


def open_esp(port: str) -> serial.Serial:
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = 115200
    ser.timeout = 0.2
    ser.dtr = False
    ser.rts = False
    ser.open()
    time.sleep(0.5)
    for _ in range(15):
        ser.reset_input_buffer()
        ser.write(b"ping\n")
        ser.flush()
        time.sleep(0.2)
        if "PONG" in ser.read(4096).decode("utf-8", errors="replace"):
            return ser
    return ser


def main() -> None:
    ap = argparse.ArgumentParser(description="Verify esp32-bare-lora TX and RX over the air with a USRP")
    ap.add_argument("--port", required=True, help="ESP32-S3 serial port")
    ap.add_argument("--freq", type=int, default=2479, help="Frequency in MHz (default: 2479)")
    ap.add_argument("--rx-gain", type=int, default=25, help="USRP RX2 gain in dB (default: 25)")
    ap.add_argument("--tx-gain", type=int, default=75, help="USRP TX/RX gain in dB (default: 75)")
    ap.add_argument("--uhd-rx", default=shutil.which("rx_samples_to_file") or "rx_samples_to_file")
    ap.add_argument("--uhd-tx", default=shutil.which("tx_samples_from_file") or "tx_samples_from_file")
    ap.add_argument("--uhd-args", default="", help="Optional UHD device args (e.g. serial=XXXX)")
    args = ap.parse_args()

    extra = ["--args", args.uhd_args] if args.uhd_args else []
    ser = open_esp(args.port)

    with tempfile.TemporaryDirectory() as td:
        rx_file = os.path.join(td, "esp32_tx.fc32")
        tx_file = os.path.join(td, "usrp_tx.fc32")

        print(f"\n=== PROOF 1: Bare ESP32-S3 TX ({args.freq} MHz) -> USRP RX2 ===")
        ser.reset_input_buffer()
        ser.write(f"tx {args.freq} 4500 WW2G4_OK! 20\n".encode())
        ser.flush()
        time.sleep(0.6)
        subprocess.run(
            [args.uhd_rx, *extra, "--file", rx_file, "--type", "float",
             "-f", f"{args.freq}e6", "-r", "4e6", "--bw", "4e6",
             "--gain", str(args.rx_gain), "--ant", "RX2", "--duration", "0.4"],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=True,
        )
        time.sleep(2.0)
        msg, snr, mode = demodulate_usrp_capture(rx_file)
        print(f"USRP RX2 decoded: msg={msg!r} snr={snr:+.1f} dB (mode={mode})")

        print("\n--- Rebooting ESP32-S3 into clean RX mode ---")
        ser.write(b"reboot\n")
        ser.flush()
        time.sleep(1.5)

        print(f"\n=== PROOF 2: USRP TX ({args.freq} MHz) -> Bare ESP32-S3 On-Chip RX ===")
        pkt = modulate_sf5_bw2m(b"HI BARE!!", fs=4_000_000.0) * 0.65
        unit = np.concatenate([pkt, np.zeros(256, dtype=np.complex64)])
        np.tile(unit, 4000).astype(np.complex64).tofile(tx_file)
        tx_p = subprocess.Popen(
            [args.uhd_tx, *extra, "--file", tx_file, "--type", "float",
             "-f", f"{args.freq}e6", "--lo-offset", "3e6", "-r", "4e6",
             "--bw", "8e6", "--gain", str(args.tx_gain), "--ant", "TX/RX", "--repeat"],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        )
        t0 = time.time()
        while time.time() - t0 < 10.0:
            if "LO: locked" in tx_p.stdout.readline():
                time.sleep(0.5)
                break
        try:
            ser.reset_input_buffer()
            ser.write(f"rx {args.freq} 15 65\n".encode())
            ser.flush()
            out, t1 = "", time.time()
            while time.time() - t1 < 10.0:
                c = ser.read(4096).decode("utf-8", errors="replace")
                if c:
                    out += c
                if "RX_DONE" in out:
                    break
            print(out.strip())
        finally:
            tx_p.terminate()
            tx_p.wait(timeout=4)
    ser.close()


if __name__ == "__main__":
    main()
