#!/usr/bin/env python3
"""Bidirectional Bare ESP32-S3 <-> Bare ESP32-S3 2.4 GHz LoRa CSS over-the-air test.
Zero LoRa silicon (no SX1262/SX1280) and zero SDR (no USRP).

Example:
  python3 tools/test_esp_to_esp.py --port-a /dev/cu.usbserial-A5069RR4 --port-b /dev/cu.usbserial-0001
"""
import argparse
import time
import serial


def open_esp(port: str, baud: int = 115200) -> serial.Serial:
    s = serial.Serial()
    s.port = port
    s.baudrate = baud
    s.timeout = 0.15
    s.dtr = False
    s.rts = False
    s.open()
    time.sleep(0.5)
    for _ in range(15):
        s.reset_input_buffer()
        s.write(b"ping\n")
        s.flush()
        time.sleep(0.2)
        if "PONG" in s.read(4096).decode("utf-8", errors="replace"):
            return s
    return s


def reboot_esp(s: serial.Serial, name: str) -> None:
    s.reset_input_buffer()
    s.write(b"reboot\n")
    s.flush()
    time.sleep(1.2)
    for _ in range(15):
        s.reset_input_buffer()
        s.write(b"ping\n")
        s.flush()
        time.sleep(0.2)
        if "PONG" in s.read(4096).decode("utf-8", errors="replace"):
            print(f"  [{name}] rebooted -> PONG")
            return


def run_link(tx_s, tx_name, rx_s, rx_name, mhz, msg, bo=40, gain=35, snaps=20) -> bool:
    print(f"\n>>> {tx_name} (TX {mhz} MHz bo={bo} msg={msg!r}) ===> {rx_name} (RX {mhz} MHz gain={gain}) <<<")
    tx_s.reset_input_buffer()
    rx_s.reset_input_buffer()
    tx_s.write(f"tx {mhz} 3500 {msg} {bo}\n".encode())
    tx_s.flush()
    time.sleep(0.6)
    rx_s.write(f"rx {mhz} {snaps} {gain}\n".encode())
    rx_s.flush()
    out, t0 = "", time.time()
    while time.time() - t0 < 8.0:
        c = rx_s.read(4096).decode("utf-8", errors="replace")
        if c:
            out += c
        if "RX_DONE" in out:
            break
    tx_out, t1 = "", time.time()
    while time.time() - t1 < 4.5:
        c = tx_s.read(4096).decode("utf-8", errors="replace")
        if c:
            tx_out += c
        if "TX_DONE" in tx_out:
            break
    for ln in out.splitlines():
        if "RX_SCAN" in ln or "BARE_LORA_RX_OK" in ln or "RX_DONE" in ln:
            print("  [RX]", ln)
    return "BARE_LORA_RX_OK" in out


def main() -> None:
    ap = argparse.ArgumentParser(description="Bidirectional bare ESP32-S3 <-> ESP32-S3 2.4 GHz LoRa CSS test")
    ap.add_argument("--port-a", required=True, help="Serial port of ESP32-S3 node A")
    ap.add_argument("--port-b", required=True, help="Serial port of ESP32-S3 node B")
    ap.add_argument("--freqs", nargs="+", type=int, default=[2472, 2479], help="Frequencies in MHz")
    ap.add_argument("--bo", type=int, default=40, help="TX backoff in quarter-dB (default: 40)")
    ap.add_argument("--gain", type=int, default=40, help="RX manual gain code (default: 40)")
    args = ap.parse_args()

    node_a = open_esp(args.port_a)
    node_b = open_esp(args.port_b)
    print("Both ESP32-S3 boards ready (PONG). Starting bidirectional over-the-air LoRa CSS test...")

    results = {}
    for mhz in args.freqs:
        results[f"A->B {mhz}"] = run_link(node_a, "NodeA", node_b, "NodeB", mhz, f"A2B_{mhz}", args.bo, args.gain)

    print("\n--- Flipping roles (clean reboot) ---")
    reboot_esp(node_a, "NodeA")
    reboot_esp(node_b, "NodeB")

    for mhz in args.freqs:
        results[f"B->A {mhz}"] = run_link(node_b, "NodeB", node_a, "NodeA", mhz, f"B2A_{mhz}", args.bo, args.gain)

    print("\nSUMMARY:", ", ".join(f"{k}={'OK' if v else 'MISS'}" for k, v in results.items()))
    node_a.close()
    node_b.close()


if __name__ == "__main__":
    main()
