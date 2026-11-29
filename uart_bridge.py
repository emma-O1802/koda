import threading
import time
import serial

ESP_URL = "rfc2217://127.0.0.1:4000"
PICO_URL = "rfc2217://127.0.0.1:4001"

ESP_COMMANDS = {
    "VOICE_GAS", "CUT_GAS", "CUT_PWR", "RESTORE", "STATUS", "TEST_VOICE"
}

last_pico_warn = ""
last_pico_warn_time = 0.0
hb_announced = False


def forward_esp_to_pico(esp_ser, pico_ser):
    try:
        while True:
            raw = esp_ser.readline()
            if not raw:
                continue
            line = raw.decode("utf-8", errors="ignore").strip()
            if not line:
                continue
            if line.startswith(("$", "CMD:")):
                pico_ser.write((line + "\r\n").encode("utf-8"))
                pico_ser.flush()
                if not line.startswith("$0,HB"):
                    print(f"  [ESP32-S3 -> PICO 2 W]  {line}")
    except Exception as e:
        print(f"[ESP32 Link Closed] {e}")


def forward_pico_to_esp(pico_ser, esp_ser):
    global last_pico_warn, last_pico_warn_time, hb_announced
    try:
        while True:
            raw = pico_ser.readline()
            if not raw:
                continue
            line = raw.decode("utf-8", errors="ignore").strip()
            if not line:
                continue

            esp_ser.write((line + "\r\n").encode("utf-8"))
            esp_ser.flush()

            if line.startswith("$0,HB"):
                if not hb_announced:
                    hb_announced = True
                    print("  [LINK STATUS] Bidirectional Heartbeat Active ($0,HB,*12)")
                continue

            if line.startswith("WARN:"):
                now = time.time()
                if line != last_pico_warn or (now - last_pico_warn_time) >= 6.0:
                    last_pico_warn = line
                    last_pico_warn_time = now
                    print(f"  [PICO 2 W SENSOR]      {line}")
                continue

            print(f"  [PICO 2 W -> ESP32-S3]  {line}")
    except Exception as e:
        print(f"[Pico Link Closed] {e}")


def run_full_demo(esp_ser):
    steps = [
        ("STEP 1/3: TinyML Voice Recognition + Gas Emergency Cutoff", "VOICE_GAS"),
        ("STEP 2/3: Querying Live Telemetry & Relay States", "STATUS"),
        ("STEP 3/3: Restoring Safe Operating Mode", "RESTORE"),
    ]
    for title, cmd in steps:
        print(f"\n>>> {title} <<<")
        esp_ser.write((cmd + "\r\n").encode("utf-8"))
        esp_ser.flush()
        time.sleep(3.5)
    print("\n>>> Full Demo Sequence Complete <<<\n")


def print_menu():
    print("\n============================================================")
    print("  KODA HOME - LIVE INTEGRATION DEMO (ESP32-S3 <-> PICO 2 W)")
    print("============================================================")
    print("  [1] Voice AI -> Cut Gas   (TinyML + CRC-8 Frame + Relay OFF)")
    print("  [2] Emergency Cut Power   (ESP32 -> Pico Power Relay OFF)")
    print("  [3] System Status         (Read Gas, Temp, Humidity, Relays)")
    print("  [4] Restore System        (Re-engage Gas & Power Relays ON)")
    print("  [5] Run Full Auto-Demo    (Steps 1 -> 3 -> 4 Automatically)")
    print("============================================================\n")


def main():
    print("Connecting to ESP32-S3 (4000) & Pico 2 W (4001)...")
    esp_ser = serial.serial_for_url(ESP_URL, baudrate=115200, timeout=0.5)
    pico_ser = serial.serial_for_url(PICO_URL, baudrate=115200, timeout=0.5)

    threading.Thread(target=forward_esp_to_pico, args=(esp_ser, pico_ser), daemon=True).start()
    threading.Thread(target=forward_pico_to_esp, args=(pico_ser, esp_ser), daemon=True).start()

    print_menu()

    try:
        while True:
            choice = input().strip().upper()
            if not choice:
                continue

            if choice == "1":
                print("\n[DEMO] Triggering TinyML Voice Inference + Gas Cutoff...")
                esp_ser.write(b"VOICE_GAS\r\n")
                esp_ser.flush()
            elif choice == "2":
                print("\n[DEMO] Triggering Power Cutoff...")
                esp_ser.write(b"CUT_PWR\r\n")
                esp_ser.flush()
            elif choice == "3":
                print("\n[DEMO] Requesting Full System Status...")
                esp_ser.write(b"STATUS\r\n")
                esp_ser.flush()
            elif choice == "4":
                print("\n[DEMO] Restoring Safe Mode...")
                esp_ser.write(b"RESTORE\r\n")
                esp_ser.flush()
            elif choice == "5":
                threading.Thread(target=run_full_demo, args=(esp_ser,), daemon=True).start()
            elif choice in ESP_COMMANDS:
                esp_ser.write((choice + "\r\n").encode("utf-8"))
                esp_ser.flush()
            else:
                pico_ser.write((choice + "\r\n").encode("utf-8"))
                pico_ser.flush()
    except (KeyboardInterrupt, EOFError):
        print("Bridge stopped.")
    finally:
        esp_ser.close()
        pico_ser.close()


if __name__ == "__main__":
    main()