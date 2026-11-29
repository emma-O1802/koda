import socket
import threading

ESP_HOST, ESP_PORT = "127.0.0.1", 4000
PICO_HOST, PICO_PORT = "127.0.0.1", 4001

def clean_rfc2217(data: bytes) -> bytes:
    out = bytearray()
    i = 0
    while i < len(data):
        if data[i] == 0xFF:
            if i + 1 < len(data) and data[i + 1] == 0xFA:
                end = data.find(b"\xFF\xF0", i + 2)
                i = (end + 2) if end != -1 else len(data)
            else:
                i += 3
        else:
            out.append(data[i])
            i += 1
    return bytes(out)

def forward_lines(src: socket.socket, dst: socket.socket, label: str, filter_prefix=None):
    buf = ""
    try:
        while True:
            raw = src.recv(1024)
            if not raw:
                break
            payload = clean_rfc2217(raw)
            if not payload:
                continue
            buf += payload.decode("utf-8", errors="ignore")
            while "\n" in buf:
                line, buf = buf.split("\n", 1)
                line = line.strip()
                if not line:
                    continue
                if filter_prefix and not line.startswith(filter_prefix):
                    continue
                dst.sendall((line + "\n").encode("utf-8"))
                print(f"[{label}] {line}")
    except Exception as e:
        print(f"[{label}] Disconnected: {e}")

def main():
    print("Connecting to Wokwi simulators...")
    esp_sock = socket.create_connection((ESP_HOST, ESP_PORT), timeout=5)
    pico_sock = socket.create_connection((PICO_HOST, PICO_PORT), timeout=5)
    esp_sock.settimeout(None)
    pico_sock.settimeout(None)
    print("Bridge active! Type CMD:CUT_GAS | CMD:CUT_PWR | CMD:RESTORE here and press Enter:")

    t1 = threading.Thread(
        target=forward_lines,
        args=(esp_sock, pico_sock, "ESP32 -> PICO", ("CMD:", "$")),
        daemon=True
    )
    t2 = threading.Thread(
        target=forward_lines,
        args=(pico_sock, esp_sock, "PICO -> ESP32", None),
        daemon=True
    )
    t1.start()
    t2.start()

    try:
        while True:
            user_cmd = input().strip()
            if user_cmd:
                pico_sock.sendall((user_cmd + "\n").encode("utf-8"))
                print(f"[MANUAL -> PICO] {user_cmd}")
    except (KeyboardInterrupt, EOFError):
        print("Bridge stopped.")

if __name__ == "__main__":
    main()