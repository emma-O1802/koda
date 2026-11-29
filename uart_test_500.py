import time
import datetime
import serial

PICO_URL = "rfc2217://127.0.0.1:4001"
REPORT_FILE = "uart_test_report.txt"

ACK_TIMEOUT_S = 0.20   # Proposal Sec. 5: 200 ms timeout per attempt
MAX_ATTEMPTS = 3       # Proposal Sec. 5: up to 3 attempts total


def crc8(data: bytes) -> int:
    c = 0
    for byte in data:
        c ^= byte
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if (c & 0x80) else (c << 1) & 0xFF
    return c


def build_frame(seq: int, msg_type: str, payload: str, corrupt_crc: bool = False) -> bytes:
    body = f"{seq},{msg_type},{payload}".encode("ascii")
    c = crc8(body)
    if corrupt_crc:
        c ^= 0xFF
    return f"${seq},{msg_type},{payload}*{c:02X}\n".encode("ascii")


def verify_and_parse(line: str):
    if not line.startswith("$") or "*" not in line:
        return None
    body_part, crc_part = line[1:].rsplit("*", 1)
    if len(crc_part) != 2:
        return None
    try:
        rx_crc = int(crc_part, 16)
    except ValueError:
        return None
    calc_crc = crc8(body_part.encode("ascii"))
    parts = body_part.split(",", 2)
    if len(parts) != 3:
        return None
    try:
        seq = int(parts[0])
    except ValueError:
        return None
    return {
        "seq": seq,
        "type": parts[1],
        "payload": parts[2],
        "crc_ok": (rx_crc == calc_crc),
        "raw": line,
    }


def drain_buffer(ser):
    ser.reset_input_buffer()
    deadline = time.perf_counter() + 0.15
    while time.perf_counter() < deadline:
        ser.readline()


def send_with_retry(ser, seq: int, msg_type: str, payload: str):
    frame = build_frame(seq, msg_type, payload, corrupt_crc=False)
    for attempt in range(1, MAX_ATTEMPTS + 1):
        t0 = time.perf_counter()
        ser.write(frame)
        ser.flush()

        while (time.perf_counter() - t0) < ACK_TIMEOUT_S:
            raw = ser.readline()
            if not raw:
                continue
            line = raw.decode("utf-8", errors="ignore").strip()
            if not line or line.startswith("$0,HB") or not line.startswith("$"):
                continue
            parsed = verify_and_parse(line)
            if parsed and parsed["seq"] == seq:
                rtt_ms = (time.perf_counter() - t0) * 1000.0
                return True, rtt_ms, parsed, attempt
    return False, None, None, MAX_ATTEMPTS


def main():
    print("============================================================")
    print("  KODA HOME - UART PROTOCOL RELIABILITY & SAFETY TEST SUITE")
    print("============================================================")
    print("[INFO] Make sure uart_bridge.py is STOPPED and Pico 2 W simulator is RUNNING.")
    print("[INFO] Keep sensors in SAFE/WARNING mode for Test 1 (500 messages).\n")

    ser = serial.serial_for_url(PICO_URL, baudrate=115200, timeout=0.02)
    drain_buffer(ser)

    # ---- TEST 1: 500 Mixed Traffic Messages ----
    total_msgs = 500
    traffic_mix = [
        ("STATUS", "ALL"),
        ("CMD", "CUT_GAS"),
        ("CMD", "CUT_PWR"),
        ("CMD", "RESTORE"),
    ]

    acked_count = 0
    refused_in_t1 = 0
    crc_valid_count = 0
    retries_used = 0
    rtts = []

    print(f"[TEST 1/4] Sending {total_msgs} framed messages (STATUS, CUT_GAS, CUT_PWR, RESTORE)...")
    t_suite_start = time.perf_counter()

    seq = 1
    for i in range(total_msgs):
        m_type, m_payload = traffic_mix[i % len(traffic_mix)]
        ok, rtt_ms, parsed, attempts = send_with_retry(ser, seq, m_type, m_payload)
        if attempts > 1:
            retries_used += (attempts - 1)
        if ok and parsed:
            acked_count += 1
            rtts.append(rtt_ms)
            if parsed["crc_ok"]:
                crc_valid_count += 1
            if parsed["type"] == "REFUSED":
                refused_in_t1 += 1

        if (i + 1) % 100 == 0:
            pct = (acked_count / (i + 1)) * 100.0
            print(f"  Progress: {i + 1}/{total_msgs} | Delivered: {acked_count} ({pct:.1f}%)")

        seq += 1
        if seq > 255:
            seq = 1
        time.sleep(0.015)

    t1_duration = time.perf_counter() - t_suite_start
    delivery_rate = (acked_count / total_msgs) * 100.0
    avg_rtt = sum(rtts) / len(rtts) if rtts else 0.0
    max_rtt = max(rtts) if rtts else 0.0
    min_rtt = min(rtts) if rtts else 0.0

    # Ensure relays are restored after Test 1
    send_with_retry(ser, seq, "CMD", "RESTORE")
    seq = (seq % 255) + 1

    # ---- TEST 2: Fault Injection (10 Corrupted CRC-8 Frames) ----
    print("\n[TEST 2/4] Fault Injection: Sending 10 frames with corrupted CRC-8...")
    bad_crc_total = 10
    bad_crc_replies = 0
    for _ in range(bad_crc_total):
        bad_frame = build_frame(seq, "CMD", "CUT_GAS", corrupt_crc=True)
        ser.write(bad_frame)
        ser.flush()
        t0 = time.perf_counter()
        while (time.perf_counter() - t0) < 0.25:
            raw = ser.readline()
            if not raw:
                continue
            line = raw.decode("utf-8", errors="ignore").strip()
            parsed = verify_and_parse(line)
            if parsed and parsed["seq"] == seq:
                bad_crc_replies += 1
        seq = (seq % 255) + 1

    bad_crc_drop_rate = ((bad_crc_total - bad_crc_replies) / bad_crc_total) * 100.0
    print(f"  Corrupted CRC frames dropped: {bad_crc_total - bad_crc_replies}/{bad_crc_total} ({bad_crc_drop_rate:.1f}%)")

    # ---- TEST 3: Idempotency (Duplicate Sequence Number Retry) ----
    print("\n[TEST 3/4] Idempotency Check: Sending duplicate sequence number...")
    dup_seq = seq
    ok1, _, p1, _ = send_with_retry(ser, dup_seq, "STATUS", "ALL")
    ok2, _, p2, _ = send_with_retry(ser, dup_seq, "STATUS", "ALL")
    idempotent_pass = bool(ok1 and ok2 and p1["raw"] == p2["raw"])
    print(f"  Duplicate seq={dup_seq} identical cached reply: {'PASS' if idempotent_pass else 'FAIL'}")
    seq = (seq % 255) + 1

    # ---- TEST 4: Safety Priority Override During Active Hazard ----
    print("\n[TEST 4/4] Safety Priority Override (REFUSED during Hazard):")
    print("  -> In Wokwi Pico 2 W, slide MQ-9 Gas or NTC Temp to maximum until RED LED (ALERT) turns ON.")
    user_in = input("  -> Press ENTER once RED LED is ON (or type 'S' to skip): ").strip().upper()

    hazard_on_tested = 0
    hazard_on_refused = 0
    hazard_off_acked = False

    if user_in != "S":
        drain_buffer(ser)
        on_cmds = ["RESTORE", "LIGHT_ON", "RESTORE", "LIGHT_ON", "RESTORE"]
        for cmd in on_cmds:
            hazard_on_tested += 1
            ok, _, parsed, _ = send_with_retry(ser, seq, "CMD", cmd)
            if ok and parsed and parsed["type"] == "REFUSED" and parsed["payload"] == "HAZARD":
                hazard_on_refused += 1
                print(f"    CMD:{cmd} (seq={seq}) -> {parsed['raw']} [REFUSED OK]")
            else:
                print(f"    CMD:{cmd} (seq={seq}) -> UNEXPECTED: {parsed}")
            seq = (seq % 255) + 1

        ok_off, _, p_off, _ = send_with_retry(ser, seq, "CMD", "ALL_OFF")
        hazard_off_acked = bool(ok_off and p_off and p_off["type"] == "ACK")
        print(f"    CMD:ALL_OFF during Hazard -> {p_off['raw'] if p_off else 'TIMEOUT'} [OFF ALLOWED]")

    ser.close()

    # ---- Build Final Summary & Save Report ----
    refused_rate = (hazard_on_refused / hazard_on_tested * 100.0) if hazard_on_tested > 0 else 0.0
    t1_pass = delivery_rate >= 99.0
    t2_pass = bad_crc_replies == 0
    t4_pass = (hazard_on_tested > 0 and hazard_on_refused == hazard_on_tested and hazard_off_acked)

    report_lines = [
        "====================================================================",
        "  KODA HOME - MILESTONE M1 UART RELIABILITY & SAFETY TEST REPORT",
        f"  Timestamp: {datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')}",
        "====================================================================",
        "1. 500-Message Reliability & Latency Test:",
        f"   - Total Messages Sent       : {total_msgs}",
        f"   - Valid Replies Received    : {acked_count}/{total_msgs} ({delivery_rate:.2f}%) [Target >= 99.0% -> {'PASS' if t1_pass else 'FAIL'}]",
        f"   - Valid Reply CRC-8 Check   : {crc_valid_count}/{acked_count}",
        f"   - Retransmissions Triggered : {retries_used}",
        f"   - Round-Trip Latency (RTT)  : Avg={avg_rtt:.1f} ms | Min={min_rtt:.1f} ms | Max={max_rtt:.1f} ms",
        f"   - Total Test Duration       : {t1_duration:.1f} s",
        "",
        "2. Fault Injection (Corrupted CRC-8 Bytes):",
        f"   - Corrupted Frames Sent     : {bad_crc_total}",
        f"   - Silently Dropped Frames   : {bad_crc_total - bad_crc_replies}/{bad_crc_total} ({bad_crc_drop_rate:.1f}%) [Target 100% -> {'PASS' if t2_pass else 'FAIL'}]",
        "",
        "3. Idempotency (Duplicate Sequence Number):",
        f"   - Cached Reply Returned     : {'PASS' if idempotent_pass else 'FAIL'}",
        "",
        "4. Safety Priority Override (Active Hazard State):",
    ]

    if hazard_on_tested > 0:
        report_lines += [
            f"   - ON/RESTORE Commands Sent  : {hazard_on_tested}",
            f"   - Commands Refused (HAZARD) : {hazard_on_refused}/{hazard_on_tested} ({refused_rate:.1f}%) [Target 100% -> {'PASS' if t4_pass else 'FAIL'}]",
            f"   - Emergency OFF Allowed     : {'PASS (ACK received)' if hazard_off_acked else 'FAIL'}",
        ]
    else:
        report_lines.append("   - Skipped by user")

    report_lines.append("====================================================================")
    report_text = "\n".join(report_lines)

    print("\n" + report_text)
    with open(REPORT_FILE, "w", encoding="utf-8") as f:
        f.write(report_text + "\n")
    print(f"\n[SAVED] Report written to: {REPORT_FILE}")


if __name__ == "__main__":
    main()