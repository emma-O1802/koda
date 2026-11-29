# UART Specification v1.0

Link between the voice node (ESP32-S3) and the safety node (Raspberry Pi Pico 2 W).

## Physical link
- **UART0** on the Pico 2 W (`GP0` TX, `GP1` RX), `115200 baud`, `8N1`, `3.3 V` logic.
- Common ground. `TX` of each board connects to `RX` of the other.
- Operates completely offline (independent of Wi-Fi or the partner's MQTT cloud bridge).

## Frame format
`$<seq>,<type>,<payload>*<crc8>\n`

- ASCII text, terminated by a newline (`\n`).
- `<seq>`: decimal number `0` to `255`. `0` is reserved for `HB`. Request sequence numbers run `1` to `255` and wrap around to `1`. A reply carries the exact `<seq>` of the request it answers.
- `<payload>`: can be empty, but the comma after `<type>` always stays.
- `<crc8>`: two uppercase hexadecimal digits covering every ASCII character strictly between `$` and `*` (excluding `$` and `*`).
- **CRC-8 variant (confirmed):** polynomial `0x07`, initial value `0x00`, no reflection, no final XOR (`0x00`). Check value for `"123456789"` is `F4`.

## Message types
| Type    | Direction        | Payload                  | Meaning                                      |
|---------|------------------|--------------------------|----------------------------------------------|
| CMD     | voice -> safety  | command name             | A recognized voice command                   |
| ACK     | safety -> voice  | command name             | The command was carried out                  |
| REFUSED | safety -> voice  | reason (`HAZARD`/`UNKNOWN`) | The command was blocked                   |
| STATUS  | voice -> safety  | empty (or `ALL`)         | Request for current safety system state      |
| STATUS  | safety -> voice  | state name               | Reply with state (`NORMAL`/`WARNING`/`HAZARD`) |
| HB      | both ways        | empty                    | 1 Hz keep-alive heartbeat                    |

## Rules
1. A sender waits **200 ms** for the reply. If none arrives, it resends the exact same frame with the same `<seq>`, up to **3 attempts** in total.
2. The safety node caches its last reply per `<seq>`. If it receives a repeated `<seq>`, it resends that cached reply and does not apply the command again (idempotency).
3. A frame with a bad CRC, a malformed format, or an unknown type is silently dropped with no reply.
4. Each node sends `HB` once per second (`$0,HB,*12\n`). `HB` frames use `<seq>` `0`, get no reply, and are not subject to the duplicate rule. Three missed heartbeats (**3 s**) mean the link is lost.
5. If the link is lost, the Pico 2 W keeps monitoring sensors and maintains the current load state. The voice node plays an error tone and never reports a command as successful.
6. **Safety priority:** in the `HAZARD` state, 100% of commands that turn a load ON or restore power (`RESTORE`, `LIGHT_ON`, `FAN_ON`) get `REFUSED,HAZARD`. Cutoff/OFF commands (`CUT_GAS`, `CUT_PWR`, `ALL_OFF`, `LIGHT_OFF`, `FAN_OFF`) are always accepted. No UART or cloud command can silence or reset a hazard; only the physical reset button (`GP22`) clears it once hazard conditions clear.

## Command names
- **Safety & Prototype Relay Commands:** `CUT_GAS`, `CUT_PWR`, `ALL_OFF`, `RESTORE`
- **Appliance Control Commands:** `LIGHT_ON`, `LIGHT_OFF`, `FAN_ON`, `FAN_OFF` (full 10-command vocabulary defined in the Requirements Specification; `STATUS` uses its own message type).
- **Confirmed System States:** `NORMAL`, `WARNING`, `HAZARD`

## Example frames (each followed by `\n` on the wire)
```text
$1,CMD,LIGHT_ON*87
$1,ACK,LIGHT_ON*D1
$2,CMD,CUT_GAS*3A
$2,ACK,CUT_GAS*18
$3,STATUS,*18
$3,STATUS,NORMAL*8C
$4,CMD,FAN_ON*36
$4,REFUSED,HAZARD*A6
$0,HB,*12