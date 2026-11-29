# UART Specification v1 (draft)

Link between the voice node (ESP32-S3) and the safety node (Raspberry Pi Pico).

## Physical link
- UART1 on the Pico, 115200 baud, 8N1, 3.3 V logic.
- Common ground. TX of each board connects to RX of the other.

## Frame format
$<seq>,<type>,<payload>*<crc8>\n

- ASCII text, ended by a newline.
- <seq>: decimal number 0 to 255, wraps around. The sender of a request
  increments it for each new request. A reply carries the same seq as the
  request it answers.
- <payload> can be empty, but the comma after <type> stays.
- <crc8>: two uppercase hex digits. It covers every character between $ and *,
  not including either.
- CRC-8 variant: polynomial 0x07, initial value 0x00, no reflection, no final
  XOR. Check value for the text 123456789 is F4.

## Message types
| Type    | Direction        | Payload      | Meaning                          |
|---------|------------------|--------------|----------------------------------|
| CMD     | voice -> safety  | command name | A recognized voice command       |
| ACK     | safety -> voice  | command name | The command was carried out      |
| REFUSED | safety -> voice  | reason       | The command was blocked          |
| STATUS  | voice -> safety  | empty        | Request for system state         |
| STATUS  | safety -> voice  | state name   | Reply with the state             |
| HB      | both ways        | empty        | Heartbeat                        |

## Rules
1. A sender waits 200 ms for the reply. If none arrives, it resends the same
   frame with the same seq, up to 3 attempts in total.
2. The safety node keeps its last reply per seq. If it receives a repeated seq,
   it resends that reply and does not apply the command again.
3. A frame with a bad CRC, a malformed format, or an unknown type is dropped
   with no reply.
4. Each node sends HB once per second. HB frames use seq 0, get no reply, and
   are not subject to the duplicate rule. Three missed heartbeats (3 s) mean
   the link is lost.
5. If the link is lost, the Pico keeps monitoring and keeps the load state.
   The voice node plays the error tone and never reports a command as
   successful.
6. Safety priority: in the Hazard state, every command that turns a load on
   gets REFUSED,HAZARD. Off commands (such as ALL_OFF) are always accepted.
   No UART command can silence or reset a hazard. Only the physical reset
   button clears it.

## Command names (placeholder)
LIGHT_ON, LIGHT_OFF, FAN_ON, FAN_OFF, ALL_OFF. STATUS is its own message type.
The full list of 10 commands belongs in the requirements document.

## Example frames (each followed by \n on the wire)
$1,CMD,LIGHT_ON*87
$1,ACK,LIGHT_ON*D1
$3,STATUS,*18
$3,STATUS,NORMAL*8C
$4,CMD,FAN_ON*36
$4,REFUSED,HAZARD*A6
$0,HB,*12

Placeholders to confirm: CRC variant, command names, state names
(NORMAL, WARNING, HAZARD).