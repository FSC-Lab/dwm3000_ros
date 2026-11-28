# Serial protocol

The protocol between a UWB module and its host computer, version 1. The serial
port is 115200 baud, 8N1, without flow control.

Implementations: `firmware/uwb-twr/src/{wire,proto}.rs` (module) and
`dwm3000_ros/src/wire.cpp` (host). `protocol/golden_frames.txt` has one frame
of each message; the tests of the two implementations must encode and decode
these frames.

## Frame

```text
0x00 | COBS( type | payload | crc_lo | crc_hi ) | 0x00
```

- `type` is one byte (see the messages).
- The payload has a maximum of 200 bytes.
- The CRC is CRC-16/CCITT-FALSE (polynomial 0x1021, start value 0xFFFF, no
  reflection) of `type` and payload. The check value of `"123456789"` is
  0x29B1.
- COBS (consistent overhead byte stuffing) removes all zero bytes, thus a zero
  byte is always a frame delimiter.
- A receiver discards bytes that are not a valid frame. The boot messages of
  the ESP32 are such bytes.

## Messages

All fields are little-endian and have a fixed offset.

A change of a message adds fields at its end. A receiver refuses a payload that
is shorter than the fields it knows and ignores the bytes after them. A change
that is not compatible increases `protocol_version` in the status message; the
host does not use a module with a different version.

### Range request (type 1, host to module, 7 bytes)

Do one ranging exchange with one responder.

| Offset | Type | Field               | Meaning                               |
| ------ | ---- | ------------------- | ------------------------------------- |
| 0      | u32  | `request_id`        | Copied to the report                  |
| 4      | u16  | `responder_address` | Address of the other module           |
| 6      | u8   | flags               | Bit 0: double-sided two-way ranging   |

### Range report (type 2, module to host, 73 bytes)

The result of one range request. A module sends one report for each request.

| Offset | Type | Field               | Meaning                                                   |
| ------ | ---- | ------------------- | --------------------------------------------------------- |
| 0      | u32  | `request_id`        | Identifier of the request                                 |
| 4      | u8   | `status`            | See the table below                                       |
| 5      | u8   | flags               | Bit 0: double-sided two-way ranging                       |
| 6      | u16  | `initiator_address` | Address of this module                                    |
| 8      | u16  | `responder_address` | Address of the other module                               |
| 10     | u64  | `measure_time_us`   | Module clock at the reception of the response [us]        |
| 18     | u64  | `send_time_us`      | Module clock immediately before the frame goes to the UART [us] |
| 26     | f64  | `range`             | Distance [m]                                              |
| 34     | u32  | `round1`            | Initiator: poll sent to response received                 |
| 38     | u32  | `reply1`            | Responder: poll received to response sent                 |
| 42     | u32  | `round2`            | Responder: response sent to final received                |
| 46     | u32  | `reply2`            | Initiator: response received to final sent                |
| 50     | i32  | `clock_offset`      | Clock offset of the responder from the radio [2^-26]      |
| 54     | u32  | `cir_power`         | Channel impulse response power (register `IP_DIAG_1`)     |
| 58     | u32  | `first_path_amp1`   | First path amplitude 1 (`IP_DIAG_2`)                      |
| 62     | u32  | `first_path_amp2`   | First path amplitude 2 (`IP_DIAG_3`)                      |
| 66     | u32  | `first_path_amp3`   | First path amplitude 3 (`IP_DIAG_4`)                      |
| 70     | u16  | `accum_count`       | Number of accumulated preamble symbols (`IP_DIAG_12`)     |
| 72     | u8   | `dgc_decision`      | Gain step of the receiver (`DGC_DBG`)                     |

The intervals are in DW3000 time units, 1 / (128 × 499.2 MHz) = 15.65 ps. The
fields after `range` are 0 if the exchange did not get to them; `round2` and
`reply2` are 0 in single-sided ranging.

| `status` | Name        | Meaning                                            |
| -------- | ----------- | -------------------------------------------------- |
| 0        | OK          | The range is valid                                 |
| 1        | NO_RESPONSE | The responder did not answer the poll              |
| 2        | RX_ERROR    | The radio reported a receive error                 |
| 3        | BAD_FRAME   | A frame came, but not the expected one             |
| 4        | TX_LATE     | A delayed transmission missed its start time       |
| 5        | NO_REPORT   | The responder did not send the last frame          |

### Status (type 3, module to host, 37 bytes)

A module sends its status after it starts and then one time each second.

| Offset | Type | Field               | Meaning                                         |
| ------ | ---- | ------------------- | ----------------------------------------------- |
| 0      | u16  | `address`           | Address of the module                           |
| 2      | u8   | `protocol_version`  | 1                                               |
| 3      | u8   | flags               | Bit 0: the radio operates                       |
| 4      | u32  | `firmware_version`  | Version of the firmware                         |
| 8      | u64  | `send_time_us`      | Module clock immediately before the frame goes to the UART [us] |
| 16     | u16  | `tx_antenna_delay`  | Antenna delay of the transmitter [time units]   |
| 18     | u16  | `rx_antenna_delay`  | Antenna delay of the receiver [time units]      |
| 20     | u32  | `polls_answered`    | Polls of other modules that this module answered |
| 24     | u32  | `ranges_ok`         | Requests with the status OK                     |
| 28     | u32  | `ranges_failed`     | Requests with a different status                |
| 32     | u32  | `bad_serial_frames` | Byte runs from the host that were not a frame   |
| 36     | u8   | `radio_fault`       | Why the radio does not operate (table below)    |

| `radio_fault` | Meaning                                                          |
| ------------- | ---------------------------------------------------------------- |
| 0             | No fault                                                         |
| 1             | The radio chip did not answer after its reset                    |
| 2             | The configuration of the chip (clock lock or calibration) failed |
| 3             | An access to the chip failed after its set-up                    |

## Radio frames

The frames between two modules are in `firmware/uwb-twr/src/air.rs`. The
sequence of one exchange is in `firmware/uwb-twr/src/twr.rs`.
