# Dashboard WebSocket protocol

The ESP32 serves the dashboard at `/`. The page uses binary WebSocket messages on `/ws` for telemetry, subscriptions, and parameter writes. Each message starts with a one-byte type. IDs are unsigned 16-bit integers and values are IEEE 754 binary32 floats. All multibyte fields are little-endian, matching the STM32 telemetry format.

| Type byte | Message | Direction | Bytes after the type |
| --- | --- | --- | --- |
| 1 | Metadata | ESP32 → browser | Repeated records of ID (2), telemetry type (1), and name |
| 2 | Subscribe | Browser → ESP32 | Append flag (1), then zero or more IDs (2 each) |
| 3 | Data | ESP32 → browser | ESP32 uptime in milliseconds (4), then one or more samples of ID (2) and value (4) |
| 4 | Set | Browser → ESP32 | ID (2), value (4) |
| 5 | Acknowledgment | ESP32 → browser | ID (2), status (1), applied value (4) |

Each name starts with its length in bytes (1), followed by that many ASCII bytes. The metadata type preserves the STM32 type byte, including bit 7 for writable variables.

A subscribe flag of 0 replaces the selection, including clearing it when the ID list is empty. A flag of 1 adds to it. The browser sends an initial subscribe message as soon as the connection opens. Client messages must fit in one WebSocket frame and have a payload below 2,048 bytes.

The ESP32-S3 sends metadata before data. It sends the latest subscribed values every 100 ms. Metadata and data messages fit in the 1,600-byte send buffer. Data messages from the same push share a timestamp. The WebSocket already carries the payload length, so the data message needs no sample count.

The server writes fields at explicit byte offsets so compiler padding cannot affect the wire layout. The browser reads the same offsets with `DataView` and checks lengths before reading a message.

## Write statuses

| Status byte | Meaning |
| --- | --- |
| 0 | Applied |
| 2 | Generic error |
| 3 | Unknown variable |
| 4 | Read-only variable |
| 5 | Unsupported type |
| 6 | Invalid value |
| 7 | No STM32 acknowledgment |
| 8 | Telemetry UART unavailable |

The applied-value field is meaningful for status 0. Only the requesting client receives the acknowledgment.

## Example

Setting variable 258 to `1.5` sends `04 02 01 00 00 C0 3F`. The ID uses the bytes `02 01` and the value uses the bytes `00 00 C0 3F`. An acknowledgment for the applied value is `05 02 01 00 00 00 C0 3F`.
