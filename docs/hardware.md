# Hardware

We use the [ESP32 UWB DW3000](https://www.makerfabs.com/esp32-uwb-dw3000.html) board in the WROVER variant.

![ESP32 UWB DWM3000](dwm3000_esp32.jpg)

We connect to this board using the pin headers.

> :exclamation: Only use the USB port to connect to the ESP32 during testing, and never when operating a robot.

The relevant pins are on the 'short' pin row on the ESP32 as shown below (Warning: NOT drawn to scale. Note ordering of pins only!)

``` text
____________
|x |    | x| 5V
|x |    | x| GND
|x |    | x| TX
|x |    | x| RX
|x |    | x|
|x |____| x|
|x        x|
|x         |
|x         |
|x         |
------------
```

> :warning: If possible, directly solder cables to the ESP32; Otherwise, hot glue Dupont connectors to the board

## Pins that the firmware uses

| Function            | ESP32 pin |
| ------------------- | --------- |
| UART TX (to host)   | GPIO1     |
| UART RX (from host) | GPIO3     |
| DW3000 SPI clock    | GPIO18    |
| DW3000 SPI MISO     | GPIO19    |
| DW3000 SPI MOSI     | GPIO23    |
| DW3000 chip select  | GPIO4     |
| DW3000 reset        | GPIO27    |

The UART is the same port as the USB connector. The serial port carries only
frames of the protocol in `docs/wire_protocol.md`, at 115200 baud.
