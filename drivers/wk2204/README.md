# WK2204 Driver for nRF52832

SPI-controlled 4-channel UART expander driver, tailored for the board in the schematic:

| WK2204 sub-port | Board net      | Connector / transceiver |
|-----------------|----------------|-------------------------|
| UART1 (CH1)     | UART4_TX/RX    | RS485 J1 via SP3485     |
| UART2 (CH2)     | UART5_TX/RX    | RS232 J2 via SIT3232    |
| UART3 (CH3)     | U2TX/U2RX      | Debug / loopback        |
| UART4 (CH4)     | DP4/DP5        | Not mounted             |

## Hardware prerequisites

- **MD0 / MD1** tied to GND → SPI host mode
- **Crystal** Y2 = 11.0592 MHz on OSCI/OSCO
- **SPI** Mode 0, manual CS on `SPICSna` (P0.08)
- **IRQ** `IRQ_URT` on P0.12 (active low, pull-up)
- **Reset** `PASRSTB` on P0.15 (active low)
- **RS485 direction** `RS485_EN` on P0.13 → SP3485 `/RE` + `DE`

## Integration (nRF52832 SDK)

1. Copy `wk2204.h` and `wk2204.c` into your project (or add this folder to build).
2. Enable in `sdk_config.h`:
   - `NRFX_SPIM3_ENABLED` (or SPIM0, matching your wiring)
   - `NRFX_GPIOTE_ENABLED`
3. Initialize SPI **before** `wk2204_init()` — use `wk2204_spim_evt_handler` as the SPIM event handler (see `wk2204_example.c`).
4. Call `wk2204_init()`, configure channels, enable RX IRQ.

```c
wk2204_uart_cfg_t cfg = wk2204_uart_cfg_default();  // 115200 8N1
wk2204_uart_config(WK2204_CH_UART1, &cfg);  // RS485
wk2204_uart_config(WK2204_CH_UART2, &cfg);  // RS232
wk2204_enable_rx_irq(BIT(WK2204_CH_UART1) | BIT(WK2204_CH_UART2));
```

## API summary

| Function | Description |
|----------|-------------|
| `wk2204_init()` | Reset chip, setup GPIO/IRQ |
| `wk2204_uart_config()` | Baud rate, parity, enable TX/RX |
| `wk2204_send()` / `wk2204_send_byte()` | Write TX FIFO |
| `wk2204_recv()` / `wk2204_recv_byte()` | Poll RX FIFO |
| `wk2204_rs485_send()` | CH1 TX with auto RS485_EN |
| `wk2204_irq_handler()` | Drain RX on IRQ (also called from GPIOTE) |

## SPI protocol (reference)

| Operation | CMD byte |
|-----------|----------|
| Write register | `0x00 \| (ch<<4) \| reg` + data |
| Read register  | `0x40 \| (ch<<4) \| reg` + read MISO |
| Write FIFO     | `0x80 \| (ch<<4)` + N bytes |
| Read FIFO      | `0xC0 \| (ch<<4)` + read N bytes |

## Baud rate

With 11.0592 MHz crystal, common values from datasheet table 8.5.1:

| Baud   | BAUD1 | BAUD0 | PRES |
|--------|-------|-------|------|
| 115200 | 0x00  | 0x05  | 0x00 |
| 57600  | 0x00  | 0x0B  | 0x00 |
| 9600   | 0x00  | 0x17  | 0x00 |

The driver calculates registers automatically via `Reg = Fosc / (16 × baud)`.

## Debug checklist

1. After reset, read `GENA` — should respond on SPI (not 0xFF).
2. Short TX3/RX3, send on CH3, read back via IRQ or poll.
3. RS232: connect J2 to PC serial adapter, 115200 8N1.
4. RS485: verify `RS485_EN` toggles during `wk2204_rs485_send()`.
