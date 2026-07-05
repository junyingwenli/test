/**
 * @file wk2204.h
 * @brief WK2204 4-channel UART expander driver for nRF52832 (nrfx_spim + GPIOTE).
 *
 * Host interface: SPI mode 0 (MD0=MD1=GND).
 * Crystal: 11.0592 MHz (standard baud table in datasheet section 8.5.1).
 *
 * Board channel mapping (this design):
 *   CH1 (UART1) -> RS485  (J1, direction via RS485_EN GPIO)
 *   CH2 (UART2) -> RS232  (J2)
 *   CH3 (UART3) -> U2TX/U2RX loopback / debug
 *   CH4 (UART4) -> not mounted
 */

#ifndef WK2204_H__
#define WK2204_H__

#include <stdint.h>
#include <stdbool.h>
#include "nrf_gpio.h"
#include "nrfx_spim.h"

#ifdef __cplusplus
extern "C" {
#endif

/** WK2204 sub-UART channel index (C1C0 field). */
typedef enum
{
    WK2204_CH_UART1 = 0,
    WK2204_CH_UART2 = 1,
    WK2204_CH_UART3 = 2,
    WK2204_CH_UART4 = 3,
    WK2204_CH_COUNT = 4,
} wk2204_channel_t;

/** UART frame format. */
typedef enum
{
    WK2204_PARITY_NONE = 0,
    WK2204_PARITY_ODD  = 1,
    WK2204_PARITY_EVEN = 2,
} wk2204_parity_t;

/** Per-channel line configuration. */
typedef struct
{
    uint32_t         baudrate;
    wk2204_parity_t  parity;
    bool             two_stop_bits;
    bool             enable_tx;
    bool             enable_rx;
} wk2204_uart_cfg_t;

/** Called from GPIOTE ISR when a byte is received on any channel. Keep it short. */
typedef void (*wk2204_rx_callback_t)(wk2204_channel_t ch, uint8_t byte, void * p_context);

/** Driver instance configuration (board-specific pins). */
typedef struct
{
    nrfx_spim_t const * p_spim;
    uint32_t            cs_pin;
    uint32_t            rst_pin;       /**< PASRSTB, active low */
    uint32_t            irq_pin;       /**< IRQ_URT, active low */
    uint32_t            rs485_en_pin;  /**< RS485 /RE+DE, active high = TX */
    bool                use_rs485_en;  /**< Set false if RS485 direction is unused */
    wk2204_rx_callback_t rx_callback;
    void *              p_rx_context;
} wk2204_config_t;

/** Default board pin assignment from schematic (nRF52832 QFAA). */
#define WK2204_BOARD_CS_PIN          NRF_GPIO_PIN_MAP(0, 8)   /**< SPICSna  -> WK2204 SSEL  */
#define WK2204_BOARD_MOSI_PIN        NRF_GPIO_PIN_MAP(0, 9)   /**< SPIMOSIA -> WK2204 MOSI  */
#define WK2204_BOARD_MISO_PIN        NRF_GPIO_PIN_MAP(0, 2)   /**< SPI3MISO / SPIMISOA      */
#define WK2204_BOARD_SCK_PIN         NRF_GPIO_PIN_MAP(0, 10)  /**< SPICLKA  -> WK2204 SCLK  */
#define WK2204_BOARD_RST_PIN         NRF_GPIO_PIN_MAP(0, 15)  /**< PASRSTB  */
#define WK2204_BOARD_IRQ_PIN         NRF_GPIO_PIN_MAP(0, 12)  /**< IRQ_URT  */
#define WK2204_BOARD_RS485_EN_PIN    NRF_GPIO_PIN_MAP(0, 13)  /**< RS485_EN -> SP3485 DE+/RE */

/** System clock on board (11.0592 MHz crystal on Y2). */
#define WK2204_FOSC_HZ  11059200UL

/** Global register addresses (6-bit, ch field ignored). */
#define WK2204_REG_GENA  0x00
#define WK2204_REG_GRST  0x01
#define WK2204_REG_GIER  0x10
#define WK2204_REG_GIFR  0x11

/** Sub-UART register addresses (low 4 bits, page selected via SPAGE). */
#define WK2204_REG_SPAGE  0x03
#define WK2204_REG_SCR    0x04
#define WK2204_REG_LCR    0x05
#define WK2204_REG_FCR    0x06
#define WK2204_REG_SIER   0x07
#define WK2204_REG_SIFR   0x08
#define WK2204_REG_TFCNT  0x09
#define WK2204_REG_RFCNT  0x0A
#define WK2204_REG_FSR    0x0B
#define WK2204_REG_FDAT   0x0D
#define WK2204_REG_BAUD1  0x04  /**< PAGE1 */
#define WK2204_REG_BAUD0  0x05  /**< PAGE1 */
#define WK2204_REG_PRES   0x06  /**< PAGE1 */

/** Register this as the nrfx_spim event handler (or forward events to it). */
void wk2204_spim_evt_handler(nrfx_spim_evt_t const * p_event, void * p_context);

/**
 * @brief Initialize WK2204: reset chip, RS485 GPIO, GPIOTE on IRQ pin.
 *
 * SPI (nrfx_spim) must already be initialized by the application before calling
 * this function. CS is driven manually by the driver.
 *
 * @param p_cfg  Board configuration. Must remain valid for driver lifetime.
 * @return 0 on success, negative errno-style code on failure.
 */
int wk2204_init(wk2204_config_t const * p_cfg);

/** Hardware reset pulse on RSTN pin. */
void wk2204_reset(void);

/**
 * @brief Configure one sub-UART channel (baud, format, FIFO, enable TX/RX).
 *
 * @param ch   Channel 0..3.
 * @param cfg  Line settings; NULL uses 115200 8N1 TX+RX enabled.
 * @return 0 on success.
 */
int wk2204_uart_config(wk2204_channel_t ch, wk2204_uart_cfg_t const * cfg);

/** Enable global and per-channel receive interrupts (RFTRIG + RXOVT). */
void wk2204_enable_rx_irq(wk2204_channel_t ch_mask);

/** Write one byte to TX FIFO. */
int wk2204_send_byte(wk2204_channel_t ch, uint8_t byte);

/** Write buffer via SPI FIFO command (efficient bulk TX). */
int wk2204_send(wk2204_channel_t ch, uint8_t const * p_data, uint16_t length);

/** Poll RFCNT and read one byte; returns -1 if FIFO empty. */
int wk2204_recv_byte(wk2204_channel_t ch);

/** Read up to max_len bytes from RX FIFO; returns count read. */
uint16_t wk2204_recv(wk2204_channel_t ch, uint8_t * p_buf, uint16_t max_len);

/** Wait until TX shift register is idle (FSR.TBUSY == 0). */
void wk2204_wait_tx_done(wk2204_channel_t ch);

/**
 * @brief RS485 send on CH1 with automatic direction control.
 *
 * Asserts RS485_EN, sends data, waits for TX complete, de-asserts RS485_EN.
 */
int wk2204_rs485_send(uint8_t const * p_data, uint16_t length);

/** Low-level register access (for advanced use). ch=0 for global regs. */
int wk2204_write_reg(wk2204_channel_t ch, uint8_t reg, uint8_t val);
uint8_t wk2204_read_reg(wk2204_channel_t ch, uint8_t reg);

/** Must be called from GPIOTE handler when IRQ pin falls (or poll in main loop). */
void wk2204_irq_handler(void);

/** Build default 115200 8N1 config. */
wk2204_uart_cfg_t wk2204_uart_cfg_default(void);

#ifdef __cplusplus
}
#endif

#endif /* WK2204_H__ */
