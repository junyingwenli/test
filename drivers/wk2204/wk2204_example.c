/**
 * @file wk2204_example.c
 * @brief Integration example for nRF52832 SDK.
 *
 * Copy the relevant parts into your main.c / board init.
 * Add drivers/wk2204 to your project include path and source list.
 */

#include "wk2204.h"
#include "nrfx_spim.h"
#include "app_error.h"
#include "nrf_log.h"

/* Use SPIM instance wired to WK2204 (SPIMOSIA / SPIMISOA / SPICLKA). */
#if defined(NRFX_SPIM3_ENABLED)
NRFX_SPIM_INSTANCE(3);
static nrfx_spim_t const m_wk_spim = NRFX_SPIM_INSTANCE(3);
#elif defined(NRFX_SPIM0_ENABLED)
NRFX_SPIM_INSTANCE(0);
static nrfx_spim_t const m_wk_spim = NRFX_SPIM_INSTANCE(0);
#else
#error "Enable NRFX_SPIM0 or NRFX_SPIM3 in sdk_config.h"
#endif

static void app_spim_handler(nrfx_spim_evt_t const * p_event, void * p_context)
{
    wk2204_spim_evt_handler(p_event, p_context);
}

static void app_wk2204_rx(wk2204_channel_t ch, uint8_t byte, void * p_context)
{
    (void)p_context;
    switch (ch)
    {
        case WK2204_CH_UART1:
            NRF_LOG_INFO("RS485 RX: 0x%02x", byte);
            break;
        case WK2204_CH_UART2:
            NRF_LOG_INFO("RS232 RX: 0x%02x '%c'", byte, byte);
            break;
        case WK2204_CH_UART3:
            NRF_LOG_INFO("UART3 RX: 0x%02x", byte);
            break;
        default:
            break;
    }
}

/** Call once during board init, before wk2204_init(). */
static void wk2204_spim_init(void)
{
    nrfx_spim_config_t cfg = NRFX_SPIM_DEFAULT_CONFIG(
        WK2204_BOARD_SCK_PIN,
        WK2204_BOARD_MOSI_PIN,
        WK2204_BOARD_MISO_PIN,
        NRFX_SPIM_PIN_NOT_USED);

    cfg.ss_pin    = NRFX_SPIM_PIN_NOT_USED; /* CS driven manually in wk2204.c */
    cfg.frequency = NRF_SPIM_FREQ_4M;
    cfg.mode      = NRF_SPIM_MODE_0;
    cfg.bit_order = NRF_SPIM_BIT_ORDER_MSB_FIRST;

    APP_ERROR_CHECK(nrfx_spim_init(&m_wk_spim, &cfg, app_spim_handler, NULL));
}

static wk2204_config_t const m_wk_cfg = {
    .p_spim         = &m_wk_spim,
    .cs_pin         = WK2204_BOARD_CS_PIN,
    .rst_pin        = WK2204_BOARD_RST_PIN,
    .irq_pin        = WK2204_BOARD_IRQ_PIN,
    .rs485_en_pin   = WK2204_BOARD_RS485_EN_PIN,
    .use_rs485_en   = true,
    .rx_callback    = app_wk2204_rx,
    .p_rx_context   = NULL,
};

void wk2204_example_init(void)
{
    wk2204_spim_init();

    APP_ERROR_CHECK(wk2204_init(&m_wk_cfg));

    /* CH1 -> RS485, CH2 -> RS232, CH3 -> U2 loopback */
    wk2204_uart_cfg_t cfg = wk2204_uart_cfg_default();
    APP_ERROR_CHECK(wk2204_uart_config(WK2204_CH_UART1, &cfg));
    APP_ERROR_CHECK(wk2204_uart_config(WK2204_CH_UART2, &cfg));
    APP_ERROR_CHECK(wk2204_uart_config(WK2204_CH_UART3, &cfg));

    wk2204_enable_rx_irq((1u << WK2204_CH_UART1) |
                         (1u << WK2204_CH_UART2) |
                         (1u << WK2204_CH_UART3));

    NRF_LOG_INFO("WK2204 ready");
}

void wk2204_example_loop(void)
{
    static uint32_t tick;

    /* Demo: send RS232 greeting every 2 s */
    if (++tick >= 2000)
    {
        tick = 0;
        static const uint8_t msg[] = "Hello RS232\r\n";
        wk2204_send(WK2204_CH_UART2, msg, sizeof(msg) - 1);

        static const uint8_t modbus[] = { 0x01, 0x03, 0x00, 0x00, 0x00, 0x01, 0x84, 0x0A };
        wk2204_rs485_send(modbus, sizeof(modbus));
    }
}
