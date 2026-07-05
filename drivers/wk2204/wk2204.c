/**
 * @file wk2204.c
 * @brief WK2204 SPI driver implementation for nRF52832.
 */

#include "wk2204.h"
#include "nrfx_gpiote.h"
#include "app_error.h"
#include "nrf_delay.h"

#define WK2204_SPI_XFER_TIMEOUT_MS  100

static wk2204_config_t const * mp_cfg;
static volatile bool             m_spim_done;
static bool                      m_gpiote_inited;

/* -------------------------------------------------------------------------- */
/* SPI helpers                                                                 */
/* -------------------------------------------------------------------------- */

void wk2204_spim_evt_handler(nrfx_spim_evt_t const * p_event, void * p_context)
{
    (void)p_context;
    if (p_event->type == NRFX_SPIM_EVENT_DONE)
    {
        m_spim_done = true;
    }
}

static int spi_transfer(uint8_t const * tx, uint8_t * rx, size_t len)
{
    if (mp_cfg == NULL || mp_cfg->p_spim == NULL || len == 0)
    {
        return -1;
    }

    nrfx_spim_t const * p_spim = mp_cfg->p_spim;
    nrf_gpio_pin_clear(mp_cfg->cs_pin);

    m_spim_done = false;

    nrfx_spim_xfer_desc_t desc = NRFX_SPIM_XFER_TRX(tx, rx, len);
    ret_code_t err = nrfx_spim_xfer(p_spim, &desc, 0);
    if (err != NRFX_SUCCESS)
    {
        nrf_gpio_pin_set(mp_cfg->cs_pin);
        return -2;
    }

    uint32_t waited = 0;
    while (!m_spim_done && waited < WK2204_SPI_XFER_TIMEOUT_MS)
    {
        nrf_delay_ms(1);
        waited++;
    }

    nrf_gpio_pin_set(mp_cfg->cs_pin);

    return m_spim_done ? 0 : -3;
}

static int spi_write(const uint8_t * data, size_t len)
{
    return spi_transfer(data, NULL, len);
}

static int spi_write_read(const uint8_t * tx, uint8_t * rx, size_t len)
{
    return spi_transfer(tx, rx, len);
}

/* -------------------------------------------------------------------------- */
/* Register / FIFO access                                                      */
/* -------------------------------------------------------------------------- */

int wk2204_write_reg(wk2204_channel_t ch, uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { (uint8_t)((ch << 4) | (reg & 0x0F)), val };
    return spi_write(buf, sizeof(buf));
}

uint8_t wk2204_read_reg(wk2204_channel_t ch, uint8_t reg)
{
    uint8_t tx[2] = { (uint8_t)(0x40 | (ch << 4) | (reg & 0x0F)), 0xFF };
    uint8_t rx[2] = { 0, 0 };
    spi_write_read(tx, rx, sizeof(tx));
    return rx[1];
}

static int fifo_write(wk2204_channel_t ch, uint8_t const * p_data, uint16_t length)
{
    if (length == 0)
    {
        return 0;
    }

    uint8_t cmd = (uint8_t)(0x80 | (ch << 4));
    nrf_gpio_pin_clear(mp_cfg->cs_pin);

    m_spim_done = false;
    nrfx_spim_xfer_desc_t desc0 = NRFX_SPIM_XFER_TX(&cmd, 1);
    ret_code_t err = nrfx_spim_xfer(mp_cfg->p_spim, &desc0, 0);
    if (err != NRFX_SUCCESS)
    {
        nrf_gpio_pin_set(mp_cfg->cs_pin);
        return -1;
    }

    uint32_t waited = 0;
    while (!m_spim_done && waited < WK2204_SPI_XFER_TIMEOUT_MS)
    {
        nrf_delay_ms(1);
        waited++;
    }
    if (!m_spim_done)
    {
        nrf_gpio_pin_set(mp_cfg->cs_pin);
        return -2;
    }

    m_spim_done = false;
    nrfx_spim_xfer_desc_t desc1 = NRFX_SPIM_XFER_TX(p_data, length);
    err = nrfx_spim_xfer(mp_cfg->p_spim, &desc1, 0);
    if (err != NRFX_SUCCESS)
    {
        nrf_gpio_pin_set(mp_cfg->cs_pin);
        return -3;
    }

    waited = 0;
    while (!m_spim_done && waited < WK2204_SPI_XFER_TIMEOUT_MS)
    {
        nrf_delay_ms(1);
        waited++;
    }

    nrf_gpio_pin_set(mp_cfg->cs_pin);
    return m_spim_done ? 0 : -4;
}

static uint16_t fifo_read(wk2204_channel_t ch, uint8_t * p_buf, uint16_t max_len)
{
    if (max_len == 0)
    {
        return 0;
    }

    uint8_t cmd = (uint8_t)(0xC0 | (ch << 4));
    nrf_gpio_pin_clear(mp_cfg->cs_pin);

    uint8_t dummy_tx[256];
    uint8_t dummy_rx[256];
    if (max_len > sizeof(dummy_tx))
    {
        max_len = sizeof(dummy_tx);
    }

    dummy_tx[0] = cmd;
    for (uint16_t i = 1; i <= max_len; i++)
    {
        dummy_tx[i] = 0xFF;
    }

    m_spim_done = false;
    nrfx_spim_xfer_desc_t desc = NRFX_SPIM_XFER_TRX(dummy_tx, dummy_rx, max_len + 1);
    nrfx_spim_xfer(mp_cfg->p_spim, &desc, 0);

    uint32_t waited = 0;
    while (!m_spim_done && waited < WK2204_SPI_XFER_TIMEOUT_MS)
    {
        nrf_delay_ms(1);
        waited++;
    }

    nrf_gpio_pin_set(mp_cfg->cs_pin);

    if (!m_spim_done)
    {
        return 0;
    }

    for (uint16_t i = 0; i < max_len; i++)
    {
        p_buf[i] = dummy_rx[i + 1];
    }
    return max_len;
}

/* -------------------------------------------------------------------------- */
/* Baud rate calculation                                                       */
/* -------------------------------------------------------------------------- */

static int baud_to_regs(uint32_t baud, uint8_t * p_baud1, uint8_t * p_baud0, uint8_t * p_pres)
{
    if (baud == 0)
    {
        return -1;
    }

    /* Reg = Fosc / (16 * baud), datasheet section 8.5.2 */
    uint32_t reg_x100 = (WK2204_FOSC_HZ * 100UL) / (16UL * baud);
    uint32_t reg_int  = reg_x100 / 100;
    uint32_t frac     = reg_x100 % 100;

    if (reg_int == 0)
    {
        return -1;
    }

    reg_int -= 1;
    *p_baud1 = (uint8_t)((reg_int >> 8) & 0xFF);
    *p_baud0 = (uint8_t)(reg_int & 0xFF);
    *p_pres  = (uint8_t)(((frac * 16) + 50) / 100);

    return 0;
}

static uint8_t lcr_from_cfg(wk2204_uart_cfg_t const * cfg)
{
    uint8_t lcr = 0;
    if (cfg->two_stop_bits)
    {
        lcr |= (1 << 0);
    }
    if (cfg->parity != WK2204_PARITY_NONE)
    {
        lcr |= (1 << 3);
        if (cfg->parity == WK2204_PARITY_ODD)
        {
            lcr |= (1 << 1);
        }
        else
        {
            lcr |= (1 << 2);
        }
    }
    return lcr;
}

/* -------------------------------------------------------------------------- */
/* GPIOTE IRQ                                                                  */
/* -------------------------------------------------------------------------- */

static void irq_pin_handler(nrfx_gpiote_pin_t pin, nrf_gpiote_polarity_t action)
{
    (void)pin;
    (void)action;
    wk2204_irq_handler();
}

static void drain_rx_channel(wk2204_channel_t ch)
{
    while (wk2204_read_reg(ch, WK2204_REG_RFCNT) > 0)
    {
        uint8_t byte = wk2204_read_reg(ch, WK2204_REG_FDAT);
        if (mp_cfg->rx_callback != NULL)
        {
            mp_cfg->rx_callback(ch, byte, mp_cfg->p_rx_context);
        }
    }
}

void wk2204_irq_handler(void)
{
    uint8_t gifr = wk2204_read_reg(WK2204_CH_UART1, WK2204_REG_GIFR);

    for (wk2204_channel_t ch = WK2204_CH_UART1; ch < WK2204_CH_COUNT; ch++)
    {
        if ((gifr & (1 << ch)) == 0)
        {
            continue;
        }

        uint8_t sifr = wk2204_read_reg(ch, WK2204_REG_SIFR);

        if (sifr & 0x03) /* RFTRIG or RXOVT */
        {
            drain_rx_channel(ch);
        }

        wk2204_write_reg(ch, WK2204_REG_SIFR, sifr);
    }
}

/* -------------------------------------------------------------------------- */
/* Public API                                                                  */
/* -------------------------------------------------------------------------- */

wk2204_uart_cfg_t wk2204_uart_cfg_default(void)
{
    wk2204_uart_cfg_t cfg = {
        .baudrate       = 115200,
        .parity         = WK2204_PARITY_NONE,
        .two_stop_bits  = false,
        .enable_tx      = true,
        .enable_rx      = true,
    };
    return cfg;
}

void wk2204_reset(void)
{
    if (mp_cfg == NULL)
    {
        return;
    }

    nrf_gpio_pin_clear(mp_cfg->rst_pin);
    nrf_delay_ms(10);
    nrf_gpio_pin_set(mp_cfg->rst_pin);
    nrf_delay_ms(50);
}

int wk2204_init(wk2204_config_t const * p_cfg)
{
    if (p_cfg == NULL || p_cfg->p_spim == NULL)
    {
        return -1;
    }

    mp_cfg = p_cfg;

    nrf_gpio_cfg_output(p_cfg->cs_pin);
    nrf_gpio_pin_set(p_cfg->cs_pin);

    nrf_gpio_cfg_output(p_cfg->rst_pin);
    wk2204_reset();

    if (p_cfg->use_rs485_en)
    {
        nrf_gpio_cfg_output(p_cfg->rs485_en_pin);
        nrf_gpio_pin_clear(p_cfg->rs485_en_pin);
    }

    if (!m_gpiote_inited)
    {
        ret_code_t err = nrfx_gpiote_init();
        if (err != NRFX_SUCCESS && err != NRFX_ERROR_INVALID_STATE)
        {
            return -3;
        }
        m_gpiote_inited = true;
    }

    ret_code_t gpiote_err = nrfx_gpiote_in_init(p_cfg->irq_pin,
                                                NRF_GPIOTE_POLARITY_HITOLO,
                                                irq_pin_handler);
    if (gpiote_err == NRFX_SUCCESS)
    {
        nrfx_gpiote_in_event_enable(p_cfg->irq_pin, true);
    }
    /* If pin already in use, poll wk2204_irq_handler() from main loop instead. */

    return 0;
}

int wk2204_uart_config(wk2204_channel_t ch, wk2204_uart_cfg_t const * cfg)
{
    if (ch >= WK2204_CH_COUNT)
    {
        return -1;
    }

    wk2204_uart_cfg_t local = (cfg != NULL) ? *cfg : wk2204_uart_cfg_default();

    uint8_t baud1, baud0, pres;
    if (baud_to_regs(local.baudrate, &baud1, &baud0, &pres) != 0)
    {
        return -2;
    }

    /* Enable sub-UART clock in GENA */
    uint8_t gena = wk2204_read_reg(WK2204_CH_UART1, WK2204_REG_GENA);
    gena |= (1 << ch);
    wk2204_write_reg(WK2204_CH_UART1, WK2204_REG_GENA, gena);

    /* PAGE1: baud rate */
    wk2204_write_reg(ch, WK2204_REG_SPAGE, 0x01);
    wk2204_write_reg(ch, WK2204_REG_BAUD1, baud1);
    wk2204_write_reg(ch, WK2204_REG_BAUD0, baud0);
    wk2204_write_reg(ch, WK2204_REG_PRES,  pres);

    /* PAGE0: line format, FIFO, enable */
    wk2204_write_reg(ch, WK2204_REG_SPAGE, 0x00);
    wk2204_write_reg(ch, WK2204_REG_LCR, lcr_from_cfg(&local));
    wk2204_write_reg(ch, WK2204_REG_FCR, 0x0C); /* TFEN | RFEN */

    uint8_t scr = 0;
    if (local.enable_tx) scr |= (1 << 1);
    if (local.enable_rx) scr |= (1 << 0);
    wk2204_write_reg(ch, WK2204_REG_SCR, scr);

    return 0;
}

void wk2204_enable_rx_irq(wk2204_channel_t ch_mask)
{
    wk2204_write_reg(WK2204_CH_UART1, WK2204_REG_GIER, ch_mask & 0x0F);

    for (wk2204_channel_t ch = WK2204_CH_UART1; ch < WK2204_CH_COUNT; ch++)
    {
        if ((ch_mask & (1 << ch)) == 0)
        {
            continue;
        }
        /* RFTRIG_IEN | RXOVT_IEN */
        wk2204_write_reg(ch, WK2204_REG_SIER, 0x03);
    }
}

int wk2204_send_byte(wk2204_channel_t ch, uint8_t byte)
{
    return wk2204_write_reg(ch, WK2204_REG_FDAT, byte);
}

int wk2204_send(wk2204_channel_t ch, uint8_t const * p_data, uint16_t length)
{
    return fifo_write(ch, p_data, length);
}

int wk2204_recv_byte(wk2204_channel_t ch)
{
    if (wk2204_read_reg(ch, WK2204_REG_RFCNT) == 0)
    {
        return -1;
    }
    return (int)wk2204_read_reg(ch, WK2204_REG_FDAT);
}

uint16_t wk2204_recv(wk2204_channel_t ch, uint8_t * p_buf, uint16_t max_len)
{
    uint8_t cnt = wk2204_read_reg(ch, WK2204_REG_RFCNT);
    if (cnt == 0)
    {
        return 0;
    }
    if (cnt > max_len)
    {
        cnt = (uint8_t)max_len;
    }
    return fifo_read(ch, p_buf, cnt);
}

void wk2204_wait_tx_done(wk2204_channel_t ch)
{
    while (wk2204_read_reg(ch, WK2204_REG_FSR) & 0x01)
    {
        /* TBUSY */
    }
}

int wk2204_rs485_send(uint8_t const * p_data, uint16_t length)
{
    if (mp_cfg == NULL || !mp_cfg->use_rs485_en)
    {
        return wk2204_send(WK2204_CH_UART1, p_data, length);
    }

    nrf_gpio_pin_set(mp_cfg->rs485_en_pin);
    nrf_delay_us(10);

    int err = wk2204_send(WK2204_CH_UART1, p_data, length);
    if (err == 0)
    {
        wk2204_wait_tx_done(WK2204_CH_UART1);
        nrf_delay_us(50);
    }

    nrf_gpio_pin_clear(mp_cfg->rs485_en_pin);
    return err;
}
