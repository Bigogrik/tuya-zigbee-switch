#include "hal/bl0942.h"
#pragma pack(push, 1)
#include "tl_common.h"
#pragma pack(pop)
#include <string.h>

// BL0942 23-byte packet structure (auto-transmit mode at 4800 baud)
// Byte 0: 0x55 header
// Bytes 1..3: I_RMS (24-bit unsigned)
// Bytes 4..6: V_RMS (24-bit unsigned)
// Bytes 7..9: I_FAST_RMS (24-bit unsigned)
// Bytes 10..12: WATT (24-bit signed)
// Bytes 13..15: CF_CNT (24-bit unsigned)
// Bytes 16..17: FREQ (16-bit unsigned)
// Byte 18: STATUS
// Bytes 19..21: Reserved
// Byte 22: Checksum = ~((0x55 + sum(bytes 1..21)) & 0xFF)

#define BL0942_PACKET_LEN    23
#define BL0942_HEADER        0x55

// Standard BL0942 calibration constants (1 mOhm shunt, standard divider)
// V_RMS_LSB = 1 / 73989.0 V  -> in 0.1 V: raw * 10 / 73989
// I_RMS_LSB = 1 / 305978.0 A -> in 1 mA:  raw * 1000 / 305978
// WATT_LSB  = 1 / 3537.0 W   -> in 1 W:   raw / 3537
// CF_LSB    = 1638.4 * 256 / 3537.0 Wh -> ~0.1186 Wh per pulse
#define BL0942_V_DIV         7399ULL
#define BL0942_I_DIV         306ULL
#define BL0942_W_DIV         3537LL
#define BL0942_E_MUL         1186ULL
#define BL0942_E_DIV         10000ULL

static bool          bl0942_initialized = false;
static bl0942_data_t last_data          = { 0 };

// DMA buffer for Telink UART (must be 4-byte aligned, size = 4 + buffer_len)
static uint8_t uart_rx_buf[68] __attribute__((aligned(4)));

void hal_bl0942_init(hal_gpio_pin_t rx_pin) {
    if (rx_pin == HAL_INVALID_PIN) {
        return;
    }

    // Configure Telink TLSR8258 hardware UART on PC2(TX)/PC3(RX) or PB1/PB7
    if (rx_pin == GPIO_PC3) {
        uart_gpio_set(UART_TX_PC2, UART_RX_PC3);
    } else if (rx_pin == GPIO_PB7) {
        uart_gpio_set(UART_TX_PB1, UART_RX_PB7);
    } else if (rx_pin == GPIO_PD3) {
        uart_gpio_set(UART_TX_PD0, UART_RX_PD3);
    } else {
        return;
    }

    uart_reset();
    // 24MHz system clock -> 4800 baud: bwpc = 9, div = 24000000 / (10 * 4800) - 1 = 499
    uart_init(499, 9, PARITY_NONE, STOP_BIT_ONE);
    uart_recbuff_init((unsigned char *)uart_rx_buf, sizeof(uart_rx_buf));
    uart_dma_enable(1, 0); // Enable RX DMA, disable TX DMA
    irq_set_mask(FLD_IRQ_DMA_EN);
    dma_chn_irq_enable(FLD_DMA_CHN_UART_RX, 1);

    bl0942_initialized = true;
}

static bool parse_packet(const uint8_t *pkt, bl0942_data_t *out) {
    if (pkt[0] != BL0942_HEADER) {
        return false;
    }

    uint8_t sum = BL0942_HEADER;
    for (int i = 1; i < BL0942_PACKET_LEN - 1; i++) {
        sum += pkt[i];
    }
    uint8_t expected_crc = (uint8_t)(~sum);
    if (pkt[BL0942_PACKET_LEN - 1] != expected_crc) {
        return false;
    }

    uint32_t i_raw = (uint32_t)pkt[1] | ((uint32_t)pkt[2] << 8) | ((uint32_t)pkt[3] << 16);
    uint32_t v_raw = (uint32_t)pkt[4] | ((uint32_t)pkt[5] << 8) | ((uint32_t)pkt[6] << 16);
    int32_t  w_raw = (int32_t)((uint32_t)pkt[10] | ((uint32_t)pkt[11] << 8) | ((uint32_t)pkt[12] << 16));
    if (w_raw & 0x00800000) {
        w_raw |= 0xFF000000; // Sign-extend 24-bit signed value
    }
    uint32_t cf_raw = (uint32_t)pkt[13] | ((uint32_t)pkt[14] << 8) | ((uint32_t)pkt[15] << 16);

    out->voltage_dv = (uint16_t)((uint64_t)v_raw / BL0942_V_DIV);
    out->current_ma = (uint16_t)((uint64_t)i_raw / BL0942_I_DIV);
    int32_t watts   = (int32_t)(w_raw / BL0942_W_DIV);
    if (watts < 0) {
        watts = -watts;
    }
    out->power_w   = (int16_t)watts;
    out->energy_wh = (uint32_t)(((uint64_t)cf_raw * BL0942_E_MUL) / BL0942_E_DIV);
    out->valid     = true;
    return true;
}

bool hal_bl0942_read(bl0942_data_t *out) {
    if (!bl0942_initialized || !out) {
        return false;
    }

    // Read length stored by Telink UART DMA in first 4 bytes
    uint32_t rx_len = (uint32_t)uart_rx_buf[0] | ((uint32_t)uart_rx_buf[1] << 8);
    if (rx_len >= BL0942_PACKET_LEN && rx_len <= sizeof(uart_rx_buf) - 4) {
        const uint8_t *data = &uart_rx_buf[4];
        for (uint32_t i = 0; i + BL0942_PACKET_LEN <= rx_len; i++) {
            if (data[i] == BL0942_HEADER && parse_packet(&data[i], &last_data)) {
                break;
            }
        }
    }

    // Clear DMA length so next packet is captured cleanly
    uart_rx_buf[0] = 0;
    uart_rx_buf[1] = 0;

    if (last_data.valid) {
        *out = last_data;
        return true;
    }
    return false;
}
