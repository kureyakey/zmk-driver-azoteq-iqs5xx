/*
- Copyright (c) 2025 Mariano Uvalle
- SPDX-License-Identifier: MIT
 */

#define DT_DRV_COMPAT azoteq_iqs5xx

#include <stdlib.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "iqs5xx.h"

LOG_MODULE_REGISTER(iqs5xx, CONFIG_INPUT_LOG_LEVEL);

/*
- Number of I2C retry attempts and inter-attempt backoff.
- Mirrors the Linux kernel iqs5xx driver's pattern (drivers/input/touchscreen/iqs5xx.c
- IQS5XX_NUM_RETRIES = 10). Reason from the Linux comment: the IQS5xx chip's
- comm-window protocol means the first I2C transaction outside an open window
- can fail; the chip then clock-stretches/recovers and accepts the next attempt.
- Without retry, isolated NACKs cause silent config failures (e.g. flip-x not
- landing) on fast power cycles where the comm window timing is unfavorable.
 */
#define IQS5XX_I2C_RETRIES 10
#define IQS5XX_I2C_RETRY_BACKOFF_US 250
#define IQS5XX_POINTER_BURST_SIZE 9
#define IQS5XX_THREE_FINGER_BURST_SIZE 27
#define IQS5XX_THREE_FINGER_SWIPE_LEFT_CODE INPUT_BTN_3
#define IQS5XX_THREE_FINGER_SWIPE_RIGHT_CODE INPUT_BTN_4
#define IQS5XX_THREE_FINGER_SWIPE_UP_CODE INPUT_BTN_5
#define IQS5XX_THREE_FINGER_SWIPE_DOWN_CODE INPUT_BTN_6
#define IQS5XX_THREE_FINGER_TAP_CODE MIDDLE_BUTTON_CODE
#define IQS5XX_THREE_FINGER_TAP_MAX_MS 250
#define IQS5XX_THREE_FINGER_TAP_MAX_TRAVEL_PERCENT 6

static int iqs5xx_i2c_write_with_retry(const struct device *dev,
                                       const uint8_t *buf, size_t len) {
    const struct iqs5xx_config *config = dev->config;
    int ret;
    for (int i = 0; i < IQS5XX_I2C_RETRIES; i++) {
        ret = i2c_write_dt(&config->i2c, buf, len);
        if (ret == 0) {
            return 0;
        }
        k_usleep(IQS5XX_I2C_RETRY_BACKOFF_US);
    }
    return ret;
}

static int iqs5xx_i2c_write_read_with_retry(const struct device *dev,
                                            const uint8_t *tx_buf, size_t tx_len,
                                            uint8_t *rx_buf, size_t rx_len) {
    const struct iqs5xx_config *config = dev->config;
    int ret;
    for (int i = 0; i < IQS5XX_I2C_RETRIES; i++) {
        ret = i2c_write_read_dt(&config->i2c, tx_buf, tx_len, rx_buf, rx_len);
        if (ret == 0) {
            return 0;
        }
        k_usleep(IQS5XX_I2C_RETRY_BACKOFF_US);
    }
    return ret;
}

/*
- Reads do NOT use retry. Runtime work-handler reads are expected to
- occasionally NACK at end-of-comm-window — the driver handles this by
- jumping to end_comm and waiting for the next RDY interrupt. Retrying
- here would burn ~2.5ms per failed read, saturating the work queue
- during chip transient states (e.g. post-fast-power-cycle ATI) and
- causing the cursor to stop responding entirely. Single-shot reads
- preserve the driver's intended fail-fast behavior.
 */
static int iqs5xx_read_reg16(const struct device *dev, uint16_t reg, uint16_t *val) {
    const struct iqs5xx_config *config = dev->config;
    uint8_t buf[2];
    uint8_t reg_buf[2] = {reg >> 8, reg & 0xFF};
    int ret;

    ret = i2c_write_read_dt(&config->i2c, reg_buf, sizeof(reg_buf), buf, sizeof(buf));
    if (ret < 0) {
        return ret;
    }

    *val = (buf[0] << 8) | buf[1];
    return 0;
}

static int iqs5xx_read_reg8(const struct device *dev, uint16_t reg, uint8_t *val) {
    const struct iqs5xx_config *config = dev->config;
    uint8_t reg_buf[2] = {reg >> 8, reg & 0xFF};

    return i2c_write_read_dt(&config->i2c, reg_buf, sizeof(reg_buf), val, 1);
}

/*
- Burst read N bytes starting at `reg`. The IQS5xx auto-increments the
- register address within a comm window, so a single i2c_write_read_dt
- pulls a contiguous block. Used in the work handler to read all per-event
- status + relative-coordinate registers in one transaction instead of 6
- separate reads — cuts I2C-on-the-wire time substantially and, more
- importantly, eliminates per-transaction START/RESTART overhead. Less
- time spent in the work handler = fewer coalesced/missed RDY events =
- smoother tracking. Single-shot, no retry — same fail-fast philosophy
- as the per-register reads.
 */
static int iqs5xx_read_burst(const struct device *dev, uint16_t reg, uint8_t *buf, size_t len) {
    const struct iqs5xx_config *config = dev->config;
    uint8_t reg_buf[2] = {reg >> 8, reg & 0xFF};

    return i2c_write_read_dt(&config->i2c, reg_buf, sizeof(reg_buf), buf, len);
}

/*
- Writes DO use retry. Setup_device writes happen once at init and the
- comm-window-timing
