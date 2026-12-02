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
- comm-window-timing-NACK they may hit benefits from a few retries to
- survive a transient closed window. The wasted time on failure is
- absorbed in the one-time init path, not the runtime hot loop.
 */
static int iqs5xx_write_reg16(const struct device *dev, uint16_t reg, uint16_t val) {
    uint8_t buf[4] = {reg >> 8, reg & 0xFF, val >> 8, val & 0xFF};

    return iqs5xx_i2c_write_with_retry(dev, buf, sizeof(buf));
}

static int iqs5xx_write_reg8(const struct device *dev, uint16_t reg, uint8_t val) {
    uint8_t buf[3] = {reg >> 8, reg & 0xFF, val};

    return iqs5xx_i2c_write_with_retry(dev, buf, sizeof(buf));
}

static int iqs5xx_end_comm_window(const struct device *dev) {
    /* End-comm window deliberately NACKs by chip-protocol design — don't
- retry, just send once. Driver callers ignore the return value. */
    const struct iqs5xx_config *config = dev->config;
    uint8_t buf[3] = {IQS5XX_END_COMM_WINDOW >> 8, IQS5XX_END_COMM_WINDOW & 0xFF, 0x00};

    return i2c_write_dt(&config->i2c, buf, sizeof(buf));
}

static void iqs5xx_button_release_work_handler(struct k_work *work) {
    struct k_work_delayable *dwork = k_work_delayable_from_work(work);
    struct iqs5xx_data *data = CONTAINER_OF(dwork, struct iqs5xx_data, button_release_work);

    // TODO: This loop should only deactivate one button.
    // Log a warning when that is not the case.
    for (int i = 0; i < 3; i++) {
        LOG_INF("Releasing synthetic button");
        if (data->buttons_pressed & BIT(i)) {
            input_report_key(data->dev, INPUT_BTN_0 + i, 0, true, K_FOREVER);
            // Turn off the bit.
            // NOTE: This is a potential race.
            data->buttons_pressed &= ~BIT(i);
        }
    }
}

static void iqs5xx_release_all_buttons(struct iqs5xx_data *data) {
    k_work_cancel_delayable(&data->button_release_work);

    for (int i = 0; i < 3; i++) {
        bool pressed = (data->buttons_pressed & BIT(i)) != 0 ||
                       (i == 0 && data->active_hold);
        if (pressed) {
            input_report_key(data->dev, INPUT_BTN_0 + i, 0, true, K_FOREVER);
        }
    }

    data->buttons_pressed = 0;
    data->active_hold = false;
}

static uint16_t iqs5xx_three_finger_centroid(const uint16_t positions[3]) {
    return ((uint32_t)positions[0] + positions[1] + positions[2]) / 3;
}

static bool iqs5xx_handle_three_finger_swipe(struct iqs5xx_data *data, uint8_t num_fingers,
                                             const uint16_t finger_x[3],
                                             const uint16_t finger_y[3]) {
    const struct iqs5xx_config *config = data->dev->config;

    if (!config->three_finger_swipe) {
        return false;
    }

    if (data->three_finger_session_active) {
        if (num_fingers == 0) {
            data->three_finger_session_active = false;
            data->three_finger_swipe_triggered = false;
            return true;
        }
        if (num_fingers != 3) {
            return true;
        }
    } else {
        if (num_fingers != 3 || data->x_resolution == 0) {
            return false;
        }

        data->three_finger_session_active = true;
        data->three_finger_swipe_triggered = false;
        data->three_finger_start_x = iqs5xx_three_finger_centroid(finger_x);
        data->three_finger_start_y = iqs5xx_three_finger_centroid(finger_y);
        return true;
    }

    if (data->three_finger_swipe_triggered) {
        return true;
    }

    int32_t delta_x = (int32_t)iqs5xx_three_finger_centroid(finger_x) -
                      data->three_finger_start_x;
    int32_t delta_y = (int32_t)iqs5xx_three_finger_centroid(finger_y) -
                      data->three_finger_start_y;
    if (config->three_finger_swipe_invert_x) {
        delta_x = -delta_x;
    }

    uint32_t abs_delta_x = delta_x < 0 ? (uint32_t)-delta_x : (uint32_t)delta_x;
    uint32_t abs_delta_y = delta_y < 0 ? (uint32_t)-delta_y : (uint32_t)delta_y;
    uint8_t threshold_percent = config->three_finger_swipe_threshold_percent;
    if (threshold_percent < 1) {
        threshold_percent = 1;
    } else if (threshold_percent > 50) {
        threshold_percent = 50;
    }

    uint16_t threshold = ((uint32_t)data->x_resolution * threshold_percent) / 100;
    if (threshold == 0) {
        threshold = 1;
    }

    /* Require clearly horizontal movement so finger placement or a mostly
- vertical gesture cannot switch desktops accidentally. */
    if (abs_delta_x < threshold || abs_delta_x * 2 < abs_delta_y * 3) {
        return true;
    }

    uint16_t code = delta_x < 0 ? IQS5XX_THREE_FINGER_SWIPE_LEFT_CODE
                                : IQS5XX_THREE_FINGER_SWIPE_RIGHT_CODE;
    input_report_key(data->dev, code, 1, true, K_FOREVER);
    input_report_key(data->dev, code, 0, true, K_FOREVER);
    data->three_finger_swipe_triggered = true;
    return true;
}

static void iqs5xx_work_handler(struct k_work *work) {
    struct iqs5xx_data *data = CONTAINER_OF(work, struct iqs5xx_data, work);
    const struct device *dev = data->dev;
    const struct iqs5xx_config *config = dev->config;
    uint8_t sys_info_0, sys_info_1, gesture_events_0, gesture_events_1;
    uint8_t num_fingers;
    int16_t rel_x, rel_y;
    uint16_t finger_x[3] = {0};
    uint16_t finger_y[3] = {0};
    int ret;

    /*
- The normal path preserves AllieCat's 9-byte burst through REL_Y.
- Three-finger swipe extends the same transaction to 27 bytes through
- finger 3 Y. Chip auto-increments the register pointer. The prefix is:
     *
-   buf[0] 0x000D GESTURE_EVENTS_0
-   buf[1] 0x000
