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
#define IQS5XX_I2C_RETRY_BACKOFF_US 350
#define IQS5XX_POINTER_BURST_SIZE 9
#define IQS5XX_THREE_FINGER_BURST_SIZE 27
#define IQS5XX_THREE_FINGER_SWIPE_LEFT_CODE INPUT_BTN_3
#define IQS5XX_THREE_FINGER_SWIPE_RIGHT_CODE INPUT_BTN_4
#define IQS5XX_THREE_FINGER_SWIPE_UP_CODE INPUT_BTN_5
#define IQS5XX_THREE_FINGER_SWIPE_DOWN_CODE INPUT_BTN_6
#define IQS5XX_THREE_FINGER_TAP_CODE MIDDLE_BUTTON_CODE
#define IQS5XX_THREE_FINGER_TAP_MAX_MS 250
#define IQS5XX_THREE_FINGER_TAP_MAX_TRAVEL_PERCENT 10

#define IQS5XX_TWO_FINGER_SWIPE_LEFT_CODE INPUT_BTN_3
#define IQS5XX_TWO_FINGER_SWIPE_RIGHT_CODE INPUT_BTN_4
#define IQS5XX_TWO_FINGER_SWIPE_THRESHOLD_PERCENT 14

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
- comm-window-timing NACK they may hit benefits from a few retries to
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

    for (int i = 0; i < 3; i++) {
        LOG_INF("Releasing synthetic button");
        if (data->buttons_pressed & BIT(i)) {
            input_report_key(data->dev, INPUT_BTN_0 + i, 0, true, K_FOREVER);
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

static uint16_t iqs5xx_two_finger_centroid(const uint16_t positions[2]) {
    return ((uint32_t)positions[0] + positions[1]) / 2;
}

static bool iqs5xx_handle_two_finger_swipe(struct iqs5xx_data *data, uint8_t num_fingers,
                                           const uint16_t finger_x[2],
                                           const uint16_t finger_y[2]) {
    const struct iqs5xx_config *config = data->dev->config;

    if (data->x_resolution == 0) {
        return false;
    }

    if (num_fingers != 2) {
        data->two_finger_session_active = false;
        data->two_finger_swipe_triggered = false;
        return false;
    }

    uint16_t cur_x = iqs5xx_two_finger_centroid(finger_x);
    uint16_t cur_y = iqs5xx_two_finger_centroid(finger_y);

    if (!data->two_finger_session_active) {
        data->two_finger_session_active = true;
        data->two_finger_swipe_triggered = false;
        data->two_finger_start_x = cur_x;
        data->two_finger_start_y = cur_y;
        return false;
    }

    if (data->two_finger_swipe_triggered) {
        data->scroll_x_acc = 0;
        data->scroll_y_acc = 0;
        return true;
    }

    int32_t delta_x = (int32_t)cur_x - (int32_t)data->two_finger_start_x;
    int32_t delta_y = (int32_t)cur_y - (int32_t)data->two_finger_start_y;
    if (config->three_finger_swipe_invert_x) {
        delta_x = -delta_x;
    }
    if (config->three_finger_swipe_invert_y) {
        delta_y = -delta_y;
    }

    uint32_t abs_delta_x = delta_x < 0 ? (uint32_t)-delta_x : (uint32_t)delta_x;
    uint32_t abs_delta_y = delta_y < 0 ? (uint32_t)-delta_y : (uint32_t)delta_y;

    uint16_t threshold_x =
        ((uint32_t)data->x_resolution * IQS5XX_TWO_FINGER_SWIPE_THRESHOLD_PERCENT) / 100;
    if (threshold_x == 0) {
        threshold_x = 1;
    }

    /* 横方向が閾値を超え、かつ縦方向より十分大きい場合のみ「戻る・進む」として発火 */
    if (abs_delta_x >= threshold_x && (abs_delta_x * 2 >= abs_delta_y * 3)) {
        uint16_t code = delta_x < 0 ? IQS5XX_TWO_FINGER_SWIPE_LEFT_CODE
                                  : IQS5XX_TWO_FINGER_SWIPE_RIGHT_CODE;

        LOG_INF("2F swipe fired: code=%u dx=%d dy=%d th_x=%u",
                code, delta_x, delta_y, threshold_x);
        data->two_finger_swipe_triggered = true;
        data->scroll_x_acc = 0;
        data->scroll_y_acc = 0;

        input_report_key(data->dev, code, 1, true, K_FOREVER);
        k_msleep(30);
        input_report_key(data->dev, code, 0, true, K_FOREVER);
        return true;
    }

    return false;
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
            return false;
        }
        if (num_fingers != 3) {
            return false;
        }
    } else {
        if (num_fingers != 3 || data->x_resolution == 0) {
            return false;
        }

        data->three_finger_session_active = true;
        data->three_finger_swipe_triggered = false;
        data->three_finger_start_x = iqs5xx_three_finger_centroid(finger_x);
        data->three_finger_start_y = iqs5xx_three_finger_centroid(finger_y);
        return false;
    }

    if (data->three_finger_swipe_triggered) {
        return false;
    }

    int32_t delta_x = (int32_t)iqs5xx_three_finger_centroid(finger_x) -
                      data->three_finger_start_x;
    int32_t delta_y = (int32_t)iqs5xx_three_finger_centroid(finger_y) -
                      data->three_finger_start_y;
    if (config->three_finger_swipe_invert_x) {
        delta_x = -delta_x;
    }
    if (config->three_finger_swipe_invert_y) {
        delta_y = -delta_y;
    }

    uint32_t abs_delta_x = delta_x < 0 ? (uint32_t)-delta_x : (uint32_t)delta_x;
    uint32_t abs_delta_y = delta_y < 0 ? (uint32_t)-delta_y : (uint32_t)delta_y;

    uint8_t threshold_percent = config->three_finger_swipe_threshold_percent;
    if (threshold_percent < 1) {
        threshold_percent = 1;
    } else if (threshold_percent > 50) {
        threshold_percent = 50;
    }

    uint16_t threshold_x = ((uint32_t)data->x_resolution * threshold_percent) / 100;
    if (threshold_x == 0) {
        threshold_x = 1;
    }

    uint16_t y_res = data->y_resolution > 0 ? data->y_resolution : data->x_resolution;
    uint16_t threshold_y = ((uint32_t)y_res * threshold_percent) / 100;
    if (threshold_y == 0) {
        threshold_y = 1;
    }

    bool horizontal_hit = (abs_delta_x >= threshold_x) && (abs_delta_x * 2 >= abs_delta_y * 3);
    bool vertical_hit = config->three_finger_swipe_vertical &&
                        (abs_delta_y >= threshold_y) && (abs_delta_y * 2 >= abs_delta_x * 3);

    if (!horizontal_hit && !vertical_hit) {
        LOG_INF("3F swipe below threshold: dx=%d dy=%d th_x=%u th_y=%u",
                delta_x, delta_y, threshold_x, threshold_y);
        return false;
    }

    uint16_t code;
    if (horizontal_hit && (!vertical_hit || abs_delta_x >= abs_delta_y)) {
        code = delta_x < 0 ? IQS5XX_THREE_FINGER_SWIPE_LEFT_CODE
                           : IQS5XX_THREE_FINGER_SWIPE_RIGHT_CODE;
    } else {
        code = delta_y < 0 ? IQS5XX_THREE_FINGER_SWIPE_UP_CODE
                           : IQS5XX_THREE_FINGER_SWIPE_DOWN_CODE;
    }

    LOG_INF("3F swipe fired: code=%u dx=%d dy=%d (x_res=%u y_res=%u)",
            code, delta_x, delta_y, data->x_resolution, data->y_resolution);
    input_report_key(data->dev, code, 1, true, K_FOREVER);
    k_msleep(30);
    input_report_key(data->dev, code, 0, true, K_FOREVER);
    data->three_finger_swipe_triggered = true;
    return true;
}

static bool iqs5xx_handle_three_finger_tap(struct iqs5xx_data *data, uint8_t num_fingers,
                                           const uint16_t finger_x[1],
                                           const uint16_t finger_y[1]) {
    const struct iqs5xx_config *config = data->dev->config;

    if (!config->three_finger_tap || data->x_resolution == 0) {
        return false;
    }

    int64_t now_ms = k_uptime_get();

    if (num_fingers == 3) {
        if (!data->three_finger_tap_candidate) {
            data->three_finger_tap_candidate = true;
            data->three_finger_tap_start_ms = now_ms;
            data->three_finger_start_x = iqs5xx_three_finger_centroid(finger_x);
            data->three_finger_start_y = iqs5xx_three_finger_centroid(finger_y);
            LOG_INF("3F tap candidate start at %lld ms", now_ms);
        } else {
            int32_t dx = (int32_t)iqs5xx_three_finger_centroid(finger_x) -
                         data->three_finger_start_x;
            int32_t dy = (int32_t)iqs5xx_three_finger_centroid(finger_y) -
                         data->three_finger_start_y;
            uint32_t max_travel = ((uint32_t)data->x_resolution *
                                   IQS5XX_THREE_FINGER_TAP_MAX_TRAVEL_PERCENT) /
                                  100;
            if (max_travel == 0) {
                max_travel = 1;
            }
            uint32_t abs_dx = dx < 0 ? (uint32_t)-dx : (uint32_t)dx;
            uint32_t abs_dy = dy < 0 ? (uint32_t)-dy : (uint32_t)dy;
            if (abs_dx > max_travel || abs_dy > max_travel ||
                (now_ms - data->three_finger_tap_start_ms) > IQS5XX_THREE_FINGER_TAP_MAX_MS) {
                LOG_INF("3F tap cancelled: dx=%d dy=%d max=%u dt=%lld",
                        dx, dy, max_travel, (now_ms - data->three_finger_tap_start_ms));
                data->three_finger_tap_candidate = false;
            }
        }
        return false;
    }

    if (num_fingers == 0 && data->three_finger_tap_candidate) {
        data->three_finger_tap_candidate = false;
        LOG_INF("3F tap release: dt=%lld swipe_trig=%d",
                (now_ms - data->three_finger_tap_start_ms),
                data->three_finger_swipe_triggered);
        if ((now_ms - data->three_finger_tap_start_ms) <= IQS5XX_THREE_FINGER_TAP_MAX_MS) {
            LOG_INF("Three-finger tap detected, sending button code %u",
                    IQS5XX_THREE_FINGER_TAP_CODE);
            k_work_cancel_delayable(&data->button_release_work);
            input_report_key(data->dev, IQS5XX_THREE_FINGER_TAP_CODE, 1, true, K_FOREVER);
            data->buttons_pressed |= BIT(IQS5XX_THREE_FINGER_TAP_CODE - INPUT_BTN_0);
            k_work_schedule(&data->button_release_work, K_MSEC(100));
            return true;
        }
    } else if (num_fingers != 0) {
        data->three_finger_tap_candidate = false;
    }

    return false;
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

    bool need_multitouch_burst = true;
    uint8_t buf[IQS5XX_THREE_FINGER_BURST_SIZE];
    size_t burst_size = need_multitouch_burst ? IQS5XX_THREE_FINGER_BURST_SIZE
                                              : IQS5XX_POINTER_BURST_SIZE;
    ret = iqs5xx_read_burst(dev, IQS5XX_GESTURE_EVENTS_0, buf, burst_size);
    if (ret < 0) {
        LOG_ERR("Failed burst read of event registers: %d", ret);
        goto end_comm;
    }
    gesture_events_0 = buf[0];
    gesture_events_1 = buf[1];
    sys_info_0 = buf[2];
    sys_info_1 = buf[3];
    num_fingers = buf[4];
    rel_x = (int16_t)((buf[5] << 8) | buf[6]);
    rel_y = (int16_t)((buf[7] << 8) | buf[8]);
    if (need_multitouch_burst) {
        finger_x[0] = (uint16_t)((buf[9] << 8) | buf[10]);
        finger_y[0] = (uint16_t)((buf[11] << 8) | buf[12]);
        finger_x[1] = (uint16_t)((buf[16] << 8) | buf[17]);
        finger_y[1] = (uint16_t)((buf[18] << 8) | buf[19]);
        finger_x[2] = (uint16_t)((buf[23] << 8) | buf[24]);
        finger_y[2] = (uint16_t)((buf[25] << 8) | buf[26]);
    }

    if (sys_info_0 & IQS5XX_SHOW_RESET) {
        LOG_INF("Device reset detected, sending ACK_RESET");
        data->two_finger_session_active = false;
        data->two_finger_swipe_triggered = false;
        data->three_finger_session_active = false;
        data->three_finger_swipe_triggered = false;
        data->three_finger_tap_candidate = false;
        iqs5xx_write_reg8(dev, IQS5XX_SYSTEM_CONTROL_0, IQS5XX_ACK_RESET);
        goto end_comm;
    }

    if (sys_info_1 & IQS5XX_RR_MISSED) {
        LOG_WRN("Chip reports RR_MISSED — sample dropped");
    }

    if (iqs5xx_handle_three_finger_swipe(data, num_fingers, finger_x, finger_y)) {
        data->scroll_x_acc = 0;
        data->scroll_y_acc = 0;
        iqs5xx_release_all_buttons(data);
        goto end_comm;
    }

    if (iqs5xx_handle_three_finger_tap(data, num_fingers, finger_x, finger_y)) {
        data->scroll_x_acc = 0;
        data->scroll_y_acc = 0;
        goto end_comm;
    }

    bool two_finger_swipe_handled =
        iqs5xx_handle_two_finger_swipe(data, num_fingers, finger_x, finger_y);

    bool tp_movement = (sys_info_1 & IQS5XX_TP_MOVEMENT) != 0;
    bool scroll = !two_finger_swipe_handled && ((gesture_events_1 & IQS5XX_SCROLL) != 0);
    bool zoom = !two_finger_swipe_handled && ((gesture_events_1 & IQS5XX_ZOOM) != 0);
    if (!scroll) {
        data->scroll_x_acc = 0;
        data->scroll_y_acc = 0;
    }

    uint16_t button_code;
    bool button_pressed = false;
    if (gesture_events_0 & IQS5XX_SINGLE_TAP) {
        button_pressed = true;
        button_code = INPUT_BTN_0;
    } else if (gesture_events_1 & IQS5XX_TWO_FINGER_TAP) {
        button_pressed = true;
        button_code = INPUT_BTN_1;
    }

    bool hold_became_active = (gesture_events_0 & IQS5XX_PRESS_AND_HOLD) && !data->active_hold;
    bool hold_released = !(gesture_events_0 & IQS5XX_PRESS_AND_HOLD) && data->active_hold;

    if (hold_became_active) {
        LOG_INF("Hold became active");
        input_report_key(dev, LEFT_BUTTON_CODE, 1, true, K_FOREVER);
        data->active_hold = true;
    } else if (hold_released) {
        LOG_INF("Hold became inactive");
        input_report_key(dev, LEFT_BUTTON_CODE, 0, true, K_FOREVER);
        data->active_hold = false;
    } else if (button_pressed) {
        k_work_cancel_delayable(&data->button_release_work);

        input_report_key(dev, button_code, 1, true, K_FOREVER);
        data->buttons_pressed |= BIT(button_code - INPUT_BTN_0);

        k_work_schedule(&data->button_release_work, K_MSEC(100));
    } else if (scroll) {
        int16_t scroll_div = 32;

        if (rel_x != 0) {
            if (!config->natural_scroll_x) {
                rel_x *= -1;
            }
            data->scroll_x_acc += rel_x;
            if (abs(data->scroll_x_acc) >= scroll_div) {
                input_report_rel(dev, INPUT_REL_HWHEEL, data->scroll_x_acc / scroll_div, true,
                                K_FOREVER);
                data->scroll_x_acc %= scroll_div;
            }
            goto end_comm;
        }
        if (rel_y != 0) {
            if (config->natural_scroll_y) {
                rel_y *= -1;
            }
            data->scroll_y_acc += rel_y;
            if (abs(data->scroll_y_acc) >= scroll_div) {
                input_report_rel(dev, INPUT_REL_WHEEL, data->scroll_y_acc / scroll_div, true,
                                 K_FOREVER);
                data->scroll_y_acc %= scroll_div;
            }

            goto end_comm;
        }
    } else if (zoom) {
        int16_t scale = config->zoom_sensitivity > 0 ? config->zoom_sensitivity : 100;
        int16_t zoom_delta = (int16_t)(((int32_t)rel_x * scale) / 100);
        if (zoom_delta != 0) {
            LOG_INF("Zoom delta: %d (rel_x=%d)", zoom_delta, rel_x);
            input_report_rel(dev, INPUT_REL_MISC, zoom_delta, true, K_FOREVER);
        }
        goto end_comm;
    } else if (!two_finger_swipe_handled && tp_movement) {
        if (rel_x != 0 || rel_y != 0) {
            input_report_rel(dev, INPUT_REL_X, rel_x, false, K_FOREVER);
            input_report_rel(dev, INPUT_REL_Y, rel_y, true, K_FOREVER);
        }
    }

end_comm:
    iqs5xx_end_comm_window(dev);
}

static void iqs5xx_rdy_handler(const struct device *port, struct gpio_callback *cb,
                               gpio_port_pins_t pins) {
    struct iqs5xx_data *data = CONTAINER_OF(cb, struct iqs5xx_data, rdy_cb);

    k_work_submit(&data->work);
}

static int iqs5xx_setup_device(const struct device *dev) {
    const struct iqs5xx_config *config = dev->config;
    struct iqs5xx_data *data = dev->data;
    int ret;

    ret = iqs5xx_write_reg8(dev, IQS5XX_SYSTEM_CONTROL_0, IQS5XX_ACK_RESET);
    if (ret < 0) {
        LOG_ERR("Failed to ACK_RESET at setup: %d", ret);
        return ret;
    }
    k_msleep(10);

    ret = iqs5xx_write_reg8(dev, IQS5XX_SYSTEM_CONFIG_0, 0);
    if (ret < 0) {
        LOG_ERR("Failed to clear SETUP_COMPLETE: %d", ret);
        return ret;
    }
    k_msleep(10);

    ret = iqs5xx_write_reg8(dev, IQS5XX_SYSTEM_CONFIG_1,
                            IQS5XX_EVENT_MODE | IQS5XX_TP_EVENT | IQS5XX_GESTURE_EVENT);
    if (ret < 0) {
        LOG_ERR("Failed to configure event mode: %d", ret);
        return ret;
    }

    ret = iqs5xx_write_reg8(dev, IQS5XX_BOTTOM_BETA, config->bottom_beta);
    if (ret < 0) {
        LOG_ERR("Failed to set bottom beta: %d", ret);
        return ret;
    }

    ret = iqs5xx_write_reg8(dev, IQS5XX_STATIONARY_THRESH, config->stationary_threshold);
    if (ret < 0) {
        LOG_ERR("Failed to set bottom stationary threshold: %d", ret);
        return ret;
    }

    if (config->report_rate_active_ms > 0) {
        ret = iqs5xx_write_reg16(dev, IQS5XX_REPORT_RATE_ACTIVE, config->report_rate_active_ms);
        if (ret < 0) {
            LOG_ERR("Failed to set active report rate: %d", ret);
            return ret;
        }
    }

    ret = iqs5xx_write_reg8(dev, IQS5XX_FILTER_SETTINGS,
                            IQS5XX_IIR_FILTER | IQS5XX_MAV_FILTER | IQS5XX_ALP_COUNT_FILTER);
    if (ret < 0) {
        LOG_ERR("Failed to configure filter settings: %d", ret);
        return ret;
    }

    uint8_t single_finger_gestures = 0;
    single_finger_gestures |= config->one_finger_tap ? IQS5XX_SINGLE_TAP : 0;
    single_finger_gestures |= config->press_and_hold ? IQS5XX_PRESS_AND_HOLD : 0;
    ret = iqs5xx_write_reg8(dev, IQS5XX_SINGLE_FINGER_GESTURES_CONF, single_finger_gestures);
    if (ret < 0) {
        LOG_ERR("Failed to configure single finger gestures: %d", ret);
        return ret;
    }

    ret = iqs5xx_write_reg16(dev, IQS5XX_HOLD_TIME, config->press_and_hold_time);
    if (ret < 0) {
        LOG_ERR("Failed to configure the hold time: %d", ret);
        return ret;
    }

    uint8_t two_finger_gestures = 0;
    two_finger_gestures |= config->two_finger_tap ? IQS5XX_TWO_FINGER_TAP : 0;
    two_finger_gestures |= config->scroll ? IQS5XX_SCROLL : 0;
    two_finger_gestures |= config->zoom ? IQS5XX_ZOOM : 0;
    ret = iqs5xx_write_reg8(dev, IQS5XX_MULTI_FINGER_GESTURES_CONF, two_finger_gestures);
    if (ret < 0) {
        LOG_ERR("Failed to configure multi finger gestures: %d", ret);
        return ret;
    }

    ret = iqs5xx_read_reg16(dev, IQS5XX_X_RESOLUTION, &data->x_resolution);
    if (ret < 0) {
        LOG_ERR("Failed to read X resolution: %d", ret);
        return ret;
    }

    ret = iqs5xx_read_reg16(dev, IQS5XX_Y_RESOLUTION, &data->y_resolution);
    if (ret < 0) {
        LOG_ERR("Failed to read Y resolution: %d", ret);
        return ret;
    }

    uint8_t max_touches = (config->three_finger_swipe || config->three_finger_tap) ? 3 : 2;
    ret = iqs5xx_write_reg8(dev, IQS5XX_MAX_MULTITOUCHES, max_touches);
    if (ret < 0) {
        LOG_ERR("Failed to configure max multitouches (%u): %d", max_touches, ret);
        return ret;
    }

    uint8_t xy_config = 0;
    xy_config |= config->flip_x ? IQS5XX_FLIP_X : 0;
    xy_config |= config->flip_y ? IQS5XX_FLIP_Y : 0;
    xy_config |= config->switch_xy ? IQS5XX_SWITCH_XY_AXIS : 0;
    ret = iqs5xx_write_reg8(dev, IQS5XX_XY_CONFIG_0, xy_config);
    if (ret < 0) {
        LOG_ERR("Failed to configure axes: %d", ret);
        return ret;
    }

    ret = iqs5xx_write_reg8(dev, IQS5XX_SYSTEM_CONFIG_0, IQS5XX_SETUP_COMPLETE | IQS5XX_WDT);
    if (ret < 0) {
        LOG_ERR("Failed to configure system: %d", ret);
        return ret;
    }

    ret = iqs5xx_end_comm_window(dev);
    if (ret < 0) {
        LOG_ERR("Failed to end comm window during initialization: %d", ret);
        return ret;
    }

    return 0;
}

static int iqs5xx_init(const struct device *dev) {
    const struct iqs5xx_config *config = dev->config;
    struct iqs5xx_data *data = dev->data;
    int ret;

    if (!i2c_is_ready_dt(&config->i2c)) {
        LOG_ERR("I2C device not ready");
        return -ENODEV;
    }

    data->dev = dev;
    k_work_init(&data->work, iqs5xx_work_handler);
    k_work_init_delayable(&data->button_release_work, iqs5xx_button_release_work_handler);

    if (config->reset_gpio.port) {
        if (!gpio_is_ready_dt(&config->reset_gpio)) {
            LOG_ERR("Reset GPIO not ready");
            return -ENODEV;
        }

        ret = gpio_pin_configure_dt(&config->reset_gpio, GPIO_OUTPUT_ACTIVE);
        if (ret < 0) {
            LOG_ERR("Failed to configure reset GPIO: %d", ret);
            return ret;
        }

        gpio_pin_set_dt(&config->reset_gpio, 1);
        k_msleep(10);
        gpio_pin_set_dt(&config->reset_gpio, 0);
        k_msleep(250);
    }

    if (!gpio_is_ready_dt(&config->rdy_gpio)) {
        LOG_ERR("RDY GPIO not ready");
        return -ENODEV;
    }

    ret = gpio_pin_configure_dt(&config->rdy_gpio, GPIO_INPUT);
    if (ret < 0) {
        LOG_ERR("Failed to configure RDY GPIO: %d", ret);
        return ret;
    }

    gpio_init_callback(&data->rdy_cb, iqs5xx_rdy_handler, BIT(config->rdy_gpio.pin));
    ret = gpio_add_callback(config->rdy_gpio.port, &data->rdy_cb);
    if (ret < 0) {
        LOG_ERR("Failed to add RDY callback: %d", ret);
        return ret;
    }

    ret = gpio_pin_interrupt_configure_dt(&config->rdy_gpio, GPIO_INT_EDGE_RISING);
    if (ret < 0) {
        LOG_ERR("Failed to configure RDY interrupt: %d", ret);
        return ret;
    }

    k_msleep(100);

    ret = iqs5xx_setup_device(dev);
    if (ret < 0) {
        LOG_ERR("Failed to setup device: %d", ret);
        return ret;
    }

    data->initialized = true;
    LOG_INF("IQS5xx trackpad initialized");

    return 0;
}

#define IQS5XX_INIT(n)                                                                             \
    static struct iqs5xx_data iqs5xx_data_##n;                                                     \
    static const struct iqs5xx_config iqs5xx_config_##n = {                                        \
        .i2c = I2C_DT_SPEC_INST_GET(n),                                                            \
        .rdy_gpio = GPIO_DT_SPEC_INST_GET(n, rdy_gpios),                                           \
        .reset_gpio = GPIO_DT_SPEC_INST_GET_OR(n, reset_gpios, {0}),                               \
        .one_finger_tap = DT_INST_PROP(n, one_finger_tap),                                         \
        .press_and_hold = DT_INST_PROP(n, press_and_hold),                                         \
        .two_finger_tap = DT_INST_PROP(n, two_finger_tap),                                         \
        .three_finger_swipe = DT_INST_PROP(n, three_finger_swipe),                                 \
        .three_finger_swipe_vertical = DT_INST_PROP_OR(n, three_finger_swipe_vertical, false),   \
        .three_finger_swipe_invert_x = DT_INST_PROP(n, three_finger_swipe_invert_x),               \
        .three_finger_swipe_invert_y = DT_INST_PROP_OR(n, three_finger_swipe_invert_y, false),   \
        .three_finger_swipe_threshold_percent =                                                    \
            DT_INST_PROP_OR(n, three_finger_swipe_threshold_percent, 18),                          \
        .three_finger_tap = DT_INST_PROP_OR(n, three_finger_tap, false),                           \
        .scroll = DT_INST_PROP(n, scroll),                                                         \
        .natural_scroll_x = DT_INST_PROP(n, natural_scroll_x),                                     \
        .natural_scroll_y = DT_INST_PROP(n, natural_scroll_y),                                     \
        .zoom = DT_INST_PROP_OR(n, zoom, false),                                                   \
        .zoom_sensitivity = DT_INST_PROP_OR(n, zoom_sensitivity, 100),                             \
        .press_and_hold_time = DT_INST_PROP_OR(n, press_and_hold_time, 250),                       \
        .switch_xy = DT_INST_PROP(n, switch_xy),                                                   \
        .flip_x = DT_INST_PROP(n, flip_x),                                                         \
        .flip_y = DT_INST_PROP(n, flip_y),                                                         \
        .bottom_beta = DT_INST_PROP_OR(n, bottom_beta, 5),                                         \
        .stationary_threshold = DT_INST_PROP_OR(n, stationary_threshold, 5),                       \
        .report_rate_active_ms = DT_INST_PROP_OR(n, report_rate_active_ms, 10),                    \
    };                                                                                             \
    DEVICE_DT_INST_DEFINE(n, iqs5xx_init, NULL, &iqs5xx_data_##n, &iqs5xx_config_##n, POST_KERNEL, \
                          CONFIG_INPUT_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(IQS5XX_INIT)
