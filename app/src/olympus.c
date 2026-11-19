/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include <errno.h>
#include <limits.h>
#include <math.h>
#include <string.h>

#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/pm/device.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>
#ifdef CONFIG_I2C_RTIO
#include <zephyr/rtio/rtio.h>
#else
#include <zephyr/drivers/i2c/i2c_nrfx_twim.h>
#endif

#include "battery.h"
#include "calibration.h"
#include "haptics.h"
#include "ibex_settings_registry.h"
#include "olympus.h"
#include "olympus_config.h"
#include "puck_interface.h"
#include "watchdog.h"

LOG_MODULE_REGISTER(olympus);

#define OLYMPUS_NODE DT_NODELABEL(olympus)
#define OLYMPUS_SENSOR_PAYLOAD_SIZE 76
#define OLYMPUS_ELECTRODE_BASELINE 40
#define OLYMPUS_TOUCH_THRESHOLD 1200
#define OLYMPUS_RELEASE_THRESHOLD 1000
#define OLYMPUS_NOISE_THRESHOLD 250
#define OLYMPUS_THRESHOLD_SCALE_DIVISOR 5
#define OLYMPUS_CLICK_THRESHOLD 500
#define OLYMPUS_CLICK_RELEASE_THRESHOLD 400
#define OLYMPUS_PRESSURE_MAX INT16_MAX
#define OLYMPUS_PRESSURE_FILTER_WEIGHT 4
#define OLYMPUS_PRESSURE_CURVE_TRIM 0.05f
#define OLYMPUS_PRESSURE_CURVE_SPAN 0.90f
#define OLYMPUS_PRESSURE_ACTIVE_HYSTERESIS 0.08f
#define OLYMPUS_PRESSURE_SCALE_REFERENCE 2000.0f
#define OLYMPUS_GRIP_BASE_THRESHOLD 225
#define OLYMPUS_GRIP_THRESHOLD_PER_PERCENT 9
#define OLYMPUS_GRIP_TOUCH_PERCENT 100
#define OLYMPUS_GRIP_RELEASE_PERCENT 80
#define OLYMPUS_GRIP_NO_SOURCE_SCALE_NUMERATOR 3
#define OLYMPUS_GRIP_NO_SOURCE_SCALE_DENOMINATOR 2
#define OLYMPUS_DESCRIPTOR_ADDRESS 0x20
#define OLYMPUS_VENDOR_ID 0x0488
#define OLYMPUS_LOADER_PRODUCT_ID 0xd0c1
#define OLYMPUS_APPLICATION_PRODUCT_ID 0x1015
#define OLYMPUS_FRAME_STALE_MS 500
#define OLYMPUS_THREAD_STACK_SIZE 2048
#define OLYMPUS_THREAD_PRIORITY 9
#define OLYMPUS_BUS_ACQUIRE_TIMEOUT_MS 500
#define OLYMPUS_PROBE_TIMEOUT_MS 40
/* A 4.1-second hold still booted CustomMeas 0.16 on Ibex. */
#define LOADER_SELECT_HOLD_MS 5000
#define LOADER_WATCHDOG_FEED_MS 250
#define OLYMPUS_REPORT_BUTTON_MASK \
	(BIT(CONTROLLER_BUTTON_LEFT_TOUCHPAD_TOUCH) | \
	 BIT(CONTROLLER_BUTTON_LEFT_TOUCHPAD_CLICK) | BIT(CONTROLLER_BUTTON_LEFT_STICK_TOUCH) | \
	 BIT(CONTROLLER_BUTTON_LEFT_GRIP_TOUCH) | BIT(CONTROLLER_BUTTON_RIGHT_TOUCHPAD_TOUCH) | \
	 BIT(CONTROLLER_BUTTON_RIGHT_TOUCHPAD_CLICK) | \
	 BIT(CONTROLLER_BUTTON_RIGHT_STICK_TOUCH) | BIT(CONTROLLER_BUTTON_RIGHT_GRIP_TOUCH))

static const struct i2c_dt_spec olympus_i2c = I2C_DT_SPEC_GET(OLYMPUS_NODE);
static const struct gpio_dt_spec olympus_irq = GPIO_DT_SPEC_GET(OLYMPUS_NODE, int_gpios);
static const struct gpio_dt_spec olympus_reset = GPIO_DT_SPEC_GET(OLYMPUS_NODE, reset_gpios);
static const struct gpio_dt_spec loader_select =
    GPIO_DT_SPEC_GET(OLYMPUS_NODE, loader_select_gpios);
static const struct device *const greenpak = DEVICE_DT_GET(DT_NODELABEL(greenpak));

static struct gpio_callback olympus_irq_callback;
K_SEM_DEFINE(olympus_irq_sem, 0, 1);
K_MUTEX_DEFINE(olympus_report_mutex);
/* Serialize initialization, complete sensor frames, shell I/O and mode changes. */
K_MUTEX_DEFINE(olympus_io_mutex);
enum olympus_mode
{
	OLYMPUS_OFFLINE,
	OLYMPUS_MEASURING,
	OLYMPUS_IN_LOADER,
};
static atomic_t olympus_mode;
static struct controller_report olympus_report;
static bool olympus_report_valid;
static struct olympus_debug_snapshot olympus_debug;
static uint32_t olympus_frame_count;
static int64_t olympus_last_valid_frame_ms;

struct olympus_pad_state
{
	bool touched;
	bool stick_touched;
	bool pad_clicked;
	bool grip_touched;
	bool click_filter_initialized;
	bool grip_filter_initialized;
	uint8_t click_sample_index;
	uint8_t grip_sample_index;
	int16_t click_samples[2];
	int16_t grip_samples[2];
	float filtered_x;
	float filtered_y;
	int32_t filtered_touch_pressure;
	int16_t filtered_pressure;
};

struct olympus_axis_calibration
{
	float x_offset;
	float x_scale;
	float y_offset;
	float y_scale;
};

static struct olympus_pad_state left_pad;
static struct olympus_pad_state right_pad;

static const struct olympus_axis_calibration left_axis_cal = {
	.x_offset = -0.01f,
	.x_scale = 0.90f,
	.y_offset = 0.05f,
	.y_scale = 0.91f,
};

static const struct olympus_axis_calibration right_axis_cal = {
	.x_offset = 0.11f,
	.x_scale = 0.88f,
	.y_offset = 0.05f,
	.y_scale = 0.91f,
};

static int16_t registry_setting_or_default(uint8_t id, int16_t fallback)
{
	int16_t value;

	return ibex_setting_get(id, &value) ? value : fallback;
}

static int32_t scaled_setting_or_default(uint8_t id, int16_t fallback)
{
	int32_t scaled = MAX((int32_t)registry_setting_or_default(id, fallback), 0) /
	                 OLYMPUS_THRESHOLD_SCALE_DIVISOR;

	return MAX(scaled, fallback);
}

static bool pad_pressure_calibration(bool right, float *low, float *high, float *scale)
{
	enum calibration_side side = right ? CALIBRATION_RIGHT : CALIBRATION_LEFT;
	struct pressure_calibration calibration;

	if(calibration_pressure_snapshot(side, &calibration))
	{
		if(calibration.mode == 128U)
		{
			*low = 0.0f;
			*high = (float)calibration.max - (float)calibration.min;
		}
		else if(calibration.mode == 1U)
		{
			*low = calibration.min;
			*high = calibration.max;
		}
		else
		{
			*low = 0.0f;
			*high = 0.0f;
			*scale = 0.0f;
			return false;
		}
		*scale = calibration.pressure_scale;
		return *scale != 0.0f;
	}

	*low = 0.0f;
	*high = 0.0f;
	*scale = 0.0f;
	return false;
}

static float pad_pressure_normalized(bool right, int16_t filtered_pressure)
{
	float low;
	float high;
	float scale;
	float range;

	if(!pad_pressure_calibration(right, &low, &high, &scale))
	{
		return 0.0f;
	}
	ARG_UNUSED(scale);
	range = high - low;
	if(range <= 0.0f)
	{
		return 0.0f;
	}
	return CLAMP(((float)filtered_pressure - (low + OLYMPUS_PRESSURE_CURVE_TRIM * range)) /
	                 (OLYMPUS_PRESSURE_CURVE_SPAN * range),
	             0.0f, 1.0f);
}

static bool pad_pressure_activation(bool right, float *activation)
{
	uint8_t id = right ? IBEX_SETTING_RIGHT_TRACKPAD_CLICK_PRESSURE
	                   : IBEX_SETTING_LEFT_TRACKPAD_CLICK_PRESSURE;
	int16_t percent = registry_setting_or_default(id, 40);

	if(percent < 0)
	{
		*activation = 0.0f;
		return false;
	}

	*activation = (float)CLAMP(percent, 0, 100) / 100.0f;
	return true;
}

static bool pad_pressure_enabled(bool right, float *activation)
{
	float low;
	float high;
	float scale;

	return pad_pressure_activation(right, activation) &&
	       pad_pressure_calibration(right, &low, &high, &scale);
}

static int32_t pad_click_threshold(bool right, bool active)
{
	float low;
	float high;
	float scale;
	float activation;
	float normalized_threshold;

	if(!pad_pressure_activation(right, &activation) ||
	   !pad_pressure_calibration(right, &low, &high, &scale))
	{
		return 0;
	}
	normalized_threshold = CLAMP(activation + (active ? -OLYMPUS_PRESSURE_ACTIVE_HYSTERESIS
	                                                  : OLYMPUS_PRESSURE_ACTIVE_HYSTERESIS),
	                             0.0f, 1.0f);
	ARG_UNUSED(scale);
	return (int32_t)(low + (high - low) * (OLYMPUS_PRESSURE_CURVE_TRIM +
	                                       OLYMPUS_PRESSURE_CURVE_SPAN * normalized_threshold));
}

static int32_t grip_touch_threshold(void)
{
	int16_t percent = registry_setting_or_default(IBEX_SETTING_OLYMPUS_GRIP_TOUCH_PERCENT,
	                                              OLYMPUS_GRIP_TOUCH_PERCENT);

	return MAX((int32_t)percent, 0) * OLYMPUS_GRIP_THRESHOLD_PER_PERCENT +
	       OLYMPUS_GRIP_BASE_THRESHOLD;
}

static int32_t grip_release_threshold(int32_t touch_threshold)
{
	int16_t percent = registry_setting_or_default(IBEX_SETTING_OLYMPUS_GRIP_RELEASE_PERCENT,
	                                              OLYMPUS_GRIP_RELEASE_PERCENT);

	percent = CLAMP(percent, 0, 100);
	return (touch_threshold * percent) / 100;
}

static bool external_source_present(void)
{
	if(transport_usb_attached() || puck_interface_active())
	{
		return true;
	}

#if CONFIG_IBEX_BATTERY
	struct controller_battery_report report;

	if(battery_get_status(&report) == 0 && report.charger_type != 0)
	{
		return true;
	}
#endif

	return false;
}

static int16_t grip_raw_for_source_state(int16_t raw)
{
	if(external_source_present())
	{
		return raw;
	}

	return CLAMP(((int32_t)raw * OLYMPUS_GRIP_NO_SOURCE_SCALE_NUMERATOR) /
	                 OLYMPUS_GRIP_NO_SOURCE_SCALE_DENOMINATOR,
	             INT16_MIN, INT16_MAX);
}

static int32_t two_sample_mean(const int16_t samples[2])
{
	return ((int32_t)samples[0] + samples[1]) / 2;
}

BUILD_ASSERT(sizeof(struct olympus_global_config) == 7);
BUILD_ASSERT(sizeof(struct olympus_group_config) == 26);
BUILD_ASSERT(sizeof(struct olympus_measurement_config) == 41);
BUILD_ASSERT(sizeof(struct olympus_noise_config) == 9);
BUILD_ASSERT(sizeof(struct olympus_unk516_config) == 7);
BUILD_ASSERT(sizeof(struct olympus_channel_reference) == 2);
BUILD_ASSERT(sizeof(struct olympus_result_map) == 136);
BUILD_ASSERT(sizeof(struct olympus_compensation_slot) == 6);
BUILD_ASSERT(sizeof(struct olympus_unk519_config) == 4);
BUILD_ASSERT(sizeof(struct olympus_result_route) == 6);
BUILD_ASSERT(sizeof(struct olympus_u16_config) == 2);
BUILD_ASSERT(sizeof(olympus_group_configs) == 5 * 26);
BUILD_ASSERT(sizeof(olympus_measurement_configs) == 9 * 41);
BUILD_ASSERT(sizeof(olympus_noise_configs) == 9 * 9);
BUILD_ASSERT(sizeof(olympus_unk516_configs) == 9 * 7);
BUILD_ASSERT(sizeof(olympus_result_maps) == 2 * 136);
BUILD_ASSERT(sizeof(olympus_compensation_slots) == 16 * 6);
BUILD_ASSERT(sizeof(olympus_unk519_configs) == 1 * 4);
BUILD_ASSERT(sizeof(olympus_result_routes) == 20 * 6);
BUILD_ASSERT(sizeof(olympus_result_route_limits) == 1 * 2);

static uint8_t checksum(const uint8_t *data, size_t size)
{
	uint8_t sum = 0;

	for(size_t i = 0; i < size; ++i)
	{
		sum += data[i];
	}
	return sum;
}

static int olympus_write_register(uint32_t address, const uint8_t *data, uint8_t size)
{
	uint8_t packet[9 + OLYMPUS_MAX_PAYLOAD_SIZE] = {
		[1] = 0x09,
	};

	if(size > OLYMPUS_MAX_PAYLOAD_SIZE)
	{
		return -E2BIG;
	}

	sys_put_le32(address, &packet[2]);
	packet[6] = size;
	memcpy(&packet[8], data, size);
	packet[8 + size] = checksum(packet, 8 + size);

	/* The factory driver leaves roughly two milliseconds between commands. */
	k_sleep(K_MSEC(2));
	return i2c_write_dt(&olympus_i2c, packet, size + 9);
}

static int olympus_read_register_mode(uint32_t address, uint8_t *data, uint8_t size, bool raw)
{
	/* 0x0901 uses CustomMeas virtual addresses; 0x0903 reads CPU memory. */
	uint8_t request[8] = {
		[0] = raw ? 0x03 : 0x01,
		[1] = 0x09,
	};
	uint8_t response[3 + OLYMPUS_MAX_PAYLOAD_SIZE];
	int err;

	if(size > OLYMPUS_MAX_PAYLOAD_SIZE)
	{
		return -E2BIG;
	}

	sys_put_le32(address, &request[2]);
	request[6] = size;
	k_sleep(K_MSEC(2));

	err = i2c_write_read_dt(&olympus_i2c, request, sizeof(request), response, size + 3);
	if(err)
	{
		return err;
	}
	if(sys_get_le16(response) != size + 3 || checksum(response, size + 2) != response[size + 2])
	{
		return -EBADMSG;
	}

	memcpy(data, &response[2], size);
	return 0;
}

static int olympus_read_register(uint32_t address, uint8_t *data, uint8_t size)
{
	return olympus_read_register_mode(address, data, size, false);
}

static int olympus_apply_factory_config(void)
{
	struct olympus_global_config activation;
	struct olympus_group_config group_config;
	int err;

	/*
	 * The normal factory path disables an already-running device before
	 * replacing its configuration.
	 */
	err = olympus_read_register(OLYMPUS_GLOBAL_BASE, (uint8_t *)&activation, sizeof(activation));
	if(err)
	{
		return err;
	}
	activation.enable = 0;
	err = olympus_write_register(OLYMPUS_GLOBAL_BASE, (const uint8_t *)&activation,
	                             sizeof(activation));
	if(err)
	{
		return err;
	}

	for(size_t block_index = 0; block_index < ARRAY_SIZE(olympus_config_blocks); ++block_index)
	{
		const struct olympus_config_block *block = &olympus_config_blocks[block_index];

		for(uint16_t record = 0; record < block->count; ++record)
		{
			err = olympus_write_register(block->base + (uint32_t)record * OLYMPUS_RECORD_STRIDE,
			                             &block->data[record * block->record_size],
			                             block->record_size);

			if(err)
			{
				LOG_ERR("config block %u record %u failed: %d", (unsigned int)block_index, record,
				        err);
				return err;
			}
		}
	}

	/*
	 * Valve's normal-mode post-pass reads each group config back and sets
	 * the request-calibration flag before starting measurements.
	 */
	for(uint32_t record = 0; record < ARRAY_SIZE(olympus_group_configs); ++record)
	{
		uint32_t address = OLYMPUS_GROUP_BASE + record * OLYMPUS_RECORD_STRIDE;

		err = olympus_read_register(address, (uint8_t *)&group_config, sizeof(group_config));
		if(err)
		{
			return err;
		}
		group_config.calibration_flags |= OLYMPUS_GROUP_REQUEST_CALIBRATION;
		err = olympus_write_register(address, (const uint8_t *)&group_config, sizeof(group_config));
		if(err)
		{
			return err;
		}
	}

	return olympus_write_register(OLYMPUS_GLOBAL_BASE, (const uint8_t *)&olympus_active_config,
	                              sizeof(olympus_active_config));
}

static int olympus_read_descriptor_locked(uint8_t descriptor[OLYMPUS_DESCRIPTOR_SIZE])
{
	uint8_t address[2];

	if(!i2c_is_ready_dt(&olympus_i2c))
	{
		return -ENODEV;
	}
	sys_put_le16(OLYMPUS_DESCRIPTOR_ADDRESS, address);
	return i2c_write_read_dt(&olympus_i2c, address, sizeof(address), descriptor,
	                         OLYMPUS_DESCRIPTOR_SIZE);
}

int olympus_read_descriptor(uint8_t descriptor[OLYMPUS_DESCRIPTOR_SIZE])
{
	int err;

	k_mutex_lock(&olympus_io_mutex, K_FOREVER);
	err = olympus_read_descriptor_locked(descriptor);
	k_mutex_unlock(&olympus_io_mutex);
	return err;
}

int olympus_debug_read(uint32_t address, uint8_t *data, uint8_t size, bool raw)
{
	k_mutex_lock(&olympus_io_mutex, K_FOREVER);
	int err = atomic_get(&olympus_mode) == OLYMPUS_MEASURING
	              ? olympus_read_register_mode(address, data, size, raw)
	              : -ENODEV;
	k_mutex_unlock(&olympus_io_mutex);
	return err;
}

static int olympus_read_product_id(uint8_t descriptor[OLYMPUS_DESCRIPTOR_SIZE])
{
	int err = olympus_read_descriptor_locked(descriptor);

	if(err)
	{
		return err;
	}

	uint16_t vendor = sys_get_le16(&descriptor[OLYMPUS_DESCRIPTOR_VENDOR_OFFSET]);
	uint16_t product = sys_get_le16(&descriptor[OLYMPUS_DESCRIPTOR_PRODUCT_OFFSET]);
	if(sys_get_le16(descriptor) != OLYMPUS_DESCRIPTOR_SIZE ||
	   vendor != OLYMPUS_VENDOR_ID ||
	   (product != OLYMPUS_LOADER_PRODUCT_ID && product != OLYMPUS_APPLICATION_PRODUCT_ID))
	{
		LOG_ERR("unexpected Olympus descriptor: len=%u vendor=%04x product=%04x",
		        sys_get_le16(descriptor), vendor, product);
		return -ENODEV;
	}
	return product;
}

static float electrode_centroid(const int16_t *samples, bool reverse, int32_t *peak)
{
	int32_t weighted = 0;
	int32_t total = 0;

	*peak = 0;
	for(int i = 0; i < 8; ++i)
	{
		int index = reverse ? 7 - i : i;
		int32_t value = MAX((int32_t)samples[index] - OLYMPUS_ELECTRODE_BASELINE, 0);

		weighted += i * value;
		total += value;
		*peak = MAX(*peak, value);
	}

	if(total == 0)
	{
		return 0.5f;
	}

	return ((float)weighted / (float)total) / 7.0f;
}

static float expand_edge_position(float normalized)
{
	float distance = fabsf(normalized - 0.5f);

	if(distance > 0.35f)
	{
		float adjustment = (distance - 0.35f) * 7.0f * (distance - 0.35f);

		normalized += normalized > 0.5f ? adjustment : -adjustment;
	}

	return normalized;
}

static float lerp_clamped(float x, float x0, float x1, float y0, float y1)
{
	if(x <= x0)
	{
		return y0;
	}
	if(x >= x1)
	{
		return y1;
	}

	return y0 + ((x - x0) * (y1 - y0)) / (x1 - x0);
}

static int32_t scale_touch_pressure_at_edge(int32_t peak, float normalized)
{
	float distance = fabsf(normalized - 0.5f);
	float scale;

	if(distance <= 0.35f)
	{
		return peak;
	}

	scale = lerp_clamped(distance, 0.35f, 0.5f, 1.0f, 3.0f);
	return (int32_t)((float)peak * scale);
}

static void apply_axis_calibration(bool right, float *normalized_x, float *normalized_y)
{
	const struct olympus_axis_calibration *cal = right ? &right_axis_cal : &left_axis_cal;

	*normalized_x = (*normalized_x - cal->x_offset) / cal->x_scale;
	*normalized_y = (*normalized_y - cal->y_offset) / cal->y_scale;
}

static int16_t normalized_to_axis(float normalized)
{
	return CLAMP((int32_t)((normalized - 0.5f) * 65532.0f), INT16_MIN, INT16_MAX);
}

static int16_t invert_axis(int16_t axis)
{
	return axis == INT16_MIN ? INT16_MAX : -axis;
}

static uint16_t scale_pad_pressure(bool right, float normalized)
{
	float low;
	float high;
	float scale;

	if(!pad_pressure_calibration(right, &low, &high, &scale))
	{
		return 0;
	}
	ARG_UNUSED(low);
	ARG_UNUSED(high);
	return CLAMP(
	    (int32_t)(normalized * (scale / OLYMPUS_PRESSURE_SCALE_REFERENCE) * OLYMPUS_PRESSURE_MAX),
	    0, OLYMPUS_PRESSURE_MAX);
}

static void decode_pad(struct olympus_pad_state *state, const int16_t *x_samples,
                       const int16_t *y_samples, int16_t raw_pressure, int16_t raw_click,
                       int16_t raw_grip, bool right, int16_t *x, int16_t *y, uint16_t *pressure,
                       bool *touched, bool *stick_touched, bool *clicked, bool *grip_touched,
                       struct olympus_pad_debug *debug)
{
	int32_t peak_x;
	int32_t peak_y;
	int32_t peak;
	int32_t filtered_pressure;
	int32_t touch_pressure;
	int32_t click_value;
	int32_t grip_value;
	int32_t noise_threshold;
	int32_t touch_threshold;
	int32_t release_threshold;
	int32_t grip_touch;
	int32_t grip_release;
	int32_t pressure_click_threshold;
	float normalized_pressure;
	float pressure_activation;
	float normalized_x;
	float normalized_y;
	bool pressure_click_enabled;

	noise_threshold =
	    scaled_setting_or_default(IBEX_SETTING_TRACKPAD_NOISE_THRESHOLD, OLYMPUS_NOISE_THRESHOLD);
	touch_threshold =
	    scaled_setting_or_default(IBEX_SETTING_OLYMPUS_TOUCH_THRESHOLD_ON, OLYMPUS_TOUCH_THRESHOLD);
	release_threshold = scaled_setting_or_default(IBEX_SETTING_OLYMPUS_TOUCH_THRESHOLD_OFF,
	                                              OLYMPUS_RELEASE_THRESHOLD);
	grip_touch = grip_touch_threshold();
	grip_release = grip_release_threshold(grip_touch);
	filtered_pressure =
	    ((int32_t)raw_pressure + (OLYMPUS_PRESSURE_FILTER_WEIGHT - 1) * state->filtered_pressure) /
	    OLYMPUS_PRESSURE_FILTER_WEIGHT;
	state->filtered_pressure = (int16_t)filtered_pressure;
	normalized_pressure = pad_pressure_normalized(right, state->filtered_pressure);
	pressure_click_enabled = pad_pressure_enabled(right, &pressure_activation);
	pressure_click_threshold = pad_click_threshold(right, state->pad_clicked);

	normalized_x = expand_edge_position(electrode_centroid(x_samples, true, &peak_x));
	normalized_y = expand_edge_position(electrode_centroid(y_samples, true, &peak_y));
	apply_axis_calibration(right, &normalized_x, &normalized_y);
	peak = MAX(peak_x, peak_y);
	touch_pressure = MAX(scale_touch_pressure_at_edge(peak_x, normalized_x),
	                     scale_touch_pressure_at_edge(peak_y, normalized_y));

	if(!state->touched && touch_threshold > 3 * peak)
	{
		normalized_x = 0.5f;
		normalized_y = 0.5f;
	}
	else if(state->touched)
	{
		int32_t filtered = (7 * state->filtered_touch_pressure + touch_pressure) / 8;
		float blend = 1.0f;

		state->filtered_touch_pressure = filtered;
		if(touch_pressure > release_threshold &&
		   release_threshold < filtered - 200 &&
		   touch_pressure < filtered - 200)
		{
			blend = lerp_clamped((float)touch_pressure, (float)release_threshold,
			                     (float)(filtered - 200), 0.2f, 1.0f);
		}

		normalized_x = state->filtered_x + (normalized_x - state->filtered_x) * blend;
		normalized_y = state->filtered_y + (normalized_y - state->filtered_y) * blend;
		state->filtered_x = normalized_x;
		state->filtered_y = normalized_y;
		state->touched = touch_pressure > release_threshold;
	}
	else
	{
		state->filtered_touch_pressure = touch_pressure;
		state->filtered_x = normalized_x;
		state->filtered_y = normalized_y;
		state->touched = touch_pressure > touch_threshold;
	}

	if(!state->touched)
	{
		normalized_x = 0.5f;
		normalized_y = 0.5f;
		state->filtered_x = normalized_x;
		state->filtered_y = normalized_y;
	}

	*x = normalized_to_axis(normalized_x);
	*y = invert_axis(normalized_to_axis(normalized_y));

	if(!state->click_filter_initialized)
	{
		state->click_samples[0] = raw_click;
		state->click_samples[1] = raw_click;
		state->click_filter_initialized = true;
	}
	else
	{
		state->click_samples[state->click_sample_index] = raw_click;
		state->click_sample_index ^= 1;
	}
	click_value = two_sample_mean(state->click_samples);

	if(state->stick_touched)
	{
		state->stick_touched =
		    click_value >= registry_setting_or_default(IBEX_SETTING_OLYMPUS_CLICK_RELEASE,
		                                               OLYMPUS_CLICK_RELEASE_THRESHOLD);
	}
	else
	{
		state->stick_touched =
		    click_value >
		    registry_setting_or_default(IBEX_SETTING_OLYMPUS_CLICK_PRESS, OLYMPUS_CLICK_THRESHOLD);
	}

	if(!pressure_click_enabled)
	{
		state->pad_clicked = false;
	}
	else if(state->pad_clicked)
	{
		float release_threshold =
		    MAX(pressure_activation - OLYMPUS_PRESSURE_ACTIVE_HYSTERESIS, 0.0f);

		state->pad_clicked = normalized_pressure > release_threshold;
	}
	else
	{
		float press_threshold = MIN(pressure_activation + OLYMPUS_PRESSURE_ACTIVE_HYSTERESIS, 1.0f);

		state->pad_clicked = normalized_pressure >= press_threshold;
	}

	raw_grip = grip_raw_for_source_state(raw_grip);
	if(!state->grip_filter_initialized)
	{
		state->grip_samples[0] = raw_grip;
		state->grip_samples[1] = raw_grip;
		state->grip_filter_initialized = true;
	}
	else
	{
		state->grip_samples[state->grip_sample_index] = raw_grip;
		state->grip_sample_index ^= 1;
	}
	grip_value = two_sample_mean(state->grip_samples);

	if(state->grip_touched)
	{
		state->grip_touched = grip_value >= grip_release;
	}
	else
	{
		state->grip_touched = grip_value > grip_touch;
	}

	*pressure = scale_pad_pressure(right, normalized_pressure);
	*touched = state->touched;
	*stick_touched = state->stick_touched;
	*clicked = state->pad_clicked;
	*grip_touched = state->grip_touched;

	if(!state->touched)
	{
		*x = 0;
		*y = 0;
		*pressure = 0;
	}

	*debug = (struct olympus_pad_debug){
		.x = *x,
		.y = *y,
		.pressure = *pressure,
		.raw_pressure = raw_pressure,
		.raw_click = raw_click,
		.raw_grip = raw_grip,
		.grip_value = grip_value,
		.peak_x = peak_x,
		.peak_y = peak_y,
		.peak = touch_pressure,
		.noise_threshold = noise_threshold,
		.touch_threshold = touch_threshold,
		.release_threshold = release_threshold,
		.grip_touch_threshold = grip_touch,
		.grip_release_threshold = grip_release,
		.pad_click_threshold = pressure_click_threshold,
		.grip_touched = *grip_touched,
		.stick_touched = *stick_touched,
		.touched = *touched,
		.clicked = *clicked,
	};
}

static void olympus_process_sensor_payload(const uint8_t *payload)
{
	int16_t values[OLYMPUS_SENSOR_PAYLOAD_SIZE / sizeof(int16_t)];
	struct controller_report next = { 0 };
	struct olympus_debug_snapshot debug = { 0 };
	int16_t left_x;
	int16_t left_y;
	int16_t right_x;
	int16_t right_y;
	uint16_t left_pressure;
	uint16_t right_pressure;
	bool left_touched, left_stick_touched, left_clicked;
	bool right_touched, right_stick_touched, right_clicked;
	bool left_grip_touched, right_grip_touched;
	int16_t click_suppress_mask;

	for(size_t i = 0; i < ARRAY_SIZE(values); ++i)
	{
		values[i] = sys_get_le16(&payload[i * sizeof(int16_t)]);
	}

	/*
	 * Stock Olympus routes the two grip-sense scalar results between the
	 * pad-pressure and pad-click scalars. They are ordered right, then left.
	 */
	decode_pad(&left_pad, &values[0], &values[8], values[33], values[37], values[35], false,
	           &left_x, &left_y, &left_pressure, &left_touched, &left_stick_touched, &left_clicked,
	           &left_grip_touched, &debug.left);
	decode_pad(&right_pad, &values[16], &values[24], values[32], values[36], values[34], true,
	           &right_x, &right_y, &right_pressure, &right_touched, &right_stick_touched,
	           &right_clicked, &right_grip_touched, &debug.right);
	click_suppress_mask = registry_setting_or_default(IBEX_SETTING_OLYMPUS_CLICK_SUPPRESS_MASK, 3);

	if(left_stick_touched && (click_suppress_mask & BIT(0)))
	{
		left_x = 0;
		left_y = 0;
		left_pressure = 0;
		left_touched = false;
		left_clicked = false;
		debug.left.x = left_x;
		debug.left.y = left_y;
		debug.left.pressure = left_pressure;
		debug.left.touched = left_touched;
		debug.left.clicked = left_clicked;
	}
	if(right_stick_touched && (click_suppress_mask & BIT(1)))
	{
		right_x = 0;
		right_y = 0;
		right_pressure = 0;
		right_touched = false;
		right_clicked = false;
		debug.right.x = right_x;
		debug.right.y = right_y;
		debug.right.pressure = right_pressure;
		debug.right.touched = right_touched;
		debug.right.clicked = right_clicked;
	}
	if(transport_usb_configured() || transport_ble_connected() || transport_esb_connected())
	{
		haptics_touchpad_update(false, left_clicked, left_touched, left_x, left_y);
		haptics_touchpad_update(true, right_clicked, right_touched, right_x, right_y);
	}

	next.touchpad_left_x = left_x;
	next.touchpad_left_y = left_y;
	next.touchpad_left_pressure = left_pressure;
	next.touchpad_right_x = right_x;
	next.touchpad_right_y = right_y;
	next.touchpad_right_pressure = right_pressure;

	if(left_touched)
	{
		next.buttons |= BIT(CONTROLLER_BUTTON_LEFT_TOUCHPAD_TOUCH);
	}
	if(left_clicked)
	{
		next.buttons |= BIT(CONTROLLER_BUTTON_LEFT_TOUCHPAD_CLICK);
	}
	if(left_stick_touched)
	{
		next.buttons |= BIT(CONTROLLER_BUTTON_LEFT_STICK_TOUCH);
	}
	if(left_grip_touched)
	{
		next.buttons |= BIT(CONTROLLER_BUTTON_LEFT_GRIP_TOUCH);
	}
	if(right_touched)
	{
		next.buttons |= BIT(CONTROLLER_BUTTON_RIGHT_TOUCHPAD_TOUCH);
	}
	if(right_clicked)
	{
		next.buttons |= BIT(CONTROLLER_BUTTON_RIGHT_TOUCHPAD_CLICK);
	}
	if(right_stick_touched)
	{
		next.buttons |= BIT(CONTROLLER_BUTTON_RIGHT_STICK_TOUCH);
	}
	if(right_grip_touched)
	{
		next.buttons |= BIT(CONTROLLER_BUTTON_RIGHT_GRIP_TOUCH);
	}

	k_mutex_lock(&olympus_report_mutex, K_FOREVER);
	olympus_report = next;
	olympus_report_valid = true;
	olympus_last_valid_frame_ms = k_uptime_get();
	debug.frame_count = ++olympus_frame_count;
	olympus_debug = debug;
	k_mutex_unlock(&olympus_report_mutex);
	hardware_signal_input_changed();
}

static void olympus_invalidate_report(void)
{
	bool was_valid;

	k_mutex_lock(&olympus_report_mutex, K_FOREVER);
	was_valid = olympus_report_valid;
	olympus_report_valid = false;
	memset(&olympus_report, 0, sizeof(olympus_report));
	olympus_debug = (struct olympus_debug_snapshot){
		.frame_count = olympus_frame_count,
	};
	k_mutex_unlock(&olympus_report_mutex);

	if(!was_valid)
	{
		return;
	}

	memset(&left_pad, 0, sizeof(left_pad));
	memset(&right_pad, 0, sizeof(right_pad));
	haptics_touchpad_update(false, false, false, 0, 0);
	haptics_touchpad_update(true, false, false, 0, 0);
	hardware_signal_input_changed();
}

static int olympus_read_frame(void)
{
	uint8_t header[5];
	uint8_t frame[5 + OLYMPUS_MAX_PAYLOAD_SIZE];
	uint16_t payload_size;
	int err;

	err = i2c_read_dt(&olympus_i2c, header, sizeof(header));
	if(err)
	{
		return err;
	}

	payload_size = sys_get_le16(&header[3]);
	if(header[2] != 0x0e || payload_size == 0xa5a5 || payload_size > OLYMPUS_MAX_PAYLOAD_SIZE)
	{
		return -EBADMSG;
	}

	err = i2c_read_dt(&olympus_i2c, frame, payload_size + 5);
	if(err)
	{
		return err;
	}

	if(payload_size == OLYMPUS_SENSOR_PAYLOAD_SIZE)
	{
		olympus_process_sensor_payload(&frame[5]);
	}
	return 0;
}

static void olympus_irq_changed(const struct device *port, struct gpio_callback *callback,
                                gpio_port_pins_t pins)
{
	ARG_UNUSED(port);
	ARG_UNUSED(callback);
	ARG_UNUSED(pins);
	k_sem_give(&olympus_irq_sem);
}

static void olympus_thread_entry(void *unused1, void *unused2, void *unused3)
{
	ARG_UNUSED(unused1);
	ARG_UNUSED(unused2);
	ARG_UNUSED(unused3);

	for(;;)
	{
		k_timeout_t timeout =
		    atomic_get(&olympus_mode) == OLYMPUS_MEASURING ? K_MSEC(20) : K_FOREVER;
		(void)k_sem_take(&olympus_irq_sem, timeout);
		k_mutex_lock(&olympus_io_mutex, K_FOREVER);
		if(atomic_get(&olympus_mode) != OLYMPUS_MEASURING)
		{
			k_mutex_unlock(&olympus_io_mutex);
			continue;
		}
		if(gpio_pin_get_dt(&olympus_irq) > 0)
		{
			int err = olympus_read_frame();
			if(err)
			{
				LOG_DBG("frame read failed: %d", err);
				olympus_invalidate_report();
			}
			else if(gpio_pin_get_dt(&olympus_irq) > 0)
			{
				k_sem_give(&olympus_irq_sem);
			}
		}

		k_mutex_lock(&olympus_report_mutex, K_FOREVER);
		bool report_active = (olympus_report.buttons & OLYMPUS_REPORT_BUTTON_MASK) != 0U ||
		                     olympus_report.touchpad_left_pressure != 0U ||
		                     olympus_report.touchpad_right_pressure != 0U;
		bool stale = olympus_report_valid &&
		             report_active &&
		             k_uptime_get() - olympus_last_valid_frame_ms >= OLYMPUS_FRAME_STALE_MS;
		k_mutex_unlock(&olympus_report_mutex);
		if(stale)
		{
			LOG_WRN("no Olympus frame for %u ms; releasing cached inputs", OLYMPUS_FRAME_STALE_MS);
			olympus_invalidate_report();
		}
		k_mutex_unlock(&olympus_io_mutex);
	}
}

K_THREAD_DEFINE(olympus, OLYMPUS_THREAD_STACK_SIZE, olympus_thread_entry, NULL, NULL, NULL,
                OLYMPUS_THREAD_PRIORITY, K_FP_REGS, 0);

static int olympus_release_reset(void)
{
	/* Preserve the minimum pulse width even when SCL setup was immediate. */
	k_msleep(2);
	return gpio_pin_set_dt(&olympus_reset, 0);
}

static int check_loader_select(bool active)
{
	int level = gpio_pin_get_dt(&loader_select);
	if(level < 0)
	{
		return level;
	}
	if(level != active)
	{
		return active ? -EIO : -EBUSY;
	}
	return 0;
}

static int assert_loader_select(void)
{
	int err =
	    gpio_pin_configure_dt(&loader_select, GPIO_INPUT | GPIO_OUTPUT_INACTIVE | GPIO_OPEN_DRAIN);
	if(err)
	{
		return err;
	}
	/* Check that the released clock is high before pulling it low. */
	err = check_loader_select(false);
	if(err)
	{
		return err;
	}
	err = gpio_pin_set_dt(&loader_select, 1);
	return err ? err : check_loader_select(true);
}

static int release_loader_select(void)
{
	int err = gpio_pin_configure_dt(&loader_select, GPIO_INPUT);
	if(err)
	{
		return err;
	}
	k_busy_wait(10);
	return check_loader_select(false);
}

static int reset_touch_controller(bool select_loader)
{
	/* Olympus may stretch SCL, so assert reset before checking the clock. */
	int err = gpio_pin_configure_dt(&olympus_reset, GPIO_OUTPUT_ACTIVE);
	if(err)
	{
		return err;
	}
	int select_err = select_loader ? assert_loader_select() : release_loader_select();
	err = olympus_release_reset();
	if(select_err || err)
	{
		return select_err ? select_err : err;
	}
	if(!select_loader)
	{
		k_msleep(12);
		return 0;
	}

	/* Olympus samples ICIO4 after reset. The resident Ibex watchdog is already running. */
	for(int elapsed = 0; elapsed < LOADER_SELECT_HOLD_MS; elapsed += LOADER_WATCHDOG_FEED_MS)
	{
		watchdog_feed();
		k_msleep(LOADER_WATCHDOG_FEED_MS);
		err = check_loader_select(true);
		if(err)
		{
			return err;
		}
	}
	return 0;
}

static int reset_with_twim_suspended(bool select_loader)
{
	int resume_err;
	int err = pm_device_action_run(olympus_i2c.bus, PM_DEVICE_ACTION_SUSPEND);
	if(err)
	{
		return err;
	}
	if(atomic_get(&olympus_mode) == OLYMPUS_MEASURING)
	{
		err = gpio_pin_interrupt_configure_dt(&olympus_irq, GPIO_INT_DISABLE);
		if(err)
		{
			goto resume;
		}
	}
	atomic_set(&olympus_mode, OLYMPUS_OFFLINE);
	olympus_invalidate_report();
	err = reset_touch_controller(select_loader);
	/* Release the open-drain output before restoring TWIM pinctrl, including on failure. */
	int release_err = release_loader_select();
	if(!err)
	{
		err = release_err;
	}
resume:
	resume_err = pm_device_action_run(olympus_i2c.bus, PM_DEVICE_ACTION_RESUME);
	if(resume_err)
	{
		LOG_ERR("failed to resume Olympus I2C bus: %d", resume_err);
	}
	return err ? err : resume_err;
}

#ifdef CONFIG_I2C_RTIO
I2C_DT_IODEV_DEFINE(loader_iodev, OLYMPUS_NODE);
RTIO_DEFINE(loader_rtio, 1, 1);

static int reset_on_idle_bus(bool select_loader)
{
	/* A timed-out AWAIT was signaled to skip itself when it reaches the front.
	 * Reap its completion before reusing the private queue on a retry. */
	static bool release_pending;
	struct rtio_cqe completion;
	if(release_pending && !rtio_cqe_copy_out(&loader_rtio, &completion, 1, K_NO_WAIT))
	{
		return -EBUSY;
	}
	release_pending = false;
	struct rtio_sqe *hold = rtio_sqe_acquire(&loader_rtio);
	if(!hold)
	{
		return -EBUSY;
	}

	/* TWIM executes AWAIT in its transfer queue. Once armed, earlier transfers
	 * have completed and later clients cannot start until we signal it. */
	rtio_sqe_prep_await_iodev(hold, &loader_iodev, RTIO_PRIO_NORM, NULL);
	int submit_err = rtio_submit(&loader_rtio, 0);
	if(submit_err)
	{
		rtio_sqe_drop_all(&loader_rtio);
		return submit_err;
	}
	k_timepoint_t deadline = sys_timepoint_calc(K_MSEC(OLYMPUS_BUS_ACQUIRE_TIMEOUT_MS));
	while(!atomic_get(&hold->await.ok))
	{
		if(rtio_cqe_copy_out(&loader_rtio, &completion, 1, K_NO_WAIT))
		{
			return completion.result ? completion.result : -EIO;
		}
		if(sys_timepoint_expired(deadline))
		{
			rtio_sqe_signal(hold);
			release_pending = true;
			return -ETIMEDOUT;
		}
		k_msleep(1);
	}
	int err = reset_with_twim_suspended(select_loader);
	rtio_sqe_signal(hold);
	rtio_cqe_copy_out(&loader_rtio, &completion, 1, K_FOREVER);
	return err ? err : completion.result;
}
#else
static int reset_on_idle_bus(bool select_loader)
{
	int err = i2c_nrfx_twim_exclusive_access_acquire(olympus_i2c.bus,
	                                                 K_MSEC(OLYMPUS_BUS_ACQUIRE_TIMEOUT_MS));
	if(err)
	{
		return err;
	}
	err = reset_with_twim_suspended(select_loader);
	i2c_nrfx_twim_exclusive_access_release(olympus_i2c.bus);
	return err;
}
#endif

static int wait_for_product_id(uint8_t descriptor[OLYMPUS_DESCRIPTOR_SIZE])
{
	k_timepoint_t deadline = sys_timepoint_calc(K_MSEC(OLYMPUS_PROBE_TIMEOUT_MS));
	for(;;)
	{
		int product = olympus_read_product_id(descriptor);
		if(product >= 0 || sys_timepoint_expired(deadline))
		{
			return product;
		}
		k_msleep(2);
	}
}

static int reset_on_shared_bus(bool select_loader)
{
	if(!i2c_is_ready_dt(&olympus_i2c) ||
	   !gpio_is_ready_dt(&olympus_irq) ||
	   !gpio_is_ready_dt(&loader_select) ||
	   !gpio_is_ready_dt(&olympus_reset) ||
	   !device_is_ready(greenpak))
	{
		return -ENODEV;
	}
	/* Drain the GreenPAK poll before reserving the bus so the workqueue can service USB. */
	int err = pm_device_action_run(greenpak, PM_DEVICE_ACTION_SUSPEND);
	if(err)
	{
		return err;
	}
	err = reset_on_idle_bus(select_loader);
	int resume_err = pm_device_action_run(greenpak, PM_DEVICE_ACTION_RESUME);
	if(resume_err)
	{
		LOG_ERR("failed to resume GreenPAK: %d", resume_err);
	}
	return err ? err : resume_err;
}

int olympus_enter_loader(uint8_t descriptor[OLYMPUS_DESCRIPTOR_SIZE])
{
	int err = 0;
	k_mutex_lock(&olympus_io_mutex, K_FOREVER);
	if(atomic_get(&olympus_mode) != OLYMPUS_IN_LOADER)
	{
		err = reset_on_shared_bus(true);
	}
	if(!err)
	{
		int product = wait_for_product_id(descriptor);
		if(product == OLYMPUS_LOADER_PRODUCT_ID)
		{
			atomic_set(&olympus_mode, OLYMPUS_IN_LOADER);
		}
		else
		{
			atomic_set(&olympus_mode, OLYMPUS_OFFLINE);
			err = product < 0 ? product : -ENODEV;
		}
	}
	k_mutex_unlock(&olympus_io_mutex);
	return err;
}

static int reset_and_probe_locked(uint8_t descriptor[OLYMPUS_DESCRIPTOR_SIZE])
{
	static bool irq_registered;

	int err = reset_on_shared_bus(false);
	if(err)
	{
		return err;
	}
	err = gpio_pin_configure_dt(&olympus_irq, GPIO_INPUT);
	if(err)
	{
		return err;
	}
	int product = wait_for_product_id(descriptor);
	if(product < 0)
	{
		return product;
	}
	LOG_INF("Olympus descriptor: vendor=%04x product=%04x", OLYMPUS_VENDOR_ID, product);
	if(product == OLYMPUS_LOADER_PRODUCT_ID)
	{
		atomic_set(&olympus_mode, OLYMPUS_IN_LOADER);
		return 0;
	}

	err = olympus_apply_factory_config();
	if(err)
	{
		return err;
	}

	if(!irq_registered)
	{
		gpio_init_callback(&olympus_irq_callback, olympus_irq_changed, BIT(olympus_irq.pin));
		err = gpio_add_callback(olympus_irq.port, &olympus_irq_callback);
		if(err)
		{
			return err;
		}
		irq_registered = true;
	}
	err = gpio_pin_interrupt_configure_dt(&olympus_irq, GPIO_INT_EDGE_TO_ACTIVE);
	if(err)
	{
		return err;
	}

	atomic_set(&olympus_mode, OLYMPUS_MEASURING);
	k_sem_give(&olympus_irq_sem);
	LOG_INF("Olympus configured at I2C address 0x%02x", olympus_i2c.addr);
	return 0;
}

int olympus_init(void)
{
	uint8_t descriptor[OLYMPUS_DESCRIPTOR_SIZE];

	k_mutex_lock(&olympus_io_mutex, K_FOREVER);
	int err = atomic_get(&olympus_mode) == OLYMPUS_OFFLINE ? reset_and_probe_locked(descriptor) : 0;
	k_mutex_unlock(&olympus_io_mutex);
	return err;
}

int olympus_reset_and_probe(uint8_t descriptor[OLYMPUS_DESCRIPTOR_SIZE])
{
	k_mutex_lock(&olympus_io_mutex, K_FOREVER);
	int err = reset_and_probe_locked(descriptor);
	k_mutex_unlock(&olympus_io_mutex);
	return err;
}

void olympus_read_report(struct controller_report *report)
{
	if(atomic_get(&olympus_mode) != OLYMPUS_MEASURING)
	{
		report->touchpad_left_x = 0;
		report->touchpad_left_y = 0;
		report->touchpad_left_pressure = 0;
		report->touchpad_right_x = 0;
		report->touchpad_right_y = 0;
		report->touchpad_right_pressure = 0;
		report->buttons &= ~OLYMPUS_REPORT_BUTTON_MASK;
		return;
	}

	k_mutex_lock(&olympus_report_mutex, K_FOREVER);
	report->touchpad_left_x = olympus_report.touchpad_left_x;
	report->touchpad_left_y = olympus_report.touchpad_left_y;
	report->touchpad_left_pressure = olympus_report.touchpad_left_pressure;
	report->touchpad_right_x = olympus_report.touchpad_right_x;
	report->touchpad_right_y = olympus_report.touchpad_right_y;
	report->touchpad_right_pressure = olympus_report.touchpad_right_pressure;
	report->buttons |= olympus_report.buttons;
	k_mutex_unlock(&olympus_report_mutex);
}

void olympus_get_debug_snapshot(struct olympus_debug_snapshot *snapshot)
{
	k_mutex_lock(&olympus_report_mutex, K_FOREVER);
	*snapshot = olympus_debug;
	k_mutex_unlock(&olympus_report_mutex);
	enum olympus_mode mode = atomic_get(&olympus_mode);
	snapshot->ready = mode == OLYMPUS_MEASURING;
	snapshot->loader_active = mode == OLYMPUS_IN_LOADER;
}
