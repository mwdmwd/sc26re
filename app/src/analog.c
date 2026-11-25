/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include <errno.h>
#include <limits.h>
#include <stdlib.h>

#include <zephyr/devicetree.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/adc/voltage_divider.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/settings/settings.h>
#include <zephyr/sys/util.h>

#include "analog.h"
#include "calibration.h"
#include "ibex_settings_registry.h"

LOG_MODULE_REGISTER(analog);

#define ANALOG_NODE DT_PATH(ibex_analog_inputs)
#define ANALOG_CHANNEL_COUNT 6
#define ANALOG_SAMPLE_COUNT 4
#define ANALOG_POWER_SETTLE_US 200
#define STICK_CENTER_MV 1650
#define STICK_MARGIN_KEY "stick_margin"
#define TRIGGER_FULL_SCALE_MV 1650
#define TRIGGER_ENDPOINT_TRIM_PERCENT 2
#define TRIGGER_RANGE_MARGIN_PERCENT 15
#define TRIGGER_CLICK_THRESHOLD_SETTING SETTING_TRIGGER_THRESHOLD_PERCENT
#define TRIGGER_CLICK_RELEASE_HYSTERESIS_PERCENT 5
/* Stock spaces PILOT_SENSE reads by 99 ticks at 32768 Hz. */
#define PUCK_PILOT_SAMPLE_COUNT 3
#define PUCK_PILOT_SAMPLE_INTERVAL_MS 3
#define PUCK_PILOT_PRESENT_MIN_MV 2000
#define PUCK_PILOT_PRESENT_MAX_MV 3300

#if CONFIG_IBEX_BATTERY
#define BATTERY_METER_NODE DT_NODELABEL(battery_meter)
#define BATTERY_METER_POWER_SETTLE_US DT_PROP(BATTERY_METER_NODE, power_on_sample_delay_us)
#define BATTERY_METER_MAX_SAMPLES 40
#endif

enum analog_channel
{
	ANALOG_STICK_LEFT_X,
	ANALOG_STICK_LEFT_Y,
	ANALOG_STICK_RIGHT_X,
	ANALOG_STICK_RIGHT_Y,
	ANALOG_TRIGGER_LEFT,
	ANALOG_TRIGGER_RIGHT,
};

static const struct adc_dt_spec analog_channels[] = {
	ADC_DT_SPEC_GET_BY_NAME(ANALOG_NODE, stick_left_x),
	ADC_DT_SPEC_GET_BY_NAME(ANALOG_NODE, stick_left_y),
	ADC_DT_SPEC_GET_BY_NAME(ANALOG_NODE, stick_right_x),
	ADC_DT_SPEC_GET_BY_NAME(ANALOG_NODE, stick_right_y),
	ADC_DT_SPEC_GET_BY_NAME(ANALOG_NODE, trigger_left),
	ADC_DT_SPEC_GET_BY_NAME(ANALOG_NODE, trigger_right),
};
static const struct gpio_dt_spec analog_enable = GPIO_DT_SPEC_GET(ANALOG_NODE, enable_gpios);
static const struct adc_dt_spec puck_pilot = ADC_DT_SPEC_GET_BY_NAME(ANALOG_NODE, puck_pilot);
#if CONFIG_IBEX_BATTERY
static const struct voltage_divider_dt_spec battery_meter =
    VOLTAGE_DIVIDER_DT_SPEC_GET(BATTERY_METER_NODE);
static const struct gpio_dt_spec battery_meter_enable =
    GPIO_DT_SPEC_GET(BATTERY_METER_NODE, power_gpios);
#endif
static bool trigger_left_click_latched;
static bool trigger_right_click_latched;
static bool analog_ready;
static uint8_t stick_margin_percent = CONFIG_IBEX_STICK_MARGIN_PERCENT;
K_MUTEX_DEFINE(analog_lock);

BUILD_ASSERT(ARRAY_SIZE(analog_channels) == ANALOG_CHANNEL_COUNT);

uint8_t analog_stick_margin_get(void)
{
	k_mutex_lock(&analog_lock, K_FOREVER);
	uint8_t percent = stick_margin_percent;
	k_mutex_unlock(&analog_lock);
	return percent;
}

int analog_stick_margin_save(const uint8_t *percent)
{
	if(percent != NULL && *percent >= 100)
	{
		return -EINVAL;
	}
	if(!IS_ENABLED(CONFIG_SETTINGS))
	{
		return -ENOTSUP;
	}

	k_mutex_lock(&analog_lock, K_FOREVER);
	int err = percent ? settings_save_one(STICK_MARGIN_KEY, percent, sizeof(*percent))
	                  : settings_delete(STICK_MARGIN_KEY);
	if(!err)
	{
		stick_margin_percent = percent ? *percent : CONFIG_IBEX_STICK_MARGIN_PERCENT;
	}
	k_mutex_unlock(&analog_lock);
	return err;
}

static void load_stick_margin(void)
{
	uint8_t saved;

	k_mutex_lock(&analog_lock, K_FOREVER);
	ssize_t len = settings_load_one(STICK_MARGIN_KEY, &saved, sizeof(saved));
	stick_margin_percent = CONFIG_IBEX_STICK_MARGIN_PERCENT;
	if(len == sizeof(saved) && saved < 100)
	{
		stick_margin_percent = saved;
	}
	else if(len != 0 && len != -ENOENT)
	{
		LOG_WRN("Ignoring unreadable or invalid stick margin (length %d)", (int)len);
	}
	k_mutex_unlock(&analog_lock);
}

static int16_t scale_stick_axis(int32_t sample, uint16_t min, uint16_t max, uint16_t center_min,
                                uint16_t center_max, int32_t travel_percent)
{
	/* Steam's input test checks for the exact stock stick endpoints, -32767 and 32767. */
	if(min == 0 && max == 0)
	{
		return CLAMP((sample - STICK_CENTER_MV) * 20, -INT16_MAX, INT16_MAX);
	}

	if(sample < center_min)
	{
		int32_t denom = center_min - min;

		if(denom <= 0)
		{
			return 0;
		}
		denom = MAX((denom * travel_percent) / 100, 1);
		int64_t val = ((int64_t)(sample - center_min) * INT16_MAX) / denom;

		return CLAMP(val, -INT16_MAX, 0);
	}
	else if(sample > center_max)
	{
		int32_t denom = max - center_max;

		if(denom <= 0)
		{
			return 0;
		}
		denom = MAX((denom * travel_percent) / 100, 1);
		int64_t val = ((int64_t)(sample - center_max) * INT16_MAX) / denom;

		return CLAMP(val, 0, INT16_MAX);
	}
	else
	{
		return 0;
	}
}

static int16_t trigger_to_report(int32_t sample, const struct trigger_calibration *cal)
{
	if(!calibration_trigger_valid(cal))
	{
		return CLAMP((sample * INT16_MAX) / TRIGGER_FULL_SCALE_MV, 0, INT16_MAX);
	}

	int32_t low = MIN(cal->pressed, cal->idle);
	int32_t high = MAX(cal->pressed, cal->idle);

	if(cal->inverted)
	{
		low = (low * 100 + (100 - TRIGGER_ENDPOINT_TRIM_PERCENT) - 1) /
		      (100 - TRIGGER_ENDPOINT_TRIM_PERCENT);
	}
	else
	{
		high = (high * (100 - TRIGGER_ENDPOINT_TRIM_PERCENT)) / 100;
	}

	int32_t full_range = high - low;
	if(full_range <= 0)
	{
		return 0;
	}

	int32_t margin = (full_range * TRIGGER_RANGE_MARGIN_PERCENT) / 100;
	int32_t active_low = low + margin;
	int32_t active_high = high - margin;
	int32_t active_range = active_high - active_low;

	if(active_range <= 0)
	{
		return 0;
	}

	int64_t normalized = ((int64_t)(sample - active_low) * INT16_MAX) / active_range;

	if(cal->inverted)
	{
		normalized = INT16_MAX - normalized;
	}

	return CLAMP(normalized, 0, INT16_MAX);
}

static bool trigger_click_active(int16_t value, bool *latched)
{
	int16_t threshold_percent = 90;

	(void)ibex_setting_get(TRIGGER_CLICK_THRESHOLD_SETTING, &threshold_percent);
	threshold_percent = CLAMP(threshold_percent, 0, 100);

	int16_t release_percent = MAX(threshold_percent - TRIGGER_CLICK_RELEASE_HYSTERESIS_PERCENT, 0);
	int32_t press_threshold = ((int32_t)INT16_MAX * threshold_percent) / 100;
	int32_t release_threshold = ((int32_t)INT16_MAX * release_percent) / 100;

	if(*latched)
	{
		*latched = value >= release_threshold;
	}
	else
	{
		*latched = value >= press_threshold;
	}

	return *latched;
}

int analog_init(void)
{
	int err;

	if(IS_ENABLED(CONFIG_SETTINGS))
	{
		load_stick_margin();
	}
	if(!adc_is_ready_dt(&analog_channels[0]))
	{
		LOG_ERR("Ibex SAADC is not ready");
		return -ENODEV;
	}
	if(!gpio_is_ready_dt(&analog_enable))
	{
		LOG_ERR("Ibex analog enable GPIO is not ready");
		return -ENODEV;
	}
#if CONFIG_IBEX_BATTERY
	if(!adc_is_ready_dt(&battery_meter.port))
	{
		LOG_ERR("Ibex battery-meter SAADC is not ready");
		return -ENODEV;
	}
	if(!gpio_is_ready_dt(&battery_meter_enable))
	{
		LOG_ERR("Ibex battery-meter power GPIO is not ready");
		return -ENODEV;
	}
#endif

	err = gpio_pin_configure_dt(&analog_enable, GPIO_OUTPUT_INACTIVE);
	if(err)
	{
		LOG_ERR("analog enable GPIO setup failed: %d", err);
		return err;
	}

	for(size_t i = 0; i < ARRAY_SIZE(analog_channels); ++i)
	{
		err = adc_channel_setup_dt(&analog_channels[i]);
		if(err)
		{
			LOG_ERR("SAADC channel %u setup failed: %d", i, err);
			return err;
		}
	}

	err = adc_channel_setup_dt(&puck_pilot);
	if(err)
	{
		LOG_ERR("puck pilot SAADC channel setup failed: %d", err);
		return err;
	}

#if CONFIG_IBEX_BATTERY
	err = adc_channel_setup_dt(&battery_meter.port);
	if(err)
	{
		LOG_ERR("battery-meter SAADC channel setup failed: %d", err);
		return err;
	}
	err = gpio_pin_configure_dt(&battery_meter_enable, GPIO_OUTPUT_INACTIVE);
	if(err)
	{
		LOG_ERR("battery-meter power GPIO setup failed: %d", err);
		return err;
	}
#endif

	if(!calibration_trigger_loaded(CALIBRATION_LEFT) ||
	   !calibration_trigger_loaded(CALIBRATION_RIGHT) ||
	   !calibration_stick_loaded(CALIBRATION_LEFT) ||
	   !calibration_stick_loaded(CALIBRATION_RIGHT))
	{
		LOG_WRN("Using raw analog fallback for missing calibration: trg_l=%u trg_r=%u joy_l=%u "
		        "joy_r=%u",
		        calibration_trigger_loaded(CALIBRATION_LEFT),
		        calibration_trigger_loaded(CALIBRATION_RIGHT),
		        calibration_stick_loaded(CALIBRATION_LEFT),
		        calibration_stick_loaded(CALIBRATION_RIGHT));
	}
	analog_ready = true;
	return 0;
}

static int analog_inputs_take(void)
{
	int err;

	k_mutex_lock(&analog_lock, K_FOREVER);
	err = gpio_pin_set_dt(&analog_enable, 1);
	if(err)
	{
		k_mutex_unlock(&analog_lock);
		return err;
	}
	k_usleep(ANALOG_POWER_SETTLE_US);
	return 0;
}

static int analog_inputs_put(void)
{
	int err;

	__ASSERT_NO_MSG(analog_lock.owner == k_current_get());

	err = gpio_pin_set_dt(&analog_enable, 0);
	k_mutex_unlock(&analog_lock);
	return err;
}

int analog_puck_pilot_present(bool *present)
{
	int16_t raw;
	const struct adc_sequence sequence = {
		.channels = BIT(puck_pilot.channel_id),
		.buffer = &raw,
		.buffer_size = sizeof(raw),
		.resolution = puck_pilot.resolution,
	};
	int present_samples = 0;

	if(present == NULL)
	{
		return -EINVAL;
	}
	*present = false;

	if(!analog_ready)
	{
		return -ENODEV;
	}

	for(int i = 0; i < PUCK_PILOT_SAMPLE_COUNT; ++i)
	{
		int32_t mv;
		int err;

		if(i != 0)
		{
			k_msleep(PUCK_PILOT_SAMPLE_INTERVAL_MS);
		}
		k_mutex_lock(&analog_lock, K_FOREVER);
		err = adc_read_dt(&puck_pilot, &sequence);
		k_mutex_unlock(&analog_lock);
		if(err)
		{
			return err;
		}

		mv = raw;
		err = adc_raw_to_millivolts_dt(&puck_pilot, &mv);
		if(err)
		{
			return err;
		}
		present_samples += IN_RANGE(mv, PUCK_PILOT_PRESENT_MIN_MV, PUCK_PILOT_PRESENT_MAX_MV);
	}

	*present = present_samples > PUCK_PILOT_SAMPLE_COUNT / 2;
	return 0;
}

int analog_battery_voltage_samples_mv(uint16_t *samples, size_t sample_count)
{
#if CONFIG_IBEX_BATTERY
	int16_t raw[BATTERY_METER_MAX_SAMPLES];
	struct adc_sequence_options options;
	struct adc_sequence sequence;
	int disable_err;
	int err;

	if(samples == NULL || sample_count == 0U)
	{
		return -EINVAL;
	}
	if(sample_count > ARRAY_SIZE(raw))
	{
		return -E2BIG;
	}
	if(!analog_ready)
	{
		return -ENODEV;
	}

	options = (struct adc_sequence_options){
		.extra_samplings = sample_count - 1U,
	};
	sequence = (struct adc_sequence){
		.options = &options,
		.channels = BIT(battery_meter.port.channel_id),
		.buffer = raw,
		.buffer_size = sample_count * sizeof(raw[0]),
		.resolution = battery_meter.port.resolution,
	};

	err = gpio_pin_set_dt(&battery_meter_enable, 1);
	if(err)
	{
		return err;
	}
	/* The divider can settle while the regular input path continues using the SAADC. */
	k_usleep(BATTERY_METER_POWER_SETTLE_US);

	k_mutex_lock(&analog_lock, K_FOREVER);
	err = adc_read(battery_meter.port.dev, &sequence);
	k_mutex_unlock(&analog_lock);

	disable_err = gpio_pin_set_dt(&battery_meter_enable, 0);
	if(err || disable_err)
	{
		return err ? err : disable_err;
	}

	for(size_t i = 0; i < sample_count; ++i)
	{
		int32_t adc_uv;
		int64_t battery_uv;

		adc_uv = raw[i];
		err = adc_raw_to_microvolts_dt(&battery_meter.port, &adc_uv);
		if(err)
		{
			return err;
		}
		battery_uv = adc_uv;
		err = voltage_divider_scale64_dt(&battery_meter, &battery_uv);
		if(err)
		{
			return err;
		}
		samples[i] = CLAMP(battery_uv / 1000, 0, UINT16_MAX);
	}

	return 0;
#else
	ARG_UNUSED(samples);
	ARG_UNUSED(sample_count);

	return -ENODEV;
#endif
}

static int scan_report(struct controller_report *report)
{
	int16_t samples[ANALOG_CHANNEL_COUNT * ANALOG_SAMPLE_COUNT];
	int32_t averaged[ANALOG_CHANNEL_COUNT] = { 0 };
	struct adc_sequence_options options = {
		.extra_samplings = ANALOG_SAMPLE_COUNT - 1,
	};
	struct adc_sequence sequence = {
		.options = &options,
		.channels = BIT_MASK(ANALOG_CHANNEL_COUNT),
		.buffer = samples,
		.buffer_size = sizeof(samples),
		.resolution = 12,
	};
	int err;

	err = adc_read(analog_channels[0].dev, &sequence);
	if(err)
	{
		return err;
	}

	for(size_t sample = 0; sample < ANALOG_SAMPLE_COUNT; ++sample)
	{
		for(size_t channel = 0; channel < ANALOG_CHANNEL_COUNT; ++channel)
		{
			averaged[channel] += samples[sample * ANALOG_CHANNEL_COUNT + channel];
		}
	}
	for(size_t channel = 0; channel < ANALOG_CHANNEL_COUNT; ++channel)
	{
		averaged[channel] /= ANALOG_SAMPLE_COUNT;
		err = adc_raw_to_millivolts_dt(&analog_channels[channel], &averaged[channel]);
		if(err)
		{
			LOG_WRN("SAADC channel %zu raw-to-mV conversion failed: %d", channel, err);
			return err;
		}
	}

	struct analog_calibration_snapshot calibration;
	int32_t travel_percent = 100 - stick_margin_percent;

	calibration_analog_snapshot(&calibration);

	report->stick_left_x = scale_stick_axis(
	    averaged[ANALOG_STICK_LEFT_X], calibration.stick_left.x_min, calibration.stick_left.x_max,
	    calibration.stick_left.x_center_min, calibration.stick_left.x_center_max, travel_percent);
	report->stick_left_y = scale_stick_axis(
	    averaged[ANALOG_STICK_LEFT_Y], calibration.stick_left.y_min, calibration.stick_left.y_max,
	    calibration.stick_left.y_center_min, calibration.stick_left.y_center_max, travel_percent);
	report->stick_right_x =
	    scale_stick_axis(averaged[ANALOG_STICK_RIGHT_X], calibration.stick_right.x_min,
	                     calibration.stick_right.x_max, calibration.stick_right.x_center_min,
	                     calibration.stick_right.x_center_max, travel_percent);
	report->stick_right_y =
	    scale_stick_axis(averaged[ANALOG_STICK_RIGHT_Y], calibration.stick_right.y_min,
	                     calibration.stick_right.y_max, calibration.stick_right.y_center_min,
	                     calibration.stick_right.y_center_max, travel_percent);
	report->trigger_left =
	    trigger_to_report(averaged[ANALOG_TRIGGER_LEFT], &calibration.trigger_left);
	report->trigger_right =
	    trigger_to_report(averaged[ANALOG_TRIGGER_RIGHT], &calibration.trigger_right);
	if(trigger_click_active(report->trigger_left, &trigger_left_click_latched))
	{
		report->buttons |= BIT(CONTROLLER_BUTTON_LEFT_TRIGGER_CLICK);
	}
	if(trigger_click_active(report->trigger_right, &trigger_right_click_latched))
	{
		report->buttons |= BIT(CONTROLLER_BUTTON_RIGHT_TRIGGER_CLICK);
	}

	return 0;
}

int analog_read_report(struct controller_report *report)
{
	if(!analog_ready)
	{
		return -ENODEV;
	}
	int err = analog_inputs_take();
	if(err)
	{
		return err;
	}
	err = scan_report(report);
	int disable_err = analog_inputs_put();
	return err ? err : disable_err;
}
