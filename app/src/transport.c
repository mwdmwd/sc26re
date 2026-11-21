/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include <errno.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/toolchain.h>

#include "controller.h"

LOG_MODULE_REGISTER(transport);

static atomic_t usb_radio_mode;
static K_MUTEX_DEFINE(radio_lifecycle_mutex);

__weak bool transport_usb_attached(void)
{
	return false;
}

__weak bool transport_usb_configured(void)
{
	return false;
}

__weak void transport_ble_deactivate(void)
{
}

__weak int transport_ble_clear_bonds(uint8_t id)
{
	ARG_UNUSED(id);

	return -ENOTSUP;
}

__weak bool transport_ble_connected(void)
{
	return false;
}

__weak void transport_esb_deactivate(void)
{
}

__weak bool transport_esb_connected(void)
{
	return false;
}

__weak uint8_t transport_esb_channel(void)
{
	return 0;
}

__weak uint32_t transport_esb_host_frames_received(void)
{
	return 0;
}

__weak uint32_t transport_esb_channel_maps_received(void)
{
	return 0;
}

__weak uint32_t transport_esb_awake_frames_received(void)
{
	return 0;
}

__weak uint32_t transport_esb_polls_received(void)
{
	return 0;
}

__weak uint32_t transport_esb_replies_sent(void)
{
	return 0;
}

__weak uint32_t transport_esb_backend_end_events(void)
{
	return 0;
}

__weak uint32_t transport_esb_backend_crc_ok_events(void)
{
	return 0;
}

__weak uint32_t transport_esb_backend_crc_bad_events(void)
{
	return 0;
}

__weak uint32_t transport_esb_backend_rx_dropped_events(void)
{
	return 0;
}

__weak bool transport_esb_bond_loaded(void)
{
	return false;
}

__weak int transport_esb_get_debug(struct valve_esb_backend_debug *debug)
{
	ARG_UNUSED(debug);

	return -ENOTSUP;
}

__weak int transport_ble_send_battery_status(const struct controller_battery_report *report)
{
	ARG_UNUSED(report);

	return -ENOTSUP;
}

__weak int transport_ble_send_input_report(uint8_t report_id, const uint8_t *data, size_t len)
{
	ARG_UNUSED(report_id);
	ARG_UNUSED(data);
	ARG_UNUSED(len);

	return -ENOTSUP;
}

__weak int transport_usb_send_battery_status(const struct controller_battery_report *report)
{
	ARG_UNUSED(report);

	return -ENOTSUP;
}

__weak int transport_usb_send_input_report(uint8_t report_id, const uint8_t *data, size_t len)
{
	ARG_UNUSED(report_id);
	ARG_UNUSED(data);
	ARG_UNUSED(len);

	return -ENOTSUP;
}

__weak int transport_esb_send_battery_status(const struct controller_battery_report *report)
{
	ARG_UNUSED(report);

	return -ENOTSUP;
}

__weak int transport_esb_send_input_report(uint8_t report_id, const uint8_t *data, size_t len)
{
	ARG_UNUSED(report_id);
	ARG_UNUSED(data);
	ARG_UNUSED(len);

	return -ENOTSUP;
}

static int transport_start_radio_locked(void)
{
	int err;

	/* USB may have entered radio-off mode while transport initialization was pending. */
	if(transport_usb_attached() && !transport_usb_radio_allowed())
	{
		return 0;
	}

	if(IS_ENABLED(CONFIG_IBEX_BLE) && radio_personality_get() == RADIO_PERSONALITY_BLE)
	{
		err = transport_ble_init();
		if(err)
		{
			return err;
		}
	}

	if(IS_ENABLED(CONFIG_IBEX_ESB) && radio_personality_get() == RADIO_PERSONALITY_ESB)
	{
		err = transport_esb_init();
		if(err)
		{
			return err;
		}
	}

	return 0;
}

bool transport_usb_radio_allowed(void)
{
	return atomic_get(&usb_radio_mode) != TRANSPORT_USB_RADIO_OFF;
}

static bool transport_usb_reports_suppressed(void)
{
	return atomic_get(&usb_radio_mode) == TRANSPORT_USB_RADIO_DIAGNOSTIC;
}

static bool transport_usb_radio_mode_valid(enum transport_usb_radio_mode mode)
{
	return mode == TRANSPORT_USB_RADIO_OFF ||
	       mode == TRANSPORT_USB_RADIO_VBUS_CHARGE ||
	       mode == TRANSPORT_USB_RADIO_DIAGNOSTIC;
}

const char *transport_usb_radio_mode_name(void)
{
	enum transport_usb_radio_mode mode = atomic_get(&usb_radio_mode);

	switch(mode)
	{
		case TRANSPORT_USB_RADIO_OFF:
			return "off";
		case TRANSPORT_USB_RADIO_VBUS_CHARGE:
			return "vbus-charge";
		case TRANSPORT_USB_RADIO_DIAGNOSTIC:
			return "diagnostic";
		default:
			return "unknown";
	}
}

int transport_set_usb_radio_mode(enum transport_usb_radio_mode mode)
{
	enum transport_usb_radio_mode old_mode;
	bool was_allowed;
	int err = 0;

	if(!transport_usb_radio_mode_valid(mode))
	{
		return -EINVAL;
	}

	k_mutex_lock(&radio_lifecycle_mutex, K_FOREVER);
	if(mode == TRANSPORT_USB_RADIO_VBUS_CHARGE && transport_usb_configured())
	{
		mode = TRANSPORT_USB_RADIO_OFF;
	}

	old_mode = atomic_get(&usb_radio_mode);
	was_allowed = transport_usb_radio_allowed();

	if(old_mode == mode)
	{
		goto out;
	}

	atomic_set(&usb_radio_mode, mode);
	if(!transport_usb_attached())
	{
		goto out;
	}

	if(transport_usb_radio_allowed())
	{
		if(atomic_get(&usb_radio_mode) == TRANSPORT_USB_RADIO_DIAGNOSTIC)
		{
			LOG_WRN("USB radio diagnostic mode enabled; USB HID reports suppressed");
		}
		else if(atomic_get(&usb_radio_mode) == TRANSPORT_USB_RADIO_VBUS_CHARGE)
		{
			LOG_INF("allowing radio while charger VBUS is attached");
		}

		if(!was_allowed)
		{
			err = transport_start_radio_locked();
			if(err)
			{
				atomic_set(&usb_radio_mode, old_mode);
			}
		}
	}
	else
	{
		LOG_INF("USB radio mode disabled");
		if(was_allowed)
		{
			transport_ble_deactivate();
			transport_esb_deactivate();
		}
	}

out:
	k_mutex_unlock(&radio_lifecycle_mutex);
	return err;
}

void transport_enter_usb_mode(void)
{
	k_mutex_lock(&radio_lifecycle_mutex, K_FOREVER);

	if(atomic_get(&usb_radio_mode) == TRANSPORT_USB_RADIO_DIAGNOSTIC)
	{
		k_mutex_unlock(&radio_lifecycle_mutex);
		return;
	}

	radio_personality_cancel_pending_persist();

	if(atomic_get(&usb_radio_mode) == TRANSPORT_USB_RADIO_VBUS_CHARGE)
	{
		LOG_INF("USB configured; leaving charger VBUS radio mode");
		atomic_set(&usb_radio_mode, TRANSPORT_USB_RADIO_OFF);
	}

	transport_ble_deactivate();
	transport_esb_deactivate();
	k_mutex_unlock(&radio_lifecycle_mutex);
}

void transport_radio_deactivate(void)
{
	k_mutex_lock(&radio_lifecycle_mutex, K_FOREVER);
	transport_ble_deactivate();
	transport_esb_deactivate();
	k_mutex_unlock(&radio_lifecycle_mutex);
}

int transport_init(bool charger_radio)
{
	int err;
	k_mutex_lock(&radio_lifecycle_mutex, K_FOREVER);
	if(charger_radio &&
	   atomic_get(&usb_radio_mode) == TRANSPORT_USB_RADIO_OFF &&
	   transport_usb_attached() &&
	   !transport_usb_configured())
	{
		atomic_set(&usb_radio_mode, TRANSPORT_USB_RADIO_VBUS_CHARGE);
	}
	err = transport_start_radio_locked();
	k_mutex_unlock(&radio_lifecycle_mutex);
	return err;
}

int transport_send(const struct controller_report *report)
{
	int ble_err = -ENOTSUP;
	int usb_err = -ENOTSUP;
	int esb_err = -ENOTSUP;

	if(IS_ENABLED(CONFIG_IBEX_USB_HID))
	{
		if(!transport_usb_reports_suppressed())
		{
			usb_err = transport_usb_send(report);
			if(transport_usb_configured())
			{
				return usb_err;
			}
		}
	}

	if(IS_ENABLED(CONFIG_IBEX_BLE) && radio_personality_get() == RADIO_PERSONALITY_BLE)
	{
		ble_err = transport_ble_send(report);
	}

	if(IS_ENABLED(CONFIG_IBEX_ESB) && radio_personality_get() == RADIO_PERSONALITY_ESB)
	{
		esb_err = transport_esb_send(report);
	}

	if(usb_err == 0 || ble_err == 0 || esb_err == 0)
	{
		return 0;
	}
	if(usb_err != -ENOTSUP && usb_err != -ENOTCONN && usb_err != -EAGAIN && usb_err != -EBUSY)
	{
		return usb_err;
	}
	if(ble_err != -ENOTSUP && ble_err != -ENOTCONN && ble_err != -EAGAIN && ble_err != -EBUSY)
	{
		return ble_err;
	}
	if(esb_err != -ENOTSUP && esb_err != -ENOTCONN)
	{
		return esb_err;
	}

	return -ENOTCONN;
}

int transport_send_battery_status(const struct controller_battery_report *report)
{
	int ble_err = -ENOTSUP;
	int usb_err = -ENOTSUP;
	int esb_err = -ENOTSUP;

	if(IS_ENABLED(CONFIG_IBEX_USB_HID))
	{
		if(!transport_usb_reports_suppressed())
		{
			usb_err = transport_usb_send_battery_status(report);
			if(transport_usb_configured())
			{
				return usb_err;
			}
		}
	}

	if(IS_ENABLED(CONFIG_IBEX_BLE) && radio_personality_get() == RADIO_PERSONALITY_BLE)
	{
		ble_err = transport_ble_send_battery_status(report);
	}

	if(IS_ENABLED(CONFIG_IBEX_ESB) && radio_personality_get() == RADIO_PERSONALITY_ESB)
	{
		esb_err = transport_esb_send_battery_status(report);
	}

	if(usb_err == 0 || ble_err == 0 || esb_err == 0)
	{
		return 0;
	}
	if(usb_err != -ENOTSUP && usb_err != -ENOTCONN && usb_err != -EAGAIN && usb_err != -EBUSY)
	{
		return usb_err;
	}
	if(ble_err != -ENOTSUP && ble_err != -ENOTCONN && ble_err != -EAGAIN && ble_err != -EBUSY)
	{
		return ble_err;
	}
	if(esb_err != -ENOTSUP && esb_err != -ENOTCONN)
	{
		return esb_err;
	}

	return -ENOTCONN;
}

int transport_send_input_report(uint8_t report_id, const uint8_t *data, size_t len)
{
	int ble_err = -ENOTSUP;
	int usb_err = -ENOTSUP;
	int esb_err = -ENOTSUP;

	if(data == NULL || len == 0)
	{
		return -EINVAL;
	}

	if(IS_ENABLED(CONFIG_IBEX_USB_HID) && !transport_usb_reports_suppressed())
	{
		usb_err = transport_usb_send_input_report(report_id, data, len);
		if(transport_usb_configured())
		{
			return usb_err;
		}
	}

	if(IS_ENABLED(CONFIG_IBEX_BLE) && radio_personality_get() == RADIO_PERSONALITY_BLE)
	{
		ble_err = transport_ble_send_input_report(report_id, data, len);
	}

	if(IS_ENABLED(CONFIG_IBEX_ESB) && radio_personality_get() == RADIO_PERSONALITY_ESB)
	{
		esb_err = transport_esb_send_input_report(report_id, data, len);
	}

	if(usb_err == 0 || ble_err == 0 || esb_err == 0)
	{
		return 0;
	}
	if(usb_err != -ENOTSUP && usb_err != -ENOTCONN && usb_err != -EAGAIN && usb_err != -EBUSY)
	{
		return usb_err;
	}
	if(ble_err != -ENOTSUP && ble_err != -ENOTCONN && ble_err != -EAGAIN && ble_err != -EBUSY)
	{
		return ble_err;
	}
	if(esb_err != -ENOTSUP && esb_err != -ENOTCONN && esb_err != -EAGAIN && esb_err != -EBUSY)
	{
		return esb_err;
	}

	return -ENOTCONN;
}
