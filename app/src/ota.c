/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#if CONFIG_UDC_NRF
#include <zephyr/drivers/usb/udc_nrf.h>
#endif
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#if OTA_TARGET_MICROBIT
#include <hal/nrf_gpio.h>
#endif

#include "battery.h"
#include "controller.h"
#include "lizard.h"
#include "ota.h"
#include "power.h"
#include "rgbw_led.h"
#include "valve_settings.h"

LOG_MODULE_REGISTER(ota);

BUILD_ASSERT(sizeof(struct ota_handoff) == OTA_RAM_HANDOFF_WORDS * sizeof(uint32_t),
             "the stackless OTA trampoline copies one handoff word per saved register");
BUILD_ASSERT(sizeof(struct ota_handoff) <= OTA_RAM_HANDOFF_CAPACITY,
             "OTA handoff does not fit its SRAM mailbox");

enum
{
	OTA_HANDOFF_DELAY_MS = 250,
	OTA_HANDOFF_TIMEOUT_MS = 1000,
	OTA_HANDOFF_RETRY_MS = 10,
	OTA_CONFIRM_HOLD_MS = 2000,
	OTA_CONFIRM_TIMEOUT_MS = 60000,
	OTA_ESB_ARM_TIMEOUT_MS = 120000,
	OTA_ESB_ERROR_REPLY_MS = 6000,
	OTA_MINIMUM_BATTERY_MV = 3500,
#if OTA_TARGET_MICROBIT
	OTA_CONFIRM_BUTTONS = BIT(CONTROLLER_BUTTON_A) | BIT(CONTROLLER_BUTTON_B),
#else
	OTA_CONFIRM_BUTTONS = BIT(CONTROLLER_BUTTON_VIEW) | BIT(CONTROLLER_BUTTON_MENU),
#endif
};

enum confirmation_state
{
	CONFIRMATION_WAIT_RELEASE,
	CONFIRMATION_WAIT_PRESS,
	CONFIRMATION_HOLDING,
	CONFIRMATION_COMPLETE,
};

extern const uint8_t ota_ram_blob_start[];
extern const uint8_t ota_ram_blob_end[];
void copy_and_jump_to_updater(const uint8_t *source, uint32_t size,
                              const struct ota_handoff *handoff_pointer) __attribute__((noreturn));

static struct ota_handoff handoff;
static K_MUTEX_DEFINE(ota_mutex);
static struct ota_exchange exchanges[OTA_TRANSPORT_ESB + 1];
static atomic_t confirming;
static atomic_t suppress_confirm_buttons;
static uint32_t prepared_at;
static uint32_t prepared_session;
static uint32_t confirmation_started_at;
static uint32_t handoff_started_at;
static uint16_t handoff_poll_sequence;
static bool prepared;
static bool authorized;
static bool entering;
static enum ota_status handoff_error;
static enum confirmation_state confirmation_state;
#if CONFIG_IBEX_RGBW_LED
static struct rgbw_color saved_led;
#endif

static void enter_work_handler(struct k_work *work);
static void authorization_timeout_handler(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(enter_work, enter_work_handler);
static K_WORK_DELAYABLE_DEFINE(authorization_timeout_work, authorization_timeout_handler);
#if OTA_SUPPORT_USB
static int64_t esb_arm_deadline;
static void esb_arm_timeout_handler(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(esb_arm_timeout_work, esb_arm_timeout_handler);
#endif

#if OTA_TARGET_MICROBIT
static void ota_microbit_indicator(uint32_t columns)
{
	static const uint32_t rows[] = {
		NRF_GPIO_PIN_MAP(0, 21), NRF_GPIO_PIN_MAP(0, 22), NRF_GPIO_PIN_MAP(0, 15),
		NRF_GPIO_PIN_MAP(0, 24), NRF_GPIO_PIN_MAP(0, 19),
	};
	static const uint32_t column_pins[] = {
		NRF_GPIO_PIN_MAP(0, 28), NRF_GPIO_PIN_MAP(0, 11), NRF_GPIO_PIN_MAP(0, 31),
		NRF_GPIO_PIN_MAP(1, 5),  NRF_GPIO_PIN_MAP(0, 30),
	};

	for(size_t i = 0; i < ARRAY_SIZE(rows); ++i)
	{
		nrf_gpio_pin_clear(rows[i]);
		nrf_gpio_cfg_output(rows[i]);
	}
	for(size_t i = 0; i < ARRAY_SIZE(column_pins); ++i)
	{
		nrf_gpio_pin_set(column_pins[i]);
		nrf_gpio_cfg_output(column_pins[i]);
		if((columns & BIT(i)) != 0u)
		{
			nrf_gpio_pin_clear(column_pins[i]);
		}
	}
	if(columns != 0u)
	{
		nrf_gpio_pin_set(rows[2]);
	}
}
#endif

static void ota_led_restore(void)
{
#if CONFIG_IBEX_RGBW_LED
	rgbw_led_set(saved_led);
#elif OTA_TARGET_MICROBIT
	ota_microbit_indicator(0);
#endif
}

static void ota_led_waiting(void)
{
#if CONFIG_IBEX_RGBW_LED
	rgbw_led_set((struct rgbw_color){ 24, 8, 0, 0 });
#elif OTA_TARGET_MICROBIT
	ota_microbit_indicator(BIT(1) | BIT(3));
#endif
}

static void ota_led_authorized(void)
{
#if CONFIG_IBEX_RGBW_LED
	rgbw_led_set((struct rgbw_color){ 0, 24, 0, 0 });
#elif OTA_TARGET_MICROBIT
	ota_microbit_indicator(BIT_MASK(5));
#endif
}

#if OTA_SUPPORT_USB
static void expire_esb_arm_after(uint32_t delay_ms)
{
	if(transport_usb_ota_radio_armed())
	{
		esb_arm_deadline = k_uptime_get() + delay_ms;
		(void)k_work_reschedule(&esb_arm_timeout_work, K_MSEC(delay_ms));
	}
}
#endif

static void authorization_clear(void)
{
#if OTA_SUPPORT_USB
	if(prepared && handoff.transport == OTA_TRANSPORT_ESB)
	{
		/* Tear down the radio from work context, outside the ESB callback. */
		expire_esb_arm_after(entering ? OTA_ESB_ERROR_REPLY_MS : 0);
	}
#endif
	prepared = false;
	authorized = false;
	atomic_clear(&confirming);
	confirmation_started_at = 0;
	confirmation_state = CONFIRMATION_WAIT_RELEASE;
	ota_led_restore();
	hardware_signal_input_changed();
}

static void cancel_handoff(enum ota_status status)
{
	handoff_error = status;
	lizard_set_ota_handoff(false);
	authorization_clear();
	entering = false;
}

#if OTA_SUPPORT_USB
static void esb_arm_timeout_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	k_mutex_lock(&ota_mutex, K_FOREVER);
	if(transport_usb_ota_radio_armed())
	{
		int64_t remaining = esb_arm_deadline - k_uptime_get();
		if(remaining > 0)
		{
			(void)k_work_reschedule(&esb_arm_timeout_work, K_MSEC(remaining));
		}
		else
		{
			(void)transport_usb_set_ota_radio(false);
		}
	}
	k_mutex_unlock(&ota_mutex);
}
#endif

static enum ota_transport link_transport(enum valve_feature_link link)
{
	switch(link)
	{
		case VALVE_FEATURE_LINK_USB:
#if OTA_SUPPORT_USB
			return OTA_TRANSPORT_USB;
#else
			return OTA_TRANSPORT_NONE;
#endif
		case VALVE_FEATURE_LINK_ESB:
			return OTA_TRANSPORT_ESB;
		default:
			return OTA_TRANSPORT_NONE;
	}
}

static bool link_ready(enum ota_transport transport)
{
	switch(transport)
	{
		case OTA_TRANSPORT_USB:
#if OTA_SUPPORT_USB
			return transport_usb_configured();
#else
			return false;
#endif
		case OTA_TRANSPORT_ESB:
			return IS_ENABLED(CONFIG_IBEX_ESB) && transport_esb_connected();
		default:
			return false;
	}
}

static uint32_t link_session(enum ota_transport transport)
{
#if OTA_SUPPORT_USB
	if(transport == OTA_TRANSPORT_USB)
	{
		return transport_usb_ota_session();
	}
#endif
	return transport_esb_ota_session();
}

static void expire_authorization(void)
{
	if(prepared &&
	   !entering &&
	   (!link_ready(handoff.transport) ||
	    prepared_session != link_session(handoff.transport) ||
	    k_uptime_get_32() - prepared_at >= OTA_CONFIRM_TIMEOUT_MS))
	{
		exchanges[handoff.transport].length = 0;
		authorization_clear();
	}
}

static void authorization_timeout_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	k_mutex_lock(&ota_mutex, K_FOREVER);
	expire_authorization();
	k_mutex_unlock(&ota_mutex);
}

static ssize_t build_response(uint8_t command, uint16_t sequence, uint8_t status,
                              uint8_t response[static OTA_RESPONSE_SIZE], size_t response_capacity)
{
	memset(response, 0, response_capacity);
	response[0] = OTA_FEATURE_OPCODE;
	response[1] = OTA_RESPONSE_SIZE - 2u;
	response[2] = command;
	ota_put_le16(sequence, &response[3]);
	response[5] = status;
	response[6] = OTA_PHASE_APPLICATION;
	ota_put_le16(OTA_INVALID_PAGE, &response[7]);
	ota_put_le16(0, &response[9]);
	ota_put_le16(handoff.image_size == 0u
	                 ? 0u
	                 : (uint16_t)((handoff.image_size + OTA_PAGE_SIZE - 1u) / OTA_PAGE_SIZE),
	             &response[11]);
	response[13] = 0;
	ota_put_le32(OTA_APP_BASE, &response[14]);
	ota_put_le32(OTA_APP_CAPACITY, &response[18]);
	return OTA_RESPONSE_SIZE;
}

static bool esb_confirmation_active(void)
{
	return prepared && handoff.transport == OTA_TRANSPORT_ESB;
}

uint32_t ota_filter_buttons(uint32_t buttons)
{
	return atomic_get(&suppress_confirm_buttons) ? (buttons & ~OTA_CONFIRM_BUTTONS) : buttons;
}

uint32_t ota_sample_buttons(uint32_t buttons)
{
	if(!atomic_get(&confirming) && !atomic_get(&suppress_confirm_buttons))
	{
		return buttons;
	}
	uint32_t confirm_buttons = buttons & OTA_CONFIRM_BUTTONS;
	k_mutex_lock(&ota_mutex, K_FOREVER);
	expire_authorization();
	if(atomic_get(&confirming))
	{
		switch(confirmation_state)
		{
			case CONFIRMATION_WAIT_RELEASE:
				if(confirm_buttons == 0u)
				{
					confirmation_state = CONFIRMATION_WAIT_PRESS;
				}
				break;
			case CONFIRMATION_WAIT_PRESS:
				if(confirm_buttons == OTA_CONFIRM_BUTTONS)
				{
					confirmation_started_at = k_uptime_get_32();
					confirmation_state = CONFIRMATION_HOLDING;
				}
				break;
			case CONFIRMATION_HOLDING:
				if(confirm_buttons != OTA_CONFIRM_BUTTONS)
				{
					confirmation_state = CONFIRMATION_WAIT_PRESS;
				}
				else if(k_uptime_get_32() - confirmation_started_at >= OTA_CONFIRM_HOLD_MS)
				{
					confirmation_state = CONFIRMATION_COMPLETE;
					atomic_clear(&confirming);
				}
				break;
			case CONFIRMATION_COMPLETE:
				break;
		}
	}
	bool suppress = atomic_get(&suppress_confirm_buttons) != 0;
	if(suppress && !esb_confirmation_active() && confirm_buttons == 0u)
	{
		atomic_clear(&suppress_confirm_buttons);
		suppress = false;
	}
	k_mutex_unlock(&ota_mutex);
	return suppress ? (buttons & ~OTA_CONFIRM_BUTTONS) : buttons;
}

static uint8_t prepare_handoff(enum ota_transport transport, const uint8_t *request, size_t length)
{
	uint32_t image_size;

	if(length != 11u)
	{
		return OTA_STATUS_BAD_LENGTH;
	}
	if(entering || (prepared && handoff.transport != (uint32_t)transport))
	{
		return OTA_STATUS_BAD_STATE;
	}
	if(!link_ready(transport))
	{
		return OTA_STATUS_BAD_TRANSPORT;
	}
	image_size = ota_get_le32(&request[3]);
	if(image_size < 8u || image_size > OTA_APP_CAPACITY || (image_size & 3u) != 0u)
	{
		return OTA_STATUS_BAD_IMAGE;
	}

#if CONFIG_IBEX_RGBW_LED
	if(!prepared)
	{
		saved_led = rgbw_led_get();
	}
#endif
	memset(&handoff, 0, sizeof(handoff));
	handoff.magic = OTA_HANDOFF_MAGIC;
	handoff.protocol_version = OTA_PROTOCOL_VERSION;
	handoff.image_size = image_size;
	handoff.image_crc32 = ota_get_le32(&request[7]);
	handoff.transport = transport;
	prepared = true;
	authorized = false;
	prepared_at = k_uptime_get_32();
	prepared_session = link_session(transport);
	confirmation_started_at = 0;
	if(transport == OTA_TRANSPORT_USB)
	{
		confirmation_state = CONFIRMATION_COMPLETE;
		atomic_clear(&confirming);
	}
	else
	{
#if OTA_SUPPORT_USB
		expire_esb_arm_after(OTA_ESB_ARM_TIMEOUT_MS);
#endif
		confirmation_state = CONFIRMATION_WAIT_RELEASE;
		atomic_set(&confirming, 1);
		atomic_set(&suppress_confirm_buttons, 1);
		hardware_signal_input_changed();
		ota_led_waiting();
	}
	handoff_error = OTA_STATUS_OK;
	(void)k_work_reschedule(&authorization_timeout_work, K_MSEC(OTA_CONFIRM_TIMEOUT_MS));
	return OTA_STATUS_OK;
}

static uint8_t authorize_handoff(enum ota_transport transport, size_t length)
{
	struct controller_battery_report battery;

	if(length != 3u)
	{
		return OTA_STATUS_BAD_LENGTH;
	}
	if(!prepared || entering || handoff.transport != (uint32_t)transport || !link_ready(transport))
	{
		return OTA_STATUS_BAD_STATE;
	}
	if(confirmation_state != CONFIRMATION_COMPLETE)
	{
		return OTA_STATUS_NOT_AUTHORIZED;
	}
	if(IS_ENABLED(CONFIG_BOARD_STEAM_CONTROLLER_IBEX) &&
	   !power_usb_vbus_present() &&
	   (battery_get_status(&battery) != 0 || battery.battery_mv < OTA_MINIMUM_BATTERY_MV))
	{
		return OTA_STATUS_POWER;
	}

	authorized = true;
	ota_led_authorized();
	return OTA_STATUS_OK;
}

static uint8_t schedule_handoff(enum ota_transport transport, const uint8_t *request, size_t length)
{
#if OTA_SUPPORT_USB
	int err;
#endif

	if(length != 7u || ota_get_le32(&request[3]) != OTA_ENTER_TOKEN)
	{
		return OTA_STATUS_BAD_LENGTH;
	}
	if(!prepared || !authorized || entering || handoff.transport != (uint32_t)transport)
	{
		return OTA_STATUS_BAD_STATE;
	}
	if(!link_ready(transport))
	{
		return OTA_STATUS_BAD_TRANSPORT;
	}

	entering = true;
	handoff_poll_sequence = ota_get_le16(&request[1]) + 1u;
	lizard_set_ota_handoff(true);
#if OTA_SUPPORT_USB
	if(transport == OTA_TRANSPORT_USB)
	{
		err = transport_usb_release_inputs();
		if(err)
		{
			cancel_handoff(OTA_STATUS_INTERNAL);
			return OTA_STATUS_INTERNAL;
		}
	}
#endif
	handoff_started_at = k_uptime_get_32();
	(void)k_work_cancel_delayable(&authorization_timeout_work);
	handoff_error = OTA_STATUS_OK;
	(void)k_work_reschedule(&enter_work, K_MSEC(OTA_HANDOFF_DELAY_MS));
	return OTA_STATUS_OK;
}

static uint8_t command_esb_arm(enum ota_transport transport, const uint8_t *request, size_t length)
{
#if OTA_SUPPORT_USB
	int err;

	if(length != 7u || ota_get_le32(&request[3]) != OTA_ENTER_TOKEN)
	{
		return OTA_STATUS_BAD_LENGTH;
	}
	if(transport != OTA_TRANSPORT_USB || !IS_ENABLED(CONFIG_IBEX_ESB))
	{
		return OTA_STATUS_BAD_TRANSPORT;
	}
	if(request[0] == OTA_CMD_ESB_DISARM)
	{
		if(transport_usb_ota_radio_armed() && prepared && handoff.transport == OTA_TRANSPORT_ESB)
		{
			(void)k_work_cancel_delayable(&enter_work);
			cancel_handoff(OTA_STATUS_BAD_STATE);
		}
		expire_esb_arm_after(0);
		return OTA_STATUS_OK;
	}
	if(radio_personality_get() != RADIO_PERSONALITY_ESB)
	{
		return OTA_STATUS_BAD_TRANSPORT;
	}
	err = transport_usb_set_ota_radio(true);
	if(err != 0)
	{
		return OTA_STATUS_INTERNAL;
	}
	expire_esb_arm_after(OTA_ESB_ARM_TIMEOUT_MS);
	return OTA_STATUS_OK;
#else
	ARG_UNUSED(transport);
	ARG_UNUSED(request);
	ARG_UNUSED(length);
	return OTA_STATUS_BAD_TRANSPORT;
#endif
}

static ssize_t respond_locked(enum ota_transport transport, const uint8_t *request,
                              size_t request_len, uint8_t response[static OTA_RESPONSE_SIZE],
                              size_t response_capacity)
{
	uint8_t command = request[0];
	uint16_t sequence = ota_get_le16(&request[1]);
	enum ota_status status = OTA_STATUS_OK;

	expire_authorization();
	if(transport == OTA_TRANSPORT_NONE)
	{
		return build_response(command, sequence, OTA_STATUS_BAD_TRANSPORT, response,
		                      response_capacity);
	}
	struct ota_exchange *last = &exchanges[transport];
	switch(ota_check_sequence(last, request, request_len))
	{
		case OTA_REPEAT_RESPONSE:
			memset(response, 0, response_capacity);
			memcpy(response, last->response, OTA_RESPONSE_SIZE);
			return OTA_RESPONSE_SIZE;
		case OTA_REJECT_SEQUENCE:
			return build_response(command, sequence, OTA_STATUS_BAD_SEQUENCE, response,
			                      response_capacity);
		case OTA_ACCEPT_REQUEST:
			break;
	}
	switch(command)
	{
		case OTA_CMD_HELLO:
			if(request_len != 7u)
			{
				status = OTA_STATUS_BAD_LENGTH;
			}
			else if(ota_get_le32(&request[3]) != OTA_PROTOCOL_VERSION)
			{
				status = OTA_STATUS_BAD_PROTOCOL;
			}
			else if(handoff_error != OTA_STATUS_OK &&
			        handoff.transport == (uint32_t)transport &&
			        sequence == handoff_poll_sequence &&
			        prepared_session == link_session(transport))
			{
				status = handoff_error;
			}
			break;
		case OTA_CMD_PREPARE:
			status = prepare_handoff(transport, request, request_len);
			break;
		case OTA_CMD_AUTHORIZE:
			status = authorize_handoff(transport, request_len);
			break;
		case OTA_CMD_ENTER:
			status = schedule_handoff(transport, request, request_len);
			break;
		case OTA_CMD_ESB_ARM:
		case OTA_CMD_ESB_DISARM:
			status = command_esb_arm(transport, request, request_len);
			break;
		default:
			status = OTA_STATUS_BAD_COMMAND;
			break;
	}
	build_response(command, sequence, status, response, response_capacity);
	last->length = request_len;
	memcpy(last->request, request, request_len);
	memcpy(last->response, response, OTA_RESPONSE_SIZE);
	return OTA_RESPONSE_SIZE;
}

ssize_t ota_feature_respond(enum valve_feature_link link, const uint8_t *request,
                            size_t request_len, uint8_t *response, size_t response_capacity)
{
	if(request_len < OTA_RECORD_HEADER_SIZE || request_len > OTA_RECORD_MAX)
	{
		return -EINVAL;
	}
	if(response == NULL || response_capacity < OTA_RESPONSE_SIZE)
	{
		return -ENOSPC;
	}
	/* Radio teardown can wait for the ESB event callback. Let the host retry
	 * a busy request instead of blocking that callback on the OTA worker. */
	if(k_mutex_lock(&ota_mutex, K_NO_WAIT) != 0)
	{
		return -EBUSY;
	}
	ssize_t len =
	    respond_locked(link_transport(link), request, request_len, response, response_capacity);
	k_mutex_unlock(&ota_mutex);
	return len;
}

#if CONFIG_UDC_NRF
static bool usb_handoff_ready(bool keep_usb)
{
#if OTA_SUPPORT_USB
	if(keep_usb && !transport_usb_input_idle())
	{
		return false;
	}
#endif
	/* CDC shares the UDC's DMA channel even when the update is over ESB. */
	return !NRF_USBD->ENABLE || udc_nrf_handoff_ready(keep_usb);
}
#endif

static void enter_updater(void)
{
	size_t blob_size = (size_t)(ota_ram_blob_end - ota_ram_blob_start);
	uint32_t stack_pointer;
	uint32_t entry;

	if(!entering)
	{
		return;
	}
	if(!prepared ||
	   !authorized ||
	   !link_ready(handoff.transport) ||
	   prepared_session != link_session(handoff.transport))
	{
		cancel_handoff(OTA_STATUS_BAD_TRANSPORT);
		return;
	}
	if(blob_size < 8u || blob_size > OTA_RAM_BLOB_MAX_SIZE || (blob_size & 3u) != 0u)
	{
		LOG_ERR("Invalid OTA runtime size: %u", (unsigned int)blob_size);
		cancel_handoff(OTA_STATUS_INTERNAL);
		return;
	}
	stack_pointer = ota_get_le32(&ota_ram_blob_start[0]);
	entry = ota_get_le32(&ota_ram_blob_start[4]);
	if(stack_pointer <= OTA_RAM_BASE ||
	   stack_pointer > OTA_RAM_LIMIT ||
	   (stack_pointer & 7u) != 0u ||
	   (entry & 1u) == 0u ||
	   (entry & ~1u) < OTA_RAM_BASE ||
	   (entry & ~1u) >= OTA_RAM_BASE + blob_size)
	{
		LOG_ERR("OTA RAM blob has invalid vectors: sp=0x%08x entry=0x%08x", stack_pointer, entry);
		cancel_handoff(OTA_STATUS_INTERNAL);
		return;
	}

	/* Wait for raw and mounted settings writers, then keep this exact link
	 * alive until the trampoline has taken ownership of the peripherals. */
	if(!valve_settings_ota_lock())
	{
		cancel_handoff(OTA_STATUS_SETTINGS_BUSY);
		return;
	}
	unsigned int key = irq_lock();
	if(!link_ready(handoff.transport) ||
	   prepared_session != link_session(handoff.transport) ||
	   (handoff.transport == OTA_TRANSPORT_ESB && transport_esb_ota_snapshot(&handoff) != 0))
	{
		irq_unlock(key);
		valve_settings_ota_unlock();
		cancel_handoff(OTA_STATUS_BAD_TRANSPORT);
		return;
	}
#if CONFIG_UDC_NRF
	bool keep_usb = handoff.transport == OTA_TRANSPORT_USB;
	if(!usb_handoff_ready(keep_usb))
	{
		irq_unlock(key);
		valve_settings_ota_unlock();
		if(k_uptime_get_32() - handoff_started_at < OTA_HANDOFF_TIMEOUT_MS)
		{
			(void)k_work_reschedule(&enter_work, K_MSEC(OTA_HANDOFF_RETRY_MS));
		}
		else
		{
			LOG_ERR("OTA handoff timed out waiting for USB");
			cancel_handoff(OTA_STATUS_INTERNAL);
		}
		return;
	}
#if OTA_SUPPORT_USB
	if(keep_usb)
	{
		handoff.usb_out_ep = transport_usb_ota_out_ep();
		if(handoff.usb_out_ep == 0u || handoff.usb_out_ep > 7u)
		{
			irq_unlock(key);
			valve_settings_ota_unlock();
			cancel_handoff(OTA_STATUS_BAD_TRANSPORT);
			return;
		}
	}
#endif
#endif
	handoff.checksum = ota_handoff_checksum(&handoff);
	ota_quiesce_peripherals(handoff.transport);
	copy_and_jump_to_updater(ota_ram_blob_start, (uint32_t)blob_size, &handoff);
}

static void enter_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	k_mutex_lock(&ota_mutex, K_FOREVER);
	enter_updater();
	k_mutex_unlock(&ota_mutex);
}
