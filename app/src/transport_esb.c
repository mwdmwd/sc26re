/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include <errno.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>

#include "controller.h"
#include "esb_backend.h"
#include "haptics.h"
#include "lizard.h"
#if CONFIG_SC26RE_OTA
#include "ota.h"
#endif
#include "sdl/controller_constants.h"
#include "sdl/controller_structs.h"
#include "triton_state_report.h"
#include "valve_feature.h"
#include "valve_identity.h"
#include "valve_settings.h"

LOG_MODULE_REGISTER(transport_esb);

enum
{
	ESB_DISCOVERY_CHANNEL = 2,
	ESB_HOST_FRAME = 0xE1,
	ESB_HOST_IDLE = 0xE2,
	ESB_HOST_POLL = 0xE3,
	ESB_HOST_CHANNEL_MAP = 0xE4,
	ESB_HOST_AWAKE = 0xE7,
	ESB_CONTROLLER_INPUT = 0xF1,
	ESB_CONTROLLER_STATUS = 0xF3,
	ESB_APP_REPORT_WRITE = 0x01,
	ESB_APP_REPORT_READ = 0x03,
	ESB_APP_HAPTICS = 0x05,
	ESB_TLV_WRITE_RESULT = 0x02,
	ESB_TLV_FEATURE_RESPONSE = 0x04,
	ESB_REPORT_TLV = 0x06,
	ESB_FEATURE_REPORT_SIZE = VALVE_FEATURE_REPORT_SIZE - 1,
	ESB_REPORT_42_ID = ID_TRITON_CONTROLLER_STATE,
	ESB_REPORT_42_SIZE = 54,
	ESB_REPORT_43_ID = ID_TRITON_BATTERY_STATUS,
	ESB_REPORT_43_SIZE = 15,
	ESB_REPORT_40_ID = 0x40,
	ESB_REPORT_40_BODY_SIZE = 5,
	ESB_REPORT_41_ID = 0x41,
	ESB_REPORT_41_BODY_SIZE = 8,
	ESB_MAX_PAYLOAD_SIZE = 128,
	ESB_CHANNEL_MAP_SIZE = 4,
	ESB_CHANNEL_UNUSED = 0xff,
	ESB_RF_CHANNEL_MAX = 100,
	/* OFW stores these as 32.768 kHz ticks: */
	ESB_CHANNEL_HOLD_MS = 10,          /* 328 ticks */
	ESB_CHANNEL_SCAN_INTERVAL_MS = 13, /* 426 ticks */
	ESB_SESSION_TIMEOUT_MS = 500,      /* 16384 ticks */
	ESB_LEGACY_FEATURE_FALLBACK_MS = 50,
	ESB_BOND_CHANGE_DEFER_MS = 1,
	/* OFW's ibex_esb_input_report_msgq has five pointer entries. Keeping the
	 * same bound also keeps one F1 below the puck's eight-buffer HID IN pool. */
	ESB_INPUT_REPORT_QUEUE_DEPTH = 5,
	ESB_INPUT_REPORT_MAX_BODY_SIZE = ESB_REPORT_43_SIZE - 1,
};

struct esb_input_report_entry
{
	uint8_t id;
	uint8_t len;
	uint8_t data[ESB_INPUT_REPORT_MAX_BODY_SIZE];
};

enum esb_pending_session_state
{
	ESB_PENDING_SESSION_IDLE,
	ESB_PENDING_SESSION_QUEUED,
	ESB_PENDING_SESSION_APPLYING,
};

struct esb_pending_session
{
	uint8_t channel;
	uint8_t base[4];
	uint8_t prefix;
	enum esb_pending_session_state state;
};

static const uint8_t discovery_base[] = { 'i', 'b', 'e', 'x' };
static const uint8_t discovery_prefix[] = { 0x10 };
static struct valve_esb_payload latest_input_42;
static struct esb_input_report_entry input_report_queue[ESB_INPUT_REPORT_QUEUE_DEPTH];
static struct valve_esb_payload rx_payload;
static struct k_spinlock latest_input_lock;
static uint8_t pending_feature_response[ESB_FEATURE_REPORT_SIZE];
static size_t pending_feature_response_len;
static uint8_t esb_feature_response[ESB_FEATURE_REPORT_SIZE];
static uint8_t last_feature_response[ESB_FEATURE_REPORT_SIZE];
static size_t last_feature_response_len;
static int32_t pending_write_result;
static bool pending_write_result_valid;
static uint32_t pending_feature_generation;
static uint32_t pending_write_generation;
static uint32_t last_feature_generation;
static uint32_t legacy_feature_fallback_generation;
static uint8_t report_sequence;
static uint8_t input_report_queue_head;
static uint8_t input_report_queue_count;
static uint32_t input_report_queue_generation;
static bool latest_input_valid;
static bool legacy_feature_fallback_pending;
static struct k_spinlock pending_session_lock;
static struct esb_pending_session pending_session;
static uint8_t current_channel = ESB_DISCOVERY_CHANNEL;
static uint8_t channel_map[ESB_CHANNEL_MAP_SIZE] = {
	ESB_DISCOVERY_CHANNEL,
	ESB_CHANNEL_UNUSED,
	ESB_CHANNEL_UNUSED,
	ESB_CHANNEL_UNUSED,
};
static struct k_spinlock channel_map_lock;
static uint8_t channel_map_index;
static uint8_t pending_map_channel = ESB_CHANNEL_UNUSED;
static uint32_t pending_map_generation;
static atomic_t last_host_rx_ms;
static atomic_t session_generation;
static atomic_t session_connected;
static atomic_t bond_change_pending;
static atomic_t esb_started;
static uint32_t host_frames_received;
static uint32_t channel_maps_received;
static uint32_t awake_frames_received;
static uint32_t polls_received;
static uint32_t replies_sent;
static struct k_spinlock pairing_bond_lock;
static uint8_t pairing_bond[VALVE_ESB_BOND_SIZE];
static uint8_t pairing_bond_slot = UINT8_MAX;
static bool pairing_bond_valid;

enum
{
	ESB_BOND_PREFIX_SIZE = 20,
	ESB_BOND_SERIAL_OFFSET = 8,
	ESB_BOND_SERIAL_STORED_SIZE = ESB_BOND_PREFIX_SIZE - ESB_BOND_SERIAL_OFFSET,
};
static uint8_t rejected_host_frame_logs_remaining = 8;
static uint8_t unknown_host_opcode_logs_remaining = 8;

static void queue_latest_input(void);
static void feature_response_fallback_work_handler(struct k_work *work);
static void bond_change_work_handler(struct k_work *work);
static void channel_scan_work_handler(struct k_work *work);
static void channel_map_work_handler(struct k_work *work);

static K_WORK_DELAYABLE_DEFINE(feature_response_fallback_work,
                               feature_response_fallback_work_handler);
static K_WORK_DELAYABLE_DEFINE(bond_change_work, bond_change_work_handler);
static K_WORK_DELAYABLE_DEFINE(channel_scan_work, channel_scan_work_handler);
static K_WORK_DEFINE(channel_map_work, channel_map_work_handler);

static bool pending_session_busy(void)
{
	k_spinlock_key_t key;
	bool busy;

	key = k_spin_lock(&pending_session_lock);
	busy = pending_session.state != ESB_PENDING_SESSION_IDLE;
	k_spin_unlock(&pending_session_lock, key);
	return busy;
}

static bool pending_session_queue(const struct valve_esb_payload *payload)
{
	k_spinlock_key_t key;
	bool queued = false;

	key = k_spin_lock(&pending_session_lock);
	if(pending_session.state == ESB_PENDING_SESSION_IDLE)
	{
		pending_session.channel = payload->data[9];
		memcpy(pending_session.base, &payload->data[13], sizeof(pending_session.base));
		pending_session.prefix = payload->data[17];
		pending_session.state = ESB_PENDING_SESSION_QUEUED;
		queued = true;
	}
	k_spin_unlock(&pending_session_lock, key);
	return queued;
}

static bool pending_session_take(struct esb_pending_session *session)
{
	k_spinlock_key_t key;
	bool taken = false;

	key = k_spin_lock(&pending_session_lock);
	if(pending_session.state == ESB_PENDING_SESSION_QUEUED)
	{
		*session = pending_session;
		pending_session.state = ESB_PENDING_SESSION_APPLYING;
		taken = true;
	}
	k_spin_unlock(&pending_session_lock, key);
	return taken;
}

static void pending_session_clear(void)
{
	k_spinlock_key_t key = k_spin_lock(&pending_session_lock);

	memset(&pending_session, 0, sizeof(pending_session));
	pending_session.state = ESB_PENDING_SESSION_IDLE;
	k_spin_unlock(&pending_session_lock, key);
}

static void clear_session_reports(void)
{
	k_spinlock_key_t key;

	(void)k_work_cancel_delayable(&feature_response_fallback_work);
	key = k_spin_lock(&latest_input_lock);
	pending_feature_response_len = 0;
	pending_feature_generation++;
	last_feature_response_len = 0;
	last_feature_generation++;
	pending_write_result_valid = false;
	pending_write_generation++;
	legacy_feature_fallback_pending = false;
	latest_input_valid = false;
	input_report_queue_head = 0;
	input_report_queue_count = 0;
	input_report_queue_generation++;
	k_spin_unlock(&latest_input_lock, key);
}

static void refresh_pairing_bond(void)
{
	uint8_t bond[VALVE_ESB_BOND_SIZE] = { 0 };
	uint8_t slot = UINT8_MAX;
	k_spinlock_key_t key;
	bool valid;
	bool changed;

	valid = valve_settings_copy_active_esb_bond(bond, sizeof(bond), &slot);
	key = k_spin_lock(&pairing_bond_lock);
	changed = valid != pairing_bond_valid ||
	          slot != pairing_bond_slot ||
	          (valid && memcmp(pairing_bond, bond, sizeof(bond)) != 0);
	memcpy(pairing_bond, bond, sizeof(pairing_bond));
	pairing_bond_slot = slot;
	pairing_bond_valid = valid;
	k_spin_unlock(&pairing_bond_lock, key);

	if(changed && valid)
	{
		LOG_INF("selected ESB bond slot %u %08x/%08x for puck %.*s", slot, sys_get_le32(&bond[0]),
		        sys_get_le32(&bond[4]), ESB_BOND_SERIAL_STORED_SIZE, &bond[ESB_BOND_SERIAL_OFFSET]);
	}
	else if(changed)
	{
		LOG_INF("no active ESB bond selected");
	}

	if(changed && atomic_get(&esb_started) != 0)
	{
		atomic_set(&bond_change_pending, 1);
		k_work_reschedule(&bond_change_work, K_MSEC(ESB_BOND_CHANGE_DEFER_MS));
	}
}

static int queue_payload(const struct valve_esb_payload *payload)
{
	int err;

	if(atomic_get(&session_connected) == 0 || atomic_get(&bond_change_pending) != 0)
	{
		return -ECANCELED;
	}

	err = valve_esb_backend_write_payload(payload);
	if(err && err != -ENOMEM)
	{
		LOG_DBG("failed to queue ESB ACK payload: %d", err);
	}
	return err;
}

static int stop_and_flush(void)
{
	int err;

	err = valve_esb_backend_stop_rx();
	if(err)
	{
		return err;
	}
	(void)valve_esb_backend_flush_rx();
	(void)valve_esb_backend_flush_tx();
	return 0;
}

static int configure_address(uint8_t channel, const uint8_t *base, const uint8_t *prefix)
{
	int err;

	err = stop_and_flush();
	if(err)
	{
		return err;
	}
	err = valve_esb_backend_set_rf_channel(channel);
	if(err)
	{
		return err;
	}
	(void)valve_esb_backend_set_base_address_0(base);
	(void)valve_esb_backend_set_prefixes(prefix, 1);
	return 0;
}

static int start_discovery(void)
{
	int err;

	err = configure_address(ESB_DISCOVERY_CHANNEL, discovery_base, discovery_prefix);
	if(err)
	{
		return err;
	}
	if(atomic_get(&esb_started) == 0)
	{
		return -ESHUTDOWN;
	}
	err = valve_esb_backend_start_rx();
	if(!err)
	{
		current_channel = ESB_DISCOVERY_CHANNEL;
	}
	return err;
}

static void reset_channel_map(uint8_t channel)
{
	k_spinlock_key_t key = k_spin_lock(&channel_map_lock);

	pending_map_channel = ESB_CHANNEL_UNUSED;
	pending_map_generation = (uint32_t)atomic_get(&session_generation);
	channel_map[0] = channel;
	for(size_t i = 1; i < ARRAY_SIZE(channel_map); ++i)
	{
		channel_map[i] = ESB_CHANNEL_UNUSED;
	}
	channel_map_index = 0;
	k_spin_unlock(&channel_map_lock, key);
}

static int restore_discovery(void)
{
	pending_session_clear();
	reset_channel_map(ESB_DISCOVERY_CHANNEL);
	return start_discovery();
}

static void abandon_session(void)
{
	atomic_clear(&session_connected);
	atomic_inc(&session_generation);
	(void)k_work_cancel(&channel_map_work);
	(void)k_work_cancel_delayable(&channel_scan_work);
	clear_session_reports();
}

static int switch_channel(uint8_t channel)
{
	int discovery_err;
	int err;

	if(channel == current_channel || channel == ESB_CHANNEL_UNUSED)
	{
		return 0;
	}

	err = valve_esb_backend_stop_rx();
	if(!err)
	{
		err = valve_esb_backend_set_rf_channel(channel);
	}
	if(!err && atomic_get(&esb_started) == 0)
	{
		err = -ESHUTDOWN;
	}
	if(!err)
	{
		err = valve_esb_backend_start_rx();
	}
	if(!err)
	{
		current_channel = channel;
		return 0;
	}

	abandon_session();
	discovery_err = restore_discovery();
	if(discovery_err)
	{
		LOG_ERR("failed to switch ESB channel to %u (%d) and restore discovery (%d)", channel, err,
		        discovery_err);
	}
	else
	{
		LOG_WRN("failed to switch ESB channel to %u: %d, restored discovery", channel, err);
	}
	return err;
}

static void channel_map_work_handler(struct k_work *work)
{
	k_spinlock_key_t key;
	uint32_t generation;
	uint8_t channel;

	ARG_UNUSED(work);

	key = k_spin_lock(&channel_map_lock);
	channel = pending_map_channel;
	generation = pending_map_generation;
	k_spin_unlock(&channel_map_lock, key);

	if(atomic_get(&esb_started) == 0 ||
	   atomic_get(&session_connected) == 0 ||
	   atomic_get(&bond_change_pending) != 0 ||
	   generation != (uint32_t)atomic_get(&session_generation))
	{
		return;
	}

	/* The original controller gives the puck's E4 reply time to finish. */
	k_usleep(500);

	if(atomic_get(&esb_started) == 0 ||
	   atomic_get(&session_connected) == 0 ||
	   atomic_get(&bond_change_pending) != 0 ||
	   generation != (uint32_t)atomic_get(&session_generation))
	{
		return;
	}

	(void)switch_channel(channel);
}

static void queue_latest_input(void)
{
	struct valve_esb_payload payload;
	k_spinlock_key_t key;
	size_t feature_len;
	uint32_t feature_generation;
	uint32_t write_generation;
	uint32_t queue_generation;
	bool write_valid;
	bool write_included = false;
	bool report_included = false;
	uint8_t queued_reports_included = 0;
	int err;

	key = k_spin_lock(&latest_input_lock);
	payload = (struct valve_esb_payload){
		.length = 1,
		.pipe = 0,
	};
	payload.data[0] = ESB_CONTROLLER_INPUT;
	feature_len = pending_feature_response_len;
	feature_generation = pending_feature_generation;
	write_generation = pending_write_generation;
	queue_generation = input_report_queue_generation;
	write_valid = pending_write_result_valid;
	if(feature_len != 0 && payload.length + feature_len + 2 <= ESB_MAX_PAYLOAD_SIZE)
	{
		payload.data[payload.length++] = feature_len;
		payload.data[payload.length++] = ESB_TLV_FEATURE_RESPONSE;
		memcpy(&payload.data[payload.length], pending_feature_response, feature_len);
		payload.length += feature_len;
	}
	if(feature_len == 0 &&
	   write_valid &&
	   payload.length + sizeof(pending_write_result) + 2 <= ESB_MAX_PAYLOAD_SIZE)
	{
		payload.data[payload.length++] = sizeof(pending_write_result);
		payload.data[payload.length++] = ESB_TLV_WRITE_RESULT;
		sys_put_le32(pending_write_result, &payload.data[payload.length]);
		payload.length += sizeof(pending_write_result);
		write_included = true;
	}
	if(latest_input_valid && payload.length + latest_input_42.length - 1 <= ESB_MAX_PAYLOAD_SIZE)
	{
		memcpy(&payload.data[payload.length], &latest_input_42.data[1], latest_input_42.length - 1);
		payload.length += latest_input_42.length - 1;
		report_included = true;
	}
	for(uint8_t i = 0; i < input_report_queue_count; ++i)
	{
		const uint8_t queue_index = (input_report_queue_head + i) % ARRAY_SIZE(input_report_queue);
		const struct esb_input_report_entry *entry = &input_report_queue[queue_index];
		const uint8_t report_size = entry->len + 1U;

		if(payload.length + report_size + 2U > ESB_MAX_PAYLOAD_SIZE)
		{
			break;
		}
		payload.data[payload.length++] = report_size;
		payload.data[payload.length++] = ESB_REPORT_TLV;
		payload.data[payload.length++] = entry->id;
		memcpy(&payload.data[payload.length], entry->data, entry->len);
		payload.length += entry->len;
		queued_reports_included++;
	}
	k_spin_unlock(&latest_input_lock, key);
	if(feature_len == 0 && !write_included && !report_included && queued_reports_included == 0)
	{
		return;
	}

	err = queue_payload(&payload);
	if(err)
	{
		return;
	}

	key = k_spin_lock(&latest_input_lock);
	if(feature_len != 0 && feature_generation == pending_feature_generation)
	{
		pending_feature_response_len = 0;
	}
	if(write_included && write_generation == pending_write_generation)
	{
		pending_write_result_valid = false;
	}
	if(queued_reports_included != 0 && queue_generation == input_report_queue_generation)
	{
		input_report_queue_head =
		    (input_report_queue_head + queued_reports_included) % ARRAY_SIZE(input_report_queue);
		input_report_queue_count -= queued_reports_included;
		input_report_queue_generation++;
	}
	k_spin_unlock(&latest_input_lock, key);
}

static void session_work_handler(struct k_work *work)
{
	struct esb_pending_session session;
	int discovery_err;
	int err;

	ARG_UNUSED(work);

	if(atomic_get(&esb_started) == 0 || atomic_get(&bond_change_pending) != 0)
	{
		pending_session_clear();
		return;
	}
	if(!pending_session_take(&session))
	{
		return;
	}

	/* A new E1 replaces the old private session. Stop producers and discard
	 * relative input before readdressing so it cannot leak across reconnects. */
	abandon_session();

	err = configure_address(session.channel, session.base, &session.prefix);
	if(!err && atomic_get(&esb_started) == 0)
	{
		err = -ESHUTDOWN;
	}
	if(!err)
	{
		err = valve_esb_backend_start_rx();
	}
	if(err)
	{
		discovery_err = restore_discovery();
		if(discovery_err)
		{
			LOG_ERR("failed to configure ESB session (%d) and restore discovery (%d)", err,
			        discovery_err);
		}
		else
		{
			LOG_WRN("failed to configure ESB session: %d; restored discovery", err);
		}
		return;
	}

	reset_channel_map(session.channel);
	atomic_set(&last_host_rx_ms, (atomic_val_t)k_uptime_get_32());
	current_channel = session.channel;
	atomic_set(&session_connected, 1);
	pending_session_clear();
	(void)k_work_reschedule(&channel_scan_work, K_MSEC(ESB_CHANNEL_HOLD_MS));
	/* OFW activates input only after private RX is running. The reset wakes the
	 * input loop, whose first fresh full-state sample builds the first F1. */
	lizard_transport_reset();

	LOG_INF("ESB session: channel %u, base %02x%02x%02x%02x, prefix %02x", session.channel,
	        session.base[0], session.base[1], session.base[2], session.base[3], session.prefix);
}

K_WORK_DEFINE(session_work, session_work_handler);

static void channel_scan_work_handler(struct k_work *work)
{
	int32_t next_delay_ms;
	k_spinlock_key_t key;
	uint32_t silence_ms;
	uint8_t channel;

	ARG_UNUSED(work);

	if(atomic_get(&esb_started) == 0)
	{
		return;
	}

	if(atomic_get(&session_connected) == 0 || pending_session_busy())
	{
		return;
	}

	silence_ms = k_uptime_get_32() - (uint32_t)atomic_get(&last_host_rx_ms);
	if(silence_ms >= ESB_SESSION_TIMEOUT_MS)
	{
		int err;

		/* OFW abandons the private address after 0x4000 RTC ticks. */
		abandon_session();
		err = restore_discovery();
		if(err)
		{
			LOG_WRN("failed to restart ESB discovery after session timeout: %d", err);
		}
		else
		{
			LOG_INF("ESB session timed out; returned to discovery");
		}
		return;
	}
	if(silence_ms < ESB_CHANNEL_HOLD_MS)
	{
		next_delay_ms = ESB_CHANNEL_HOLD_MS - silence_ms;
		goto out;
	}

	channel = ESB_CHANNEL_UNUSED;
	key = k_spin_lock(&channel_map_lock);
	for(size_t i = 0; i < ARRAY_SIZE(channel_map); ++i)
	{
		channel_map_index = (channel_map_index + 1) % ARRAY_SIZE(channel_map);
		if(channel_map[channel_map_index] != ESB_CHANNEL_UNUSED)
		{
			channel = channel_map[channel_map_index];
			break;
		}
	}
	k_spin_unlock(&channel_map_lock, key);
	if(channel != ESB_CHANNEL_UNUSED)
	{
		if(switch_channel(channel))
		{
			return;
		}
	}
	next_delay_ms = ESB_CHANNEL_SCAN_INTERVAL_MS;

out:
	if(atomic_get(&esb_started) != 0 &&
	   atomic_get(&session_connected) != 0 &&
	   !pending_session_busy())
	{
		k_work_reschedule(k_work_delayable_from_work(work), K_MSEC(next_delay_ms));
	}
}

static void bond_change_work_handler(struct k_work *work)
{
	int err;

	ARG_UNUSED(work);

	if(atomic_get(&esb_started) == 0)
	{
		atomic_clear(&bond_change_pending);
		return;
	}

	/* Prevent queued work for the previous puck from rebuilding its session. */
	k_work_cancel(&session_work);
	abandon_session();
	atomic_set(&last_host_rx_ms, (atomic_val_t)k_uptime_get_32());
	report_sequence = 0;
	rejected_host_frame_logs_remaining = 8;

	if(atomic_get(&esb_started) == 0)
	{
		atomic_clear(&bond_change_pending);
		return;
	}

	err = restore_discovery();
	atomic_clear(&bond_change_pending);
	if(err)
	{
		LOG_WRN("failed to restart ESB discovery after active bond change: %d", err);
	}
	else
	{
		LOG_INF("ESB discovery restarted after active bond change");
	}
}

static bool handle_host_frame(const struct valve_esb_payload *payload)
{
	uint8_t expected_bond[8];
	k_spinlock_key_t key;
	bool bond_valid;

	if(payload->length != 18)
	{
		if(rejected_host_frame_logs_remaining != 0)
		{
			LOG_INF("invalid ESB E1 frame length %u", payload->length);
			rejected_host_frame_logs_remaining--;
		}
		return false;
	}
	if(atomic_get(&bond_change_pending) != 0)
	{
		return false;
	}

	key = k_spin_lock(&pairing_bond_lock);
	bond_valid = pairing_bond_valid;
	memcpy(expected_bond, pairing_bond, sizeof(expected_bond));
	k_spin_unlock(&pairing_bond_lock, key);
	if(!bond_valid || memcmp(&payload->data[1], expected_bond, sizeof(expected_bond)) != 0)
	{
		if(rejected_host_frame_logs_remaining != 0)
		{
			LOG_INF("ignoring ESB E1 %08x/%08x; bond loaded=%u expected=%08x/%08x",
			        sys_get_le32(&payload->data[1]), sys_get_le32(&payload->data[5]), bond_valid,
			        sys_get_le32(&expected_bond[0]), sys_get_le32(&expected_bond[4]));
			rejected_host_frame_logs_remaining--;
		}
		return false;
	}
	if(payload->data[9] > ESB_RF_CHANNEL_MAX)
	{
		if(rejected_host_frame_logs_remaining != 0)
		{
			LOG_INF("ignoring ESB E1 with invalid channel %u", payload->data[9]);
			rejected_host_frame_logs_remaining--;
		}
		return false;
	}

	if(!pending_session_queue(payload))
	{
		return false;
	}
	host_frames_received++;
	k_work_submit(&session_work);
	return true;
}

static void stage_feature_response(const uint8_t *response, size_t response_len)
{
	k_spinlock_key_t key;

	if(response_len > sizeof(pending_feature_response))
	{
		response_len = sizeof(pending_feature_response);
	}

	key = k_spin_lock(&latest_input_lock);
	memcpy(pending_feature_response, response, response_len);
	pending_feature_response_len = response_len;
	pending_feature_generation++;
	k_spin_unlock(&latest_input_lock, key);
}

static void remember_feature_response(const uint8_t *response, size_t response_len)
{
	k_spinlock_key_t key;

	if(response_len > sizeof(last_feature_response))
	{
		response_len = sizeof(last_feature_response);
	}

	key = k_spin_lock(&latest_input_lock);
	memcpy(last_feature_response, response, response_len);
	last_feature_response_len = response_len;
	last_feature_generation++;
	k_spin_unlock(&latest_input_lock, key);
}

static void clear_last_feature_response(void)
{
	k_spinlock_key_t key;

	key = k_spin_lock(&latest_input_lock);
	memset(last_feature_response, 0, sizeof(last_feature_response));
	last_feature_response_len = 0;
	last_feature_generation++;
	legacy_feature_fallback_pending = false;
	k_spin_unlock(&latest_input_lock, key);
	(void)k_work_cancel_delayable(&feature_response_fallback_work);
}

/* PROTEUS_FW_6A3BFE78 and newer only accept subtype-4 feature responses after issuing a
 * subtype-3 ESB_APP_REPORT_READ. */
static bool copy_last_feature_response(uint8_t *response, size_t *response_len)
{
	k_spinlock_key_t key;
	bool copied = false;

	key = k_spin_lock(&latest_input_lock);
	if(last_feature_response_len != 0)
	{
		memcpy(response, last_feature_response, last_feature_response_len);
		*response_len = last_feature_response_len;
		legacy_feature_fallback_pending = false;
		copied = true;
	}
	k_spin_unlock(&latest_input_lock, key);

	if(copied)
	{
		(void)k_work_cancel_delayable(&feature_response_fallback_work);
	}
	return copied;
}

/* PROTEUS_FW_6A18D053 and older send GET_FEATURE as subtype-1 and do not follow with subtype-3.
 * Give newer pucks a short chance to request the response, then send it unprompted. */
static void schedule_legacy_feature_response_fallback(void)
{
	k_spinlock_key_t key;
	bool pending;

	key = k_spin_lock(&latest_input_lock);
	pending = last_feature_response_len != 0;
	legacy_feature_fallback_generation = last_feature_generation;
	legacy_feature_fallback_pending = pending;
	k_spin_unlock(&latest_input_lock, key);

	if(pending)
	{
		(void)k_work_reschedule(&feature_response_fallback_work,
		                        K_MSEC(ESB_LEGACY_FEATURE_FALLBACK_MS));
	}
}

static bool copy_legacy_feature_fallback(uint8_t *response, size_t *response_len)
{
	k_spinlock_key_t key;
	bool copied = false;

	key = k_spin_lock(&latest_input_lock);
	if(legacy_feature_fallback_pending &&
	   legacy_feature_fallback_generation == last_feature_generation &&
	   last_feature_response_len != 0)
	{
		memcpy(response, last_feature_response, last_feature_response_len);
		*response_len = last_feature_response_len;
		legacy_feature_fallback_pending = false;
		copied = true;
	}
	k_spin_unlock(&latest_input_lock, key);
	return copied;
}

static void feature_response_fallback_work_handler(struct k_work *work)
{
	uint8_t response[ESB_FEATURE_REPORT_SIZE];
	size_t response_len;

	ARG_UNUSED(work);

	if(!copy_legacy_feature_fallback(response, &response_len))
	{
		return;
	}

	LOG_DBG("legacy E3 feature fallback for 0x%02x", response[0]);
	stage_feature_response(response, response_len);
}

static void stage_write_result(int32_t result)
{
	k_spinlock_key_t key;

	key = k_spin_lock(&latest_input_lock);
	pending_write_result = result;
	pending_write_result_valid = true;
	pending_write_generation++;
	k_spin_unlock(&latest_input_lock, key);
}

static bool feature_request_expects_response(const uint8_t *request)
{
	switch(request[0])
	{
		case VALVE_FEATURE_GET_DIGITAL_MAPPINGS:
		case VALVE_FEATURE_GET_ATTRIBUTES_VALUES:
		case VALVE_FEATURE_GET_SETTINGS_VALUES:
		case VALVE_FEATURE_GET_SETTINGS_MAXS:
		case VALVE_FEATURE_GET_SETTINGS_DEFAULTS:
		case VALVE_FEATURE_GET_DEVICE_INFO:
		case VALVE_FEATURE_GET_STRING_ATTRIBUTE:
		case VALVE_FEATURE_CHECK_GYRO_FW_LOAD:
		case VALVE_FEATURE_GET_CHIPID:
		case VALVE_FEATURE_GET_SYSTEM_INFO:
		case VALVE_FEATURE_READ_SETTING:
			return true;
		default:
			return false;
	}
}

static bool handle_host_poll(const struct valve_esb_payload *payload)
{
	static uint8_t diagnostic_logs_remaining = 20;
	size_t index = 1;
	uint8_t deferred_feature_response[ESB_FEATURE_REPORT_SIZE];
	size_t deferred_feature_response_len = 0;
	bool deferred_feature_response_valid = false;

	/* Keep the management dispatcher safe even if a future caller bypasses the RX check. */
	if(atomic_get(&session_connected) == 0 || atomic_get(&bond_change_pending) != 0)
	{
		return false;
	}
	while(index < payload->length)
	{
		uint8_t body_len;
		uint8_t subtype;

		if(index + 1 >= payload->length)
		{
			return false;
		}
		body_len = payload->data[index];
		subtype = payload->data[index + 1];
		if(index + body_len + 2 > payload->length ||
		   (subtype != ESB_APP_REPORT_WRITE &&
		    subtype != ESB_APP_REPORT_READ &&
		    subtype != ESB_APP_HAPTICS) ||
		   (subtype == ESB_APP_REPORT_WRITE && body_len == 0U))
		{
			return false;
		}
		index += body_len + 2;
	}
	index = 1;

	if(diagnostic_logs_remaining != 0 && !(payload->length == 5 &&
	                                       payload->data[1] == 2 &&
	                                       payload->data[2] == ESB_APP_REPORT_WRITE &&
	                                       payload->data[3] == ID_TRITON_CONTROLLER_STATE_BLE))
	{
		LOG_HEXDUMP_INF(payload->data, payload->length, "unusual ESB E3");
		diagnostic_logs_remaining--;
	}

	while(index < payload->length)
	{
		const uint8_t body_len = payload->data[index];
		const uint8_t subtype = payload->data[index + 1];
		const uint8_t *body = &payload->data[index + 2];

		switch(subtype)
		{
			case ESB_APP_REPORT_WRITE:
			{
				ssize_t n;

				deferred_feature_response_valid = false;
				n = valve_feature_respond(VALVE_FEATURE_LINK_ESB, body, body_len,
				                          esb_feature_response, sizeof(esb_feature_response));
				if(n == -ENOTSUP)
				{
					/* OFW's HID write dispatcher reports a missing feature handler as EINVAL. */
					n = -EINVAL;
				}

				if(n >= 0)
				{
					remember_feature_response(esb_feature_response, n);
					/* For PROTEUS_FW_6A18D053 and below */
					if(feature_request_expects_response(body))
					{
						schedule_legacy_feature_response_fallback();
					}
					stage_write_result(0);
				}
				else
				{
					clear_last_feature_response();
					stage_write_result((int32_t)n);
				}
				break;
			}
			case ESB_APP_REPORT_READ:
			{
				uint8_t response[ESB_FEATURE_REPORT_SIZE];
				size_t response_len;

				ARG_UNUSED(body);
				ARG_UNUSED(body_len);

				if(copy_last_feature_response(response, &response_len))
				{
					memcpy(deferred_feature_response, response, response_len);
					deferred_feature_response_len = response_len;
					deferred_feature_response_valid = true;
				}
				else
				{
					LOG_DBG("E3 feature read requested with no pending response");
				}
				break;
			}
			case ESB_APP_HAPTICS:
			{
				(void)haptics_handle_output_report(0, body, body_len);
				break;
			}
		}
		index += body_len + 2;
	}

	if(deferred_feature_response_valid)
	{
		stage_feature_response(deferred_feature_response, deferred_feature_response_len);
	}
	polls_received++;
	return true;
}

static bool handle_host_channel_map(const struct valve_esb_payload *payload)
{
	uint8_t received_map[ESB_CHANNEL_MAP_SIZE];
	k_spinlock_key_t key;
	uint32_t generation;
	bool submit_work = false;
	size_t count;

	if(payload->length < 2 ||
	   payload->length > ESB_CHANNEL_MAP_SIZE + 1 ||
	   atomic_get(&session_connected) == 0 ||
	   atomic_get(&bond_change_pending) != 0)
	{
		return false;
	}

	generation = (uint32_t)atomic_get(&session_generation);
	count = payload->length - 1;
	for(size_t i = 0; i < count; ++i)
	{
		received_map[i] = payload->data[i + 1];
		if(received_map[i] > ESB_RF_CHANNEL_MAX && received_map[i] != ESB_CHANNEL_UNUSED)
		{
			LOG_WRN("ignoring ESB channel map with invalid channel %u", received_map[i]);
			return false;
		}
	}
	for(size_t i = count; i < ARRAY_SIZE(channel_map); ++i)
	{
		received_map[i] = ESB_CHANNEL_UNUSED;
	}

	key = k_spin_lock(&channel_map_lock);
	if(atomic_get(&session_connected) == 0 ||
	   atomic_get(&bond_change_pending) != 0 ||
	   generation != (uint32_t)atomic_get(&session_generation))
	{
		k_spin_unlock(&channel_map_lock, key);
		return false;
	}
	memcpy(channel_map, received_map, sizeof(channel_map));
	channel_maps_received++;
	pending_map_channel = channel_map[0];
	pending_map_generation = generation;
	if(channel_map[0] != current_channel && channel_map[0] != ESB_CHANNEL_UNUSED)
	{
		submit_work = true;
	}
	k_spin_unlock(&channel_map_lock, key);

	if(submit_work)
	{
		k_work_submit(&channel_map_work);
	}

	LOG_DBG("ESB channel map: %u %u %u %u", received_map[0], received_map[1], received_map[2],
	        received_map[3]);
	return true;
}

static bool handle_host_awake(const struct valve_esb_payload *payload)
{
	struct valve_esb_payload status = {
		.length = 2,
		.pipe = 0,
	};

	if(atomic_get(&session_connected) == 0 || atomic_get(&bond_change_pending) != 0)
	{
		return false;
	}
	if(payload->length != 3)
	{
		return false;
	}

	status.data[0] = ESB_CONTROLLER_STATUS;
	status.data[1] = payload->data[2] != 0 ? 1 : 0;
	awake_frames_received++;
	queue_payload(&status);
	return true;
}

static void event_handler(const struct valve_esb_backend_event *event)
{
	switch(event->evt_id)
	{
		case VALVE_ESB_EVENT_TX_SUCCESS:
			replies_sent++;
			break;
		case VALVE_ESB_EVENT_RX_RECEIVED:
			while(atomic_get(&esb_started) && valve_esb_backend_read_rx_payload(&rx_payload) == 0)
			{
				bool accepted = false;
				uint8_t frame_type;

				if(rx_payload.length == 0)
				{
					continue;
				}
				/* Drain stale traffic without letting the previous puck rebuild state. */
				if(atomic_get(&bond_change_pending) != 0)
				{
					continue;
				}
				frame_type = rx_payload.data[0];
				/* The discovery address is only an authentication rendezvous. E1 carries
				 * the replayable OFW-compatible bearer credential for the session. */
				if(atomic_get(&session_connected) == 0 && frame_type != ESB_HOST_FRAME)
				{
					if(rejected_host_frame_logs_remaining != 0)
					{
						LOG_INF("ignoring unauthenticated ESB opcode 0x%02x", frame_type);
						rejected_host_frame_logs_remaining--;
					}
					continue;
				}
				switch(frame_type)
				{
					case ESB_HOST_FRAME:
						accepted = handle_host_frame(&rx_payload);
						break;
					case ESB_HOST_IDLE:
						accepted = rx_payload.length == 1;
						break;
					case ESB_HOST_POLL:
						accepted = handle_host_poll(&rx_payload);
						break;
					case ESB_HOST_CHANNEL_MAP:
						accepted = handle_host_channel_map(&rx_payload);
						break;
					case ESB_HOST_AWAKE:
						accepted = handle_host_awake(&rx_payload);
						break;
					default:
						if(unknown_host_opcode_logs_remaining != 0)
						{
							LOG_INF("unknown ESB host opcode 0x%02x length %u", rx_payload.data[0],
							        rx_payload.length);
							unknown_host_opcode_logs_remaining--;
						}
						break;
				}
				if(accepted)
				{
					atomic_set(&last_host_rx_ms, (atomic_val_t)k_uptime_get_32());
				}
			}
			break;
		case VALVE_ESB_EVENT_TX_FAILED:
			break;
	}
}

int transport_esb_init(void)
{
	struct valve_esb_backend_config config = VALVE_ESB_BACKEND_DEFAULT_CONFIG;
	int err;
	if(atomic_get(&esb_started))
	{
		return 0;
	}

	atomic_clear(&bond_change_pending);
	atomic_clear(&esb_started);
	err = valve_settings_register_esb_bond_changed_callback(refresh_pairing_bond);
	if(err)
	{
		return err;
	}

	config.event_handler = event_handler;
	config.retransmit_delay = 600;
	config.retransmit_count = 0;
	config.payload_length = 128;
	config.selective_auto_ack = true;
	config.use_fast_ramp_up = true;

	err = valve_esb_backend_init(&config);
	if(err)
	{
		return err;
	}
	err = valve_esb_backend_set_address_length(5);
	if(err)
	{
		goto fail;
	}

	err = configure_address(ESB_DISCOVERY_CHANNEL, discovery_base, discovery_prefix);
	if(err)
	{
		goto fail;
	}
	atomic_set(&esb_started, 1);
	err = valve_esb_backend_start_rx();
	if(err)
	{
		goto fail;
	}
	current_channel = ESB_DISCOVERY_CHANNEL;
	atomic_inc(&session_generation);
	LOG_INF("ESB listening on discovery address ibex/10, channel 2");
	return 0;

fail:
	atomic_clear(&esb_started);
	valve_esb_backend_disable();
	atomic_clear(&session_connected);
	return err;
}

#if CONFIG_SC26RE_OTA
uint32_t transport_esb_ota_session(void)
{
	return (uint32_t)atomic_get(&session_generation);
}

int transport_esb_ota_snapshot(struct ota_handoff *handoff)
{
	struct valve_esb_backend_debug debug;
	k_spinlock_key_t key;
	int err;

	if(handoff == NULL)
	{
		return -EINVAL;
	}
	if(atomic_get(&esb_started) == 0 ||
	   atomic_get(&session_connected) == 0 ||
	   atomic_get(&bond_change_pending) != 0)
	{
		return -ENOTCONN;
	}
	err = valve_esb_backend_get_debug(&debug);
	if(err)
	{
		return err;
	}
	memcpy(handoff->esb_base, debug.base, sizeof(handoff->esb_base));
	handoff->esb_prefix = debug.prefix;
	handoff->esb_channel = debug.channel;
	key = k_spin_lock(&channel_map_lock);
	memcpy(handoff->esb_channel_map, channel_map, sizeof(handoff->esb_channel_map));
	k_spin_unlock(&channel_map_lock, key);
	return 0;
}
#endif

void transport_esb_deactivate(void)
{
	if(!atomic_cas(&esb_started, 1, 0))
	{
		return;
	}

	atomic_clear(&session_connected);
	atomic_inc(&session_generation);

	valve_esb_backend_quiesce_events();
	/* Finish work queued by the last event before releasing the radio. */
	if(k_current_get() == k_work_queue_thread_get(&k_sys_work_q))
	{
		k_work_cancel_delayable(&bond_change_work);
		k_work_cancel(&channel_map_work);
		k_work_cancel(&session_work);
		k_work_cancel_delayable(&channel_scan_work);
		k_work_cancel_delayable(&feature_response_fallback_work);
	}
	else
	{
		struct k_work_sync sync;
		k_work_cancel_delayable_sync(&bond_change_work, &sync);
		k_work_cancel_sync(&channel_map_work, &sync);
		k_work_cancel_sync(&session_work, &sync);
		k_work_cancel_delayable_sync(&channel_scan_work, &sync);
		k_work_cancel_delayable_sync(&feature_response_fallback_work, &sync);
	}

	(void)stop_and_flush();
	valve_esb_backend_disable();
	pending_session_clear();
	clear_session_reports();
	atomic_clear(&bond_change_pending);
}

static void build_input_payload(struct valve_esb_payload *payload, uint8_t report_id,
                                uint8_t report_size, uint8_t sequence,
                                const struct controller_report *report)
{
	uint8_t *input_report;

	*payload = (struct valve_esb_payload){
		.length = 3 + report_size,
		.pipe = 0,
	};
	payload->data[0] = ESB_CONTROLLER_INPUT;
	payload->data[1] = report_size;
	payload->data[2] = ESB_REPORT_TLV;

	input_report = &payload->data[3];
	input_report[0] = report_id;
	triton_state_report_pack_body(&input_report[1], report_size - 1, sequence, report,
	                              triton_state_report_timestamp_us());
}

int transport_esb_send(const struct controller_report *report)
{
	struct valve_esb_payload input_42;
	k_spinlock_key_t key;
	uint8_t sequence;

	if(atomic_get(&session_connected) == 0 || atomic_get(&bond_change_pending) != 0)
	{
		return -ENOTCONN;
	}

	key = k_spin_lock(&latest_input_lock);
	if(atomic_get(&session_connected) == 0 || atomic_get(&bond_change_pending) != 0)
	{
		k_spin_unlock(&latest_input_lock, key);
		return -ENOTCONN;
	}
	sequence = report_sequence++;
	build_input_payload(&input_42, ESB_REPORT_42_ID, ESB_REPORT_42_SIZE, sequence, report);
	latest_input_42 = input_42;
	latest_input_valid = true;
	k_spin_unlock(&latest_input_lock, key);
	/* As in OFW, a full-state report builds one F1 and then drains reports
	 * queued by lizard processing of the preceding input sample. */
	queue_latest_input();

	return 0;
}

static int queue_input_report(uint8_t report_id, const uint8_t *data, size_t len)
{
	struct esb_input_report_entry *entry;
	k_spinlock_key_t key;
	uint8_t tail;

	if(atomic_get(&session_connected) == 0 || atomic_get(&bond_change_pending) != 0)
	{
		return -ENOTCONN;
	}
	if(data == NULL || len > ESB_INPUT_REPORT_MAX_BODY_SIZE)
	{
		return -EINVAL;
	}

	key = k_spin_lock(&latest_input_lock);
	/* Teardown clears the public flag before draining under this lock. Recheck
	 * here so a producer cannot append a stale report after that drain. */
	if(atomic_get(&session_connected) == 0 || atomic_get(&bond_change_pending) != 0)
	{
		k_spin_unlock(&latest_input_lock, key);
		return -ENOTCONN;
	}
	if(input_report_queue_count == ARRAY_SIZE(input_report_queue))
	{
		/* This producer tracks absolute keyboard and button state, so it must
		 * retry any report that was not retained. */
		k_spin_unlock(&latest_input_lock, key);
		return -EAGAIN;
	}
	tail = (input_report_queue_head + input_report_queue_count) % ARRAY_SIZE(input_report_queue);
	entry = &input_report_queue[tail];
	entry->id = report_id;
	entry->len = len;
	memcpy(entry->data, data, len);
	input_report_queue_count++;
	k_spin_unlock(&latest_input_lock, key);
	return 0;
}

int transport_esb_send_battery_status(const struct controller_battery_report *report)
{
	uint8_t body[ESB_REPORT_43_SIZE - 1];

	if(!report->valid)
	{
		return -EINVAL;
	}

	body[0] = report->charge_state;
	body[1] = report->level_percent;
	sys_put_le16(report->battery_mv, &body[2]);
	sys_put_le16(report->system_mv, &body[4]);
	sys_put_le16(report->input_mv, &body[6]);
	sys_put_le16(report->current_ma, &body[8]);
	sys_put_le16(report->input_current_ma, &body[10]);
	sys_put_le16(report->temperature_mc, &body[12]);

	return queue_input_report(ESB_REPORT_43_ID, body, sizeof(body));
}

int transport_esb_send_input_report(uint8_t report_id, const uint8_t *data, size_t len)
{
	uint8_t expected_len;

	if(report_id == ESB_REPORT_40_ID)
	{
		expected_len = ESB_REPORT_40_BODY_SIZE;
	}
	else if(report_id == ESB_REPORT_41_ID)
	{
		expected_len = ESB_REPORT_41_BODY_SIZE;
	}
	else
	{
		return -EINVAL;
	}
	if(data == NULL || len != expected_len)
	{
		return -EINVAL;
	}

	return queue_input_report(report_id, data, len);
}

bool transport_esb_connected(void)
{
	return atomic_get(&session_connected) != 0;
}

uint8_t transport_esb_channel(void)
{
	return current_channel;
}

uint32_t transport_esb_host_frames_received(void)
{
	return host_frames_received;
}

uint32_t transport_esb_channel_maps_received(void)
{
	return channel_maps_received;
}

uint32_t transport_esb_awake_frames_received(void)
{
	return awake_frames_received;
}

uint32_t transport_esb_polls_received(void)
{
	return polls_received;
}

uint32_t transport_esb_replies_sent(void)
{
	return replies_sent;
}

uint32_t transport_esb_backend_end_events(void)
{
	return valve_esb_backend_end_events();
}

uint32_t transport_esb_backend_crc_ok_events(void)
{
	return valve_esb_backend_crc_ok_events();
}

uint32_t transport_esb_backend_crc_bad_events(void)
{
	return valve_esb_backend_crc_bad_events();
}

uint32_t transport_esb_backend_rx_dropped_events(void)
{
	return valve_esb_backend_rx_dropped_events();
}

bool transport_esb_bond_loaded(void)
{
	k_spinlock_key_t key;
	bool loaded;

	key = k_spin_lock(&pairing_bond_lock);
	loaded = pairing_bond_valid;
	k_spin_unlock(&pairing_bond_lock, key);
	return loaded;
}

int transport_esb_provision_bond(uint8_t slot, uint32_t proteus_uuid, uint32_t ibex_uuid,
                                 const char *serial)
{
	uint8_t bond[VALVE_ESB_BOND_SIZE] = { 0 };
	int err;

	if(slot >= VALVE_ESB_BOND_SLOT_COUNT)
	{
		return -EINVAL;
	}

	sys_put_le32(proteus_uuid, &bond[0]);
	sys_put_le32(ibex_uuid, &bond[4]);
	if(serial != NULL && serial[0] != '\0')
	{
		memcpy(&bond[ESB_BOND_SERIAL_OFFSET], serial,
		       MIN(strlen(serial), ESB_BOND_SERIAL_STORED_SIZE));
	}
	else
	{
		valve_identity_copy_serial(VALVE_IDENTITY_UNIT_SERIAL, &bond[ESB_BOND_SERIAL_OFFSET],
		                           ESB_BOND_SERIAL_STORED_SIZE);
	}

	err = valve_settings_save_esb_bond(slot, bond, sizeof(bond), true);
	if(err)
	{
		LOG_ERR("failed to provision ESB bond slot %u: %d", slot, err);
		return err;
	}

	LOG_INF("provisioned ESB bond slot %u %08x/%08x for %.*s", slot, sys_get_le32(&bond[0]),
	        sys_get_le32(&bond[4]), ESB_BOND_SERIAL_STORED_SIZE, &bond[ESB_BOND_SERIAL_OFFSET]);
	return 0;
}

int transport_esb_get_debug(struct valve_esb_backend_debug *debug)
{
	return valve_esb_backend_get_debug(debug);
}
