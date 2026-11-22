/* SPDX-License-Identifier: AGPL-3.0-or-later */
#pragma once

#include <stdint.h>

#include "ota_ram_layout.h"

/*
 * OTA updater protocol. This is intentionally separate from Valve's
 * updater protocol and is only built with SC26RE_OTA.
 */
#ifndef OTA_APP_BASE
#error "OTA_APP_BASE must be supplied by the target build"
#endif

#ifndef OTA_APP_LIMIT
#error "OTA_APP_LIMIT must be supplied by the target build"
#endif

#ifndef OTA_TARGET_MICROBIT
#error "OTA_TARGET_MICROBIT must be supplied by the target build"
#endif

#ifndef OTA_SUPPORT_USB
#error "OTA_SUPPORT_USB must be supplied by the target build"
#endif

#if !OTA_TARGET_MICROBIT && (!defined(OTA_HEADER_PAGE) || !defined(OTA_HEADER_ADDRESS))
#error "Ibex OTA requires the Valve application header location"
#endif

#define OTA_TARGET_VALVE_HEADER (!OTA_TARGET_MICROBIT)
#define OTA_APP_CAPACITY (OTA_APP_LIMIT - OTA_APP_BASE)
#define OTA_MAX_PAGES (OTA_APP_CAPACITY / OTA_PAGE_SIZE)

enum
{
	OTA_FEATURE_OPCODE = 0xd0,
	OTA_STREAM_REPORT_ID = 0x87,
	OTA_PROTOCOL_VERSION = 1,
	OTA_HANDOFF_MAGIC = 0x3141544fu, /* "OTA1" */
	OTA_ENTER_TOKEN = 0x21544f47u,   /* "GOT!" little-endian */
	OTA_SHA256_SIZE = 32u,

	OTA_VALVE_IBEX_IMAGE_MAGIC = 0xd2d86467u,
	OTA_PAGE_SIZE = 4096u,
	/* Payload bytes carried in a 64-byte 0x87 output report (id+opcode+page+chunk+data+crc32). */
	OTA_CHUNK_DATA_MAX = 56u,
	OTA_MAX_PAGE_CHUNKS = (OTA_PAGE_SIZE + OTA_CHUNK_DATA_MAX - 1u) / OTA_CHUNK_DATA_MAX,
	OTA_CHUNK_BITMAP_BYTES = (OTA_MAX_PAGE_CHUNKS + 7u) / 8u,
	OTA_FEATURE_REPORT_SIZE = 64u,
	OTA_RECORD_MAX = OTA_FEATURE_REPORT_SIZE - 3u,
	OTA_RECORD_HEADER_SIZE = 3u, /* command and 16-bit sequence */
	/* opcode, record length, 20 bytes of status, and the active page bitmap */
	OTA_RESPONSE_SIZE = 22u + OTA_CHUNK_BITMAP_BYTES,
	OTA_INVALID_PAGE = 0xffffu,

	OTA_RAM_BLOB_MAX_SIZE = OTA_RAM_HANDOFF_ADDRESS - OTA_RAM_BASE,
	OTA_RAM_HANDOFF_CAPACITY = 0x28u,
	OTA_RAM_HANDOFF_WORDS = 9u,

	OTA_ESB_CHANNEL_MAP_SIZE = 4u,
};

_Static_assert(OTA_MAX_PAGES <= 255u, "OTA page index must fit in one byte");
_Static_assert(4u + OTA_CHUNK_DATA_MAX + 4u == OTA_FEATURE_REPORT_SIZE,
               "OTA stream packet must match the 64-byte output report");

enum ota_transport
{
	OTA_TRANSPORT_NONE = 0,
	OTA_TRANSPORT_USB = 1,
	OTA_TRANSPORT_ESB = 2,
};

enum ota_command
{
	OTA_CMD_HELLO = 1,
	OTA_CMD_PREPARE = 2,
	OTA_CMD_AUTHORIZE = 3,
	OTA_CMD_ENTER = 4,
	OTA_CMD_PAGE_BEGIN = 5,
	OTA_CMD_PAGE_COMMIT = 6,
	OTA_CMD_FINALIZE = 7,
	OTA_CMD_ABORT_TO_RECOVERY = 8,
	OTA_CMD_ACTIVATE = 9,
	/* Reset normally only while application flash is still untouched. */
	OTA_CMD_EXIT = 10,
	/* Application-only: temporarily run ESB while USB remains attached. */
	OTA_CMD_ESB_ARM = 11,
	OTA_CMD_ESB_DISARM = 12,
};

enum ota_phase
{
	OTA_PHASE_APPLICATION = 1,
	OTA_PHASE_RAM = 2,
	OTA_PHASE_RECEIVING = 3,
	OTA_PHASE_READY = 4,
	OTA_PHASE_FAILED = 5,
};

enum ota_status
{
	OTA_STATUS_OK = 0,
	OTA_STATUS_BAD_COMMAND = 1,
	OTA_STATUS_BAD_LENGTH = 2,
	OTA_STATUS_BAD_STATE = 3,
	OTA_STATUS_BAD_SEQUENCE = 4,
	OTA_STATUS_BAD_TRANSPORT = 5,
	OTA_STATUS_BAD_IMAGE = 6,
	OTA_STATUS_BAD_PAGE = 7,
	OTA_STATUS_BAD_CRC = 8,
	OTA_STATUS_FLASH = 9,
	OTA_STATUS_VERIFY = 10,
	OTA_STATUS_POWER = 11,
	OTA_STATUS_INTERNAL = 12,
	OTA_STATUS_BAD_PROTOCOL = 13,
	OTA_STATUS_NOT_AUTHORIZED = 14,
	OTA_STATUS_HASH_MISMATCH = 15,
	OTA_STATUS_INCOMPLETE = 16,
	OTA_STATUS_SETTINGS_BUSY = 17,
};

/* Passed in r0 to the fixed-address SRAM image. */
struct ota_handoff
{
	uint32_t magic;
	uint32_t protocol_version;
	uint32_t image_size;
	uint32_t image_crc32;
	uint32_t transport;
	uint32_t checksum;

	/* Logical (pre-bit-reversal) ESB address and current hopping state. */
	uint8_t esb_base[4];
	uint8_t esb_prefix;
	uint8_t esb_channel;
	uint8_t esb_channel_map[OTA_ESB_CHANNEL_MAP_SIZE];
	uint8_t usb_out_ep;
	uint8_t reserved;
};

struct ota_exchange
{
	uint8_t request[OTA_RECORD_MAX];
	uint8_t length;
	uint8_t response[OTA_RESPONSE_SIZE];
};

enum ota_sequence_action
{
	OTA_ACCEPT_REQUEST,
	OTA_REPEAT_RESPONSE,
	OTA_REJECT_SEQUENCE,
};

static inline uint16_t ota_get_le16(const uint8_t data[static 2])
{
	return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

/* HELLO starts a fresh sequence. Only an exact retry of the previous record
 * may reuse its sequence number and response. */
static inline enum ota_sequence_action
ota_check_sequence(const struct ota_exchange *last,
                   const uint8_t request[static OTA_RECORD_HEADER_SIZE], uint8_t length)
{
	if(request[0] == OTA_CMD_HELLO || last->length == 0)
	{
		return OTA_ACCEPT_REQUEST;
	}
	uint16_t previous = ota_get_le16(&last->request[1]);
	uint16_t sequence = ota_get_le16(&request[1]);
	if(sequence == (uint16_t)(previous + 1u))
	{
		return OTA_ACCEPT_REQUEST;
	}
	if(sequence != previous || length != last->length)
	{
		return OTA_REJECT_SEQUENCE;
	}
	for(uint8_t i = 0; i < length; ++i)
	{
		if(last->request[i] != request[i])
		{
			return OTA_REJECT_SEQUENCE;
		}
	}
	return OTA_REPEAT_RESPONSE;
}

static inline uint32_t ota_get_le32(const uint8_t data[static 4])
{
	return (uint32_t)data[0] |
	       ((uint32_t)data[1] << 8) |
	       ((uint32_t)data[2] << 16) |
	       ((uint32_t)data[3] << 24);
}

static inline void ota_put_le16(uint16_t value, uint8_t data[static 2])
{
	data[0] = (uint8_t)value;
	data[1] = (uint8_t)(value >> 8);
}

static inline void ota_put_le32(uint32_t value, uint8_t data[static 4])
{
	data[0] = (uint8_t)value;
	data[1] = (uint8_t)(value >> 8);
	data[2] = (uint8_t)(value >> 16);
	data[3] = (uint8_t)(value >> 24);
}

static inline uint32_t ota_handoff_checksum(const struct ota_handoff *handoff)
{
	uint32_t value = handoff->magic ^
	                 handoff->protocol_version ^
	                 handoff->image_size ^
	                 handoff->image_crc32 ^
	                 handoff->transport ^
	                 0x6d3a21f0u;

	for(uint32_t i = 0; i < sizeof(handoff->esb_base); ++i)
	{
		value = (value << 5) | (value >> 27);
		value ^= handoff->esb_base[i];
	}
	value ^= (uint32_t)handoff->esb_prefix << 24;
	value ^= (uint32_t)handoff->esb_channel << 16;
	value ^= (uint32_t)handoff->usb_out_ep << 8;
	for(uint32_t i = 0; i < sizeof(handoff->esb_channel_map); ++i)
	{
		value ^= (uint32_t)handoff->esb_channel_map[i] << (i * 8u);
	}
	return value;
}
