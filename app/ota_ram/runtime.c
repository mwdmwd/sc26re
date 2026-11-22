/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <nrf52833.h>
#include <nrf52833_bitfields.h>
#include <tinycrypt/sha256.h>

#include "ota_protocol.h"

enum
{
	OTA_ESB_MAX_PAYLOAD = 128,
	/* A full poll can contain this many two-byte READ records. */
	OTA_ESB_REPLY_COUNT = OTA_ESB_MAX_PAYLOAD / 2,
	OTA_ESB_HOST_IDLE = 0xe2,
	OTA_ESB_HOST_POLL = 0xe3,
	OTA_ESB_HOST_CHANNEL_MAP = 0xe4,
	OTA_ESB_HOST_AWAKE = 0xe7,
	OTA_ESB_APP_REPORT_WRITE = 0x01,
	OTA_ESB_APP_REPORT_READ = 0x03,
	OTA_ESB_APP_HAPTICS = 0x05,
	OTA_ESB_CONTROLLER_INPUT = 0xf1,
	OTA_ESB_CONTROLLER_STATUS = 0xf3,
	OTA_ESB_TLV_WRITE_RESULT = 0x02,
	OTA_ESB_TLV_FEATURE_RESPONSE = 0x04,
	OTA_ESB_TLV_INPUT_REPORT = 0x06,
	OTA_ESB_STATE_REPORT_ID = 0x42,
	OTA_ESB_STATE_REPORT_SIZE = 54,
	OTA_ESB_MOUSE_REPORT_ID = 0x40,
	OTA_ESB_MOUSE_REPORT_SIZE = 5,
	OTA_ESB_KEYBOARD_REPORT_ID = 0x41,
	OTA_ESB_KEYBOARD_REPORT_SIZE = 8,
	OTA_ESB_CHANNEL_UNUSED = 0xff,
	OTA_ESB_CHANNEL_MAX = 100,
	OTA_ESB_SCAN_INTERVAL_US = 13000,

	OTA_USB_REQUEST_GET_REPORT = 0x01,
	OTA_USB_REQUEST_SET_REPORT = 0x09,
	OTA_USB_REQUEST_TYPE_GET_FEATURE = 0xa1,
	OTA_USB_REQUEST_TYPE_SET_FEATURE = 0x21,
	OTA_USB_REPORT_TYPE_FEATURE = 3,

	OTA_WDT_RELOAD = 0x6e524635u,
	OTA_INACTIVITY_TIMEOUT_US = 120000000u,
	OTA_LED_RED_PIN = 9u,
	OTA_LED_GREEN_PIN = 22u,
	OTA_LED_BLUE_PIN = 0u,
	OTA_LED_WHITE_PIN = 8u,
};

struct ota_page_state
{
	uint8_t data[OTA_PAGE_SIZE] __attribute__((aligned(4)));
	uint8_t expected_sha256[OTA_SHA256_SIZE];
	uint8_t received_bitmap[OTA_CHUNK_BITMAP_BYTES];
	uint16_t index;
	uint16_t valid_length;
	uint8_t total_chunks;
	uint8_t received_chunks;
	uint8_t matches_flash;
	uint8_t active;
};

struct ota_esb_packet
{
	uint8_t length;
	uint8_t data[OTA_ESB_MAX_PAYLOAD];
};

struct ota_esb_reply
{
	uint8_t subtype;
	uint8_t data[OTA_RESPONSE_SIZE];
};

struct ota_runtime_state
{
	uint32_t crc32_table[256];
	struct ota_handoff handoff;
	struct ota_exchange last;
	struct ota_page_state page;
	uint8_t committed[(OTA_MAX_PAGES + 7u) / 8u];
	uint8_t feature_response[OTA_FEATURE_REPORT_SIZE - 1u];
	uint8_t usb_out[OTA_FEATURE_REPORT_SIZE] __attribute__((aligned(4)));
	uint8_t usb_in[OTA_FEATURE_REPORT_SIZE] __attribute__((aligned(4)));
	uint8_t usb_stream[OTA_FEATURE_REPORT_SIZE] __attribute__((aligned(4)));
	uint8_t esb_rx_dma[OTA_ESB_MAX_PAYLOAD + 2u] __attribute__((aligned(4)));
	uint8_t esb_tx_dma[OTA_ESB_MAX_PAYLOAD + 2u] __attribute__((aligned(4)));
	struct ota_esb_reply esb_replies[OTA_ESB_REPLY_COUNT];
	struct ota_esb_packet esb_active_ack;
	uint32_t last_esb_crc;
	uint32_t last_esb_rx_us;
	uint32_t last_activity_us;
	uint32_t app_base;
	uint32_t pending_reset_vector;
	uint16_t total_pages;
	uint16_t committed_count;
	uint8_t phase;
	uint8_t last_esb_pid;
	uint8_t esb_scan_index;
	uint8_t invalidated;
	uint8_t page_zero_committed;
	uint8_t esb_duplicate_valid;
	uint8_t esb_reply_head;
	uint8_t esb_reply_count;
	uint8_t esb_releases_pending;
	uint8_t esb_status_pending;
	uint8_t esb_awake;
	uint8_t usb_stream_ep;
	uint8_t usb_out_active;
	uint8_t usb_out_dma_active;
	uint8_t usb_in_active;
	uint8_t usb_in_dma_active;
	uint8_t led_on;
	uint8_t finalized;
};

static struct ota_runtime_state state;

extern uint32_t __bss_start;
extern uint32_t __bss_end;
extern uint32_t __stack_top;

static void ota_ram_fault(void) __attribute__((noreturn));
void ota_ram_reset(const struct ota_handoff *handoff) __attribute__((noreturn));

__attribute__((section(".vectors"), used)) const uintptr_t ota_ram_vectors[] = {
	(uintptr_t)&__stack_top,
	(uintptr_t)ota_ram_reset,
	(uintptr_t)ota_ram_fault, /* NMI */
	(uintptr_t)ota_ram_fault, /* HardFault */
	(uintptr_t)ota_ram_fault, /* MemManage */
	(uintptr_t)ota_ram_fault, /* BusFault */
	(uintptr_t)ota_ram_fault, /* UsageFault */
	0,
	0,
	0,
	0,
	(uintptr_t)ota_ram_fault, /* SVCall */
	(uintptr_t)ota_ram_fault, /* DebugMonitor */
	0,
	(uintptr_t)ota_ram_fault, /* PendSV */
	(uintptr_t)ota_ram_fault, /* SysTick */
};

/* The updater supplies its own C runtime while application flash is busy. */
void *memcpy(void *destination, const void *source, size_t length)
{
	unsigned char *out = destination;
	const unsigned char *in = source;

	while(length-- != 0u)
	{
		*out++ = *in++;
	}
	return destination;
}

void *memset(void *destination, int value, size_t length)
{
	unsigned char *out = destination;

	while(length-- != 0u)
	{
		*out++ = (unsigned char)value;
	}
	return destination;
}

int memcmp(const void *left, const void *right, size_t length)
{
	const unsigned char *a = left;
	const unsigned char *b = right;

	while(length-- != 0u)
	{
		if(*a != *b)
		{
			return *a - *b;
		}
		a++;
		b++;
	}
	return 0;
}

static void watchdog_feed(void)
{
	if((NRF_WDT->RUNSTATUS & 1u) != 0u && (NRF_WDT->RREN & 1u) != 0u)
	{
		NRF_WDT->RR[0] = OTA_WDT_RELOAD;
	}
}

static void ota_led_set(uint8_t on)
{
	state.led_on = on != 0u;
#if OTA_TARGET_MICROBIT
	if(state.led_on)
	{
		NRF_P0->OUTSET = 1u << 15;
	}
	else
	{
		NRF_P0->OUTCLR = 1u << 15;
	}
#else
	if(state.led_on)
	{
		NRF_P1->OUTCLR = 1u << OTA_LED_BLUE_PIN;
	}
	else
	{
		NRF_P1->OUTSET = 1u << OTA_LED_BLUE_PIN;
	}
#endif
}

static void ota_led_toggle(void)
{
	ota_led_set(!state.led_on);
}

static void ota_led_off(void)
{
	state.led_on = 0;
#if OTA_TARGET_MICROBIT
	/* Matrix rows are active-high and columns active-low. */
	NRF_P0->OUTCLR = (1u << 21) | (1u << 22) | (1u << 15) | (1u << 24) | (1u << 19);
	NRF_P0->OUTSET = (1u << 28) | (1u << 11) | (1u << 31) | (1u << 30);
	NRF_P1->OUTSET = 1u << 5;
#else
	NRF_P1->OUTSET = 1u << OTA_LED_BLUE_PIN;
#endif
}

static void ota_led_start(void)
{
#if OTA_TARGET_MICROBIT
	ota_led_off();
	NRF_P0->DIRSET = (1u << 21) |
	                 (1u << 22) |
	                 (1u << 15) |
	                 (1u << 24) |
	                 (1u << 19) |
	                 (1u << 28) |
	                 (1u << 11) |
	                 (1u << 31) |
	                 (1u << 30);
	NRF_P1->DIRSET = 1u << 5;
	/* A horizontal line remains visible without refresh interrupts. */
	NRF_P0->OUTCLR = (1u << 28) | (1u << 11) | (1u << 31) | (1u << 30);
	NRF_P1->OUTCLR = 1u << 5;
	ota_led_set(1);
#else
	/* The RGBW channels are active-low: leave only blue asserted. */
	NRF_P0->OUTSET = 1u << OTA_LED_GREEN_PIN;
	NRF_P0->DIRSET = 1u << OTA_LED_GREEN_PIN;
	NRF_P1->OUTSET = (1u << OTA_LED_RED_PIN) | (1u << OTA_LED_BLUE_PIN) | (1u << OTA_LED_WHITE_PIN);
	NRF_P1->DIRSET = (1u << OTA_LED_RED_PIN) | (1u << OTA_LED_BLUE_PIN) | (1u << OTA_LED_WHITE_PIN);
	ota_led_set(1);
#endif
}

static void system_reset(void) __attribute__((noreturn));

static void system_reset(void)
{
	ota_led_off();
	__asm volatile("dsb" ::: "memory");
	SCB->AIRCR = (0x5fau << SCB_AIRCR_VECTKEY_Pos) | SCB_AIRCR_SYSRESETREQ_Msk;
	__asm volatile("dsb" ::: "memory");
	for(;;)
	{
		__asm volatile("nop");
	}
}

#if OTA_TARGET_VALVE_HEADER
static void enter_valve_isp(void) __attribute__((noreturn));
static void enter_valve_isp(void)
{
	volatile uint32_t *const magic = (volatile uint32_t *)0x2001fff0u;

	magic[0] = 0xcd595b80u;
	magic[1] = 0x93541da0u;
	magic[2] = 0x0078143cu;
	magic[3] = 0;
	system_reset();
}
#endif

static void enter_wired_recovery(void) __attribute__((noreturn));

static void enter_wired_recovery(void)
{
#if OTA_TARGET_VALVE_HEADER
	enter_valve_isp();
#else
	system_reset();
#endif
}

static void ota_ram_fault(void)
{
	enter_wired_recovery();
}

static void crc32_init_table(void)
{
	for(uint32_t i = 0; i < 256u; ++i)
	{
		uint32_t value = i;

		for(uint32_t bit = 0; bit < 8u; ++bit)
		{
			uint32_t mask = 0u - (value & 1u);
			value = (value >> 1) ^ (0xedb88320u & mask);
		}
		state.crc32_table[i] = value;
	}
}

/* Keep full-image CRC32 verification well under the ESB session timeout. */
static uint32_t crc32_update(uint32_t crc, const uint8_t *data, uint32_t length)
{
	while(length != 0u && (((uintptr_t)data) & 3u) != 0u)
	{
		crc = (crc >> 8) ^ state.crc32_table[(crc ^ *data++) & 0xffu];
		length--;
	}
	while(length >= 4u)
	{
		crc ^= *(const uint32_t *)data;
		data += 4;
		length -= 4u;
		crc = (crc >> 8) ^ state.crc32_table[crc & 0xffu];
		crc = (crc >> 8) ^ state.crc32_table[crc & 0xffu];
		crc = (crc >> 8) ^ state.crc32_table[crc & 0xffu];
		crc = (crc >> 8) ^ state.crc32_table[crc & 0xffu];
	}
	while(length-- != 0u)
	{
		crc = (crc >> 8) ^ state.crc32_table[(crc ^ *data++) & 0xffu];
	}
	return crc;
}

static uint32_t crc32(const uint8_t *data, uint32_t length)
{
	return ~crc32_update(0xffffffffu, data, length);
}

static uint8_t page_matches_sha256(const uint8_t data[static OTA_PAGE_SIZE],
                                   const uint8_t expected[static OTA_SHA256_SIZE])
{
	struct tc_sha256_state_struct context;
	uint8_t digest[OTA_SHA256_SIZE];

	return tc_sha256_init(&context) == 1 &&
	       tc_sha256_update(&context, data, OTA_PAGE_SIZE) == 1 &&
	       tc_sha256_final(digest, &context) == 1 &&
	       memcmp(digest, expected, sizeof(digest)) == 0;
}

static uint8_t power_good(void)
{
	return NRF_POWER->EVENTS_POFWARN == 0u;
}

static uint8_t nvmc_wait_ready(void)
{
	uint8_t good = power_good();

	while(NRF_NVMC->READY == 0u)
	{
		watchdog_feed();
		if(!power_good())
		{
			good = 0;
		}
	}
	return good && power_good();
}

static uint8_t nvmc_store_and_wait(uint32_t address, uint32_t value)
{
	*(volatile uint32_t *)address = value;
	/* Drain the flash store before polling NVMC READY from SRAM. */
	__asm volatile("dsb" ::: "memory");
	return nvmc_wait_ready();
}

static uint8_t nvmc_read_mode(void)
{
	NRF_NVMC->CONFIG = NVMC_CONFIG_WEN_Ren;
	return nvmc_wait_ready();
}

static uint8_t nvmc_erase_page(uint32_t address)
{
	if((address & (OTA_PAGE_SIZE - 1u)) != 0u || !power_good())
	{
		return 0;
	}

	NRF_NVMC->CONFIG = NVMC_CONFIG_WEN_Een;
	if(!nvmc_wait_ready())
	{
		(void)nvmc_read_mode();
		return 0;
	}
	/* A warning after this write can leave a partially erased page. */
	state.invalidated = 1;
	NRF_NVMC->ERASEPAGE = address;
	if(!nvmc_wait_ready())
	{
		(void)nvmc_read_mode();
		return 0;
	}
	return nvmc_read_mode();
}

static uint8_t nvmc_write_word(uint32_t address, uint32_t value)
{
	if((address & 3u) != 0u || !power_good())
	{
		return 0;
	}

	NRF_NVMC->CONFIG = NVMC_CONFIG_WEN_Wen;
	if(!nvmc_wait_ready())
	{
		(void)nvmc_read_mode();
		return 0;
	}
	if(!nvmc_store_and_wait(address, value))
	{
		(void)nvmc_read_mode();
		return 0;
	}
	return nvmc_read_mode();
}

static uint8_t page_committed(uint16_t page)
{
	return (state.committed[page >> 3] & (uint8_t)(1u << (page & 7u))) != 0u;
}

static void mark_page_committed(uint16_t page)
{
	uint8_t mask = (uint8_t)(1u << (page & 7u));

	if((state.committed[page >> 3] & mask) == 0u)
	{
		state.committed[page >> 3] |= mask;
		state.committed_count++;
	}
}

static uint8_t all_body_pages_committed(void)
{
	for(uint16_t page = 1; page < state.total_pages; ++page)
	{
		if(!page_committed(page))
		{
			return 0;
		}
	}
	return 1;
}

static uint8_t invalidate_installed_image(void)
{
	if(state.invalidated)
	{
		return 1;
	}
#if OTA_TARGET_VALVE_HEADER
	if(!nvmc_erase_page(OTA_HEADER_PAGE))
	{
		return 0;
	}
#endif
	if(!nvmc_erase_page(state.app_base))
	{
		return 0;
	}
	return 1;
}

static uint32_t page_word(uint32_t offset)
{
	return ota_get_le32(&state.page.data[offset]);
}

static uint8_t nvmc_write_page(uint32_t address, uint8_t is_page_zero)
{
	if((address & (OTA_PAGE_SIZE - 1u)) != 0u || !power_good())
	{
		return 0;
	}

	NRF_NVMC->CONFIG = NVMC_CONFIG_WEN_Wen;
	if(!nvmc_wait_ready())
	{
		(void)nvmc_read_mode();
		return 0;
	}
	for(uint32_t offset = 0; offset < OTA_PAGE_SIZE; offset += 4u)
	{
		uint32_t value = page_word(offset);

		if((is_page_zero && offset == 4u) || value == 0xffffffffu)
		{
			continue;
		}
		if(!power_good())
		{
			(void)nvmc_read_mode();
			return 0;
		}
		if(!nvmc_store_and_wait(address + offset, value))
		{
			(void)nvmc_read_mode();
			return 0;
		}
	}
	return nvmc_read_mode();
}

static uint8_t program_active_page(void)
{
	uint32_t address = state.app_base + ((uint32_t)state.page.index << 12);
	uint8_t is_page_zero = state.page.index == 0u;

	if(!invalidate_installed_image())
	{
		return power_good() ? OTA_STATUS_FLASH : OTA_STATUS_POWER;
	}
	if(!is_page_zero && !nvmc_erase_page(address))
	{
		return power_good() ? OTA_STATUS_FLASH : OTA_STATUS_POWER;
	}
	if(!nvmc_write_page(address, is_page_zero))
	{
		return power_good() ? OTA_STATUS_FLASH : OTA_STATUS_POWER;
	}

	for(uint32_t offset = 0; offset < OTA_PAGE_SIZE; offset += 4u)
	{
		uint32_t expected = page_word(offset);

		if(is_page_zero && offset == 4u)
		{
			expected = 0xffffffffu;
		}
		if(*(volatile const uint32_t *)(address + offset) != expected)
		{
			return OTA_STATUS_VERIFY;
		}
	}

	if(is_page_zero)
	{
		state.pending_reset_vector = page_word(4u);
		state.page_zero_committed = 1;
	}
	mark_page_committed(state.page.index);
	return OTA_STATUS_OK;
}

static uint8_t image_vectors_valid(void)
{
	uint32_t initial_sp = *(volatile const uint32_t *)state.app_base;
	uint32_t reset = state.pending_reset_vector;
	uint32_t reset_address = reset & ~1u;

	if((initial_sp & 7u) != 0u || initial_sp <= 0x20000000u || initial_sp > 0x20020000u)
	{
		return 0;
	}
	if((reset & 1u) == 0u || reset_address - state.app_base >= state.handoff.image_size)
	{
		return 0;
	}
	return 1;
}

static uint8_t all_pages_committed(void)
{
	return state.committed_count == state.total_pages && state.page_zero_committed;
}

static uint32_t virtual_image_crc32(void)
{
	uint8_t reset_vector[4];
	uint32_t crc = 0xffffffffu;
	const uint8_t *flash = (const uint8_t *)state.app_base;

	ota_put_le32(state.pending_reset_vector, reset_vector);
	crc = crc32_update(crc, flash, 4u);
	crc = crc32_update(crc, reset_vector, sizeof(reset_vector));
	crc = crc32_update(crc, flash + 8u, state.handoff.image_size - 8u);
	return ~crc;
}

static void invalidate_candidate_image(void)
{
	(void)nvmc_erase_page(state.app_base);
}

static uint8_t finalize_image(void)
{
#if OTA_TARGET_VALVE_HEADER
	uint32_t header[8] = {
		OTA_VALVE_IBEX_IMAGE_MAGIC,
		state.handoff.image_size,
		state.handoff.image_crc32,
		0,
		0,
		0,
		0,
		0,
	};
#endif

	if(!all_pages_committed() || !image_vectors_valid())
	{
		return OTA_STATUS_BAD_STATE;
	}
	if(virtual_image_crc32() != state.handoff.image_crc32)
	{
		return OTA_STATUS_BAD_CRC;
	}
	if(!nvmc_write_word(state.app_base + 4u, state.pending_reset_vector))
	{
		invalidate_candidate_image();
		return power_good() ? OTA_STATUS_FLASH : OTA_STATUS_POWER;
	}
	if(*(volatile const uint32_t *)(state.app_base + 4u) != state.pending_reset_vector)
	{
		invalidate_candidate_image();
		return OTA_STATUS_VERIFY;
	}

#if OTA_TARGET_VALVE_HEADER
	/* Publish the magic only after every other header word has read back. */
	for(uint32_t i = 8u; i-- > 0u;)
	{
		if(header[i] != 0xffffffffu && !nvmc_write_word(OTA_HEADER_ADDRESS + i * 4u, header[i]))
		{
			invalidate_candidate_image();
			return power_good() ? OTA_STATUS_FLASH : OTA_STATUS_POWER;
		}
		if(*(volatile const uint32_t *)(OTA_HEADER_ADDRESS + i * 4u) != header[i])
		{
			invalidate_candidate_image();
			return OTA_STATUS_VERIFY;
		}
	}
#endif
	return OTA_STATUS_OK;
}

static void activity_touch(void)
{
	NRF_TIMER4->TASKS_CAPTURE[0] = 1;
	state.last_activity_us = NRF_TIMER4->CC[0];
}

static uint8_t page_chunk_count(uint16_t valid_length)
{
	return (uint8_t)((valid_length + OTA_CHUNK_DATA_MAX - 1u) / OTA_CHUNK_DATA_MAX);
}

static uint32_t page_chunk_length(uint16_t valid_length, uint8_t chunk_index)
{
	uint32_t offset = (uint32_t)chunk_index * OTA_CHUNK_DATA_MAX;
	uint32_t remaining;

	if(offset >= valid_length)
	{
		return 0u;
	}
	remaining = valid_length - offset;
	return remaining > OTA_CHUNK_DATA_MAX ? OTA_CHUNK_DATA_MAX : remaining;
}

static void mark_chunk_received(uint8_t chunk_index)
{
	uint8_t byte_index = (uint8_t)(chunk_index >> 3);
	uint8_t mask = (uint8_t)(1u << (chunk_index & 7u));

	if((state.page.received_bitmap[byte_index] & mask) == 0u)
	{
		state.page.received_bitmap[byte_index] |= mask;
		state.page.received_chunks++;
	}
}

static void build_response(uint8_t command, uint16_t sequence, uint8_t status)
{
	uint8_t *response = state.feature_response;

	memset(response, 0, sizeof(state.feature_response));
	response[0] = OTA_FEATURE_OPCODE;
	response[1] = OTA_RESPONSE_SIZE - 2u;
	response[2] = command;
	ota_put_le16(sequence, &response[3]);
	response[5] = status;
	response[6] = state.phase;
	ota_put_le16(state.page.active ? state.page.index : OTA_INVALID_PAGE, &response[7]);
	ota_put_le16(state.committed_count, &response[9]);
	ota_put_le16(state.total_pages, &response[11]);
	response[13] = state.invalidated;
	ota_put_le32(OTA_APP_BASE, &response[14]);
	ota_put_le32(OTA_APP_CAPACITY, &response[18]);
	if(state.page.active)
	{
		memcpy(&response[22], state.page.received_bitmap, OTA_CHUNK_BITMAP_BYTES);
	}
}

static uint8_t command_page_begin(const uint8_t *request, uint32_t length)
{
	uint16_t page;
	uint16_t valid_length;
	uint32_t expected_length;

	if(length != 7u + OTA_SHA256_SIZE)
	{
		return OTA_STATUS_BAD_LENGTH;
	}
	page = ota_get_le16(&request[3]);
	valid_length = ota_get_le16(&request[5]);
	if(page >= state.total_pages || page_committed(page))
	{
		return OTA_STATUS_BAD_PAGE;
	}
	expected_length = state.handoff.image_size - ((uint32_t)page << 12);
	if(expected_length > OTA_PAGE_SIZE)
	{
		expected_length = OTA_PAGE_SIZE;
	}
	if(valid_length != expected_length || valid_length == 0u)
	{
		return OTA_STATUS_BAD_LENGTH;
	}
	if(page == 0u && !all_body_pages_committed())
	{
		return OTA_STATUS_BAD_STATE;
	}

	memset(state.page.received_bitmap, 0, sizeof(state.page.received_bitmap));
	state.page.index = page;
	state.page.valid_length = valid_length;
	memcpy(state.page.expected_sha256, &request[7], sizeof(state.page.expected_sha256));
	state.page.total_chunks = page_chunk_count(valid_length);
	state.page.received_chunks = 0;
	state.page.active = 1;
	state.phase = OTA_PHASE_RECEIVING;

	/* Rewriting page zero defers publication of the reset vector until FINALIZE. */
	const uint8_t *flash = (const uint8_t *)(state.app_base + (uint32_t)page * OTA_PAGE_SIZE);
	state.page.matches_flash = page != 0u && page_matches_sha256(flash, state.page.expected_sha256);
	if(state.page.matches_flash)
	{
		for(uint8_t chunk = 0; chunk < state.page.total_chunks; ++chunk)
		{
			state.page.received_bitmap[chunk >> 3] |= (uint8_t)(1u << (chunk & 7u));
		}
		state.page.received_chunks = state.page.total_chunks;
	}
	else
	{
		memset(state.page.data, 0xffu, sizeof(state.page.data));
	}
	return OTA_STATUS_OK;
}

static void process_stream_packet(const uint8_t *packet, uint32_t length)
{
	uint8_t page;
	uint8_t chunk_index;
	uint32_t chunk_length;
	uint32_t offset;

	if(length != OTA_FEATURE_REPORT_SIZE ||
	   packet[0] != OTA_STREAM_REPORT_ID ||
	   packet[1] != OTA_FEATURE_OPCODE ||
	   state.phase != OTA_PHASE_RECEIVING ||
	   state.finalized ||
	   !state.page.active)
	{
		return;
	}
	page = packet[2];
	chunk_index = packet[3];
	if(page != state.page.index || chunk_index >= state.page.total_chunks)
	{
		return;
	}
	if(crc32(&packet[1], 3u + OTA_CHUNK_DATA_MAX) != ota_get_le32(&packet[4u + OTA_CHUNK_DATA_MAX]))
	{
		return;
	}
	activity_touch();
	if(state.page.matches_flash)
	{
		return;
	}
	chunk_length = page_chunk_length(state.page.valid_length, chunk_index);
	offset = (uint32_t)chunk_index * OTA_CHUNK_DATA_MAX;
	memcpy(&state.page.data[offset], &packet[4], chunk_length);
	mark_chunk_received(chunk_index);
}

static uint8_t command_page_commit(const uint8_t *request, uint32_t length)
{
	uint16_t page;
	uint8_t status;

	if(length != 5u)
	{
		return OTA_STATUS_BAD_LENGTH;
	}
	page = ota_get_le16(&request[3]);
	if(!state.page.active || page != state.page.index)
	{
		return OTA_STATUS_BAD_PAGE;
	}
	if(state.page.received_chunks != state.page.total_chunks)
	{
		return OTA_STATUS_INCOMPLETE;
	}
	if(state.page.matches_flash)
	{
		mark_page_committed(state.page.index);
		status = OTA_STATUS_OK;
	}
	else
	{
		if(!page_matches_sha256(state.page.data, state.page.expected_sha256))
		{
			return OTA_STATUS_HASH_MISMATCH;
		}
		status = program_active_page();
	}
	if(status == OTA_STATUS_OK)
	{
		state.page.active = 0;
		state.phase = all_pages_committed() ? OTA_PHASE_READY : OTA_PHASE_RAM;
		ota_led_toggle();
	}
	else
	{
		state.phase = OTA_PHASE_FAILED;
	}
	return status;
}

static void process_feature_request(const uint8_t *report, uint32_t length)
{
	uint8_t command;
	uint8_t status = OTA_STATUS_OK;
	uint16_t sequence;
	uint32_t record_length;

	if(length > 1u && report[0] == 1u)
	{
		report++;
		length--;
	}
	if(length < 2u || report[0] != OTA_FEATURE_OPCODE)
	{
		return;
	}
	record_length = report[1];
	if(record_length < OTA_RECORD_HEADER_SIZE ||
	   record_length > OTA_RECORD_MAX ||
	   record_length > length - 2u)
	{
		return;
	}
	report += 2;
	length = record_length;
	command = report[0];
	sequence = ota_get_le16(&report[1]);
	activity_touch();

	switch(ota_check_sequence(&state.last, report, length))
	{
		case OTA_REPEAT_RESPONSE:
			memcpy(state.feature_response, state.last.response, OTA_RESPONSE_SIZE);
			return;
		case OTA_REJECT_SEQUENCE:
			build_response(command, sequence, OTA_STATUS_BAD_SEQUENCE);
			return;
		case OTA_ACCEPT_REQUEST:
			break;
	}

	/* A flash error is terminal. Retrying a failed erase as though it had
	 * succeeded can leave executable fragments from the previous image. */
	if((state.phase == OTA_PHASE_FAILED || state.finalized) &&
	   command != OTA_CMD_HELLO &&
	   command != OTA_CMD_ABORT_TO_RECOVERY &&
	   command != OTA_CMD_EXIT &&
	   command != OTA_CMD_ACTIVATE)
	{
		build_response(command, sequence, OTA_STATUS_BAD_STATE);
		return;
	}
	switch(command)
	{
		case OTA_CMD_HELLO:
			if(length != 7u)
			{
				status = OTA_STATUS_BAD_LENGTH;
			}
			else if(ota_get_le32(&report[3]) != OTA_PROTOCOL_VERSION)
			{
				status = OTA_STATUS_BAD_PROTOCOL;
			}
			break;
		case OTA_CMD_PAGE_BEGIN:
			status = command_page_begin(report, length);
			break;
		case OTA_CMD_PAGE_COMMIT:
			status = command_page_commit(report, length);
			break;
		case OTA_CMD_FINALIZE:
			if(length != 7u || ota_get_le32(&report[3]) != OTA_ENTER_TOKEN)
			{
				status = OTA_STATUS_BAD_LENGTH;
				break;
			}
			status = finalize_image();
			if(status == OTA_STATUS_OK)
			{
				state.finalized = 1;
			}
			else
			{
				state.phase = OTA_PHASE_FAILED;
			}
			break;
		case OTA_CMD_ABORT_TO_RECOVERY:
			if(length == 7u && ota_get_le32(&report[3]) == OTA_ENTER_TOKEN)
			{
				enter_wired_recovery();
			}
			status = OTA_STATUS_BAD_LENGTH;
			break;
		case OTA_CMD_ACTIVATE:
			if(length == 7u && ota_get_le32(&report[3]) == OTA_ENTER_TOKEN && state.finalized)
			{
				system_reset();
			}
			status = OTA_STATUS_BAD_STATE;
			break;
		case OTA_CMD_EXIT:
			if(length == 7u && ota_get_le32(&report[3]) == OTA_ENTER_TOKEN && !state.invalidated)
			{
				system_reset();
			}
			status = OTA_STATUS_BAD_STATE;
			break;
		default:
			status = OTA_STATUS_BAD_COMMAND;
			break;
	}

	build_response(command, sequence, status);
	state.last.length = length;
	memcpy(state.last.request, report, length);
	memcpy(state.last.response, state.feature_response, OTA_RESPONSE_SIZE);
}

#if OTA_SUPPORT_USB
static uint8_t usb_poll_stream_out(void)
{
	uint8_t ep = state.usb_stream_ep;
	uint32_t bit;
	uint32_t size;
	uint32_t amount;

	if(ep == 0u || state.usb_out_dma_active || state.usb_in_dma_active)
	{
		return 0;
	}
	bit = 1u << (16u + ep);
	if((NRF_USBD->EPDATASTATUS & bit) == 0u)
	{
		return 0;
	}
	NRF_USBD->EVENTS_EPDATA = 0;
	NRF_USBD->EPDATASTATUS = bit;
	size = NRF_USBD->SIZE.EPOUT[ep];
	if(size == 0u)
	{
		NRF_USBD->SIZE.EPOUT[ep] = 0;
		return 1;
	}
	if(size > sizeof(state.usb_stream))
	{
		size = sizeof(state.usb_stream);
	}
	NRF_USBD->EVENTS_ENDEPOUT[ep] = 0;
	NRF_USBD->EPOUT[ep].PTR = (uint32_t)state.usb_stream;
	NRF_USBD->EPOUT[ep].MAXCNT = size;
	NRF_USBD->TASKS_STARTEPOUT[ep] = 1;
	while(NRF_USBD->EVENTS_ENDEPOUT[ep] == 0u)
	{
		watchdog_feed();
	}
	amount = NRF_USBD->EPOUT[ep].AMOUNT;
	NRF_USBD->EVENTS_ENDEPOUT[ep] = 0;
	process_stream_packet(state.usb_stream, amount);
	return 1;
}

static uint8_t usb_control_superseded(void)
{
	return NRF_USBD->EVENTS_EP0SETUP || NRF_USBD->EVENTS_USBRESET;
}

static void usb_start_out(uint32_t length)
{
	NRF_USBD->EVENTS_ENDEPOUT[0] = 0;
	NRF_USBD->EPOUT[0].PTR = (uint32_t)state.usb_out;
	NRF_USBD->EPOUT[0].MAXCNT = length;
	if(usb_control_superseded())
	{
		return;
	}
	/* Admit the host packet first. EasyDMA starts after EP0DATADONE. */
	NRF_USBD->TASKS_EP0RCVOUT = 1;
	state.usb_out_active = 1;
	state.usb_out_dma_active = 0;
}

static void usb_start_in(uint32_t length)
{
	memset(state.usb_in, 0, sizeof(state.usb_in));
	state.usb_in[0] = 1;
	memcpy(&state.usb_in[1], state.feature_response, sizeof(state.feature_response));
	NRF_USBD->EVENTS_ENDEPIN[0] = 0;
	NRF_USBD->EPIN[0].PTR = (uint32_t)state.usb_in;
	NRF_USBD->EPIN[0].MAXCNT = length;
	if(usb_control_superseded())
	{
		return;
	}
	NRF_USBD->TASKS_STARTEPIN[0] = 1;
	state.usb_in_active = 1;
	state.usb_in_dma_active = 1;
}

static void usb_poll(void)
{
	if(NRF_USBD->EVENTS_USBRESET != 0u)
	{
		NRF_USBD->EVENTS_USBRESET = 0;
		if(state.finalized || !state.invalidated)
		{
			system_reset();
		}
		enter_wired_recovery();
	}

	if(state.usb_in_dma_active && NRF_USBD->EVENTS_ENDEPIN[0] != 0u)
	{
		/* EasyDMA is done; host acknowledgement arrives as EP0DATADONE. */
		NRF_USBD->EVENTS_ENDEPIN[0] = 0;
		state.usb_in_dma_active = 0;
	}
	if(state.usb_out_dma_active && NRF_USBD->EVENTS_ENDEPOUT[0] != 0u)
	{
		uint32_t amount = NRF_USBD->EPOUT[0].AMOUNT;

		NRF_USBD->EVENTS_ENDEPOUT[0] = 0;
		state.usb_out_active = 0;
		state.usb_out_dma_active = 0;
		/* Drain any queued Output stream packet before handling EP0 commands
		 * such as PAGE_COMMIT. */
		for(uint32_t drained = 0; drained < 4u && usb_poll_stream_out(); ++drained)
		{
		}
		if(!usb_control_superseded() && amount <= sizeof(state.usb_out))
		{
			process_feature_request(state.usb_out, amount);
		}
		/* A new SETUP can also arrive while the flash command is executing. */
		if(!usb_control_superseded())
		{
			NRF_USBD->TASKS_EP0STATUS = 1;
		}
	}

	(void)usb_poll_stream_out();

	if(NRF_USBD->EVENTS_EP0SETUP != 0u)
	{
		if(state.usb_out_dma_active || state.usb_in_dma_active || NRF_USBD->EVENTS_USBRESET)
		{
			return;
		}
		NRF_USBD->EVENTS_EP0SETUP = 0;
		NRF_USBD->EVENTS_EP0DATADONE = 0;
		uint32_t request_type = NRF_USBD->BMREQUESTTYPE;
		uint32_t request = NRF_USBD->BREQUEST;
		uint32_t report_type = NRF_USBD->WVALUEH;
		uint32_t report_id = NRF_USBD->WVALUEL;
		uint32_t length = NRF_USBD->WLENGTHL | (NRF_USBD->WLENGTHH << 8);

		/* A SETUP token aborts any earlier control transfer. */
		state.usb_out_active = 0;
		state.usb_in_active = 0;
		if(usb_control_superseded())
		{
			return;
		}
		if(length != OTA_FEATURE_REPORT_SIZE ||
		   report_type != OTA_USB_REPORT_TYPE_FEATURE ||
		   report_id != 1u)
		{
			NRF_USBD->TASKS_EP0STALL = 1;
		}
		else if(request_type == OTA_USB_REQUEST_TYPE_SET_FEATURE &&
		        request == OTA_USB_REQUEST_SET_REPORT)
		{
			usb_start_out(length);
		}
		else if(request_type == OTA_USB_REQUEST_TYPE_GET_FEATURE &&
		        request == OTA_USB_REQUEST_GET_REPORT)
		{
			usb_start_in(length);
		}
		else
		{
			NRF_USBD->TASKS_EP0STALL = 1;
		}
		return;
	}
	if(NRF_USBD->EVENTS_EP0DATADONE != 0u)
	{
		NRF_USBD->EVENTS_EP0DATADONE = 0;
		if(usb_control_superseded())
		{
			return;
		}
		if(state.usb_out_active && !state.usb_out_dma_active)
		{
			NRF_USBD->EVENTS_ENDEPOUT[0] = 0;
			NRF_USBD->TASKS_STARTEPOUT[0] = 1;
			state.usb_out_dma_active = 1;
		}
		else if(state.usb_in_active)
		{
			state.usb_in_active = 0;
			NRF_USBD->TASKS_EP0STATUS = 1;
		}
	}
}
#endif

static uint8_t bit_reverse(uint8_t value)
{
	value = (uint8_t)(((value & 0xf0u) >> 4) | ((value & 0x0fu) << 4));
	value = (uint8_t)(((value & 0xccu) >> 2) | ((value & 0x33u) << 2));
	value = (uint8_t)(((value & 0xaau) >> 1) | ((value & 0x55u) << 1));
	return value;
}

static void radio_wait_disabled(void)
{
	while(NRF_RADIO->STATE != RADIO_STATE_STATE_Disabled)
	{
		watchdog_feed();
	}
	NRF_RADIO->EVENTS_DISABLED = 0;
}

static void esb_apply_channel(uint8_t channel)
{
	if(NRF_RADIO->STATE != RADIO_STATE_STATE_Disabled)
	{
		NRF_RADIO->TASKS_DISABLE = 1;
		radio_wait_disabled();
	}
	/* FREQUENCY stores the MHz offset from 2400 on nRF52833. */
	NRF_RADIO->FREQUENCY = channel;
	state.handoff.esb_channel = channel;
}

static void esb_start_rx(void)
{
	memset(state.esb_rx_dma, 0, sizeof(state.esb_rx_dma));
	NRF_RADIO->PACKETPTR = (uint32_t)state.esb_rx_dma;
	NRF_RADIO->SHORTS = RADIO_SHORTS_READY_START_Msk | RADIO_SHORTS_END_DISABLE_Msk;
	NRF_RADIO->EVENTS_END = 0;
	NRF_RADIO->EVENTS_DISABLED = 0;
	NRF_RADIO->TASKS_RXEN = 1;
}

static void esb_send_ack(const struct ota_esb_packet *packet)
{
	memset(state.esb_tx_dma, 0, sizeof(state.esb_tx_dma));
	state.esb_tx_dma[0] = packet->length;
	state.esb_tx_dma[1] = state.esb_rx_dma[1] & 7u;
	memcpy(&state.esb_tx_dma[2], packet->data, packet->length);
	NRF_RADIO->PACKETPTR = (uint32_t)state.esb_tx_dma;
	NRF_RADIO->SHORTS = RADIO_SHORTS_READY_START_Msk | RADIO_SHORTS_END_DISABLE_Msk;
	NRF_RADIO->EVENTS_END = 0;
	NRF_RADIO->EVENTS_DISABLED = 0;
	NRF_RADIO->TASKS_TXEN = 1;
	while(NRF_RADIO->EVENTS_END == 0u)
	{
		watchdog_feed();
	}
	NRF_RADIO->EVENTS_END = 0;
	radio_wait_disabled();
}

static struct ota_esb_reply *esb_queue_reply(uint8_t subtype)
{
	uint32_t tail = (state.esb_reply_head + state.esb_reply_count) % OTA_ESB_REPLY_COUNT;
	struct ota_esb_reply *reply = &state.esb_replies[tail];

	reply->subtype = subtype;
	state.esb_reply_count++;
	return reply;
}

static void esb_input_releases(struct ota_esb_packet *packet)
{
	uint32_t offset = 0;

	packet->data[offset++] = OTA_ESB_CONTROLLER_INPUT;
	/* Valve's puck uses a full state report as the controller-slot boundary
	 * for the lizard reports that follow it. */
	packet->data[offset++] = OTA_ESB_STATE_REPORT_SIZE;
	packet->data[offset++] = OTA_ESB_TLV_INPUT_REPORT;
	packet->data[offset++] = OTA_ESB_STATE_REPORT_ID;
	memset(&packet->data[offset], 0, OTA_ESB_STATE_REPORT_SIZE - 1u);
	offset += OTA_ESB_STATE_REPORT_SIZE - 1u;
	packet->data[offset++] = OTA_ESB_MOUSE_REPORT_SIZE + 1u;
	packet->data[offset++] = OTA_ESB_TLV_INPUT_REPORT;
	packet->data[offset++] = OTA_ESB_MOUSE_REPORT_ID;
	memset(&packet->data[offset], 0, OTA_ESB_MOUSE_REPORT_SIZE);
	offset += OTA_ESB_MOUSE_REPORT_SIZE;
	packet->data[offset++] = OTA_ESB_KEYBOARD_REPORT_SIZE + 1u;
	packet->data[offset++] = OTA_ESB_TLV_INPUT_REPORT;
	packet->data[offset++] = OTA_ESB_KEYBOARD_REPORT_ID;
	memset(&packet->data[offset], 0, OTA_ESB_KEYBOARD_REPORT_SIZE);
	offset += OTA_ESB_KEYBOARD_REPORT_SIZE;
	packet->length = (uint8_t)offset;
}

static void esb_next_ack(void)
{
	struct ota_esb_packet *packet = &state.esb_active_ack;

	if(state.esb_releases_pending)
	{
		state.esb_releases_pending = 0;
		esb_input_releases(packet);
		return;
	}
	if(state.esb_status_pending)
	{
		state.esb_status_pending = 0;
		packet->length = 2;
		packet->data[0] = OTA_ESB_CONTROLLER_STATUS;
		packet->data[1] = state.esb_awake;
		return;
	}
	packet->length = 0;
	if(state.esb_reply_count == 0u)
	{
		return;
	}
	packet->data[packet->length++] = OTA_ESB_CONTROLLER_INPUT;
	while(state.esb_reply_count != 0u)
	{
		const struct ota_esb_reply *reply = &state.esb_replies[state.esb_reply_head];
		uint8_t length = reply->subtype == OTA_ESB_TLV_WRITE_RESULT ? 4u : OTA_RESPONSE_SIZE;

		if(packet->length + 2u + length > sizeof(packet->data))
		{
			break;
		}
		packet->data[packet->length++] = length;
		packet->data[packet->length++] = reply->subtype;
		memcpy(&packet->data[packet->length], reply->data, length);
		packet->length += length;
		state.esb_reply_head = (state.esb_reply_head + 1u) % OTA_ESB_REPLY_COUNT;
		state.esb_reply_count--;
	}
}

static uint8_t esb_poll_valid(const uint8_t *data, uint32_t length)
{
	uint32_t offset = 1;
	uint32_t replies = state.esb_reply_count;

	if(length == 0u || data[0] != OTA_ESB_HOST_POLL)
	{
		return 0;
	}
	while(offset < length)
	{
		uint32_t body_length;
		uint8_t subtype;

		if(offset + 2u > length)
		{
			return 0;
		}
		body_length = data[offset];
		subtype = data[offset + 1u];
		if(offset + body_length + 2u > length ||
		   (subtype != OTA_ESB_APP_REPORT_WRITE &&
		    subtype != OTA_ESB_APP_REPORT_READ &&
		    subtype != OTA_ESB_APP_HAPTICS) ||
		   (subtype == OTA_ESB_APP_REPORT_WRITE && body_length == 0u))
		{
			return 0;
		}
		if(subtype != OTA_ESB_APP_HAPTICS)
		{
			replies++;
		}
		offset += body_length + 2u;
	}
	/* Accept a poll only when every requested result can be retained. */
	return replies <= OTA_ESB_REPLY_COUNT;
}

static void esb_process_poll(const uint8_t *data, uint32_t length)
{
	uint32_t offset = 1;

	if(!esb_poll_valid(data, length))
	{
		return;
	}
	while(offset < length)
	{
		uint32_t body_length = data[offset];
		uint8_t subtype = data[offset + 1u];
		const uint8_t *body = &data[offset + 2u];

		if(subtype == OTA_ESB_APP_REPORT_WRITE && body_length != 0u)
		{
			process_feature_request(body, body_length);
			ota_put_le32(0, esb_queue_reply(OTA_ESB_TLV_WRITE_RESULT)->data);
		}
		else if(subtype == OTA_ESB_APP_REPORT_READ)
		{
			memcpy(esb_queue_reply(OTA_ESB_TLV_FEATURE_RESPONSE)->data, state.feature_response,
			       OTA_RESPONSE_SIZE);
		}
		else if(subtype == OTA_ESB_APP_HAPTICS && body_length != 0u)
		{
			process_stream_packet(body, body_length);
		}
		offset += body_length + 2u;
	}
}

static void esb_process_packet(const uint8_t *data, uint32_t length)
{
	if(length == 0u)
	{
		return;
	}
	switch(data[0])
	{
		case OTA_ESB_HOST_IDLE:
			break;
		case OTA_ESB_HOST_POLL:
			esb_process_poll(data, length);
			break;
		case OTA_ESB_HOST_CHANNEL_MAP:
		{
			uint8_t new_map[OTA_ESB_CHANNEL_MAP_SIZE];
			uint32_t count;

			if(length < 2u || length > OTA_ESB_CHANNEL_MAP_SIZE + 1u)
			{
				break;
			}
			count = length - 1u;
			for(uint32_t i = 0; i < OTA_ESB_CHANNEL_MAP_SIZE; ++i)
			{
				uint8_t channel = i < count ? data[i + 1u] : OTA_ESB_CHANNEL_UNUSED;

				if(channel > OTA_ESB_CHANNEL_MAX && channel != OTA_ESB_CHANNEL_UNUSED)
				{
					return;
				}
				new_map[i] = channel;
			}
			memcpy(state.handoff.esb_channel_map, new_map, sizeof(new_map));
			state.esb_scan_index = 0;
			if(state.handoff.esb_channel_map[0] <= OTA_ESB_CHANNEL_MAX)
			{
				esb_apply_channel(state.handoff.esb_channel_map[0]);
			}
			break;
		}
		case OTA_ESB_HOST_AWAKE:
			if(length != 3u)
			{
				break;
			}
			state.esb_awake = data[2] != 0u;
			state.esb_status_pending = 1;
			break;
		default:
			break;
	}
}

static void esb_scan_next_channel(void)
{
	state.last_esb_rx_us = NRF_TIMER4->CC[0];
	for(uint32_t attempt = 0; attempt < OTA_ESB_CHANNEL_MAP_SIZE; ++attempt)
	{
		uint8_t channel;

		state.esb_scan_index = (uint8_t)((state.esb_scan_index + 1u) & 3u);
		channel = state.handoff.esb_channel_map[state.esb_scan_index];
		if(channel <= OTA_ESB_CHANNEL_MAX && channel != state.handoff.esb_channel)
		{
			esb_apply_channel(channel);
			esb_start_rx();
			return;
		}
	}
}

static void timer_capture(void)
{
	NRF_TIMER4->TASKS_CAPTURE[0] = 1;
}

static void timer_init(void)
{
	NRF_TIMER4->TASKS_STOP = 1;
	NRF_TIMER4->TASKS_CLEAR = 1;
	NRF_TIMER4->SHORTS = 0;
	NRF_TIMER4->INTENCLR = 0xffffffffu;
	NRF_TIMER4->MODE = TIMER_MODE_MODE_Timer;
	NRF_TIMER4->BITMODE = TIMER_BITMODE_BITMODE_32Bit;
	NRF_TIMER4->PRESCALER = 4;
	NRF_TIMER4->TASKS_START = 1;
	timer_capture();
	state.last_activity_us = NRF_TIMER4->CC[0];
}

static void recover_after_timeout(void) __attribute__((noreturn));

static void recover_after_timeout(void)
{
	if(state.finalized || !state.invalidated)
	{
		system_reset();
	}
	enter_wired_recovery();
}

static void esb_poll(void)
{
	uint32_t now;

	if(NRF_RADIO->EVENTS_END == 0u)
	{
		timer_capture();
		now = NRF_TIMER4->CC[0];
		if(now - state.last_esb_rx_us >= OTA_ESB_SCAN_INTERVAL_US)
		{
			esb_scan_next_channel();
		}
		return;
	}

	NRF_RADIO->EVENTS_END = 0;
	radio_wait_disabled();
	if(NRF_RADIO->CRCSTATUS != 0u && state.esb_rx_dma[0] <= OTA_ESB_MAX_PAYLOAD)
	{
		uint8_t s1 = state.esb_rx_dma[1] & 7u;
		uint8_t pid = (s1 >> 1) & 3u;
		uint32_t received_crc = NRF_RADIO->RXCRC;
		uint8_t duplicate = state.esb_duplicate_valid &&
		                    pid == state.last_esb_pid &&
		                    received_crc == state.last_esb_crc;
		uint8_t ack_requested = (s1 & 1u) != 0u;

		if(ack_requested)
		{
			if(!duplicate)
			{
				esb_next_ack();
			}
			esb_send_ack(&state.esb_active_ack);
		}
		if(!duplicate)
		{
			state.esb_duplicate_valid = 1;
			state.last_esb_pid = pid;
			state.last_esb_crc = received_crc;
			esb_process_packet(&state.esb_rx_dma[2], state.esb_rx_dma[0]);
		}
		timer_capture();
		state.last_esb_rx_us = NRF_TIMER4->CC[0];
	}
	esb_start_rx();
}

#if OTA_SUPPORT_USB
static void usb_init(void)
{
	uint8_t ep = state.handoff.usb_out_ep;

	/* usb_poll() owns any SETUP or bus reset latched during the handoff. */
	NRF_USBD->EVENTS_EP0DATADONE = 0;
	NRF_USBD->EVENTS_ENDEPIN[0] = 0;
	NRF_USBD->EVENTS_ENDEPOUT[0] = 0;
	if(ep >= 1u && ep <= 7u && (NRF_USBD->EPOUTEN & (1u << ep)) != 0u)
	{
		state.usb_stream_ep = ep;
		/* Drop any stale pre-handoff packet and arm EPOUT[ep] for 0x87 reports. */
		NRF_USBD->EVENTS_EPDATA = 0;
		NRF_USBD->EPDATASTATUS = 1u << (16u + ep);
		NRF_USBD->EVENTS_ENDEPOUT[ep] = 0;
		NRF_USBD->SIZE.EPOUT[ep] = 0;
	}
}
#endif

static void esb_init(void)
{
	uint8_t reversed[4];

	NRF_CLOCK->EVENTS_HFCLKSTARTED = 0;
	NRF_CLOCK->TASKS_HFCLKSTART = 1;
	while((NRF_CLOCK->HFCLKSTAT & CLOCK_HFCLKSTAT_SRC_Msk) !=
	      (CLOCK_HFCLKSTAT_SRC_Xtal << CLOCK_HFCLKSTAT_SRC_Pos))
	{
		watchdog_feed();
	}

	NRF_RADIO->MODE = RADIO_MODE_MODE_Ble_2Mbit;
	NRF_RADIO->TXPOWER = RADIO_TXPOWER_TXPOWER_0dBm;
	NRF_RADIO->MODECNF0 = RADIO_MODECNF0_RU_Fast << RADIO_MODECNF0_RU_Pos;
	NRF_RADIO->PCNF0 = (8u << RADIO_PCNF0_LFLEN_Pos) | (3u << RADIO_PCNF0_S1LEN_Pos);
	NRF_RADIO->PCNF1 = (OTA_ESB_MAX_PAYLOAD << RADIO_PCNF1_MAXLEN_Pos) |
	                   (4u << RADIO_PCNF1_BALEN_Pos) |
	                   (RADIO_PCNF1_ENDIAN_Big << RADIO_PCNF1_ENDIAN_Pos);
	NRF_RADIO->CRCCNF = (RADIO_CRCCNF_LEN_Two << RADIO_CRCCNF_LEN_Pos) |
	                    (RADIO_CRCCNF_SKIPADDR_Include << RADIO_CRCCNF_SKIPADDR_Pos);
	NRF_RADIO->CRCPOLY = 0x11021u;
	NRF_RADIO->CRCINIT = 0xffffu;
	NRF_RADIO->TXADDRESS = 0;
	NRF_RADIO->RXADDRESSES = 1;
	for(uint32_t i = 0; i < 4u; ++i)
	{
		reversed[i] = bit_reverse(state.handoff.esb_base[i]);
	}
	NRF_RADIO->BASE0 = ((uint32_t)reversed[0] << 24) |
	                   ((uint32_t)reversed[1] << 16) |
	                   ((uint32_t)reversed[2] << 8) |
	                   reversed[3];
	NRF_RADIO->PREFIX0 = bit_reverse(state.handoff.esb_prefix);
	esb_apply_channel(state.handoff.esb_channel);
	/* Release the authorization buttons and any lizard keys on the first ACK. */
	state.esb_releases_pending = 1;
	timer_capture();
	state.last_esb_rx_us = NRF_TIMER4->CC[0];
	esb_start_rx();
}

static uint8_t handoff_valid(const struct ota_handoff *handoff)
{
	if(handoff == NULL ||
	   handoff->magic != OTA_HANDOFF_MAGIC ||
	   handoff->protocol_version != OTA_PROTOCOL_VERSION ||
	   handoff->image_size < 8u ||
	   (handoff->image_size & 3u) != 0u ||
	   handoff->image_size > OTA_APP_CAPACITY ||
	   handoff->checksum != ota_handoff_checksum(handoff))
	{
		return 0;
	}
#if OTA_SUPPORT_USB
	if(handoff->transport != OTA_TRANSPORT_USB && handoff->transport != OTA_TRANSPORT_ESB)
#else
	if(handoff->transport != OTA_TRANSPORT_ESB)
#endif
	{
		return 0;
	}
	if(handoff->transport == OTA_TRANSPORT_ESB && handoff->esb_channel > OTA_ESB_CHANNEL_MAX)
	{
		return 0;
	}
	if(handoff->transport == OTA_TRANSPORT_USB &&
	   (handoff->usb_out_ep == 0u || handoff->usb_out_ep > 7u))
	{
		return 0;
	}
	return 1;
}

void ota_ram_reset(const struct ota_handoff *handoff)
{
	for(uint32_t *word = &__bss_start; word < &__bss_end; ++word)
	{
		*word = 0;
	}
	if(!handoff_valid(handoff))
	{
		enter_wired_recovery();
	}
	memcpy(&state.handoff, handoff, sizeof(state.handoff));
	crc32_init_table();
	state.app_base = OTA_APP_BASE;
	state.total_pages = (uint16_t)((state.handoff.image_size + OTA_PAGE_SIZE - 1u) >> 12);
	state.phase = OTA_PHASE_RAM;
	state.page.index = OTA_INVALID_PAGE;

	__asm volatile("cpsid i" ::: "memory");
	SysTick->CTRL = 0;
	for(uint32_t i = 0; i < 8u; ++i)
	{
		NVIC->ICER[i] = 0xffffffffu;
		NVIC->ICPR[i] = 0xffffffffu;
	}
	SCB->VTOR = OTA_RAM_BASE;
	__asm volatile("dsb" ::: "memory");
	__asm volatile("isb" ::: "memory");
	ota_led_start();

	/* 2.8 V warning threshold. Never begin an NVMC operation after warning. */
	NRF_POWER->EVENTS_POFWARN = 0;
	NRF_POWER->POFCON = (POWER_POFCON_THRESHOLD_V28 << POWER_POFCON_THRESHOLD_Pos) |
	                    (POWER_POFCON_POF_Enabled << POWER_POFCON_POF_Pos);
	build_response(OTA_CMD_HELLO, 0, OTA_STATUS_OK);
	timer_init();

#if OTA_SUPPORT_USB
	if(state.handoff.transport == OTA_TRANSPORT_USB)
		usb_init();
	else
#endif
		esb_init();

	for(;;)
	{
		uint32_t now;

		watchdog_feed();
#if OTA_SUPPORT_USB
		if(state.handoff.transport == OTA_TRANSPORT_USB)
			usb_poll();
		else
#endif
			esb_poll();
		timer_capture();
		now = NRF_TIMER4->CC[0];
		if(now - state.last_activity_us >= OTA_INACTIVITY_TIMEOUT_US)
		{
			recover_after_timeout();
		}
	}
}
