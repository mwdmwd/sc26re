/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include <ctype.h>
#include <string.h>

#include <stdbool.h>
#include <zephyr/drivers/hwinfo.h>
#include <zephyr/init.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>

#include "valve_identity.h"

#define VALVE_UICR_CUSTOM_BASE 0x10001080u
#define VALVE_UICR_MAGIC 0xac32a429u
#define VALVE_UICR_UNIT_SERIAL_OFFSET 8
#define VALVE_UICR_BOARD_SERIAL_OFFSET 24

static char unit_serial[VALVE_IDENTITY_SERIAL_TEXT_SIZE + 1];
static char board_serial[VALVE_IDENTITY_SERIAL_TEXT_SIZE + 1];
static const char *unit = VALVE_IDENTITY_SERIAL_PLACEHOLDER;
static const char *board = VALVE_IDENTITY_SERIAL_PLACEHOLDER;
static uint32_t hardware_id = UINT32_MAX;

static bool valid_ofw_serial(const char *serial)
{
	for(size_t i = 0; i < VALVE_IDENTITY_SERIAL_TEXT_SIZE; ++i)
	{
		if(!isalnum((unsigned char)serial[i]))
		{
			return false;
		}
	}

	return serial[VALVE_IDENTITY_SERIAL_TEXT_SIZE] == '\0';
}

static const char *read_uicr_serial(size_t offset, char *buffer)
{
	const uint8_t *uicr = (const uint8_t *)VALVE_UICR_CUSTOM_BASE;

	memcpy(buffer, &uicr[offset], VALVE_IDENTITY_SERIAL_TEXT_SIZE + 1);
	if(!valid_ofw_serial(buffer))
	{
		return VALVE_IDENTITY_SERIAL_PLACEHOLDER;
	}

	return buffer;
}

static uint32_t fnv1a32(const uint8_t *data, size_t len)
{
	uint32_t hash = 2166136261u;

	for(size_t i = 0; i < len; ++i)
	{
		hash ^= data[i];
		hash *= 16777619u;
	}

	return hash;
}

static void init_non_ibex_serials(void)
{
	uint8_t id[16];
	ssize_t id_len;
	uint32_t hash;

	if(!IS_ENABLED(CONFIG_HWINFO))
	{
		return;
	}

	id_len = hwinfo_get_device_id(id, sizeof(id));
	if(id_len <= 0)
	{
		return;
	}

	/* Steam checks for F on Ibex unit serials and accepts MXA for the PCB. */
	hash = fnv1a32(id, (size_t)id_len);
	snprintk(unit_serial, sizeof(unit_serial), "FMBIT%08X", hash);
	snprintk(board_serial, sizeof(board_serial), "MXAMB%08X", hash);
	unit = unit_serial;
	board = board_serial;
}

static int valve_identity_init(void)
{
	if(IS_ENABLED(CONFIG_BOARD_STEAM_CONTROLLER_IBEX))
	{
		const uint32_t *customer = (const uint32_t *)VALVE_UICR_CUSTOM_BASE;

		if(customer[0] == VALVE_UICR_MAGIC)
		{
			hardware_id = customer[1];
			unit = read_uicr_serial(VALVE_UICR_UNIT_SERIAL_OFFSET, unit_serial);
			board = read_uicr_serial(VALVE_UICR_BOARD_SERIAL_OFFSET, board_serial);
		}
	}
	else
	{
		init_non_ibex_serials();
	}
	return 0;
}
SYS_INIT(valve_identity_init, APPLICATION, 0);

const char *valve_identity_serial(enum valve_identity_serial which)
{
	return which == VALVE_IDENTITY_BOARD_SERIAL ? board : unit;
}

uint32_t valve_identity_hardware_id(uint32_t emulated_id)
{
	return IS_ENABLED(CONFIG_BOARD_STEAM_CONTROLLER_IBEX) ? hardware_id : emulated_id;
}

const char *valve_identity_board_id(void)
{
	return VALVE_IDENTITY_BOARD_ID;
}

void valve_identity_copy_serial(enum valve_identity_serial which, uint8_t *dest, size_t dest_size)
{
	const char *serial = valve_identity_serial(which);
	size_t copy_len = MIN(strlen(serial), dest_size);

	memset(dest, 0, dest_size);
	memcpy(dest, serial, copy_len);
}
