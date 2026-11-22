/* SPDX-License-Identifier: AGPL-3.0-or-later */
#pragma once

/* Fixed SRAM addresses shared by the updater and the assembly trampoline. */
#define OTA_RAM_BASE 0x2001a000
#define OTA_RAM_HANDOFF_ADDRESS 0x2001f7c8
#define OTA_RAM_LIMIT 0x2001fff0
