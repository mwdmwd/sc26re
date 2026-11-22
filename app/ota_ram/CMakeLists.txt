# SPDX-License-Identifier: AGPL-3.0-or-later

# Both images must agree on the flash layout and available transports.
math(EXPR app_limit "${app_base} + ${app_capacity}" OUTPUT_FORMAT HEXADECIMAL)
set(ota_config OTA_APP_BASE=${app_base}u OTA_APP_LIMIT=${app_limit}u
	OTA_SUPPORT_USB=$<BOOL:${CONFIG_IBEX_USB_HID}>)
if(CONFIG_BOARD_STEAM_CONTROLLER_IBEX)
	dt_nodelabel(header_partition NODELABEL valve_app_header REQUIRED)
	dt_reg_addr(header_page PATH "${header_partition}")
	dt_reg_size(header_size PATH "${header_partition}")
	math(EXPR header_addr "${header_page} + ${header_size} - 32" OUTPUT_FORMAT HEXADECIMAL)
	list(APPEND ota_config OTA_TARGET_MICROBIT=0 OTA_HEADER_PAGE=${header_page}u
		OTA_HEADER_ADDRESS=${header_addr}u)
else()
	list(APPEND ota_config OTA_TARGET_MICROBIT=1)
endif()
target_compile_definitions(app PRIVATE ${ota_config})

# This image executes while application flash is being erased. Keep its objects,
# linker script and dependencies independent of the Zephyr application.
set(tinycrypt ${ZEPHYR_TINYCRYPT_MODULE_DIR}/lib)
set(cpu_flags -mcpu=cortex-m4 -mthumb -mfloat-abi=soft)
set(linker_script ${CMAKE_CURRENT_SOURCE_DIR}/linker.ld)
add_executable(ota_ram runtime.c ${tinycrypt}/source/sha256.c ${tinycrypt}/source/utils.c)
set_target_properties(ota_ram PROPERTIES SUFFIX ".elf" LINK_DEPENDS "${linker_script}")
target_compile_definitions(ota_ram PRIVATE ${ota_config})
target_include_directories(ota_ram PRIVATE
	../src
	${ZEPHYR_HAL_NORDIC_MODULE_DIR}/nrfx/bsp/stable/mdk
	${ZEPHYR_CMSIS_6_MODULE_DIR}/CMSIS/Core/Include
	${tinycrypt}/include
)
target_compile_options(ota_ram PRIVATE ${cpu_flags}
	-Os -std=c11 -ffreestanding -fno-builtin -fno-common -fno-delete-null-pointer-checks
	-ffunction-sections -fdata-sections -fno-unwind-tables -fno-asynchronous-unwind-tables
	-fno-strict-aliasing -Wall -Wextra -Werror
)
target_link_options(ota_ram PRIVATE ${cpu_flags} -nostdlib
	-Wl,--gc-sections -Wl,--build-id=none -T${linker_script}
)

set(OTA_RAM_BIN ${CMAKE_CURRENT_BINARY_DIR}/ota_ram.bin)
set(ram_check ${CMAKE_CURRENT_SOURCE_DIR}/check-ram-run.py)
add_custom_command(OUTPUT ${OTA_RAM_BIN}
	COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:ota_ram> ${OTA_RAM_BIN}.tmp
	COMMAND ${PYTHON_EXECUTABLE} ${ram_check} --elf $<TARGET_FILE:ota_ram> --bin ${OTA_RAM_BIN}.tmp
		--nm ${CMAKE_NM} --readelf ${CMAKE_READELF} --objdump ${CMAKE_OBJDUMP}
		--base 0x2001a000 --limit 0x2001fff0
	COMMAND ${CMAKE_COMMAND} -E rename ${OTA_RAM_BIN}.tmp ${OTA_RAM_BIN}
	DEPENDS ota_ram ${ram_check}
	VERBATIM
)
add_custom_target(ota_ram_blob DEPENDS ${OTA_RAM_BIN})
add_dependencies(app ota_ram_blob)

configure_file(blob.S.in blob.S @ONLY)
set(blob_source ${CMAKE_CURRENT_BINARY_DIR}/blob.S)
set_property(SOURCE ${blob_source} TARGET_DIRECTORY app PROPERTY OBJECT_DEPENDS ${OTA_RAM_BIN})
target_sources(app PRIVATE ${blob_source})
