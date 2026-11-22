/* SPDX-License-Identifier: AGPL-3.0-or-later */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/types.h>

#include "ota_protocol.h"
#include "valve_feature.h"

void ota_quiesce_peripherals(enum ota_transport transport);
uint32_t ota_sample_buttons(uint32_t buttons);
uint32_t ota_filter_buttons(uint32_t buttons);
ssize_t ota_feature_respond(enum valve_feature_link link, const uint8_t *request,
                            size_t request_len, uint8_t *response, size_t response_capacity);
int transport_esb_ota_snapshot(struct ota_handoff *handoff);
uint32_t transport_esb_ota_session(void);
#if OTA_SUPPORT_USB
uint32_t transport_usb_ota_session(void);
int transport_usb_release_inputs(void);
uint8_t transport_usb_ota_out_ep(void);
bool transport_usb_input_idle(void);
bool transport_usb_ota_radio_armed(void);
int transport_usb_set_ota_radio(bool arm);
#endif
