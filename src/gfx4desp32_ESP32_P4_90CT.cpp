// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 4D Systems Pty Ltd

#include "gfx4desp32_ESP32_P4_90CT.h"

gfx4desp32_ESP32_P4_90CT::gfx4desp32_ESP32_P4_90CT()
    : gfx4desp32_mipi_panel_t(config, ESP32P4_90_WIDTH, ESP32P4_90_HEIGHT, ESP32P4_90_BL_IO, GEN4_MIPI_BK_LIGHT_ON_LEVEL, GEN4_MIPI_BK_LIGHT_OFF_LEVEL, ESP32_90_SWAP_TOUCHY + (ESP32_90_SWAP_TOUCHXY << 2) + (DISPLAY_TOUCH_TYPE << 1) + (TOUCH_CONTROLLER << 4))
{
}

gfx4desp32_ESP32_P4_90CT::~gfx4desp32_ESP32_P4_90CT()
{
}
