// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 4D Systems Pty Ltd

#include "gfx4desp32_ESP32_P4_34R_CLB.h"

gfx4desp32_ESP32_P4_34R_CLB::gfx4desp32_ESP32_P4_34R_CLB()
    : gfx4desp32_mipi_panel(config, ESP32P4_34RD_WIDTH, ESP32P4_34RD_HEIGHT, ESP32P4_34RD_BL_IO, GEN4_MIPI_BK_LIGHT_ON_LEVEL, GEN4_MIPI_BK_LIGHT_OFF_LEVEL, 0)
{
}

gfx4desp32_ESP32_P4_34R_CLB::~gfx4desp32_ESP32_P4_34R_CLB()
{
}
