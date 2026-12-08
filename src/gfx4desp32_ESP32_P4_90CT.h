// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 4D Systems Pty Ltd

#ifndef __GFX4D_ESP32_P4_90CT__
#define __GFX4D_ESP32_P4_90CT__

#define DISPLAY_TOUCH_TYPE DISP_TOUCH_CTP
#define ESP32_90_SWAP_TOUCHY 0
#define ESP32_90_SWAP_TOUCHXY 0


#include "gfx4desp32_mipi_common.h"
#include "gfx4desp32_mipi_panel_t.h"

#define TOUCH_CONTROLLER TOUCH_CONTROLLER_GT911

#include <Arduino.h>

#define EXAMPLE_LCD_NAME               JD9365
#define ESP32P4_90_WIDTH               (800)
#define ESP32P4_90_HEIGHT              (1280)
//#define ESP32P4_90_COLOR_BITS          (ESP_PANEL_LCD_COLOR_BITS_RGB565)
                                                // or `ESP_PANEL_LCD_COLOR_BITS_RGB565`
#define ESP32P4_90_DSI_PHY_LDO_ID      (3)     // -1 if not used
#define ESP32P4_90_DSI_LANE_NUM        (2)     // ESP32-P4 supports 1 or 2 lanes
#define ESP32P4_90_DSI_LANE_RATE_MBPS  (1200)  /* Single lane bit rate, should consult the LCD supplier or check the
                                                 * LCD drive IC datasheet for the supported lane rate.
                                                 * ESP32-P4 supports max 1500Mbps
                                                 */
#define ESP32P4_90_DPI_CLK_MHZ         (60)
//#define ESP32P4_90_DPI_COLOR_BITS      (ESP32P4_90_COLOR_BITS)
#define ESP32P4_90_DPI_TIMINGS_HPW     (20)
#define ESP32P4_90_DPI_TIMINGS_HBP     (20)
#define ESP32P4_90_DPI_TIMINGS_HFP     (40)
#define ESP32P4_90_DPI_TIMINGS_VPW     (4)
#define ESP32P4_90_DPI_TIMINGS_VBP     (12)
#define ESP32P4_90_DPI_TIMINGS_VFP     (30)
#define ESP32P4_90_USE_EXTERNAL_CMD    (4)
#define ESP32P4_90_INPUT_COLOUR_FMT	   (16)

////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//////////////////// Please update the following configuration according to your board spec ////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
#define ESP32P4_90_RST_IO          (23)    // Set to -1 if not used
#define ESP32P4_90_BL_IO           (22)    // Set to -1 if not used
#define ESP32P4_90_BL_ON_LEVEL     (1)
#define ESP32P4_90_BL_OFF_LEVEL    (!ESP32P4_90_BL_ON_LEVEL)

class gfx4desp32_ESP32_P4_90CT : public gfx4desp32_mipi_panel_t
{
private:
    const char* TAG = "gfx4desp32_ESP32P4_90CT";
    int bk_pin = ESP32P4_90_BL_IO;
    int bk_on_lvl = ESP32P4_90_BL_ON_LEVEL;
    int bk_off_lvl = ESP32P4_90_BL_OFF_LEVEL;
	
	int hres = ESP32P4_90_WIDTH;
	int vres = ESP32P4_90_HEIGHT;
	
	int config[20] = {
		NAME_JD9365B,
		ESP32P4_90_WIDTH,
		ESP32P4_90_HEIGHT,
		ESP32P4_90_DSI_PHY_LDO_ID,
		ESP32P4_90_DSI_LANE_NUM,
		ESP32P4_90_DSI_LANE_RATE_MBPS,
		ESP32P4_90_DPI_CLK_MHZ,
		ESP32P4_90_DPI_TIMINGS_HPW,
		ESP32P4_90_DPI_TIMINGS_HBP,
		ESP32P4_90_DPI_TIMINGS_HFP,
		ESP32P4_90_DPI_TIMINGS_VPW,
		ESP32P4_90_DPI_TIMINGS_VBP,
		ESP32P4_90_DPI_TIMINGS_VFP,
		ESP32P4_90_USE_EXTERNAL_CMD,
		ESP32P4_90_RST_IO,
		ESP32P4_90_INPUT_COLOUR_FMT,
	};

public:
    gfx4desp32_ESP32_P4_90CT();
    ~gfx4desp32_ESP32_P4_90CT();
};

#endif // __GFX4D_ESP32_P4_90CT__