# Third-Party Notices

GFX4dESP32P4 is licensed under the Apache License, Version 2.0 (see `LICENSE`).
The following components are third-party works and remain under their own terms.
Their notices must be retained when you redistribute this library.

## Espressif JPEG decoder wrapper (esp_jpeg)
- Files: `src/jpeg_decoder.c`, `src/jpeg_decoder.h`
- Upstream: https://github.com/espressif/idf-extra-components (`esp_jpeg`)
- Copyright: Espressif Systems (Shanghai) CO LTD
- License: Apache-2.0 (SPDX identifier in each file header)
- Modifications by 4D Systems: none; both files match upstream.

## TJpgDec - Tiny JPEG Decompressor
- Files: `src/tjpgd.c`, `src/tjpgd.h` (and configuration `src/tjpgdcnf.h`)
- Obtained via Espressif's esp_jpeg; code is identical to upstream TJpgDec R0.03 as
  shipped in an earlier esp_jpeg release (later upstream changes are comment fixes only).
  `tjpgdcnf.h` is 4D's fixed-value adaptation of Espressif's `tjpgdcnf.h` (Apache-2.0).
- Copyright: (C) 2021, ChaN, all rights reserved
- Terms (from the file header): free software with no warranty; no restriction
  on use, modification or redistribution for personal, non-profit or commercial
  products under your own responsibility; redistributions of source code must
  retain the original copyright notice, which is kept in those files.

## ES8311 audio codec driver
- Files: `src/es8311.c`, `src/es8311.h`, `src/es8311_reg.h`
- Upstream: https://github.com/espressif/esp-bsp (`components/es8311`)
- Copyright: Espressif Systems (Shanghai) CO LTD
- License: Apache-2.0 (SPDX identifier in each file header)
- Modifications by 4D Systems: `es8311.c` and `es8311.h` use the Arduino ESP32 I2C HAL
  instead of the ESP-IDF I2C driver (noted in the files). `es8311_reg.h` is unchanged.

## JD9365 MIPI-DSI LCD driver (esp_lcd_jd9365)
- Files: `src/esp_lcd_jd9365.c`, `src/esp_lcd_jd9365.h`
- Upstream: https://github.com/espressif/esp-iot-solution
  (`components/display/lcd/esp_lcd_jd9365`, v1.0.1)
- Copyright: Espressif Systems (Shanghai) CO LTD
- License: Apache-2.0 (SPDX identifier in each file header)
- Modifications by 4D Systems: listed in each file header.

## Async framebuffer copy (esp_async_fbcpy)
- Files: `src/esp_async_fbcpy.c`, `src/esp_async_fbcpy.h`
- Upstream: https://github.com/espressif/esp-idf (`components/esp_lcd`, v5.4 / v5.5)
- Copyright: Espressif Systems (Shanghai) CO LTD
- License: Apache-2.0 (SPDX identifier in each file header)
- Modifications by 4D Systems: `esp_async_fbcpy_install` takes a non-const config, and the
  files compile only for ESP-IDF < 6.0 (noted in the files).

## TinyExpr
- Files: `src/tinyexpr.c`, `src/tinyexpr.h`
- Upstream: https://github.com/codeplea/tinyexpr (matches commit 9907207e5d)
- Copyright: (c) 2015-2020 Lewis Van Winkle
- License: Zlib. The full license text is in each file header and must not be removed.
- Modifications by 4D Systems: none.

## ES8311 Arduino driver (InternetRadio example only)
- Files: `examples/InternetRadio/es8311.cpp`, `examples/InternetRadio/es8311.h`
- Upstream: https://github.com/schreibfaul1/ESP32-audioI2S (`examples/ES8311`)
- Author: Wolle (schreibfaul1); the file header names no copyright holder
- License: GPL-3.0-or-later (notice in the file header). The full license text is in
  `examples/InternetRadio/LICENSE-GPL-3.0.txt`.
- Modifications by 4D Systems: none; both files match upstream.
- This driver is not part of the library in `src/`. Programs built from the InternetRadio
  example include it and are therefore subject to the GPL-3.0.

## Noto Sans font (TextWindow_X example)
- Files: `examples/TextWindow_X/TextWindow_X.ImgData/Noto Sans-16____A.font` and the
  `IFont1` bitmap font array in `examples/TextWindow_X/TextWindow_XConst.h`
- Upstream: https://github.com/notofonts/latin-greek-cyrillic
- Copyright: 2022 The Noto Project Authors
- License: SIL Open Font License, Version 1.1. The full license text is in
  `examples/TextWindow_X/TextWindow_X.ImgData/OFL.txt` and must be retained.
- Modifications by 4D Systems: converted to a 16 pt bitmap font by Workshop4.

## GT911 touch driver
- Files: `src/GT911.h`, `src/GT911.cpp`, `src/GT911_Structs.h`
- Derived from https://github.com/alex-code/GT911, which is based on
  https://github.com/nik-sharky/arduino-goodix
- Verified: `GT911_Structs.h` matches alex-code's file. `GT911.h` and `GT911.cpp` keep its
  structure and API, with 4D additions (configuration and resolution writing, rotation
  handling, fixed I2C pins, up to 6 contacts).
- License: MIT. Both upstream notices are reproduced below and must be retained.

### Copyright (c) 2021 alex-code

MIT License

Copyright (c) 2021 alex-code

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.

### Copyright (c) 2017 Nik

MIT License

Copyright (c) 2017 Nik

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
