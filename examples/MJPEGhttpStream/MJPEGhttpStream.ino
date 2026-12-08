//
// NB! This is a file generated from the .4Dino file, changes will be lost
//     the next time the .4Dino file is built
//
#include "gfx4desp32_ESP32_P4_70CT.h"

gfx4desp32_ESP32_P4_70CT gfx = gfx4desp32_ESP32_P4_70CT();

#include "MJPEGhttpStreamConst.h"    // Note. This file will not be created if there are no generated graphics

// Uncomment if using GC* in program flash.
// #include "MJPEGhttpStreamGCx.h"     // Note. This file will be generated when graphics destination program flash

#include <WiFi.h>
#include <HTTPClient.h>

const char* ssid = "WIFI_SSID";
const char* password = "WIFI_PASS";
const char* streamUrl = "http://63.142.190.238:6120/mjpg/video.mjpg"; // Replace with your MJPEG stream URL

HTTPClient http;
bool videoPlaying = false;

// Helper function to open/reconnect the HTTP MJPEG stream
bool connectMJPEGStream() {
  http.end(); // Clean up any existing connection first
  http.setReuse(true);

  if (http.begin(streamUrl)) {
    int httpCode = http.GET();
    if (httpCode == HTTP_CODE_OK) {
      WiFiClient* stream = http.getStreamPtr();
      // Pass the WiFiClient (which inherits from Stream) into OpenMJPEGvideoStream
      return gfx.OpenMJPEGvideoStream(stream, 100, 100, 600, 600, 0.0f, true, onStreamDrop, nullptr);
    }
  }
  return false;
}

// Rewind callback acts as a reconnect handler for live HTTP streams
void onStreamDrop(void* ctx) {
  videoPlaying = false;
  delay(500); // Brief pause before attempting reconnect
  if (connectMJPEGStream()) {
    videoPlaying = true;
  }
}

void setup()
{
  gfx.begin();
  gfx.Cls();
  gfx.ScrollEnable(false);
  gfx.BacklightOn(true);
  gfx.Orientation(PORTRAIT);
  gfx.SmoothScrollSpeed(5);
  gfx.TextColor(WHITE, BLACK); gfx.Font(2);  gfx.TextSize(1);
// Uncomment one of the three followin statements depending on the type of graphics file you are using GCI, GCJ, or GC* in program flash.
//gfx.Open4dGFX("MJPEGhttpStream"); // Opens DAT and GCI files for read using filename without extension.
//gfx.Open4dGFX("MJPEGhttpStream.gcj"); // Opens GCJ file for read using complete filename.
//gfx.Open4dGFX(MJPEGhttpStream, MJPEGhttpStream_size); // Opens GCJ from program space using array name and size
//gfx.Open4dGFX(MJPEGhttpStream_dat, MJPEGhttpStream_dat_size, MJPEGhttpStream_gci, MJPEGhttpStream_gci_size); // Opens DAT/GCI from program space using array name and size
  gfx.touch_Set(TOUCH_ENABLE);                // Global touch enabled
  // Connect to Wi-Fi (or Ethernet if using an ESP32-P4 Ethernet board)
  WiFi.setPins(18, 19, 14, 15, 16, 17, 3);
  gfx.println("Connecting to Wi-Fi...");
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(250);
  }
  gfx.Cls();

  // Start the HTTP MJPEG stream
  if (connectMJPEGStream()) {
    videoPlaying = true;
  } else {
    gfx.println("Failed to connect to MJPEG stream.");
  }
  gfx.MJPEGkeepAspectRatio(true); // keeps aspect ratio in selected width & height
} // end Setup **do not alter, remove or duplicate this line**

void loop()
{
  // put your main code here, to run repeatedly:
  int itouched, val ;
  if(gfx.touch_Update())
  {
    itouched = gfx.imageTouched() ;
    switch (itouched)
    {                                                         // start touched selection **do not alter, remove or duplicate this line**
      // case statements for Knobs and Sliders go here
      default :                                               // end touched selection **do not alter, remove or duplicate this line**
        int button = gfx.ImageTouchedAuto();    // use default for keyboards and buttons
        val = gfx.getImageValue(button);
        switch (button)
        {                                                     // start button selection **do not alter, remove or duplicate this line**
          // case, one for each button or keyboard, default should end up as -1
        }                                                     // end button selection **do not alter, remove or duplicate this line**
    }
  }
  if (videoPlaying) {
    gfx.PlayMJPEGnextFrame();
  }
}

