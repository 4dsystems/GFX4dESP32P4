//
// NB! This is a file generated from the .4Dino file, changes will be lost
//     the next time the .4Dino file is built
//
#include "gfx4desp32_ESP32_P4_70CT.h"

gfx4desp32_ESP32_P4_70CT gfx = gfx4desp32_ESP32_P4_70CT();

#include "MJPEGfileStreamConst.h"    // Note. This file will not be created if there are no generated graphics

// Uncomment if using GC* in program flash.
// #include "MJPEGfileStreamGCx.h"     // Note. This file will be generated when graphics destination program flash

File videoFile;
String mjpegName = "earth.mjpeg"; // Change to MJPEG filename or copy the included file in the project
bool videoPlaying = false;
float framesPerSecond = 50.0;

/********* Loop callback ***********/
void onMJPEGRewind(void* ctx) {
  File* f = static_cast<File*>(ctx);
  if (f && *f) {
    f->seek(0); // Rewinds the SD_MMC file back to byte 0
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
//gfx.Open4dGFX("MJPEGfileStream"); // Opens DAT and GCI files for read using filename without extension.
//gfx.Open4dGFX("MJPEGfileStream.gcj"); // Opens GCJ file for read using complete filename.
//gfx.Open4dGFX(MJPEGfileStream, MJPEGfileStream_size); // Opens GCJ from program space using array name and size
//gfx.Open4dGFX(MJPEGfileStream_dat, MJPEGfileStream_dat_size, MJPEGfileStream_gci, MJPEGfileStream_gci_size); // Opens DAT/GCI from program space using array name and size
  gfx.touch_Set(TOUCH_ENABLE);                // Global touch enabled

  videoFile = SD_MMC.open("/" + mjpegName, FILE_READ);
  //                                       x,  y,   w,   h,   FPS,             loop, callback if loop, stream control
  if (gfx.OpenMJPEGvideoStream(&videoFile, 199, 199, 400, 400, framesPerSecond, true, onMJPEGRewind,    (void*)&videoFile)) videoPlaying = true;
  gfx.MJPEGkeepAspectRatio(true); // keeps aspect ratio in selected width & height
} // end Setup **do not alter, remove or duplicate this line**

void loop()
{
  // put your main code here, to run repeatedly:
  /*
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
  */
  if (videoPlaying) gfx.PlayMJPEGnextFrame();
}


