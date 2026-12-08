//
// NB! This is a file generated from the .4Dino file, changes will be lost
//     the next time the .4Dino file is built
//
#include "gfx4desp32_ESP32_P4_70CT.h"

gfx4desp32_ESP32_P4_70CT gfx = gfx4desp32_ESP32_P4_70CT();

#include "MJPEGarrayConst.h"    // Note. This file will not be created if there are no generated graphics

// Uncomment if using GC* in program flash.
// #include "MJPEGarrayGCx.h"     // Note. This file will be generated when graphics destination program flash
#include "EarthMJPEG.h"

bool videoPlaying = false;
float framesPerSecond = 50.0;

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
//gfx.Open4dGFX("MJPEGarray"); // Opens DAT and GCI files for read using filename without extension.
//gfx.Open4dGFX("MJPEGarray.gcj"); // Opens GCJ file for read using complete filename.
//gfx.Open4dGFX(MJPEGarray, MJPEGarray_size); // Opens GCJ from program space using array name and size
//gfx.Open4dGFX(MJPEGarray_dat, MJPEGarray_dat_size, MJPEGarray_gci, MJPEGarray_gci_size); // Opens DAT/GCI from program space using array name and size
  gfx.touch_Set(TOUCH_ENABLE);                // Global touch enabled
  if (gfx.OpenMJPEGvideoArray(EarthMJPEG, 645355, 199, 199, framesPerSecond, 400, 400, true)) videoPlaying = true;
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
  if (videoPlaying) gfx.PlayMJPEGnextFrame();
}

