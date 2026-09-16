/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  sdimage.h                                                                 */
/*                                                                            */
/*  Pictures on the brain screen, loaded from the SD card.                     */
/*                                                                            */
/*  WHY NOT JUST Brain.Screen.drawImageFromFile: because the selector redraws  */
/*  the whole screen 25 times a second, and that call re-reads and re-decodes  */
/*  the file every time it is made. Once per frame it is a flash read and an   */
/*  image decode inside the UI loop; the frame rate falls through the floor    */
/*  and the touch handling goes with it.                                       */
/*                                                                            */
/*  So Image reads the file ONCE, into a buffer of finished screen pixels, and */
/*  every frame after that is a rectangle copy. Loading costs whatever it      */
/*  costs, on the frame it happens; drawing costs a memcpy.                    */
/*                                                                            */
/*  drawFile() is still here for the one-shot case (the boot splash), where    */
/*  the simple call is the right one and the cost lands on nobody.             */
/*                                                                            */
/*  FORMAT: uncompressed BMP, 24- or 32-bit, which every image editor exports  */
/*  and which needs no decoder worth the name. See sdimage.cpp for the exact   */
/*  requirements and docs/sd-card.md for how to produce the files.             */
/*                                                                            */
/*  MISSING CARD, MISSING FILE, WRONG FORMAT: load() returns false, draw() is  */
/*  a no-op, and every caller in this project draws what it drew before the    */
/*  card existed. The UI must never depend on a file.                          */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __SDIMAGE_H__
#define __SDIMAGE_H__

#include <stdint.h>

namespace sdimage {

/*
 * Image
 * One decoded picture, held as screen-ready pixels.
 *
 * Intended as a file-static in whatever draws it, loaded lazily on the first
 * frame that wants it:
 *
 *     static sdimage::Image field;
 *     static bool tried = false;
 *     if (!tried) { tried = true; field.load("FIELD.BMP"); }
 *     if (!field.draw(MAP_X, MAP_Y)) { ...draw the vector version... }
 *
 * The `tried` flag matters: without it a missing file is a failed card read on
 * every single frame.
 */
class Image {
 public:
  Image() : px(nullptr), w(0), h(0) {}
  ~Image() { unload(); }

  // Read and decode. False on any problem at all, and the object stays empty.
  // Safe to call again; the previous contents are released first.
  bool load(const char* filename);

  // Blit at (x, y), top-left origin, no clipping and no scaling -- the image
  // is drawn at its own size. Returns false if there is nothing loaded, which
  // is the caller's cue to draw its fallback.
  bool draw(int x, int y) const;

  // Blit centred inside a rectangle. Handy when the art is not exactly the
  // size of the hole it goes in.
  bool drawCentered(int x, int y, int box_w, int box_h) const;

  void unload();

  bool valid() const { return px != nullptr; }
  int width() const { return w; }
  int height() const { return h; }

  // Why the last load() failed, for the SYSTEM tab. "" once one has succeeded.
  static const char* lastError();

 private:
  // Holds a heap buffer it frees in its destructor, so copying it would double
  // free. Nothing needs to copy one.
  Image(const Image&) = delete;
  Image& operator=(const Image&) = delete;

  uint32_t* px;   // w*h screen pixels, heap
  int w, h;
};

/*
 * drawFile
 * The one-shot draw: hands the file straight to VEXos. Use for something drawn
 * once and then left alone -- a boot splash -- never inside a redraw loop.
 * False if there is no card, no file, or VEXos would not have it.
 */
bool drawFile(const char* filename, int x, int y);

/*
 * splash
 * Clear the screen and put `filename` in the middle of it. Returns false if
 * nothing was drawn, so the caller can fall back to text.
 */
bool splash(const char* filename);

}  // namespace sdimage

#endif  // __SDIMAGE_H__
