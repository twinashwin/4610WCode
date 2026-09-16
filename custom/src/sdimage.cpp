/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  sdimage.cpp                                                               */
/*                                                                            */
/*  A BMP reader, which is a strange thing to write in 2026 and the right one  */
/*  here. See sdimage.h for why the file is decoded once instead of per frame; */
/*  this comment is about why the format is BMP.                              */
/*                                                                            */
/*  An uncompressed BMP is a header and then the pixels. Reading one is fifty  */
/*  lines and cannot fail in an interesting way. PNG would mean shipping a     */
/*  decoder -- zlib, a filter reconstruction pass, a palette path -- into a    */
/*  robot program to save space on a card that has gigabytes of it. VEXos will */
/*  happily decode a PNG for drawFile(), and that is what drawFile() is for;   */
/*  what it will not do is hand back the decoded pixels, which is the thing    */
/*  this file exists to keep.                                                  */
/*                                                                            */
/*  WHAT LOADS                                                                */
/*    - BM signature, BITMAPINFOHEADER or later (header size >= 40)            */
/*    - 24 bpp BI_RGB, or 32 bpp BI_RGB / BI_BITFIELDS                        */
/*    - bottom-up (the normal case) or top-down (negative height)              */
/*  WHAT DOES NOT                                                             */
/*    - RLE, 16 bpp, and paletted images. Re-export as 24-bit.                 */
/*    - anything over IMG_MAX_PIXELS. The screen is 480 x 240; art larger than */
/*      the screen is a mistake in the art, not a limitation to work around.   */
/*                                                                            */
/*  32 bpp NOTE: the alpha channel is READ AND IGNORED -- every pixel is drawn */
/*  opaque. The V5 display copy has no blend step, so a transparent PNG        */
/*  exported to BMP would composite against nothing and come out black.        */
/*  Flatten the art onto its background before exporting.                      */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "sdimage.h"
#include <stdlib.h>
#include <string.h>

namespace sdimage {

// 480 x 240 is the whole screen. Nothing legitimate is bigger, and the cap is
// what keeps a mis-exported 4000 px photo from trying to take 64 MB of heap.
static const int32_t IMG_MAX_PIXELS = 480 * 240;

// Enough for a full-screen 32 bpp BMP plus headers, with room to spare.
static const int32_t IMG_MAX_FILE = IMG_MAX_PIXELS * 4 + 4096;

static char last_error[48] = "";

static bool fail(const char* why) {
  strncpy(last_error, why, sizeof(last_error) - 1);
  last_error[sizeof(last_error) - 1] = 0;
  return false;
}

const char* Image::lastError() { return last_error; }

// Little-endian scalar reads. BMP is little-endian regardless of the host, and
// the buffer is not guaranteed aligned, so these go byte by byte rather than
// casting a pointer -- which on ARM is how you earn an alignment fault.
static uint32_t rd32(const uint8_t* p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
         ((uint32_t)p[3] << 24);
}
static uint16_t rd16(const uint8_t* p) {
  return (uint16_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8));
}

void Image::unload() {
  if (px) free(px);
  px = nullptr;
  w = 0;
  h = 0;
}

bool Image::load(const char* filename) {
  unload();

  if (!Brain.SDcard.isInserted()) return fail("no SD card");
  if (!filename || !filename[0]) return fail("no filename");
  if (!Brain.SDcard.exists(filename)) return fail("file not found");

  int32_t fsize = Brain.SDcard.size(filename);
  if (fsize < 54) return fail("too small for a BMP");
  if (fsize > IMG_MAX_FILE) return fail("file too large");

  uint8_t* file = (uint8_t*)malloc(fsize);
  if (!file) return fail("out of memory (file)");

  int32_t got = Brain.SDcard.loadfile(filename, file, fsize);
  if (got < 54) {
    free(file);
    return fail("read failed");
  }

  // ---- Headers ------------------------------------------------------------
  if (file[0] != 'B' || file[1] != 'M') {
    free(file);
    return fail("not a BMP");
  }
  uint32_t data_off = rd32(file + 10);
  uint32_t dib_size = rd32(file + 14);
  if (dib_size < 40) {
    free(file);
    return fail("BMP too old (need >= 40)");
  }

  int32_t bw = (int32_t)rd32(file + 18);
  int32_t bh = (int32_t)rd32(file + 22);
  uint16_t bpp = rd16(file + 28);
  uint32_t compression = rd32(file + 30);

  // A negative height means the rows are stored top-down. Both orders occur in
  // the wild; getting this wrong flips the picture, which is exactly the kind
  // of bug that gets blamed on the export tool for an hour.
  bool top_down = (bh < 0);
  if (bh < 0) bh = -bh;

  if (bw <= 0 || bh <= 0) {
    free(file);
    return fail("bad dimensions");
  }
  if ((int64_t)bw * bh > IMG_MAX_PIXELS) {
    free(file);
    return fail("larger than the screen");
  }
  if (bpp != 24 && bpp != 32) {
    free(file);
    return fail("need 24 or 32 bpp");
  }
  // 3 is BI_BITFIELDS, which for a 32 bpp image out of any normal editor is
  // still BGRA in that order. 24 bpp only ever legitimately appears as BI_RGB.
  if (compression != 0 && !(compression == 3 && bpp == 32)) {
    free(file);
    return fail("compressed BMP");
  }

  // Rows are padded to a 4-byte boundary. For 32 bpp that is free; for 24 bpp
  // it is up to 3 bytes a row, and ignoring it shears the image diagonally.
  int32_t bytes_pp = bpp / 8;
  int32_t stride = ((bw * bytes_pp + 3) / 4) * 4;
  if ((int64_t)data_off + (int64_t)stride * bh > got) {
    free(file);
    return fail("truncated pixel data");
  }

  // ---- Decode -------------------------------------------------------------
  uint32_t* out = (uint32_t*)malloc((size_t)bw * bh * sizeof(uint32_t));
  if (!out) {
    free(file);
    return fail("out of memory (pixels)");
  }

  for (int32_t y = 0; y < bh; y++) {
    // Bottom-up files store the LAST screen row first.
    const uint8_t* row = file + data_off + (int32_t)stride * (top_down ? y : (bh - 1 - y));
    uint32_t* dst = out + (int32_t)y * bw;
    for (int32_t x = 0; x < bw; x++) {
      const uint8_t* p = row + (int32_t)x * bytes_pp;
      // BMP stores blue, green, red in that order. The V5 display wants
      // 0xAARRGGBB, always opaque -- see the alpha note in the file header.
      dst[x] = 0xFF000000u | ((uint32_t)p[2] << 16) | ((uint32_t)p[1] << 8) |
               (uint32_t)p[0];
    }
  }

  free(file);
  px = out;
  w = (int)bw;
  h = (int)bh;
  last_error[0] = 0;
  return true;
}

bool Image::draw(int x, int y) const {
  if (!px) return false;
  // const_cast because the VEXos signature is not const-correct; the call does
  // not write to the buffer.
  Brain.Screen.drawImageFromBuffer(const_cast<uint32_t*>(px), x, y, w, h);
  return true;
}

bool Image::drawCentered(int x, int y, int box_w, int box_h) const {
  if (!px) return false;
  return draw(x + (box_w - w) / 2, y + (box_h - h) / 2);
}

// ============================================================================
// One-shot draws
// ============================================================================

bool drawFile(const char* filename, int x, int y) {
  if (!Brain.SDcard.isInserted()) return false;
  if (!filename || !filename[0]) return false;
  if (!Brain.SDcard.exists(filename)) return false;
  return Brain.Screen.drawImageFromFile(filename, x, y);
}

bool splash(const char* filename) {
  if (!Brain.SDcard.isInserted()) return false;
  if (!filename || !filename[0]) return false;
  if (!Brain.SDcard.exists(filename)) return false;

  Brain.Screen.clearScreen(vex::black);
  // VEXos centres nothing for us and will not tell us the image size before
  // drawing it, so (0, 0) is the honest position for a full-screen splash.
  // Art that is meant to be centred should be exported at 480 x 240 with the
  // margins baked in.
  bool ok = Brain.Screen.drawImageFromFile(filename, 0, 0);
  if (ok) Brain.Screen.render();
  return ok;
}

}  // namespace sdimage
