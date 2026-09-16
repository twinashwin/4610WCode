/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  sdcard.h                                                                  */
/*                                                                            */
/*  The micro SD card, as the rest of the project sees it: a place to put a    */
/*  capture that is too big, too fast, or too far from a laptop to go to the   */
/*  console.                                                                  */
/*                                                                            */
/*  THE ONE RULE: NOTHING HERE MAY EVER CHANGE WHAT THE ROBOT DOES. There is   */
/*  no card at a competition, or it is full, or somebody formatted it wrong.   */
/*  Every call below is a no-op that returns false in those cases, and every   */
/*  caller is written so that "false" costs nothing but the capture. Do not    */
/*  add a function to this file that a control path has to succeed at.         */
/*                                                                            */
/*  WHY A WRITER RATHER THAN raw appendfile: an SD write is a blocking flash   */
/*  transaction, and the loops that want to log run at 20-100 Hz. Writer       */
/*  batches lines into a RAM buffer and hits the card once every few KB, so    */
/*  the cost lands on one tick in sixty instead of on every tick. It also      */
/*  latches failure -- once a write has failed the writer goes quiet, because  */
/*  a full card that is retried every line turns a logging feature into a      */
/*  robot that misses its auton.                                              */
/*                                                                            */
/*  FILE NAMES ARE 8.3 AND UPPERCASE. VEXos is FatFs underneath and long       */
/*  names are not worth finding out about at a competition.                    */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __SDCARD_H__
#define __SDCARD_H__

#include <stdint.h>

namespace sd {

// Is there a card in the slot right now. Cheap; safe to call anywhere.
bool available();

/*
 * runIndex
 * A number that is different on every power cycle, for naming this boot's
 * capture files. Read-increment-write of RUNSEQ.TXT on the first call, cached
 * for the rest of the session, so MCL00007.CSV and SYSID007.CSV from the same
 * boot share an index and can be lined up after the fact.
 *
 * Returns 0 when there is no card, which callers use as "do not bother".
 *
 * The first call is not thread-safe, and deliberately not made so: the worst a
 * race between two first-callers can do is hand out two adjacent numbers in one
 * boot, which costs a pair of capture files their shared suffix and nothing
 * else. A lock here would be protecting a filename.
 */
int runIndex();

/*
 * Writer
 * An append-only text file with a RAM buffer in front of it.
 *
 * Typical use:
 *     static sd::Writer w;
 *     if (w.open("MCL00007.CSV")) {
 *       w.line("# whatever the reader needs to know");
 *       ...
 *       w.line("%.0f,%.2f,%.2f", t, x, y);
 *       ...
 *       w.close();
 *     }
 *
 * open() TRUNCATES. A run owns its file; two runs never interleave into one.
 */
class Writer {
 public:
  Writer() : len(0), bytes(0), ok(false) { name[0] = 0; }

  // Create `filename` and start buffering. False = no card or a bad name; the
  // object is inert afterwards.
  //
  // `truncate` false REOPENS an existing file and adds to the end of it. That
  // is for the case where one session opens the same capture twice -- MCL
  // being enabled, disabled and enabled again inside one routine, say. Both
  // stretches belong in one file, and truncating on the second open would
  // silently throw the first one away.
  bool open(const char* filename, bool truncate = true);

  // printf a line into the buffer, newline appended. Flushes to the card
  // whenever the buffer is full. Silent no-op once the writer has failed.
  void line(const char* fmt, ...) __attribute__((format(printf, 2, 3)));

  // Push whatever is buffered to the card now. Call at a natural pause -- the
  // end of a move, a rest between tests -- to bound how much a brownout costs.
  void flush();

  // Flush and stop. Safe to call twice.
  void close();

  bool isOpen() const { return ok; }
  int32_t written() const { return bytes; }        // bytes actually on the card
  const char* filename() const { return name; }

 private:
  static const int BUF = 2048;

  char buf[BUF];
  int len;         // bytes currently buffered
  int32_t bytes;   // bytes handed to the card so far
  bool ok;
  char name[16];
};

// ============================================================================
// Session status -- what the SYSTEM tab of the selector reports
//
// So the screen can say "yes, it is recording, into that file, that much so
// far" without knowing which subsystem owns the capture.
// ============================================================================

// Called by a Writer on open/flush/close. Not for general use.
void noteActivity(const char* filename, int32_t bytes, bool open);

// The most recent capture: its name, its size, and whether it is still being
// written. name is "" when nothing has been captured this session.
const char* lastFile();
int32_t lastBytes();
bool logging();

}  // namespace sd

#endif  // __SDCARD_H__
