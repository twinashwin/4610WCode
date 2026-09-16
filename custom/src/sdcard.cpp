/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  sdcard.cpp                                                                */
/*                                                                            */
/*  See sdcard.h. Everything here is written to fail quietly -- the card is    */
/*  optional equipment and no control path is allowed to notice it missing.    */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "sdcard.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

namespace sd {

// ============================================================================
// Card presence
// ============================================================================

bool available() { return Brain.SDcard.isInserted(); }

// ============================================================================
// Run numbering
//
// One tiny file, read and rewritten once per boot. The alternative -- scanning
// for the highest existing MCLnnnnn.CSV -- needs a directory listing, which
// the VEXos API does not offer.
//
// A card that is inserted, read and then pulled mid-session keeps the index it
// already handed out. That is deliberate: the number's job is to keep this
// session's files apart from the last session's, and it can still do that from
// memory.
// ============================================================================

static const char* SEQ_FILE = "RUNSEQ.TXT";

int runIndex() {
  static int cached = -1;
  if (cached >= 0) return cached;
  if (!available()) return 0;   // do not cache: a card may yet be inserted

  int next = 1;
  if (Brain.SDcard.exists(SEQ_FILE)) {
    uint8_t buf[16];
    memset(buf, 0, sizeof(buf));
    int32_t n = Brain.SDcard.loadfile(SEQ_FILE, buf, sizeof(buf) - 1);
    if (n > 0) {
      buf[n < (int32_t)sizeof(buf) ? n : (int32_t)sizeof(buf) - 1] = 0;
      int parsed = atoi((const char*)buf);
      // Garbage, a negative, or a number long enough to break the 8.3 name
      // wraps rather than being trusted. 99999 fits "MCL99999.CSV".
      if (parsed > 0 && parsed < 99999) next = parsed + 1;
    }
  }

  char out[16];
  int len = snprintf(out, sizeof(out), "%d\n", next);
  Brain.SDcard.savefile(SEQ_FILE, (uint8_t*)out, len);

  cached = next;
  return cached;
}

// ============================================================================
// Session status
// ============================================================================

static char last_name[16] = "";
static int32_t last_bytes = 0;
static bool is_logging = false;

void noteActivity(const char* filename, int32_t bytes, bool open) {
  strncpy(last_name, filename, sizeof(last_name) - 1);
  last_name[sizeof(last_name) - 1] = 0;
  last_bytes = bytes;
  is_logging = open;
}

const char* lastFile() { return last_name; }
int32_t lastBytes() { return last_bytes; }
bool logging() { return is_logging; }

// ============================================================================
// Writer
// ============================================================================

// True until the first flush, which is the one that truncates.
//
// Kept as a bit of `len` bookkeeping rather than another member: `bytes == 0`
// already means "nothing has gone to the card yet", which is exactly the
// condition for using savefile instead of appendfile. One less thing to keep
// in sync.
static bool firstFlush(int32_t bytes) { return bytes == 0; }

bool Writer::open(const char* filename, bool truncate) {
  close();  // an open writer being reopened flushes its old file first
  len = 0;
  bytes = 0;
  ok = false;
  name[0] = 0;

  if (!available() || filename == nullptr || filename[0] == 0) return false;

  strncpy(name, filename, sizeof(name) - 1);
  name[sizeof(name) - 1] = 0;
  ok = true;

  if (!truncate && Brain.SDcard.exists(name)) {
    // `bytes` doubles as "has anything gone to the card under this name", which
    // is what firstFlush() reads to choose savefile over appendfile. Seeding it
    // with the existing size therefore makes the very first flush an append.
    int32_t existing = Brain.SDcard.size(name);
    if (existing > 0) bytes = existing;
  }

  // Nothing is written to the card here. The file is created (and truncated)
  // by the first flush, so a capture that produces no lines leaves no file --
  // which beats littering the card with empty ones.
  noteActivity(name, bytes, true);
  return true;
}

void Writer::flush() {
  if (!ok || len == 0) return;

  int32_t n = firstFlush(bytes)
                  ? Brain.SDcard.savefile(name, (uint8_t*)buf, len)
                  : Brain.SDcard.appendfile(name, (uint8_t*)buf, len);

  if (n < len) {
    // Short write: the card is full, was pulled, or is faulty. Latch off --
    // retrying every line would put a failing flash transaction inside the
    // control loop this is only supposed to be watching.
    ok = false;
    len = 0;
    noteActivity(name, bytes, false);
    return;
  }

  bytes += n;
  len = 0;
  noteActivity(name, bytes, true);
}

void Writer::line(const char* fmt, ...) {
  if (!ok) return;

  // Formatted into the tail of the buffer directly when it fits, so the common
  // case is one vsnprintf and no copy.
  int room = BUF - len - 1;   // -1 leaves space for the newline
  if (room < 256) {
    flush();
    if (!ok) return;
    room = BUF - len - 1;
  }

  va_list args;
  va_start(args, fmt);
  int n = vsnprintf(buf + len, room, fmt, args);
  va_end(args);

  if (n < 0) return;
  // A line longer than the buffer is truncated rather than split: these are
  // CSV rows of known width, so this can only fire on a bug, and a truncated
  // row is easier to spot in the capture than a silently split one.
  if (n > room - 1) n = room - 1;
  len += n;
  buf[len++] = '\n';
}

void Writer::close() {
  if (!ok) return;
  flush();
  ok = false;
  noteActivity(name, bytes, false);
}

}  // namespace sd
