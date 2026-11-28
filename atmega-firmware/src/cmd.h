// Command lines from the ESP: "1P2P" followed by one command letter and its argument.
// No hardware access, so it can be tested on a host.
//
//   W<hex>   write this frame (checksum included) on the bus
//   V        print the firmware version
//   T<n>     bus idle time before a write starts, ms (decimal)
//   O<n>     give up on a write that found no idle bus within this time, ms (decimal)
//   G, H     accepted for compatibility, no effect (F1/F2 frames carry their own checksum)
//   *        comment line (the ESP sends two after a reset), ignored
#ifndef CMD_H
#define CMD_H

#include <stdbool.h>
#include <stdint.h>

#include "hbs.h"

#define CMD_MAGIC "1P2P"
#define CMD_MAX_WRITE 80u

typedef enum {
  CMD_NONE,     // not for us (no magic) or a comment
  CMD_WRITE,    // frame in result.frame / result.length
  CMD_VERSION,
  CMD_SET_IDLE,     // result.value
  CMD_SET_TIMEOUT,  // result.value
  CMD_IGNORED,      // understood, no effect (G, H)
  CMD_ERROR,        // result.message says why
} cmd_kind_t;

typedef struct {
  cmd_kind_t kind;
  uint8_t frame[CMD_MAX_WRITE];
  uint8_t length;
  uint16_t value;
  const char *message;
} cmd_result_t;

void cmd_parse(const char *line, cmd_result_t *result);

#endif
