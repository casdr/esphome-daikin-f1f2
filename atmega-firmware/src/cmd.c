#include "cmd.h"

#include <string.h>

static bool parse_decimal(const char *text, uint16_t max, uint16_t *value) {
  while (*text == ' ') text++;
  if (*text == 0) return false;
  uint32_t v = 0;
  for (; *text; text++) {
    if (*text == ' ') continue;
    if (*text < '0' || *text > '9') return false;
    v = v * 10u + (uint32_t) (*text - '0');
    if (v > max) return false;
  }
  *value = (uint16_t) v;
  return true;
}

void cmd_parse(const char *line, cmd_result_t *result) {
  result->kind = CMD_NONE;
  result->length = 0;
  result->value = 0;
  result->message = 0;
  size_t magic = strlen(CMD_MAGIC);
  if (strncmp(line, CMD_MAGIC, magic) != 0) return;
  const char *arg = line + magic + 1;
  switch (line[magic]) {
    case 'W':
    case 'w': {
      int16_t n = hbs_parse_hex(arg, result->frame, CMD_MAX_WRITE);
      if (n < 0) {
        result->kind = CMD_ERROR;
        result->message = "Refusing write: bad hex or longer than 80 bytes";
        return;
      }
      if (n == 0) {
        result->kind = CMD_ERROR;
        result->message = "Refusing write: empty frame";
        return;
      }
      if (n >= 2 && result->frame[1] == 0x0A) {
        // 0x0A is the iTM's own address: another sender with it makes the iTM report
        // "address duplicated" (docs/protocol.md)
        result->kind = CMD_ERROR;
        result->message = "Refusing write: source 0A is the iTM";
        return;
      }
      // Every DIII-NET frame has a 5-byte header and a checksum; only the ACK (06) is
      // shorter. So a write is the ACK, or a whole frame with the right length and checksum.
      if (n == 1) {
        if (result->frame[0] != 0x06) {
          result->kind = CMD_ERROR;
          result->message = "Refusing write: one byte that is not an ACK (06)";
          return;
        }
      } else if (n < 6) {
        result->kind = CMD_ERROR;
        result->message = "Refusing write: shorter than a frame";
        return;
      } else {
        uint8_t sum = 0;
        for (int16_t i = 1; i < n; i++) sum = (uint8_t) (sum + result->frame[i]);
        if (n != 6 + result->frame[4] || sum != 0) {
          result->kind = CMD_ERROR;
          result->message = "Refusing write: length or checksum wrong";
          return;
        }
      }
      result->kind = CMD_WRITE;
      result->length = (uint8_t) n;
      return;
    }
    case 'V':
    case 'v':
      result->kind = CMD_VERSION;
      return;
    case 'T':
    case 't':
    case 'O':
    case 'o': {
      bool idle = line[magic] == 'T' || line[magic] == 't';
      uint16_t v;
      if (!parse_decimal(arg, idle ? 1000u : 10000u, &v) || (idle && v < 5u)) {
        result->kind = CMD_ERROR;
        result->message = idle ? "T needs 5-1000 (ms)" : "O needs 0-10000 (ms)";
        return;
      }
      result->kind = idle ? CMD_SET_IDLE : CMD_SET_TIMEOUT;
      result->value = v;
      return;
    }
    case 'G':
    case 'g':
    case 'H':
    case 'h':
      result->kind = CMD_IGNORED;
      return;
    case '*':
    case 0:
      return;
    default:
      result->kind = CMD_ERROR;
      result->message = "Unknown command";
      return;
  }
}
