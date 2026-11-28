#include "hbs.h"

#include <stddef.h>

// 1 << slot without a variable shift (a shift loop on the AVR)
static const uint16_t SLOT_MASK[11] = {0x001, 0x002, 0x004, 0x008, 0x010, 0x020,
                                       0x040, 0x080, 0x100, 0x200, 0x400};

void hbs_rx_char_init(hbs_rx_char_t *rx) {
  rx->active = false;
  rx->start = 0;
  rx->zeros = 0;
  rx->errors = 0;
}

bool hbs_rx_char_edge(hbs_rx_char_t *rx, uint16_t now) {
  if (!rx->active) {
    rx->active = true;
    rx->start = now;
    rx->last = now;
    rx->zeros = 1u;  // the start bit
    rx->errors = 0;
    return true;
  }
  if ((uint16_t) (now - rx->last) < HBS_SPIKE_TICKS) return false;  // spike or ringing
  rx->last = now;
  // Which bit slot does this pulse belong to? Work in thirds of a tick so a bit is an
  // integer (2500). This runs in an interrupt on an 8 MHz AVR next to the transmit
  // timing, so no division: at most 11 subtractions of 16-bit values.
  uint16_t elapsed = (uint16_t) (now - rx->start);
  if (elapsed > 12u * HBS_BIT_TICKS) {  // far past this character: stop-bit area
    rx->errors |= HBS_ERR_FRAMING;
    return false;
  }
  uint16_t rest = (uint16_t) (elapsed * 3u + HBS_BIT_3TICKS / 2u);
  uint8_t slot = 0;
  while (rest >= HBS_BIT_3TICKS) {
    rest = (uint16_t) (rest - HBS_BIT_3TICKS);
    slot++;
  }
  // rest is now offset + half a bit, with the offset from the slot boundary in -1250..1249
  if (rest < HBS_BIT_3TICKS / 2u - HBS_ALIGN_TOLERANCE_3TICKS || rest > HBS_BIT_3TICKS / 2u + HBS_ALIGN_TOLERANCE_3TICKS)
    rx->errors |= HBS_ERR_ALIGN;
  if (slot == 0) return false;          // a second edge of the start pulse
  if (slot >= 10) {                     // the stop bit must not carry a pulse
    rx->errors |= HBS_ERR_FRAMING;
    return false;
  }
  rx->zeros |= SLOT_MASK[slot];
  return false;
}

bool hbs_even_parity_bit(uint8_t byte) {
  // the parity bit makes the number of ones even: XOR of all bits
  byte ^= (uint8_t) (byte >> 4);
  byte ^= (uint8_t) (byte >> 2);
  byte ^= (uint8_t) (byte >> 1);
  return (byte & 1u) != 0;
}

void hbs_rx_char_done(hbs_rx_char_t *rx, uint8_t *byte, uint8_t *errors) {
  uint8_t value = (uint8_t) ~(uint8_t) (rx->zeros >> 1);  // a data bit is 1 without a pulse
  bool parity = !(rx->zeros & SLOT_MASK[9]);
  uint8_t err = rx->errors;
  if (parity != hbs_even_parity_bit(value)) err |= HBS_ERR_PARITY;
  *byte = value;
  *errors = err;
  rx->active = false;
}

uint16_t hbs_char_bits(uint8_t byte) {
  // slot 0 start (0), slots 1..8 data, slot 9 parity, slot 10 stop (1)
  uint16_t bits = (uint16_t) byte << 1;
  if (hbs_even_parity_bit(byte)) bits |= 1u << 9;
  bits |= 1u << 10;
  return bits;
}

uint8_t hbs_expected_length(const uint8_t *data, uint8_t length) {
  if (length >= 1 && data[0] == 0x06) return 1;
  if (length < 5) return 0;
  uint16_t total = 6u + data[4];
  return total > HBS_MAX_FRAME ? HBS_MAX_FRAME : (uint8_t) total;
}

bool hbs_frame_complete(const hbs_frame_t *frame) {
  uint8_t expected = hbs_expected_length(frame->data, frame->length);
  return expected != 0 && frame->length >= expected;
}

uint8_t hbs_checksum(const uint8_t *data, uint8_t length) {
  uint8_t sum = 0;
  for (uint8_t i = 1; i < length; i++) sum = (uint8_t) (sum + data[i]);
  return (uint8_t) (0u - sum);
}

void hbs_frame_finish(hbs_frame_t *frame) {
  if (frame->length == 1 && frame->data[0] == 0x06) return;  // ACK
  uint8_t expected = hbs_expected_length(frame->data, frame->length);
  if (expected == 0 || frame->length != expected) {
    frame->errors |= HBS_ERR_LENGTH;
    return;
  }
  uint8_t sum = 0;
  for (uint8_t i = 1; i < frame->length; i++) sum = (uint8_t) (sum + frame->data[i]);
  if (sum != 0) frame->errors |= HBS_ERR_CHECKSUM;
}

static const char HEX[] = "0123456789ABCDEF";

uint16_t hbs_format_line(char *out, uint16_t capacity, char kind, uint32_t gap_ms, const uint8_t *data,
                         uint8_t length) {
  // "R T %2u.%03u: " then hex; gap capped at 99.999 s as the field is fixed width
  if (capacity < 16u + 2u * (uint16_t) length) return 0;
  if (gap_ms > 99999u) gap_ms = 99999u;
  uint16_t seconds = (uint16_t) (gap_ms / 1000u), millis = (uint16_t) (gap_ms % 1000u);
  uint16_t n = 0;
  out[n++] = kind;
  out[n++] = ' ';
  out[n++] = 'T';
  out[n++] = ' ';
  out[n++] = seconds >= 10 ? (char) ('0' + seconds / 10u) : ' ';
  out[n++] = (char) ('0' + seconds % 10u);
  out[n++] = '.';
  out[n++] = (char) ('0' + millis / 100u);
  out[n++] = (char) ('0' + (millis / 10u) % 10u);
  out[n++] = (char) ('0' + millis % 10u);
  out[n++] = ':';
  out[n++] = ' ';
  for (uint8_t i = 0; i < length; i++) {
    out[n++] = HEX[data[i] >> 4];
    out[n++] = HEX[data[i] & 0x0F];
  }
  out[n] = 0;
  return n;
}

static int8_t hexval(char c) {
  if (c >= '0' && c <= '9') return (int8_t) (c - '0');
  if (c >= 'A' && c <= 'F') return (int8_t) (c - 'A' + 10);
  if (c >= 'a' && c <= 'f') return (int8_t) (c - 'a' + 10);
  return -1;
}

int16_t hbs_parse_hex(const char *text, uint8_t *out, uint8_t capacity) {
  int16_t count = 0;
  int8_t high = -1;
  for (const char *p = text; *p; p++) {
    if (*p == ' ') continue;
    int8_t v = hexval(*p);
    if (v < 0) return -1;
    if (high < 0) {
      high = v;
    } else {
      if (count >= capacity) return -1;
      out[count++] = (uint8_t) (high << 4 | v);
      high = -1;
    }
  }
  return high < 0 ? count : -1;
}
