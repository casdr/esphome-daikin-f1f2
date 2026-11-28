// HBS (Home Bus System) bit and frame layer for the Daikin F1/F2 bus, without any
// hardware access, so it can be tested on a host.
//
// Line coding as seen by the ATmega behind the transceiver: 9600 bit/s, characters of
// one start bit (0), 8 data bits LSB first, an even parity bit and one stop bit (1).
// A 0 bit is a pulse at the start of its bit slot, a 1 bit is no pulse; the idle bus
// carries no pulses. The receiver therefore only needs the times of the pulse edges.
//
// Time unit: CPU clock ticks at 8 MHz (Timer1 without prescaler). One bit is 2500/3 = 833.33 ticks.
#ifndef HBS_H
#define HBS_H

#include <stdbool.h>
#include <stdint.h>

#define HBS_TICKS_PER_US 8u
// bit time in thirds of a tick, so every bit boundary is an integer
#define HBS_BIT_3TICKS 2500u
#define HBS_BIT_TICKS (HBS_BIT_3TICKS / 3u)
// pulses further than this from a bit boundary (in thirds of a tick, 0.3 bit) are noise
#define HBS_ALIGN_TOLERANCE_3TICKS 750u
// a second edge closer than this to the previous one is a spike (0.6 bit)
#define HBS_SPIKE_TICKS ((uint16_t) (HBS_BIT_3TICKS * 6u / 30u))
// a character has 11 bit slots; it is complete half a slot after the stop bit starts
#define HBS_CHAR_DONE_TICKS ((uint16_t) ((10u * HBS_BIT_3TICKS + HBS_BIT_3TICKS / 2u) / 3u))

#define HBS_MAX_FRAME 96u

// Errors of a received character or frame (bit flags)
#define HBS_ERR_PARITY 0x01u   // parity bit does not make the count even
#define HBS_ERR_FRAMING 0x02u  // stop bit was 0
#define HBS_ERR_ALIGN 0x04u    // a pulse fell between bit boundaries
#define HBS_ERR_LENGTH 0x08u   // frame ended before its length byte said, or ran past it
#define HBS_ERR_OVERFLOW 0x10u // more bytes than HBS_MAX_FRAME
#define HBS_ERR_CHECKSUM 0x20u // sum of bytes 1..n is not 0 (F1/F2 frames)

// ---------------------------------------------------------------- characters

typedef struct {
  bool active;        // between a start pulse and the end of the character
  uint16_t start;     // tick of the start pulse
  uint16_t last;      // tick of the last accepted edge
  uint16_t zeros;     // bit i set: a pulse was seen in slot i (0 = start bit)
  uint8_t errors;
} hbs_rx_char_t;

void hbs_rx_char_init(hbs_rx_char_t *rx);
// A pulse edge at tick `now`. Returns true when this edge starts a new character.
bool hbs_rx_char_edge(hbs_rx_char_t *rx, uint16_t now);
// True when the active character is complete at tick `now` (its stop bit is half over).
static inline bool hbs_rx_char_due(const hbs_rx_char_t *rx, uint16_t now) {
  return rx->active && (uint16_t) (now - rx->start) >= HBS_CHAR_DONE_TICKS;
}
// The character is complete (call HBS_CHAR_DONE_TICKS after the start). Fills the
// byte and its error flags and makes the receiver idle again.
void hbs_rx_char_done(hbs_rx_char_t *rx, uint8_t *byte, uint8_t *errors);

// 11 bit slots for one character: bit i of the result is the value of slot i
// (start = 0, data LSB first, even parity, stop = 1).
uint16_t hbs_char_bits(uint8_t byte);
bool hbs_even_parity_bit(uint8_t byte);

// Transmit position: the Timer1 tick where the current bit slot starts, plus thirds of a
// tick (a bit is 833 1/3 ticks). Only additions, for use in the compare interrupt.
typedef struct {
  uint16_t tick;
  uint8_t thirds;
} hbs_tx_pos_t;

static inline void hbs_tx_advance_bit(hbs_tx_pos_t *p) {
  p->tick = (uint16_t) (p->tick + HBS_BIT_3TICKS / 3u);  // 833
  if (++p->thirds == 3u) {
    p->thirds = 0;
    p->tick++;
  }
}

// End of a pulse starting at p: half a bit (416 2/3 ticks) later
static inline uint16_t hbs_tx_pulse_end(const hbs_tx_pos_t *p) {
  return (uint16_t) (p->tick + HBS_BIT_3TICKS / 6u + (p->thirds + 2u >= 3u ? 1u : 0u));
}

// ---------------------------------------------------------------- frames

// F1/F2 frames: cmd, src, dst, class, payload length, payload, checksum. Total length
// is 6 + byte 4. The checksum makes the sum of bytes 1..n zero (byte 0 is not summed).
// An ACK is the single byte 06.
typedef struct {
  uint8_t data[HBS_MAX_FRAME];
  uint8_t length;
  uint8_t errors;
  uint32_t start_us;  // time of the first start pulse
  uint32_t end_us;    // end of the last character
} hbs_frame_t;

// Expected total length once enough bytes are known, 0 while unknown.
uint8_t hbs_expected_length(const uint8_t *data, uint8_t length);
// True when the frame is complete by its own length (or is an ACK).
bool hbs_frame_complete(const hbs_frame_t *frame);
// Final checks when a frame ends (complete or by silence): length and checksum.
void hbs_frame_finish(hbs_frame_t *frame);
// Checksum byte for bytes 1..length-1 of a frame without checksum.
uint8_t hbs_checksum(const uint8_t *data, uint8_t length);

// ---------------------------------------------------------------- text

// "R T  3.745: FD0AFF..." (or 'E'), the line format the ESP expects. gap_ms is the
// time since the end of the previous frame. Returns the length written (no newline).
uint16_t hbs_format_line(char *out, uint16_t capacity, char kind, uint32_t gap_ms, const uint8_t *data,
                         uint8_t length);
// Parses hex digits (spaces allowed) into bytes; returns the count, or -1 on a bad digit
// or an odd number of digits.
int16_t hbs_parse_hex(const char *text, uint8_t *out, uint8_t capacity);

#endif
