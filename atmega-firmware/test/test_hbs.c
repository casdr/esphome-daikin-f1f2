// Host tests for src/hbs.c: cc -std=c11 -Wall -Wextra -I../src test_hbs.c ../src/hbs.c && ./a.out <fixture.tsv>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cmd.h"
#include "hbs.h"

static int failures = 0;
#define CHECK(cond)                                                \
  do {                                                             \
    if (!(cond)) {                                                 \
      printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);       \
      failures++;                                                  \
    }                                                              \
  } while (0)

// Pulse edges for one character starting at tick `start` (one edge per 0 bit), with
// up to +-jitter ticks of noise per edge.
static int char_edges(uint8_t byte, uint16_t start, int jitter, uint16_t *edges) {
  uint16_t bits = hbs_char_bits(byte);
  int n = 0;
  for (int slot = 0; slot < 11; slot++) {
    if (bits & (1u << slot)) continue;
    int j = jitter ? (rand() % (2 * jitter + 1)) - jitter : 0;
    edges[n++] = (uint16_t) (start + (slot * HBS_BIT_3TICKS + 1) / 3 + j);
  }
  return n;
}

// Decode a byte sequence sent back to back (or with an idle gap of `gap_bits`) through
// the character receiver, the way the timer interrupts drive it.
static int roundtrip(const uint8_t *bytes, int count, int jitter, int gap_bits, uint8_t *out, uint8_t *errs) {
  hbs_rx_char_t rx;
  hbs_rx_char_init(&rx);
  uint16_t t = 1234;  // arbitrary, also exercises the 16-bit wrap over a long frame
  int got = 0;
  // as the interrupts do it: a start edge finishes the previous byte when it is due,
  // and only the last byte of the frame is finished by the timer
  for (int i = 0; i < count; i++) {
    uint16_t edges[11];
    int n = char_edges(bytes[i], t, jitter, edges);
    for (int k = 0; k < n; k++) {
      if (hbs_rx_char_due(&rx, edges[k])) {
        hbs_rx_char_done(&rx, &out[got], &errs[got]);
        got++;
      }
      hbs_rx_char_edge(&rx, edges[k]);
    }
    t = (uint16_t) (t + (11 + gap_bits) * HBS_BIT_3TICKS / 3);
  }
  if (rx.active) {
    hbs_rx_char_done(&rx, &out[got], &errs[got]);
    got++;
  }
  return got;
}

static void test_char_bits(void) {
  // 0x00: start 0, data 0x00, parity 0 (even), stop 1
  CHECK(hbs_char_bits(0x00) == (1u << 10));
  // 0x01: one 1 -> parity 1
  CHECK(hbs_char_bits(0x01) == ((1u << 1) | (1u << 9) | (1u << 10)));
  CHECK(hbs_even_parity_bit(0xFF) == 0 && hbs_even_parity_bit(0xFE) == 1);
}

static void test_every_byte(void) {
  for (int jitter = 0; jitter <= 120; jitter += 60) {  // 120 ticks = 15 us = 0.14 bit
    int bad = 0;
    for (int v = 0; v < 256; v++) {
      uint8_t in = (uint8_t) v, out, err;
      roundtrip(&in, 1, jitter, 0, &out, &err);
      if (out != in || err) bad++;
    }
    CHECK(bad == 0);
  }
}

static void test_errors(void) {
  hbs_rx_char_t rx;
  uint8_t b, e;
  // parity: send 0x01 but leave the parity pulse off -> parity bit reads 1... flip it
  hbs_rx_char_init(&rx);
  hbs_rx_char_edge(&rx, 0);
  hbs_rx_char_edge(&rx, 9 * HBS_BIT_3TICKS / 3);  // a pulse in the parity slot makes parity 0
  hbs_rx_char_done(&rx, &b, &e);        // data 0xFF (no data pulses), parity 0: 8 ones -> ok
  CHECK(b == 0xFF && e == 0);
  hbs_rx_char_init(&rx);
  hbs_rx_char_edge(&rx, 0);
  hbs_rx_char_done(&rx, &b, &e);        // data 0xFF, parity 1: 9 ones -> parity error
  CHECK(b == 0xFF && (e & HBS_ERR_PARITY));
  // framing: a pulse in the stop slot
  hbs_rx_char_init(&rx);
  hbs_rx_char_edge(&rx, 0);
  hbs_rx_char_edge(&rx, 9 * HBS_BIT_3TICKS / 3);
  hbs_rx_char_edge(&rx, 10 * HBS_BIT_3TICKS / 3);
  hbs_rx_char_done(&rx, &b, &e);
  CHECK(e & HBS_ERR_FRAMING);
  // a spike right after an edge is ignored
  hbs_rx_char_init(&rx);
  hbs_rx_char_edge(&rx, 0);
  hbs_rx_char_edge(&rx, 100);
  hbs_rx_char_edge(&rx, 9 * HBS_BIT_3TICKS / 3);
  hbs_rx_char_done(&rx, &b, &e);
  CHECK(b == 0xFF && e == 0);
  // alignment: a pulse half way between two boundaries
  hbs_rx_char_init(&rx);
  hbs_rx_char_edge(&rx, 0);
  hbs_rx_char_edge(&rx, (3 * HBS_BIT_3TICKS + HBS_BIT_3TICKS / 2) / 3);
  hbs_rx_char_done(&rx, &b, &e);
  CHECK(e & HBS_ERR_ALIGN);
}

static void test_frames(void) {
  hbs_frame_t f;
  memset(&f, 0, sizeof(f));
  f.data[0] = 0x06;
  f.length = 1;
  CHECK(hbs_frame_complete(&f));
  hbs_frame_finish(&f);
  CHECK(f.errors == 0);
  // FD0AFF080550B0000100 + checksum
  const uint8_t body[] = {0xFD, 0x0A, 0xFF, 0x08, 0x05, 0x50, 0xB0, 0x00, 0x01, 0x00};
  memset(&f, 0, sizeof(f));
  memcpy(f.data, body, sizeof(body));
  f.data[10] = hbs_checksum(body, 10);
  CHECK(f.data[10] == 0xE9);  // matches the bus log line "FD0AFF080550B0000100E9"
  f.length = 4;
  CHECK(!hbs_frame_complete(&f));
  f.length = 11;
  CHECK(hbs_frame_complete(&f));
  hbs_frame_finish(&f);
  CHECK(f.errors == 0);
  f.data[7] ^= 1;
  f.errors = 0;
  hbs_frame_finish(&f);
  CHECK(f.errors & HBS_ERR_CHECKSUM);
  f.length = 9;
  f.errors = 0;
  hbs_frame_finish(&f);
  CHECK(f.errors & HBS_ERR_LENGTH);
}

static void test_text(void) {
  char line[256];
  const uint8_t d[] = {0xFD, 0x0A, 0xFF, 0x08, 0x05, 0x50, 0xB0, 0x00, 0x01, 0x00, 0xE9};
  hbs_format_line(line, sizeof(line), 'R', 3745, d, sizeof(d));
  CHECK(strcmp(line, "R T  3.745: FD0AFF080550B0000100E9") == 0);
  hbs_format_line(line, sizeof(line), 'R', 2, d, 1);
  CHECK(strcmp(line, "R T  0.002: FD") == 0);
  hbs_format_line(line, sizeof(line), 'E', 123456, d, 2);
  CHECK(strcmp(line, "E T 99.999: FD0A") == 0);
  uint8_t out[8];
  CHECK(hbs_parse_hex("A5300114", out, 8) == 4 && out[0] == 0xA5 && out[3] == 0x14);
  CHECK(hbs_parse_hex("a5 30", out, 8) == 2 && out[0] == 0xA5);
  CHECK(hbs_parse_hex("A5G0", out, 8) == -1);
  CHECK(hbs_parse_hex("A53", out, 8) == -1);
  CHECK(hbs_parse_hex("0011223344556677889900", out, 8) == -1);
}

// The transmit path: walk a frame slot by slot the way the compare interrupt does,
// collect pulse starts and ends, decode the starts, and check every pulse is half a bit.
static void test_transmit(void) {
  const uint8_t f[] = {0xA5, 0x30, 0x07, 0x14, 0x14, 0x40, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                       0x00, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
  hbs_tx_pos_t pos = {60000u, 0};  // near the 16-bit wrap on purpose
  hbs_rx_char_t rx;
  hbs_rx_char_init(&rx);
  uint8_t out[sizeof(f)], errs[sizeof(f)];
  int got = 0;
  int bad_width = 0;
  for (unsigned b = 0; b < sizeof(f); b++) {
    uint16_t bits = hbs_char_bits(f[b]);
    for (unsigned slot = 0; slot < 11; slot++) {
      if (!(bits & (1u << slot))) {
        uint16_t end = hbs_tx_pulse_end(&pos);
        uint16_t width = (uint16_t) (end - pos.tick);
        if (width < 416 || width > 417) bad_width++;
        hbs_rx_char_edge(&rx, pos.tick);
      }
      hbs_tx_advance_bit(&pos);
    }
    hbs_rx_char_done(&rx, &out[got], &errs[got]);
    got++;
  }
  CHECK(bad_width == 0);
  CHECK(memcmp(out, f, sizeof(f)) == 0);
  int errors = 0;
  for (int i = 0; i < got; i++) errors += errs[i] != 0;
  CHECK(errors == 0);
  // 26 bytes x 11 bits x 833 1/3 ticks, exactly
  CHECK((uint16_t) (pos.tick - 60000u) == (uint16_t) (26u * 11u * 2500u / 3u) && pos.thirds == (26u * 11u) % 3u);
}

static void test_commands(void) {
  cmd_result_t r;
  // a fan command the bridge sent on 2026-11-26 (source 30)
  cmd_parse("1P2PWA5300414064116B0000000AB", &r);
  CHECK(r.kind == CMD_WRITE && r.length == 12 && r.frame[0] == 0xA5);
  cmd_parse("1P2Pwa5 30 04 14 06 41 16 b0 00 00 00 ab", &r);
  CHECK(r.kind == CMD_WRITE && r.length == 12);
  cmd_parse("1P2PWA5300414064116B0000000AC", &r);  // checksum off by one
  CHECK(r.kind == CMD_ERROR);
  // source 0A, with the right length and checksum: only the guard refuses it
  cmd_parse("1P2PWA50A071414400300000000000000008000000000000000000004", &r);
  CHECK(r.kind == CMD_ERROR && strstr(r.message, "source 0A"));
  cmd_parse("1P2PWA530071414400300000000000000008000000000000000000004", &r);  // same from 30: wrong checksum
  CHECK(r.kind == CMD_ERROR && strstr(r.message, "checksum"));
  // the ACK is the only write shorter than a frame
  cmd_parse("1P2PW06", &r);
  CHECK(r.kind == CMD_WRITE && r.length == 1 && r.frame[0] == 0x06);
  cmd_parse("1P2PW15", &r);
  CHECK(r.kind == CMD_ERROR && strstr(r.message, "ACK"));
  cmd_parse("1P2PWA530", &r);  // 2 bytes
  CHECK(r.kind == CMD_ERROR && strstr(r.message, "shorter"));
  cmd_parse("1P2PWA53004", &r);  // 3 bytes
  CHECK(r.kind == CMD_ERROR && strstr(r.message, "shorter"));
  cmd_parse("1P2PWA5300414", &r);  // 4 bytes
  CHECK(r.kind == CMD_ERROR && strstr(r.message, "shorter"));
  cmd_parse("1P2PWA530041406", &r);  // 5 bytes: header without payload or checksum
  CHECK(r.kind == CMD_ERROR && strstr(r.message, "shorter"));
  // length byte says 7 payload bytes, the frame has 6 (checksum right for what is there)
  cmd_parse("1P2PWA5300414074116B0000000AA", &r);
  CHECK(r.kind == CMD_ERROR && strstr(r.message, "length"));
  cmd_parse("1P2PWZZ", &r);
  CHECK(r.kind == CMD_ERROR && strstr(r.message, "efus"));
  cmd_parse("1P2PW", &r);
  CHECK(r.kind == CMD_ERROR);
  cmd_parse("1P2PV", &r);
  CHECK(r.kind == CMD_VERSION);
  cmd_parse("1P2PT50", &r);
  CHECK(r.kind == CMD_SET_IDLE && r.value == 50);
  cmd_parse("1P2PT2", &r);
  CHECK(r.kind == CMD_ERROR);
  cmd_parse("1P2PO2500", &r);
  CHECK(r.kind == CMD_SET_TIMEOUT && r.value == 2500);
  cmd_parse("1P2PG1", &r);
  CHECK(r.kind == CMD_IGNORED);
  cmd_parse("1P2P* Dummy line 1.", &r);
  CHECK(r.kind == CMD_NONE);
  cmd_parse("WFD0A", &r);  // no magic
  CHECK(r.kind == CMD_NONE);
  cmd_parse("1P2PQ", &r);
  CHECK(r.kind == CMD_ERROR);
}

// Every frame of a real bus log through the receiver, back to back and with jitter.
static void test_capture(const char *path) {
  FILE *file = fopen(path, "r");
  if (!file) {
    printf("no capture %s, skipped\n", path);
    return;
  }
  char row[512];
  long frames = 0, bad = 0;
  while (fgets(row, sizeof(row), file)) {
    char *hex = strchr(row, '\t');
    if (!hex) continue;
    hex = strchr(hex + 1, '\t');
    if (!hex) continue;
    hex++;
    hex[strcspn(hex, "\t\r\n #")] = 0;
    uint8_t in[HBS_MAX_FRAME], out[HBS_MAX_FRAME], err[HBS_MAX_FRAME];
    int16_t n = hbs_parse_hex(hex, in, HBS_MAX_FRAME);
    if (n <= 0) continue;
    roundtrip(in, n, 100, 0, out, err);
    hbs_frame_t f;
    memset(&f, 0, sizeof(f));
    memcpy(f.data, out, (size_t) n);
    f.length = (uint8_t) n;
    hbs_frame_finish(&f);
    int ok = memcmp(in, out, (size_t) n) == 0 && f.errors == 0;
    for (int i = 0; i < n; i++) ok = ok && err[i] == 0;
    frames++;
    if (!ok) bad++;
  }
  fclose(file);
  printf("capture: %ld frames, %ld wrong\n", frames, bad);
  CHECK(frames > 100 && bad == 0);
}

int main(int argc, char **argv) {
  srand(1);
  test_char_bits();
  test_every_byte();
  test_errors();
  test_frames();
  test_text();
  test_transmit();
  test_commands();
  if (argc > 1) test_capture(argv[1]);
  if (failures) {
    printf("%d failure(s)\n", failures);
    return 1;
  }
  printf("all hbs tests passed\n");
  return 0;
}
