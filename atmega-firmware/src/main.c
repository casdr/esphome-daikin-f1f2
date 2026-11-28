// ATmega328P firmware for the P1P2MQTT bridge on a Daikin F1/F2 (DIII-NET) bus,
// written from scratch. It speaks the line protocol the daikin_diii component
// expects from the ATmega:
//
//   to the ESP:   "R T  3.745: <hex>"  a frame (gap since the previous one in s)
//                 "E T  0.002: <hex>"  a frame with errors
//                 "* text"             messages; a failed write contains "Refusing"
//                                      or "Collision"
//   from the ESP: "1P2P<command>", see cmd.h
//
// Hardware (bridge v1.2/v1.3, 8 MHz crystal):
//   PB0 / ICP1  bus receive from the transceiver: idle high, a 0 bit is a falling edge
//               at the start of its slot and half a bit low
//   PB1 / OC1A  bus transmit to the transceiver: idle high, low for the first half of
//               every 0 bit. The transceiver echoes the bus on PB0, which is how every
//               written byte is checked (collision detection).
//   PB5         serial enable from the ESP (GPIO15): low = keep off the serial line
//   PD5, PD6    write and read LEDs, active low
//   USART0      to the ESP, 250000 baud 8N1
//
// Timing: Timer1 runs at the CPU clock (one tick = 125 ns). The only time-critical
// interrupt is the transmit compare (TIMER1_COMPA): it must program the end of a
// pulse within half a bit (52 us) of its start. Everything else is kept out of the
// interrupts: the capture interrupt only stores edge times in a ring, and the main
// loop turns them into bytes and frames and checks the read-back of a write.

#include <avr/interrupt.h>
#include <avr/io.h>
#include <avr/pgmspace.h>
#include <avr/wdt.h>
#include <string.h>

#include "cmd.h"
#include "hbs.h"

#define VERSION "0.2.2"
#define DEFAULT_IDLE_MS 50u       // bus silence needed before a write starts
#define DEFAULT_TIMEOUT_MS 1000u  // give up on a write without that silence
#define TICKS_PER_MS 8000u
#define CHAR_TICKS ((uint32_t) 11u * HBS_BIT_3TICKS / 3u)       // one character, 9167
#define FRAME_END_TICKS ((uint32_t) 10u * HBS_BIT_3TICKS / 3u)  // silence ending a frame

// ------------------------------------------------------------------- time

static volatile uint16_t overflows;

ISR(TIMER1_OVF_vect) { overflows++; }

// 32-bit tick count for a Timer1 value read with interrupts off at about the same
// moment (wraps after 536 s; only differences are used).
static uint32_t ticks32_at(uint16_t ticks) {
  uint16_t o = overflows;
  if ((TIFR1 & (1 << TOV1)) && ticks < 0x8000u) o++;  // overflow not counted yet
  return (uint32_t) o << 16 | ticks;
}

static uint32_t now_ticks(void) {
  uint8_t sreg = SREG;
  cli();
  uint32_t t = ticks32_at(TCNT1);
  SREG = sreg;
  return t;
}

// Ticks from `earlier` to `later`, signed: several of the times compared here (the end
// of the byte just received, the first start bit of a write) lie slightly in the
// future, where an unsigned difference would wrap to a huge value.
static int32_t ticks_between(uint32_t earlier, uint32_t later) { return (int32_t) (later - earlier); }

// ------------------------------------------------------------------- bus receive: edges

#define EDGE_RING 64u  // power of two
static volatile uint32_t edge_ring[EDGE_RING];
static volatile uint8_t edge_head, edge_tail;
static volatile bool edge_overflow;

ISR(TIMER1_CAPT_vect) {
  uint16_t t = ICR1;
  uint8_t next = (uint8_t) ((edge_head + 1u) & (EDGE_RING - 1u));
  if (next == edge_tail) {
    edge_overflow = true;
    return;
  }
  edge_ring[edge_head] = ticks32_at(t);
  edge_head = next;
}

// ------------------------------------------------------------------- bus transmit

typedef enum { TX_IDLE, TX_WAITING, TX_SENDING, TX_DONE, TX_COLLISION, TX_NO_ECHO } tx_state_t;

static uint8_t tx_frame[CMD_MAX_WRITE];
static uint8_t tx_length;
static volatile tx_state_t tx_state;
static uint32_t tx_queued;  // ticks
static uint32_t tx_start;   // ticks of the first start bit
// Position in the frame being sent: byte, bit slot, and the Timer1 tick where that slot
// starts (ticks plus thirds, see hbs_tx_pos_t). Only additions in the interrupt.
static volatile uint8_t tx_byte;
static volatile uint8_t tx_slot;
static hbs_tx_pos_t tx_pos;
static volatile bool tx_pulse_low;  // the next compare event ends a pulse
static uint8_t tx_checked;          // bytes read back so far
static uint8_t tx_bad_index;
static uint8_t tx_bad_byte, tx_bad_errors;

static uint16_t idle_ms = DEFAULT_IDLE_MS;
static uint16_t timeout_ms = DEFAULT_TIMEOUT_MS;

// OC1A: 0b10 clears the pin on the next compare match, 0b11 sets it
static void oc1a_clear_on_match(void) { TCCR1A = (uint8_t) ((TCCR1A & 0x3F) | (1 << COM1A1)); }
static void oc1a_set_on_match(void) { TCCR1A = (uint8_t) ((TCCR1A & 0x3F) | (1 << COM1A1) | (1 << COM1A0)); }

static void oc1a_force_high(void) {
  oc1a_set_on_match();
  TCCR1C = (1 << FOC1A);
}

// From (tx_byte, tx_slot, tx_pos) on, find the next 0 bit and program the compare unit
// to start its pulse; false when no 0 bit is left. Bytes follow back to back.
static bool tx_schedule_next_pulse(void) {
  while (tx_byte < tx_length) {
    uint16_t bits = hbs_char_bits(tx_frame[tx_byte]);
    while (tx_slot < 11u) {
      if (!(bits & (1u << tx_slot))) {
        OCR1A = tx_pos.tick;
        oc1a_clear_on_match();
        tx_pulse_low = false;
        return true;
      }
      tx_slot++;
      hbs_tx_advance_bit(&tx_pos);
    }
    tx_byte++;
    tx_slot = 0;
  }
  return false;
}

static void tx_abort(tx_state_t why) {
  TIMSK1 &= (uint8_t) ~(1 << OCIE1A);
  oc1a_force_high();
  tx_state = why;
}

ISR(TIMER1_COMPA_vect) {
  if (!tx_pulse_low) {
    // a pulse started (pin went low): end it half a bit later
    uint16_t end = hbs_tx_pulse_end(&tx_pos);
    OCR1A = end;
    oc1a_set_on_match();
    tx_pulse_low = true;
    // if this interrupt ran so late that the end is (nearly) past, the compare would
    // only match after a full timer wrap with the pin low: end the pulse now instead
    if ((uint16_t) (TCNT1 - tx_pos.tick) > (uint16_t) (end - tx_pos.tick - 40u)) {
      TCCR1C = (1 << FOC1A);
      TIFR1 = (1 << OCF1A);
      tx_slot++;
      hbs_tx_advance_bit(&tx_pos);
      if (!tx_schedule_next_pulse()) TIMSK1 &= (uint8_t) ~(1 << OCIE1A);
    }
    return;
  }
  // the pulse ended (pin high again): on to the next 0 bit
  tx_slot++;
  hbs_tx_advance_bit(&tx_pos);
  if (!tx_schedule_next_pulse()) TIMSK1 &= (uint8_t) ~(1 << OCIE1A);  // all pulses out
}

// ------------------------------------------------------------------- bus receive: bytes

typedef struct {
  uint8_t byte;
  uint8_t errors;
  uint32_t start;  // ticks of the start edge
} rx_char_t;

#define CHAR_RING 32u  // power of two
static rx_char_t char_ring[CHAR_RING];
static uint8_t char_head, char_tail;
static bool char_overflow;

static hbs_rx_char_t rx;
static uint32_t rx_char_start;  // ticks
static uint32_t last_char_end;  // ticks; bus silence is measured from here

static void finish_char(void) {
  uint8_t byte, errors;
  hbs_rx_char_done(&rx, &byte, &errors);
  last_char_end = rx_char_start + CHAR_TICKS;
  uint8_t next = (uint8_t) ((char_head + 1u) & (CHAR_RING - 1u));
  if (next == char_tail) {
    char_overflow = true;
  } else {
    char_ring[char_head].byte = byte;
    char_ring[char_head].errors = errors;
    char_ring[char_head].start = rx_char_start;
    char_head = next;
  }
  // read-back check of our own write, byte by byte
  if (tx_state == TX_SENDING) {
    uint8_t i = tx_checked;
    if (i < tx_length && (errors || byte != tx_frame[i])) {
      tx_bad_index = i;
      tx_bad_byte = byte;
      tx_bad_errors = errors;
      cli();
      tx_abort(TX_COLLISION);
      sei();
    } else if (++tx_checked >= tx_length) {
      tx_state = TX_DONE;
    }
  }
}

// Edge times to bytes. Called from the main loop, and while it waits for room in the
// serial buffer, so edges never pile up. Prints nothing.
static void decode_edges(void) {
  for (;;) {
    cli();
    if (edge_tail == edge_head) {
      sei();
      break;
    }
    uint32_t t = edge_ring[edge_tail];
    edge_tail = (uint8_t) ((edge_tail + 1u) & (EDGE_RING - 1u));
    sei();
    // a byte is complete once its stop bit is half over; back-to-back bytes reach that
    // point with the next start edge
    if (rx.active && ticks_between(rx_char_start, t) >= (int32_t) HBS_CHAR_DONE_TICKS) finish_char();
    if (hbs_rx_char_edge(&rx, (uint16_t) t)) rx_char_start = t;
  }
  // the last byte of a frame has no next start edge: finish it on time
  if (rx.active && ticks_between(rx_char_start, now_ticks()) >= (int32_t) HBS_CHAR_DONE_TICKS) {
    cli();
    bool edge_pending = edge_tail != edge_head;
    sei();
    if (!edge_pending) finish_char();
  }
}

// ------------------------------------------------------------------- serial to the ESP

#define UART_TX_SIZE 256u
static volatile uint8_t uart_tx[UART_TX_SIZE];
static volatile uint8_t uart_tx_head, uart_tx_tail;

#define LINE_SIZE 180u
static volatile char line_in[LINE_SIZE];
static volatile uint8_t line_in_len;
static volatile bool line_ready, line_overflow;

ISR(USART_UDRE_vect) {
  if (uart_tx_head == uart_tx_tail) {
    UCSR0B &= (uint8_t) ~(1 << UDRIE0);
    return;
  }
  UDR0 = uart_tx[uart_tx_tail];
  uart_tx_tail = (uint8_t) (uart_tx_tail + 1u);
}

ISR(USART_RX_vect) {
  char c = (char) UDR0;
  if (line_ready || c == '\r') return;  // the main loop has not taken the last line yet
  if (c == '\n') {
    if (line_in_len > 0 || line_overflow) {
      line_in[line_in_len] = 0;
      line_ready = true;
    }
    return;
  }
  if (line_in_len < LINE_SIZE - 1u)
    line_in[line_in_len++] = c;
  else
    line_overflow = true;
}

static bool serial_on;

static void uart_put(char c) {
  if (!serial_on) return;
  uint8_t next = (uint8_t) (uart_tx_head + 1u);
  while (next == uart_tx_tail) {  // full: keep decoding while the interrupt drains it
    wdt_reset();
    decode_edges();
  }
  uart_tx[uart_tx_head] = (uint8_t) c;
  uart_tx_head = next;
  UCSR0B |= (1 << UDRIE0);
}

static void uart_puts(const char *s) {
  while (*s) uart_put(*s++);
}

static void uart_puts_P(const char *s) {
  char c;
  while ((c = (char) pgm_read_byte(s++))) uart_put(c);
}

static void uart_hex(const uint8_t *data, uint8_t length) {
  static const char hex[] = "0123456789ABCDEF";
  for (uint8_t i = 0; i < length; i++) {
    uart_put(hex[data[i] >> 4]);
    uart_put(hex[data[i] & 0x0F]);
  }
}

static void uart_dec(uint16_t v) {
  char buf[6];
  uint8_t n = 0;
  do {
    buf[n++] = (char) ('0' + v % 10u);
    v /= 10u;
  } while (v);
  while (n) uart_put(buf[--n]);
}

static void serial_start(void) {
  UBRR0 = 3;  // 8 MHz / (8 * (3 + 1)) = 250000 baud with U2X0
  UCSR0A = (1 << U2X0);
  UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
  line_in_len = 0;
  line_ready = false;
  line_overflow = false;
  UCSR0B = (1 << RXEN0) | (1 << TXEN0) | (1 << RXCIE0);
  serial_on = true;
}

static void serial_stop(void) {
  serial_on = false;
  UCSR0B = 0;  // TXD back to an input: off the ESP's serial line
  uart_tx_head = uart_tx_tail = 0;
}

// ------------------------------------------------------------------- LEDs

static void led_read(bool on) {
  if (on)
    PORTD &= (uint8_t) ~(1 << PD6);
  else
    PORTD |= (1 << PD6);
}

static void led_write(bool on) {
  if (on)
    PORTD &= (uint8_t) ~(1 << PD5);
  else
    PORTD |= (1 << PD5);
}

// ------------------------------------------------------------------- frames to text

typedef struct {
  uint8_t data[HBS_MAX_FRAME];
  uint8_t length;
  uint8_t errors;
  uint32_t start;  // ticks
} frame_t;

static frame_t frame;
static uint32_t previous_frame_end;
static uint16_t frames_ok, frames_bad;

static void emit_frame(void) {
  hbs_frame_t check;  // only the fields hbs_frame_finish looks at
  check.length = frame.length;
  check.errors = frame.errors;
  memcpy(check.data, frame.data, frame.length);
  hbs_frame_finish(&check);
  int32_t gap = ticks_between(previous_frame_end, frame.start);
  if (gap < 0) gap = 0;
  previous_frame_end = last_char_end;
  char kind = check.errors ? 'E' : 'R';
  if (check.errors)
    frames_bad++;
  else
    frames_ok++;
  // "R T  3.745: " then hex, written straight into the serial buffer
  static char head[16];
  hbs_format_line(head, sizeof(head), kind, (uint32_t) gap / TICKS_PER_MS, frame.data, 0);
  uart_puts(head);
  uart_hex(frame.data, frame.length);
  uart_put('\n');
  frame.length = 0;
  frame.errors = 0;
  led_read(false);
}

static void take_chars(void) {
  while (char_tail != char_head) {
    rx_char_t *c = &char_ring[char_tail];
    if (frame.length == 0) {
      frame.start = c->start;
      led_read(true);
    }
    if (frame.length < HBS_MAX_FRAME)
      frame.data[frame.length++] = c->byte;
    else
      frame.errors |= HBS_ERR_OVERFLOW;
    frame.errors |= c->errors;
    char_tail = (uint8_t) ((char_tail + 1u) & (CHAR_RING - 1u));
    uint8_t expected = hbs_expected_length(frame.data, frame.length);
    if (expected != 0 && frame.length >= expected) emit_frame();
  }
  if (char_overflow || edge_overflow) {
    char_overflow = false;
    edge_overflow = false;
    uart_puts_P(PSTR("* Receive buffer overrun\n"));
  }
  // an incomplete frame ends when the bus has been quiet for ~10 bits
  if (frame.length > 0 && !rx.active && ticks_between(last_char_end, now_ticks()) > (int32_t) FRAME_END_TICKS)
    emit_frame();
}

// ------------------------------------------------------------------- writing

static void tx_try_start(void) {
  if (ticks_between(tx_queued, now_ticks()) > (int32_t) timeout_ms * (int32_t) TICKS_PER_MS) {
    tx_state = TX_IDLE;
    uart_puts_P(PSTR("* Refusing to write packet: no idle bus within "));
    uart_dec(timeout_ms);
    uart_puts_P(PSTR(" ms: "));
    uart_hex(tx_frame, tx_length);
    uart_put('\n');
    return;
  }
  if (rx.active || frame.length > 0 || char_tail != char_head) return;
  bool started = false;
  cli();
  if (edge_tail == edge_head && !(TIFR1 & (1 << ICF1))) {
    uint16_t tcnt = TCNT1;
    if (ticks_between(last_char_end, ticks32_at(tcnt)) >= (int32_t) idle_ms * (int32_t) TICKS_PER_MS) {
      tx_pos.tick = (uint16_t) (tcnt + 400u);  // first start bit 50 us from now
      tx_pos.thirds = 0;
      tx_start = ticks32_at(tcnt) + 400u;
      tx_byte = 0;
      tx_slot = 0;
      tx_checked = 0;
      tx_state = TX_SENDING;
      tx_schedule_next_pulse();  // the start bit of byte 0
      TIFR1 = (1 << OCF1A);
      TIMSK1 |= (1 << OCIE1A);
      started = true;
    }
  }
  sei();
  if (started) led_write(true);
}

// No read-back at all (a transceiver that does not echo, a dead bus) would otherwise go
// unnoticed: every byte must come back within its own time plus a few bits.
static void tx_watch(void) {
  if (ticks_between(tx_start, now_ticks()) > (int32_t) (((uint32_t) tx_checked + 1u) * CHAR_TICKS + 3u * HBS_BIT_TICKS)) {
    tx_bad_index = tx_checked;
    cli();
    if (tx_state == TX_SENDING) tx_abort(TX_NO_ECHO);
    sei();
  }
}

static void tx_report(void) {
  tx_state_t s = tx_state;
  if (s == TX_DONE) {
    // the frame itself comes out as an R line on the receive path
    tx_state = TX_IDLE;
    led_write(false);
  } else if (s == TX_COLLISION || s == TX_NO_ECHO) {
    tx_state = TX_IDLE;
    led_write(false);
    if (s == TX_COLLISION) {
      uart_puts_P(PSTR("* Collision on byte "));
      uart_dec(tx_bad_index);
      uart_puts_P(PSTR(" (read "));
      uart_hex(&tx_bad_byte, 1);
      uart_puts_P(PSTR(", errors "));
      uart_hex(&tx_bad_errors, 1);
      uart_puts_P(PSTR(")"));
    } else {
      uart_puts_P(PSTR("* Collision (no read-back) on byte "));
      uart_dec(tx_bad_index);
    }
    uart_puts_P(PSTR(", write aborted: "));
    uart_hex(tx_frame, tx_length);
    uart_put('\n');
  }
}

// ------------------------------------------------------------------- commands

static bool ignore_line;

static void print_version(void) {
  uart_puts_P(PSTR("* P1P2 F1F2 firmware v" VERSION " (own, " __DATE__ "), T "));
  uart_dec(idle_ms);
  uart_puts_P(PSTR(" ms, O "));
  uart_dec(timeout_ms);
  uart_puts_P(PSTR(" ms, frames ok "));
  uart_dec(frames_ok);
  uart_puts_P(PSTR(", with errors "));
  uart_dec(frames_bad);
  uart_put('\n');
}

// The receive interrupt leaves line_in alone while line_ready is set, so the line is
// parsed in place and released afterwards.
static void release_line(void) {
  line_in_len = 0;
  line_overflow = false;
  line_ready = false;
}

static void handle_line(void) {
  static cmd_result_t cmd;
  if (ignore_line) {  // the first line after a (re)start may be a fragment
    ignore_line = false;
    release_line();
    return;
  }
  if (line_overflow) {
    release_line();
    uart_puts_P(PSTR("* Line too long, ignored\n"));
    return;
  }
  cmd_parse((const char *) line_in, &cmd);
  release_line();
  switch (cmd.kind) {
    case CMD_NONE:
      break;
    case CMD_WRITE:
      if (tx_state != TX_IDLE) {
        uart_puts_P(PSTR("* Refusing to write packet while previous packet wasn't finished\n"));
        break;
      }
      memcpy(tx_frame, cmd.frame, cmd.length);
      tx_length = cmd.length;
      tx_queued = now_ticks();
      tx_state = TX_WAITING;
      uart_puts_P(PSTR("* Scheduling write: "));
      uart_hex(tx_frame, tx_length);
      uart_put('\n');
      break;
    case CMD_VERSION:
      print_version();
      break;
    case CMD_SET_IDLE:
      idle_ms = cmd.value;
      uart_puts_P(PSTR("* Delay set to "));
      uart_dec(idle_ms);
      uart_put('\n');
      break;
    case CMD_SET_TIMEOUT:
      timeout_ms = cmd.value;
      uart_puts_P(PSTR("* DelayTimeout set to "));
      uart_dec(timeout_ms);
      uart_put('\n');
      break;
    case CMD_IGNORED:
      uart_puts_P(PSTR("* Command has no effect on F1/F2\n"));
      break;
    case CMD_ERROR:
      uart_puts_P(PSTR("* "));
      uart_puts(cmd.message);
      uart_put('\n');
      break;
  }
}

// ------------------------------------------------------------------- start-up

// Keep the reset flags and stop a watchdog left running by a watchdog reset, before
// anything else (it would otherwise reset us again within 15 ms).
static uint8_t reset_cause __attribute__((section(".noinit")));
void early_init(void) __attribute__((naked, used, section(".init3")));
void early_init(void) {
  reset_cause = MCUSR;
  MCUSR = 0;
  wdt_disable();
}

static void hardware_init(void) {
  // bus: PB0 receive with pull-up, PB1 transmit idle high
  DDRB &= (uint8_t) ~(1 << PB0);
  PORTB |= (1 << PB0) | (1 << PB1);
  DDRB |= (1 << PB1);
  // serial enable from the ESP on PB5 with pull-up; PB3/PB4 (ISP) stay inputs
  DDRB &= (uint8_t) ~((1 << PB3) | (1 << PB4) | (1 << PB5));
  PORTB |= (1 << PB5);
  // LEDs off (active low)
  PORTD |= (1 << PD5) | (1 << PD6);
  DDRD |= (1 << PD5) | (1 << PD6);
  // Timer1: no prescaler, input capture on falling edges with noise canceler
  TCCR1A = 0;
  TCCR1B = (1 << ICNC1) | (1 << CS10);
  oc1a_force_high();  // OC1A now owns PB1 and holds it high
  TIFR1 = 0xFF;
  TIMSK1 = (1 << ICIE1) | (1 << TOIE1);
  hbs_rx_char_init(&rx);
}

static void welcome(void) {
  uart_puts_P(PSTR("* (first line, may be ignored)\n"));
  print_version();
  uart_puts_P(PSTR("* Reset cause: MCUSR=0x"));
  uart_hex(&reset_cause, 1);
  uart_put('\n');
}

int main(void) {
  hardware_init();
  sei();
  wdt_enable(WDTO_1S);
  last_char_end = now_ticks();
  previous_frame_end = last_char_end;
  bool enabled = false;
  for (;;) {
    wdt_reset();
    // serial only while the ESP holds PB5 high
    bool enable = (PINB & (1 << PB5)) != 0;
    if (enable && !enabled) {
      serial_start();
      ignore_line = true;
      welcome();
    } else if (!enable && enabled) {
      serial_stop();
    }
    enabled = enable;

    // the transmit pin must never stay low outside a write: a low TX line would keep
    // the transceiver pulsing and jam the whole bus
    if (tx_state != TX_SENDING && !(PINB & (1 << PB1))) oc1a_force_high();

    decode_edges();
    take_chars();
    if (tx_state == TX_WAITING) tx_try_start();
    if (tx_state == TX_SENDING) tx_watch();
    tx_report();
    if (line_ready) handle_line();
  }
}
