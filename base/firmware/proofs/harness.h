/* The world as the proofs see it: a board where anything may happen, and stand-ins for the
 * parts each proof leaves out. Included once by each harness, after ../app.c.
 *
 * The board answers with any value (CBMC tries them all). It also checks, at the hardware
 * boundary, the rules that matter on the robot: the duty sent to the motors, and the state in
 * which the bootloader may start. */
#ifndef PROOF_HARNESS_H
#define PROOF_HARNESS_H

#include <string.h>

#include "invariants.h"

int nondet_int(void);
uint32_t nondet_u32(void);
int32_t nondet_i32(void);
float nondet_float(void);
uint8_t nondet_u8(void);

static app *g_app; /* the state under proof, for the board's checks */
static uint32_t g_ms;
static int32_t g_counts[2];
static int g_pwm_calls;
static float g_pwm_out[2];
static int g_bootloader_calls;

void board_init(void) {}
uint32_t board_millis(void) { return g_ms; }
void board_wait_for_tick(void) {}
void board_watchdog_kick(void) {}
void board_boot_ok(void) {}
int board_uart_read(void) { return BOARD_UART_EMPTY; } /* bytes are proved in parser_step.c */

void board_read_counts(int32_t *left, int32_t *right)
{
    *left = g_counts[0];
    *right = g_counts[1];
}

void board_set_pwm(float left_pct, float right_pct, int brake_at_zero)
{
    (void)brake_at_zero;
    __CPROVER_assert(within(left_pct, PWM_MAX_PCT) && within(right_pct, PWM_MAX_PCT),
                     "the motors only ever get a duty from -100 to +100 % (never NaN)");
    __CPROVER_assert(g_app->safety.faults == 0u || (left_pct == 0.0f && right_pct == 0.0f),
                     "with an encoder fault both motors get zero duty");
    g_pwm_calls++;
    g_pwm_out[0] = left_pct;
    g_pwm_out[1] = right_pct;
}

void board_uart_write(const char *data, int length)
{
    __CPROVER_assert(length >= 0 && length < PROTOCOL_MAX_REPLY, "a reply fits its buffer");
    __CPROVER_assert(__CPROVER_r_ok(data, (size_t)length), "a reply is readable memory");
}

void board_enter_bootloader(void)
{
    const app *a = g_app;
    __CPROVER_assert(a->pwm[0] == 0.0f && a->pwm[1] == 0.0f, "the bootloader starts only at zero PWM");
    __CPROVER_assert(a->ramped.left == 0.0f && a->ramped.right == 0.0f,
                     "the bootloader starts only with the ramp at zero");
    g_bootloader_calls++;
}

/* ---- Stand-ins for the reply formatters ----
 *
 * CBMC cannot see inside snprintf, so these return any length 0 to 63 with the text ended.
 * That is the formatters' contract, which base/pi/tests/test_firmware_link.py checks on the
 * real C code with every kind of float (NaN and infinities included). The formatters write
 * only into the reply buffer, so they cannot change the state under proof. */

static int any_reply(char *out)
{
    int n = nondet_int();
    __CPROVER_assume(n >= 0 && n < PROTOCOL_MAX_REPLY);
    out[n] = '\0';
    return n;
}

int format_odom(char *out, float x, float y, float th)
{
    (void)x, (void)y, (void)th;
    return any_reply(out);
}

int format_pose(char *out, float x, float y, float th, uint32_t t)
{
    (void)x, (void)y, (void)th, (void)t;
    return any_reply(out);
}

int format_encoders(char *out, int32_t l, int32_t r, float pl, float pr, unsigned f)
{
    (void)l, (void)r, (void)pl, (void)pr, (void)f;
    return any_reply(out);
}

int format_param(char *out, const char *name, float value)
{
    __CPROVER_assert(name_ok(name), "a K reply names a valid parameter");
    __CPROVER_assert(within(value, 6000.0f), "a K reply carries a bounded parameter");
    return any_reply(out);
}

int format_diag(char *out, const float t[2], const float s[2], const float p[2])
{
    (void)t, (void)s, (void)p;
    return any_reply(out);
}

/* ---- Stand-ins for the parser (proved on its own in parser_step.c) ---- */

void parser_init(parser *p)
{
    p->length = 0;
    p->broken = 0;
}

void parser_line_error(parser *p)
{
    p->broken = 1;
}

int parser_feed(parser *p, uint8_t byte, message *out)
{
    (void)p, (void)byte, (void)out;
    return 0;
}

int parse_message(const char *text, int length, message *out)
{
    (void)text, (void)length, (void)out;
    return 0;
}

/* ---- Any state for which the invariant holds, any message the parser can produce ---- */

static void any_state(app *a)
{
    __CPROVER_havoc_object(a);
    __CPROVER_assume(app_ok(a));
}

static void any_message(message *m)
{
    __CPROVER_havoc_object(m);
    __CPROVER_assume(message_ok(m));
}

#endif
