/* Proof: ONE received byte (or one line error), from ANY parser state that satisfies
 * parser_ok(), keeps parser_ok(), touches no memory outside the parser, and every message it
 * completes satisfies message_ok() (invariants.h): the speeds are within +-9.99, a parameter
 * name is lower case and ends inside its buffer, a value is a number below 1e9.
 *
 * app_message.c assumes exactly message_ok(), so the two proofs join up: whatever bytes
 * arrive, in any order, of any length, app_poll_uart only ever hands handle() such messages.
 * The 32 bytes of text the parser holds are left free, so this covers every history of bytes
 * that led to this state. */
#include "../params.c"
#include "../protocol.h"
#include "invariants.h"

int nondet_int(void);
uint8_t nondet_u8(void);

int main(void)
{
    parser p;
    __CPROVER_havoc_object(&p);
    __CPROVER_assume(parser_ok(&p));
    message m;
    __CPROVER_havoc_object(&m);

    int ok;
    if (nondet_int()) {
        ok = parser_feed(&p, nondet_u8(), &m);
    } else {
        parser_line_error(&p);
        ok = 0;
    }

    __CPROVER_assert(parser_ok(&p), "the parser stays inside its buffer, whatever arrives");
    __CPROVER_assert(ok == 0 || ok == 1, "a byte completes at most one message");
    if (ok) {
        __CPROVER_assert(message_ok(&m), "every message the parser hands on is well formed");
    }
    REACHED_THE_END();
    return 0;
}
