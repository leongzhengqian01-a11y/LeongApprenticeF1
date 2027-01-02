#include "cmd_parser.h"

#include <assert.h>
#include <stdio.h>

static bool feed(CmdParser_t *p, const char *s, Cmd_t *c)
{
    bool got = false;
    while (*s != '\0') got |= CmdParser_Feed(p, (uint8_t)*s++, c);
    return got;
}

int main(void)
{
    CmdParser_t p = {0};
    Cmd_t c;
    assert(feed(&p, "kp 0.5\n", &c) && c.type == CMD_KP && c.value == 0.5f);
    assert(feed(&p, "ki 0.25\n", &c) && c.type == CMD_KI);
    assert(feed(&p, "kd 0\n", &c) && c.type == CMD_KD);
    assert(feed(&p, "rate 0\r\n", &c) && c.type == CMD_RATE);
    assert(!feed(&p, "t -4", &c));                      /* partial */
    assert(feed(&p, "5\n", &c) && c.type == CMD_TARGET && c.value == -45.0f);

    const char *bad[] = {"kp\n", "kp x\n", "kp -1\n", "kp nan\n", "t 90\n",
                         "kp 1 2\n", "zz 1\n",
                         "kp 1111111111111111111111111111111111\n"};
    for (size_t i = 0U; i < sizeof(bad) / sizeof(bad[0]); ++i) {
        assert(!feed(&p, bad[i], &c));
    }
    assert(feed(&p, "kp 1\n", &c));                     /* recovers */
    puts("OK");
    return 0;
}
