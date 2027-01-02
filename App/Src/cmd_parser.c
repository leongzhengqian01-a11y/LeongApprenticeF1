#include "cmd_parser.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

static bool parse_line(const char *line, Cmd_t *out)
{
    static const struct { const char *name; CmdType_t type; } table[] = {
        {"kp ", CMD_KP}, {"ki ", CMD_KI}, {"kd ", CMD_KD},
        {"t ", CMD_TARGET}, {"rate ", CMD_RATE},
    };

    for (size_t i = 0U; i < sizeof(table) / sizeof(table[0]); ++i) {
        size_t n = strlen(table[i].name);
        if (strncmp(line, table[i].name, n) != 0) {
            continue;
        }
        char *end = NULL;
        float v = strtof(line + n, &end);
        if (end == line + n || *end != '\0' || !isfinite(v)) {
            return false;
        }
        if (table[i].type == CMD_TARGET) {
            if (fabsf(v) > 60.0f) return false;
        } else if (v < 0.0f) {
            return false;
        }
        out->type = table[i].type;
        out->value = v;
        return true;
    }
    return false;
}

bool CmdParser_Feed(CmdParser_t *parser, uint8_t byte, Cmd_t *out)
{
    if (parser == NULL || out == NULL) {
        return false;
    }
    if (byte == '\n' || byte == '\r') {
        bool ok = false;
        if (!parser->overflow && parser->len > 0U) {
            parser->line[parser->len] = '\0';
            ok = parse_line(parser->line, out);
        }
        parser->len = 0U;
        parser->overflow = false;
        return ok;
    }
    if (byte == '\0' || parser->len >= CMD_LINE_MAX - 1U) {
        parser->overflow = true;    /* discard the whole line */
    } else {
        parser->line[parser->len++] = (char)byte;
    }
    return false;
}
