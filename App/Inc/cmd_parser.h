#ifndef CMD_PARSER_H
#define CMD_PARSER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define CMD_LINE_MAX 32U

typedef enum { CMD_KP, CMD_KI, CMD_KD, CMD_TARGET, CMD_RATE } CmdType_t;

/** value: gain, target (deg, -60..60) or rate (deg/s, 0 = raw step). */
typedef struct { CmdType_t type; float value; } Cmd_t;

/** Line buffer. Zero-initialise; use from one task only. */
typedef struct { char line[CMD_LINE_MAX]; size_t len; bool overflow; } CmdParser_t;

/** Add one byte. True when a newline completes a valid command in *out.
 *  Invalid and over-long lines are discarded. */
bool CmdParser_Feed(CmdParser_t *parser, uint8_t byte, Cmd_t *out);

#endif
