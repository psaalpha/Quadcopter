#include "tuning.h"
#include <string.h>

/* Bounded by the 99-character frame. No heap or locale-dependent parser. */
static int number(const char *s, float *out)
{
    double value = 0, place = 0.1;
    int digits = 0, negative, exp;
    if (*s == '+') ++s;
    while (*s >= '0' && *s <= '9') {
        value = value * 10 + (*s++ - '0');
        digits = 1;
    }
    if (*s == '.') {
        ++s;
        while (*s >= '0' && *s <= '9') {
            value += (*s++ - '0') * place;
            place *= 0.1;
            digits = 1;
        }
    }
    if (!digits) return 0;
    if (*s == 'e' || *s == 'E') {
        ++s;
        negative = *s == '-';
        if (negative || *s == '+') ++s;
        if (*s < '0' || *s > '9') return 0;
        exp = 0;
        while (*s >= '0' && *s <= '9') {
            exp = exp * 10 + (*s++ - '0');
            if (exp > 6) return 0;
        }
        while (exp--) value *= negative ? 0.1 : 10.0;
    }
    if (*s || value > 41) return 0;
    *out = (float)value;
    return value == 0 || *out > 0;
}

static int parse(char *s, GainCommand *cmd)
{
    static const char *const names[4][3] = {
        {"RAKp","PAKp","YAKp"}, {"RKp","PKp","YKp"},
        {"RKi","PKi","YKi"}, {"RKd","PKd","YKd"}
    };
    /* Legacy limits expressed in algorithm units. No scaling at runtime. */
    static const float limits[4][3] = {
        {40,40,40}, {10,40,10}, {10,1,10}, {0.05f,0.05f,5}
    };
    unsigned k, a;
    char *v;
    if (!strncmp(s,"set,",4)) s += 4;
    else if (!strncmp(s,"slider,",7)) s += 7;
    else return -1;
    v = strchr(s, ',');
    if (!v) return -1;
    *v++ = '\0';
    for (k = 0; k < 4; ++k)
        for (a = 0; a < 3; ++a)
            if (!strcmp(s, names[k][a])) {
                if (!number(v, &cmd->value) || cmd->value > limits[k][a]) return -1;
                cmd->kind = (GainKind)k;
                cmd->axis = (uint8_t)a;
                return 1;
            }
    return -1;
}

int gain_feed(GainParser *p, uint8_t byte, GainCommand *cmd)
{
    if (byte == '[') {
        p->collecting = 1;
        p->length = 0;
    } else if (p->collecting) {
        if (byte == ']') {
            p->collecting = 0;
            p->body[p->length] = '\0';
            return parse(p->body, cmd);
        }
        if (byte < 32 || byte > 126 || p->length == sizeof(p->body)-1) {
            p->collecting = 0;
            return -1;
        }
        p->body[p->length++] = (char)byte;
    }
    return 0;
}
