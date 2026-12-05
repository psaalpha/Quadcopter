#ifndef TUNING_H
#define TUNING_H
#include <stdint.h>
typedef enum { ANGLE_P, RATE_P, RATE_I, RATE_D } GainKind;
typedef struct {
    GainKind kind;
    uint8_t axis; /* 0 roll, 1 pitch, 2 yaw */
    float value;
} GainCommand;

typedef struct {
    char body[100];
    uint8_t collecting, length;
} GainParser;

/* -1 malformed frame, 0 incomplete, 1 validated command. */
int gain_feed(GainParser *p, uint8_t byte, GainCommand *cmd);

void bluetooth_create_task(void);
int bluetooth_take_gain(int outer, GainCommand *cmd);
void bluetooth_gain_applied(void);
#endif
