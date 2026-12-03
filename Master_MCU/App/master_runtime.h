#ifndef MASTER_RUNTIME_H
#define MASTER_RUNTIME_H

/* Call once after board and application initialization. Owns TIM2 and task startup. */
void master_runtime_start(void);

#endif
