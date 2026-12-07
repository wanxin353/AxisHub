#ifndef BOARD_TOUCH_H
#define BOARD_TOUCH_H

#include <stdbool.h>
#include <stdint.h>

void Touch_Init(uint16_t display_id);
bool Touch_ReadRaw(uint16_t *x, uint16_t *y);
bool Touch_ReadScreen(uint16_t *x, uint16_t *y);
bool Touch_IsPressed(void);

#endif
