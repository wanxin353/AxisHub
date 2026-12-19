#pragma once
#include <stdbool.h>
#include "driver/i2c_master.h"
typedef struct {
    int state, samples, seconds_left, action, axis, angle, result;
    unsigned proposal;
    bool authorized;
} ai_view_t;
enum { AI_IDLE, AI_RECORDING, AI_READY, AI_ERROR };
enum { AI_MOVE = 1, AI_ENABLE, AI_DISABLE, AI_ZERO, AI_STOP };
enum { AI_SUBMITTED = 1, AI_CANCELED, AI_NO_FEEDBACK, AI_EXPIRED, AI_BUSY };
enum { AI_RATE = 16000 };
typedef enum { CUE_MUTE, CUE_ENTER, CUE_BACK, CUE_PICK } ui_cue_t;
bool ai_sound_ready(void);
void ai_play_cue(ui_cue_t cue);
void ai_init(i2c_master_bus_handle_t bus);
void ai_enter(void);
void ai_leave(void);
void ai_record(void);
void ai_accept(unsigned proposal, bool accept);
ai_view_t ai_view(void);
