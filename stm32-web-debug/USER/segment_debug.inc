/* Segment scheduler: debug build only. See segment_defaults.h for flash defaults. */
typedef struct { uint8_t type; int16_t value; uint16_t speed; uint8_t accel; } WebActionSegment;
static WebActionSegment web_segments[WEB_SEGMENT_MAX] = WEB_SEGMENT_DEFAULTS;
static uint8_t web_segment_count = WEB_SEGMENT_DEFAULT_COUNT;
static uint8_t web_segment_index, web_segment_single, web_segment_state;
static uint8_t web_active_axis, web_limit_tripped;
/* Relative encoder tracking assumes both axes are homed to zero before power-up. */
static float web_axis_position[2];
static uint8_t web_axis_position_valid[2] = {1U, 1U};
/* States: 0 idle, 1 running, 2 done, 3 fault, 4 stopped. */
#if WEB_HARD_LIMIT_CONFIGURED
/* Board owner must implement these using the actual, debounced limit GPIOs. */
extern uint8_t WebDebug_ExtensionLimitActive(void);
extern uint8_t WebDebug_LiftLimitActive(void);
#endif
static uint8_t WebDebug_LimitActive(void)
{
#if WEB_HARD_LIMIT_CONFIGURED
    if (web_active_axis == 6U) return WebDebug_ExtensionLimitActive();
    if (web_active_axis == 5U) return WebDebug_LiftLimitActive();
#endif
    return 0U;
}
static uint8_t WebDebug_SegmentAbort(void)
{
    if (WebDebug_LimitActive()) { web_limit_tripped = 1U; web_stop_requested = 1U; }
    return WebDebug_Abort();
}
static void WebDebug_SegmentStatus(void)
{
    (void)snprintf(web_reply, sizeof(web_reply), "SEG,STATE,%u,%u,%u,%u\r\n",
                   web_segment_state, web_segment_index + 1U,
                   web_segment_count, (unsigned)WEB_HARD_LIMIT_CONFIGURED);
    UART5_SendString(web_reply);
}
static uint8_t WebDebug_ValidSegment(const WebActionSegment *s)
{
    switch (s->type) {
    case 1U: case 2U:
        return s->value != 0 && s->value >= -300 && s->value <= 300 &&
               s->speed >= 10U && s->speed <= 150U && s->accel > 0U;
    case 3U: return s->value != 0 && s->value >= -180 && s->value <= 180;
    case 4U: return s->value >= -122 && s->value <= 65 &&
                    s->speed >= 100U && s->speed <= 2000U && s->accel > 0U;
    case 5U: return s->value >= 0 && s->value <= 130 &&
                    s->speed >= 100U && s->speed <= 2000U && s->accel > 0U;
    case 6U: return s->value >= YUANTAI_MIN_DEG && s->value <= YUANTAI_MAX_DEG &&
                    s->speed >= 200U && s->speed <= 3000U;
    case 7U: case 8U: return 1U;
    case 9U: return s->value >= GRIP_MIN_DEG && s->value <= GRIP_MAX_DEG;
    case 10U: return s->value >= 0 && s->value <= 5000;
    default: return 0U;
    }
}
static uint8_t WebDebug_SegmentCommand(char *line)
{
    long index, type, value, speed, accel;
    char extra;
    WebActionSegment s;
    char *end;
    if (strncmp(line, "DBG,SEG,", 8) != 0) return 0U;
    if (strcmp(line + 8, "STATUS") == 0) { WebDebug_SegmentStatus(); return 1U; }
    if (strncmp(line + 8, "COUNT,", 6) == 0) {
        index = strtol(line + 14, &end, 10);
        if (*end || index < 1 || index > WEB_SEGMENT_MAX || web_segment_state == 1U)
            UART5_SendString("ERR,SEG,COUNT\r\n");
        else { web_segment_count = (uint8_t)index;
            (void)snprintf(web_reply,sizeof(web_reply),"OK,SEG,COUNT,%ld\r\n",index);
            UART5_SendString(web_reply); }
        return 1U;
    }
    if (strncmp(line + 8, "SET,", 4) == 0) {
        if (sscanf(line + 12, "%ld,%ld,%ld,%ld,%ld%c",
                   &index,&type,&value,&speed,&accel,&extra) != 5 ||
            index < 1 || index > WEB_SEGMENT_MAX ||
            type < 1 || type > 10 || value < -32768 || value > 32767 ||
            speed < 0 || speed > 65535 || accel < 0 || accel > 255 ||
            web_segment_state == 1U) {
            UART5_SendString("ERR,SEG,SET\r\n"); return 1U;
        }
        s.type=(uint8_t)type; s.value=(int16_t)value;
        s.speed=(uint16_t)speed; s.accel=(uint8_t)accel;
        if (!WebDebug_ValidSegment(&s)) {
            UART5_SendString("ERR,SEG,RANGE\r\n"); return 1U;
        }
        web_segments[index-1] = s;
        (void)snprintf(web_reply,sizeof(web_reply),"OK,SEG,SET,%ld\r\n",index);
        UART5_SendString(web_reply);
        return 1U;
    }
    if (strcmp(line + 8, "START") == 0) {
        if (web_segment_state == 1U) UART5_SendString("ERR,SEG,BUSY\r\n");
        else { web_segment_index=0U; web_segment_single=0U;
            web_segment_state=1U; UART5_SendString("OK,SEG,START\r\n"); }
        return 1U;
    }
    if (strncmp(line + 8, "RUN,", 4) == 0) {
        index = strtol(line + 12, &end, 10);
        if (*end || index < 1 || index > web_segment_count ||
            web_segment_state == 1U) UART5_SendString("ERR,SEG,RUN\r\n");
        else { web_segment_index=(uint8_t)(index-1); web_segment_single=1U;
            web_segment_state=1U;
            (void)snprintf(web_reply,sizeof(web_reply),"OK,SEG,RUN,%ld\r\n",index);
            UART5_SendString(web_reply); }
        return 1U;
    }
    UART5_SendString("ERR,SEG,UNKNOWN\r\n");
    return 1U;
}
/* Issue a position command, sample the motor encoder and update the inferred position
 * even after an interrupted move. A failed read invalidates the axis until reset. */
static uint8_t WebDebug_MoveAxis(uint8_t lift, const WebActionSegment *s)
{
    uint8_t axis = lift ? 5U : 6U, slot = lift ? 1U : 0U;
    int32_t before, now;
    float delta, travelled = 0.0f, pulses_per_mm = lift ? 80.0f : 25.465f;
    float target = (float)s->value;
    uint32_t pulses, started, deadline;
    uint8_t success = 0U;
    if (!web_axis_position_valid[slot]) {
        UART5_SendString("SEG,FAULT,AXIS_UNHOMED\r\n"); return 0U;
    }
    delta = target - web_axis_position[slot];
    if (delta > -0.2f && delta < 0.2f) return 1U;
    if (!Emm_V5_Read_Current_Position(axis, &before, 30U)) {
        web_axis_position_valid[slot] = 0U;
        UART5_SendString("SEG,FAULT,ENCODER\r\n"); return 0U;
    }
    pulses = (uint32_t)((delta > 0.0f ? delta : -delta) * pulses_per_mm);
    if (!pulses) pulses = 1U;
    web_active_axis = axis;
    if (WebDebug_SegmentAbort()) { web_active_axis = 0U; return 0U; }
    Emm_V5_Pos_Control(axis, delta > 0.0f ? 0U : 1U,
                       s->speed, s->accel, pulses, false, false);
    started = MotionClock_Millis();
    deadline = (pulses * 19U / s->speed) + 6000U;
    if (deadline > 30000U) deadline = 30000U;
    while ((uint32_t)(MotionClock_Millis() - started) < deadline) {
        if (WebDebug_SegmentAbort()) break;
        if (!Emm_V5_Read_Current_Position(axis, &now, 30U)) {
            web_axis_position_valid[slot] = 0U; break;
        }
        travelled = (float)(now - before) * 3200.0f / (3600.0f * pulses_per_mm);
        web_axis_position[slot] += travelled;
        before = now;
        if ((lift && (web_axis_position[slot] < -1.0f || web_axis_position[slot] > 131.0f)) ||
            (!lift && (web_axis_position[slot] < -123.0f || web_axis_position[slot] > 66.0f))) {
            web_limit_tripped = 1U; break;
        }
        if ((delta > 0.0f && web_axis_position[slot] >= target - 0.8f) ||
            (delta < 0.0f && web_axis_position[slot] <= target + 0.8f)) {
            success = 1U; break;
        }
        delay_ms1(10U);
    }
    Emm_V5_Stop_Now(axis, false);
    /* Capture the final travel after stopping; never claim a target after a read failure. */
    if (web_axis_position_valid[slot] &&
        Emm_V5_Read_Current_Position(axis, &now, 30U)) {
        web_axis_position[slot] += (float)(now - before) * 3200.0f /
                                   (3600.0f * pulses_per_mm);
    } else web_axis_position_valid[slot] = 0U;
    (void)snprintf(web_reply,sizeof(web_reply),"SEG,AXIS,%u,%ld,%u\r\n",
                   axis,(long)(web_axis_position[slot]*100.0f),web_axis_position_valid[slot]);
    UART5_SendString(web_reply);
    web_active_axis = 0U;
    return success && web_axis_position_valid[slot] && !web_limit_tripped && !web_stop_requested;
}

static void WebDebug_SegmentPoll(void)
{
    WebActionSegment s;
    ChassisMotionConfig config;
    ChassisMotionResult result;
    uint8_t ok=1U, index;
    uint32_t started;
    if (web_segment_state != 1U) return;
    index = web_segment_index;
    if (index >= web_segment_count) { web_segment_state=2U;
        UART5_SendString("SEG,COMPLETE\r\n"); WebDebug_SegmentStatus(); return; }
    if (web_stop_requested) { web_segment_state=4U;
        Chassis_Stop(); UART5_SendString("SEG,STOPPED\r\n");
        WebDebug_SegmentStatus(); web_stop_requested=0U; return; }
    web_limit_tripped=0U;
    s = web_segments[index];
    if (!WebDebug_ValidSegment(&s)) { web_segment_state=3U;
        UART5_SendString("SEG,FAULT,PARAM\r\n"); WebDebug_SegmentStatus(); return; }
    (void)snprintf(web_reply,sizeof(web_reply),"SEG,BEGIN,%u,%u,%d\r\n",
                   index+1U,s.type,s.value); UART5_SendString(web_reply);
    config.speed_rpm=s.speed; config.acceleration=s.accel;
    started=MotionClock_Millis();
    switch(s.type) {
    case 1U: case 2U:
        ok=Chassis_MoveAxisEncoderCancelable(s.type==1U,(float)s.value,
                                               &config,WebDebug_SegmentAbort);
        Chassis_GetLastMotionResult(&result);
        (void)snprintf(web_reply,sizeof(web_reply),"SEG,ENCODER,%u,%ld,%ld,%u\r\n",
                       index+1U,(long)s.value,
                       (long)((s.type==1U ? result.body_y_mm : result.body_x_mm)*100),
                       result.encoder_valid);
        UART5_SendString(web_reply);
        break;
    case 3U: ok=Chassis_TurnRelativeCancelable((float)s.value,
                   &CHASSIS_TURN_DEFAULT,WebDebug_SegmentAbort); break;
    case 4U: case 5U:
        ok=WebDebug_MoveAxis(s.type==5U,&s);
        break;
    case 6U: set_yuantai_Angle((float)s.value,(float)s.speed);
             started=MotionClock_Millis();
             while ((uint32_t)(MotionClock_Millis()-started) < s.speed) {
                 if (WebDebug_SegmentAbort()) { ok=0U; break; }
                 delay_ms1(10U);
             } break;
    case 7U: set_zhuashou_kai(); break;
    case 8U: set_zhuashou_he(); break;
    case 9U: set_zhuashou_Angle((float)s.value,350.0f); break;
    case 10U: started=MotionClock_Millis();
              while ((uint32_t)(MotionClock_Millis()-started) < (uint32_t)s.value) {
                  if (WebDebug_SegmentAbort()) { ok=0U; break; }
                  delay_ms1(10U);
              } break;
    }
    if (web_stop_requested) ok=0U;
    if (ok) {
        (void)snprintf(web_reply,sizeof(web_reply),"SEG,DONE,%u\r\n",index+1U);
        UART5_SendString(web_reply);
        web_segment_index++;
        if (web_segment_single || web_segment_index >= web_segment_count) {
            web_segment_state=2U;
            UART5_SendString("SEG,COMPLETE\r\n");
        }
    } else {
        web_segment_state=(web_stop_requested && !web_limit_tripped) ? 4U : 3U;
        Chassis_Stop();
        if (web_active_axis) Emm_V5_Stop_Now(web_active_axis,false);
        if (web_limit_tripped) UART5_SendString("SEG,FAULT,LIMIT\r\n");
        (void)snprintf(web_reply,sizeof(web_reply),"SEG,%s,%u\r\n",
                       (web_stop_requested && !web_limit_tripped) ? "STOPPED" : "FAULT",index+1U);
        UART5_SendString(web_reply);
    }
    web_stop_requested=0U;
    WebDebug_SegmentStatus();
}
