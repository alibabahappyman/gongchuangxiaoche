/* Route debug mode: original chassis_path(b,a), obstacle planner and presets. */
/* TIM4 counts whole milliseconds. Include the fractional start tick. */
#define WEB_ROUTE_PAUSE_TICKS 1001U
enum { ROUTE_IDLE, ROUTE_SINGLE, ROUTE_FULL, ROUTE_MATCH };
typedef enum {
    ROUTE_WAIT_HELLO, ROUTE_WAIT_BUTTON, ROUTE_WAIT_OBSTACLES,
    ROUTE_RUN_PATH, ROUTE_SETTLE_PATH, ROUTE_WAIT_TASK1, ROUTE_WAIT_TASK2,
    ROUTE_WAIT_POSITION, ROUTE_APPLY_POSITION, ROUTE_SETTLE_POSITION,
    ROUTE_WAIT_BLOCK, ROUTE_PICK_BLOCK
} WebRoutePhase;

static uint8_t web_route_mode, web_route_index, web_route_way;
static WebRoutePhase web_route_phase;
static uint32_t web_route_phase_ms, web_route_retry_ms;
static uint8_t web_route_vision_command;
static uint8_t web_match_pass, web_match_block;
static float web_match_return_x;
enum { CAMERA_READ, CAMERA_WAIT_MOVE, CAMERA_MOVE_READY };
static uint8_t web_camera_command;
static uint8_t web_camera_mode;
static uint8_t web_probe; /* 1 waiting, 2 discard late frames until next explicit request */
static uint32_t web_camera_started;

static uint8_t WebDebug_RouteDigits(const uint8_t *packet, uint8_t count);

uint8_t WebDebug_RouteAbort(void) { return WebDebug_Abort(); }

/* Keep the original motion timing while polling for STOP during route moves. */
uint8_t WebDebug_RouteDelay(uint32_t delay_ms)
{
    uint32_t started=MotionClock_Millis();
    while ((uint32_t)(MotionClock_Millis()-started)<delay_ms) {
        if (WebDebug_RouteAbort()) return 0U;
    }
    return !web_stop_requested;
}
static uint8_t WebDebug_ValidWay(long b,long a)
{
    static const uint8_t ways[8] = {0x0F,0x06,0x0E,0x06,0x06,0x0E,0x06,0x0E};
    if (b<0 || b>7 || a<0 || a>3) return 0U;
    return (ways[b] & (1U<<a)) != 0U;
}
static void WebDebug_RouteStatus(const char *status)
{
    (void)snprintf(web_reply,sizeof(web_reply),"ROUTE,%s,%u,%u,%u\r\n",
                   status,web_route_index,web_route_mode==ROUTE_SINGLE ? 1U : 3U,
                   (unsigned)qitingflag);
    UART5_SendString(web_reply);
}

static void WebDebug_RouteEnd(const char *status)
{
    if (web_route_mode==ROUTE_MATCH) TIM_SetCompare1(TIM3,0);
    WebDebug_RouteStatus(status);
    web_route_mode=ROUTE_IDLE;
    web_stop_requested=0U;
}

static void WebDebug_RouteSend(uint8_t command)
{
    if (web_probe==2U) web_probe=0U;
    sendmessage(command);
    (void)snprintf(web_reply,sizeof(web_reply),"TX,USART1,%02X\r\n",command);
    UART5_SendString(web_reply);
}

static void WebDebug_CameraReport(uint8_t command, const uint8_t *packet)
{
    unsigned int x=0U, y=0U;
    uint8_t i;
    const char *type=command==0x78U ? "DISK" :
                     (command==0x37U || command==0x67U) ? "NUMBER" : "MATERIAL";
    for (i=0U;i<4U;i++) {
        x=x*10U+(unsigned)(packet[i]-'0');
        y=y*10U+(unsigned)(packet[i+4U]-'0');
    }
    (void)snprintf(web_reply,sizeof(web_reply),"CAMERA,%s,%u,%u,%u,%02X\r\n",
                   type,x,y,(unsigned)(packet[8]-'0'),command);
    UART5_SendString(web_reply);
}

static void WebDebug_CameraOffset(uint8_t calibration)
{
    (void)snprintf(web_reply,sizeof(web_reply),
                   "CAMERA_OFFSET,%u,%ld,%ld,%ld,%ld\r\n",
                   (unsigned)calibration,(long)x_origin,(long)y_origin,
                   (long)(direct_x*100.0f),(long)(direct_y*100.0f));
    UART5_SendString(web_reply);
}

static uint8_t WebDebug_CameraPacket(const uint8_t *packet)
{
    return WebDebug_RouteDigits(packet,9U) && memcmp(packet,wrongnumber,9U)!=0;
}

static uint8_t WebDebug_CameraCommand(char *line)
{
    long angle_cmd, duration, command;
    char extra;
    uint8_t move;
    if (strncmp(line,"DBG,CAMERA,",11U)!=0) return 0U;
    move=strncmp(line,"DBG,CAMERA,MOVE,",16U)==0;
    if (strcmp(line,"DBG,CAMERA,CANCEL")==0) {
        if (web_probe==1U) {
            web_camera_command=0U;
            web_probe=2U;
        }
        UART5_SendString("OK,CAMERA,CANCEL\r\n");
        return 1U;
    }
    if (web_route_mode || web_segment_state==1U || web_camera_command || web_stop_requested) {
        UART5_SendString("ERR,CAMERA,BUSY\r\n");
    } else if (strncmp(line,"DBG,CAMERA,PROBE,",17U)==0 && line[17] &&
               !line[18] && strchr("kl1x7234abcmno890gdrt",line[17])) {
        /* Camera switch and process restart have no measurement to await. */
        if (line[17]=='r' || line[17]=='t') {
            WebDebug_RouteSend((uint8_t)line[17]);
            web_probe=2U;
            UART5_SendString("OK,CAMERA,SENT\r\n");
            return 1U;
        }
        web_camera_mode=CAMERA_READ;
        web_probe=1U;
        web_camera_command=(uint8_t)line[17];
        web_camera_started=MotionClock_Millis();
        WebDebug_RouteSend(web_camera_command);
    } else if (sscanf(line,"DBG,CAMERA,PAN,%ld,%ld%c",&angle_cmd,&duration,&extra)==2 &&
               angle_cmd>=YUANTAI_MIN_DEG && angle_cmd<=YUANTAI_MAX_DEG && duration>=200 && duration<=3000) {
        set_yuantai_Angle((float)angle_cmd,(float)duration);
        if (!WebDebug_RouteDelay((uint32_t)duration+20U)) {
            Yuantai_Hold();
            UART5_SendString("ERR,CAMERA,STOPPED\r\n");
        }
        else UART5_SendString("OK,CAMERA,PAN\r\n");
        WebDebug_State();
    } else if ((move || strncmp(line,"DBG,CAMERA,READ,",16U)==0) &&
               sscanf(line+16U,"%ld%c",&command,&extra)==1 &&
               (command==0x78 || command==0x37 || (!move && command==0x67) ||
                (command>=0x32 && command<=0x34) || (command>=0x61 && command<=0x63))) {
        web_camera_command=(uint8_t)command;
        web_camera_mode=move ? CAMERA_WAIT_MOVE : CAMERA_READ;
        web_camera_started=MotionClock_Millis();
        WebDebug_RouteSend(web_camera_command);
    } else UART5_SendString("ERR,CAMERA,PARAM\r\n");
    return 1U;
}

static uint8_t WebDebug_CameraMoveAxis(uint8_t axis_y, float distance)
{
    ChassisMotionResult result;
    uint8_t ok=Chassis_MoveAlignmentAxis(axis_y,distance,WebDebug_Abort);
    Chassis_GetLastMotionResult(&result);
    (void)snprintf(web_reply,sizeof(web_reply),"CAMERA_TRAVEL,%c,%ld,%u\r\n",
                   axis_y?'Y':'X',(long)((axis_y?result.body_y_mm:result.body_x_mm)*100.0f),
                   (unsigned)result.encoder_valid);
    UART5_SendString(web_reply);
    return ok;
}

static void WebDebug_CameraMove(void)
{
    /* Same axis mapping as car_move_distance: camera X -> chassis Y. */
    const float x=direct_y, y=direct_x;
    uint8_t ok=1U;

    if (web_stop_requested) return;
    (void)snprintf(web_reply,sizeof(web_reply),"CAMERA_MOVE,%ld,%ld\r\n",
                   (long)(x*100.0f),(long)(y*100.0f));
    UART5_SendString(web_reply);
    if (x < -300.0f || x > 300.0f || y < -300.0f || y > 300.0f) {
        UART5_SendString("ERR,CAMERA,RANGE\r\n");
    } else {
        uint8_t needs_x=x < -CHASSIS_ALIGNMENT_TOLERANCE_MM || x > CHASSIS_ALIGNMENT_TOLERANCE_MM;
        uint8_t needs_y=y < -CHASSIS_ALIGNMENT_TOLERANCE_MM || y > CHASSIS_ALIGNMENT_TOLERANCE_MM;
        if (needs_y && !web_stop_requested) ok=WebDebug_CameraMoveAxis(1U,y);
        if (ok && needs_x && !web_stop_requested) ok=WebDebug_CameraMoveAxis(0U,x);
        if (web_stop_requested) UART5_SendString("ERR,CAMERA,STOPPED\r\n");
        else if (!needs_x && !needs_y) UART5_SendString("OK,CAMERA,ALIGNED\r\n");
        else UART5_SendString(ok ? "OK,CAMERA,MOVE\r\n" : "ERR,CAMERA,MOTION\r\n");
    }
    web_camera_command=0U;
    WebDebug_State();
}

static void WebDebug_RouteRequest(WebRoutePhase phase, uint8_t command, const char *status)
{
    web_route_phase=phase;
    web_route_phase_ms=MotionClock_Millis();
    web_route_retry_ms=web_route_phase_ms;
    web_route_vision_command=command;
    WebDebug_RouteSend(command);
    WebDebug_RouteStatus(status);
}
static void WebDebug_ArmFeedback(void)
{
    int32_t lift=0, push=0;
    uint8_t lift_ok=Emm_V5_Read_Current_Position(5U,&lift,30U);
    uint8_t push_ok=Emm_V5_Read_Current_Position(6U,&push,30U);
    (void)snprintf(web_reply,sizeof(web_reply),"ARM,ENCODER,5,%ld,%u,6,%ld,%u\r\n",
                   (long)lift,lift_ok,(long)push,push_ok);
    UART5_SendString(web_reply);
}
static uint8_t WebDebug_RouteCommand(char *line)
{
    long b,a,mode,number,reference;
    char extra;
    if (strncmp(line,"DBG,ROUTE,",10)==0) {
        if (web_route_mode || web_segment_state==1U || web_camera_command || web_stop_requested) {
            UART5_SendString("ERR,ROUTE,BUSY\r\n"); return 1U;
        }
        if (sscanf(line,"DBG,ROUTE,ONE,%ld,%ld,%ld%c",&b,&a,&mode,&extra)==3 &&
            WebDebug_ValidWay(b,a) && (mode==1 || mode==2)) {
            qitingflag=(uint8_t)mode;
            web_route_index=(uint8_t)b; web_route_way=(uint8_t)a;
            web_route_mode=ROUTE_SINGLE; web_route_phase=ROUTE_RUN_PATH;
            UART5_SendString("OK,ROUTE,ONE\r\n"); return 1U;
        }
        if (sscanf(line,"DBG,ROUTE,ONE,%ld,%ld%c",&b,&a,&extra)==2 &&
            WebDebug_ValidWay(b,a)) {
            web_route_index=(uint8_t)b; web_route_way=(uint8_t)a;
            web_route_mode=ROUTE_SINGLE; web_route_phase=ROUTE_RUN_PATH;
            UART5_SendString("OK,ROUTE,ONE\r\n"); return 1U;
        }
        if (strcmp(line,"DBG,ROUTE,FULL")==0 || strcmp(line,"DBG,ROUTE,MATCH")==0) {
            web_route_index=0U;
            web_route_mode=strcmp(line,"DBG,ROUTE,MATCH")==0 ? ROUTE_MATCH : ROUTE_FULL;
            UART5_SendString(web_route_mode==ROUTE_MATCH ? "OK,ROUTE,MATCH\r\n" : "OK,ROUTE,FULL\r\n");
            WebDebug_RouteRequest(ROUTE_WAIT_HELLO,0x72U,"WAIT_VISION_HELLO");
            return 1U;
        }
        UART5_SendString("ERR,ROUTE,PARAM\r\n"); return 1U;
    }
    if (strncmp(line,"DBG,ARM,",8)==0) {
        if (web_route_mode || web_segment_state==1U || web_camera_command || web_stop_requested) {
            UART5_SendString("ERR,ARM,BUSY\r\n"); return 1U;
        }
        if (strncmp(line,"DBG,ARM,PLATFORM,",17U)==0) {
            const char position=line[17];
            if (position<'1' || position>'3' || line[18]!='\0') {
                UART5_SendString("ERR,ARM,PLATFORM_RANGE\r\n");
                return 1U;
            }
            set_wukuaipingtai_weizhi(position-'0');
            if (!WebDebug_RouteDelay(320U)) {
                Wukuaipingtai_Hold();
                UART5_SendString("ERR,ARM,PLATFORM_STOPPED\r\n");
            } else {
                (void)snprintf(web_reply,sizeof(web_reply),"OK,ARM,DONE,PLATFORM,%c\r\n",position);
                UART5_SendString(web_reply);
            }
            return 1U;
        }
        if (sscanf(line,"DBG,ARM,MOVEALL,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld%c",
                   &b,&a,&mode,&number,&reference,&web_arm_speed,&web_arm_accel,&web_arm_yaw,&extra)==8) {
            /* Validate before casting to the 8-bit motor acceleration fields. */
            if (b < -122 || b > 65 || a < 100 || a > 2000 || mode < 1 || mode > 255 ||
                number < 0 || number > 130 || reference < 100 || reference > 2000 ||
                web_arm_speed < 1 || web_arm_speed > 255 ||
                web_arm_accel < YUANTAI_MIN_DEG || web_arm_accel > YUANTAI_MAX_DEG || web_arm_yaw < 200 || web_arm_yaw > 3000) {
                UART5_SendString("ERR,ARM,RANGE\r\n"); return 1U;
            }
            UART5_SendString("OK,ARM,BEGIN,MOVEALL\r\n");
            move_all((float)b,(uint16_t)a,(uint8_t)mode,(float)number,
                     (uint16_t)reference,(uint8_t)web_arm_speed,
                     (float)web_arm_accel,(float)web_arm_yaw);
            WebDebug_ArmFeedback();
            UART5_SendString(web_stop_requested ? "ERR,ARM,STOP_DELAYED\r\n" : "OK,ARM,DONE,MOVEALL\r\n"); return 1U;
        }
        if (sscanf(line,"DBG,ARM,FANGZHI,%ld,%ld,%ld%c",&b,&a,&mode,&extra)==3 &&
            b>=1 && b<=3 && a>=1 && a<=3 && mode>=1 && mode<=3) {
            UART5_SendString("OK,ARM,BEGIN,FANGZHI\r\n");
            fangzhi((uint8_t)b,(uint8_t)a,(int)mode);
            WebDebug_ArmFeedback();
            UART5_SendString(web_stop_requested ? "ERR,ARM,STOP_DELAYED\r\n" : "OK,ARM,DONE,FANGZHI\r\n"); return 1U;
        }
        if (sscanf(line,"DBG,ARM,NA,%ld,%ld%c",&b,&a,&extra)==2 &&
            b>=1 && b<=3 && a>=1 && a<=3) {
            UART5_SendString("OK,ARM,BEGIN,NA\r\n"); na((uint8_t)b,(uint8_t)a);
            WebDebug_ArmFeedback();
            UART5_SendString(web_stop_requested ? "ERR,ARM,STOP_DELAYED\r\n" : "OK,ARM,DONE,NA\r\n"); return 1U;
        }
        if (sscanf(line,"DBG,ARM,MADUO,%ld,%ld%c",&b,&a,&extra)==2 &&
            b>=1 && b<=3 && a>=1 && a<=3) {
            UART5_SendString("OK,ARM,BEGIN,MADUO\r\n"); maduo((uint8_t)b,(uint8_t)a);
            WebDebug_ArmFeedback();
            UART5_SendString(web_stop_requested ? "ERR,ARM,STOP_DELAYED\r\n" : "OK,ARM,DONE,MADUO\r\n"); return 1U;
        }
        UART5_SendString("ERR,ARM,PARAM\r\n"); return 1U;
    }
    return 0U;
}
static uint8_t WebDebug_RoutePlan(const uint8_t *packet)
{
    int ids[4], count, i, pos;

    if (packet[0]<'0' || packet[0]>'4') return 0U;
    count=packet[0]-'0';
    for (i=0;i<count;i++) {
        pos=1+2*i;
        if (packet[pos]<'0' || packet[pos]>'9' ||
            packet[pos+1]<'0' || packet[pos+1]>'9') return 0U;
        ids[i]=(packet[pos]-'0')*10+packet[pos+1]-'0';
        if (ids[i]>24) return 0U;
    }
    pos=snprintf(web_reply,sizeof(web_reply),"ROUTE,OBSTACLES,%d",count);
    for (i=0;i<count;i++)
        pos+=snprintf(web_reply+pos,sizeof(web_reply)-(unsigned)pos,",%d",ids[i]);
    (void)snprintf(web_reply+pos,sizeof(web_reply)-(unsigned)pos,"\r\n");
    UART5_SendString(web_reply);
    if (route_planning_set_obstacles(ids,count)!=0 || pathway_select_plan(select_way)!=0)
        return 0U;

    (void)snprintf(web_reply,sizeof(web_reply),"ROUTE,WAYS,%u,%u,%u,%u,%u,%u,%u,%u\r\n",
                   select_way[0],select_way[1],select_way[2],select_way[3],
                   select_way[4],select_way[5],select_way[6],select_way[7]);
    UART5_SendString(web_reply);
    return 1U;
}

static uint8_t WebDebug_RouteDigits(const uint8_t *packet, uint8_t count)
{
    uint8_t i;
    for (i=0U;i<count;i++) {
        if (packet[i]<'0' || packet[i]>'9') return 0U;
    }
    return 1U;
}

static void WebDebug_RouteShowTasks(void)
{
    (void)snprintf(tjcstr,sizeof(tjcstr),"t0.txt=\"%d%d%d+%d%d%d\"",
                   task[0],task[1],task[2],task[3],task[4],task[5]);
    HMISends(tjcstr);
    HMISendb(0xff);
    (void)snprintf(tjcstr,sizeof(tjcstr),"t1.txt=\"%d%d%d+%d%d%d\"",
                   task1[0],task1[1],task1[2],task1[3],task1[4],task1[5]);
    HMISends(tjcstr);
    HMISendb(0xff);
}

static void WebDebug_FinishRoutePath(void);

static uint8_t WebDebug_RouteVision(const uint8_t *packet)
{
    uint8_t i;
    int *bank;

    if (web_probe==2U && !web_route_mode && !web_camera_command) return 1U;
    if (web_probe==1U && web_camera_command) {
        web_camera_command=0U;
        web_probe=2U;
        UART5_SendString("OK,CAMERA,PROBE\r\n");
        return 1U;
    }
    if (web_camera_command) {
        const uint8_t command=web_camera_command;
        if (web_stop_requested || web_camera_mode==CAMERA_MOVE_READY ||
            (uint32_t)(MotionClock_Millis()-web_camera_started)>=RX_TIMEOUT_MS)
            return 1U;
        if (web_camera_mode==CAMERA_READ) {
            if (WebDebug_CameraPacket(packet)) {
                WebDebug_CameraReport(command,packet);
                web_camera_command=0U;
                UART5_SendString("OK,CAMERA,READ\r\n");
            }
        } else if (memcmp(packet,wrongnumber,9U)==0) {
            web_camera_command=0U;
            UART5_SendString("ERR,CAMERA,NO_TARGET\r\n");
        } else if (WebDebug_CameraPacket(packet) && memcmp(packet,woshou,9U)!=0 &&
                   memcmp(packet,wrongnumber,8U)!=0 &&
                   (command==0x78U ? packet[8]=='0' : packet[8]>='1' && packet[8]<='6')) {
            /* Never convert coordinates outside the calibrated 640 x 480 frame to motion. */
            if (memcmp(packet,"0640",4U)>=0 || memcmp(packet+4,"0480",4U)>=0 ||
                (command==0x37U && packet[8]!='2')) {
                web_camera_command=0U;
                UART5_SendString("ERR,CAMERA,INVALID_TARGET\r\n");
                return 1U;
            }
            WebDebug_CameraReport(command,packet);
            if (command==0x37U) DecodeNumberPosition(packet,0x01U);
            else DecodeMaterialPosition(packet,command==0x78U ? 0x01U : 0x02U);
            web_camera_mode=CAMERA_MOVE_READY;
        }
        return 1U;
    }
    if (!web_route_mode) return 0U;
    if (web_stop_requested) return 1U;

    switch (web_route_phase) {
    case ROUTE_WAIT_HELLO:
        if (memcmp(packet,woshou,9U)==0) {
            web_route_phase=ROUTE_WAIT_BUTTON;
            web_route_phase_ms=MotionClock_Millis();
            WebDebug_RouteStatus("WAIT_BUTTON");
        }
        break;
    case ROUTE_WAIT_OBSTACLES:
        if (memcmp(packet,wrongnumber1,9U)==0) {
            web_route_retry_ms=MotionClock_Millis();
            WebDebug_RouteSend(web_route_vision_command);
        } else if (WebDebug_RoutePlan(packet)) {
            web_route_phase=ROUTE_RUN_PATH;
            WebDebug_RouteStatus("READY");
        } else WebDebug_RouteEnd("FAULT_PLAN");
        break;
    case ROUTE_WAIT_TASK1:
    case ROUTE_WAIT_TASK2:
        if (!WebDebug_RouteDigits(packet,6U) || memcmp(packet,wrongnumber,6U)==0) {
            web_route_retry_ms=MotionClock_Millis();
            WebDebug_RouteSend(web_route_vision_command);
            break;
        }
        if (web_route_mode==ROUTE_MATCH) {
            unsigned int source=0U, destination=0U;
            for (i=0U;i<3U;i++) {
                if (packet[i]<'1' || packet[i]>'3' || packet[i+3U]<'1' || packet[i+3U]>'3') break;
                source|=1U<<(packet[i]-'1');
                destination|=1U<<(packet[i+3U]-'1');
            }
            if (i!=3U || source!=7U || destination!=7U) {
                WebDebug_RouteEnd("FAULT_TASK");
                break;
            }
        }
        bank=web_route_phase==ROUTE_WAIT_TASK1 ? task : task1;
        for (i=0U;i<6U;i++) bank[i]=packet[i]-'0';
        if (web_route_phase==ROUTE_WAIT_TASK1) {
            WebDebug_RouteRequest(ROUTE_WAIT_TASK2,0x31U,"WAIT_TASK2");
        } else {
            web_manual_task=0U;
            web_task_bank=0U;
            WebDebug_RouteShowTasks();
            WebDebug_FinishRoutePath();
        }
        break;
    case ROUTE_WAIT_POSITION:
    case ROUTE_WAIT_BLOCK:
        if (!WebDebug_CameraPacket(packet) ||
            (web_route_phase==ROUTE_WAIT_BLOCK && (packet[8]<'1' || packet[8]>'3'))) {
            web_route_retry_ms=MotionClock_Millis();
            WebDebug_RouteSend(web_route_vision_command);
            break;
        }
        WebDebug_CameraReport(web_route_vision_command,packet);
        wukuaiplace=packet[8]-'0';
        if (web_route_phase==ROUTE_WAIT_BLOCK) {
            web_route_phase=ROUTE_PICK_BLOCK;
            break;
        }
        if (web_route_vision_command==0x78U) {
            DecodeMaterialPosition(packet,0x01U);
            WebDebug_CameraOffset(1U);
        } else {
            uint8_t calibration=web_route_mode==ROUTE_MATCH ? web_match_pass : 0x01U;
            DecodeNumberPosition(packet,calibration);
            WebDebug_CameraOffset(calibration);
        }
        web_route_phase=ROUTE_APPLY_POSITION;
        break;
    default:
        break;
    }
    return 1U;
}

static void WebDebug_FinishRoutePath(void)
{
    WebDebug_RouteStatus("DONE");
    if (web_route_mode==ROUTE_SINGLE || web_route_index==7U)
        WebDebug_RouteEnd("COMPLETE");
    else {
        ++web_route_index;
        web_route_phase=ROUTE_RUN_PATH;
    }
}

static void WebDebug_MatchRequestPosition(void)
{
    uint8_t command=web_route_index==1U || web_route_index==4U ? 0x78U :
                    web_route_index==6U ? 0x67U : 0x37U;
    WebDebug_RouteRequest(ROUTE_WAIT_POSITION,command,"WAIT_POSITION");
}

static void WebDebug_MatchRequestBlock(void)
{
    uint8_t base=web_route_index==1U ? 0x32U : 0x61U;
    WebDebug_RouteRequest(ROUTE_WAIT_BLOCK,base+web_match_block,"WAIT_MATERIAL");
}

static void WebDebug_MatchStation(void)
{
    const int *bank=web_route_index>=5U ? task1 : task;
    uint8_t slot, color, order;

    if (web_route_index==6U) {
        WebDebug_RouteStatus("STACK_MATERIAL");
        for (slot=0U;slot<3U && !web_stop_requested;slot++) {
            color=(uint8_t)task1[slot];
            for (order=0U;order<3U;order++) {
                if (task[order]==color) {
                    maduo((uint8_t)task[order+3U],slot+1U);
                    break;
                }
            }
        }
    } else {
        WebDebug_RouteStatus("PLACE_MATERIAL");
        if (web_route_index==2U || web_route_index==5U) p=bank[3];
        for (slot=0U;slot<3U && !web_stop_requested;slot++)
            fangzhi((uint8_t)bank[slot+3U],slot+1U,p);
        if ((web_route_index==2U || web_route_index==5U) && !web_stop_requested) {
            WebDebug_RouteStatus("RETRIEVE_MATERIAL");
            for (slot=0U;slot<3U && !web_stop_requested;slot++)
                na((uint8_t)bank[slot+3U],slot+1U);
        }
    }
    TIM_SetCompare1(TIM3,0);
    if (web_stop_requested) return;
    if (web_route_index==2U) {
        set_wukuaipingtai_weizhi(0x01);
        set_zhuashou_kai();
        move_all2(-76.0f,250U,0.0f,113.0f);
    } else if (web_route_index==3U || web_route_index==5U) {
        move_all2(-118.0f,250U,0.0f,266.0f);
    }
    if (!web_stop_requested) WebDebug_FinishRoutePath();
}

static void WebDebug_RoutePoll(void)
{
    uint32_t now;
    uint8_t zone, way;

    if (!web_route_mode) {
        if (!web_camera_command) return;
        if (web_camera_mode==CAMERA_MOVE_READY) {
            WebDebug_CameraMove();
        } else if ((uint32_t)(MotionClock_Millis()-web_camera_started)>=RX_TIMEOUT_MS) {
            web_camera_command=0U;
            if (web_probe) web_probe=2U;
            UART5_SendString("ERR,CAMERA,TIMEOUT\r\n");
        }
        return;
    }
    if (web_stop_requested) {
        Yuantai_Hold();
        Chassis_Stop();
        Emm_V5_Stop_Now(5U,false);
        Emm_V5_Stop_Now(6U,false);
        WebDebug_RouteEnd("STOPPED");
        return;
    }

    now=MotionClock_Millis();
    switch (web_route_phase) {
    case ROUTE_WAIT_HELLO:
    case ROUTE_WAIT_OBSTACLES:
    case ROUTE_WAIT_TASK1:
    case ROUTE_WAIT_TASK2:
    case ROUTE_WAIT_POSITION:
    case ROUTE_WAIT_BLOCK:
        if ((uint32_t)(now-web_route_phase_ms)>=2U*RX_TIMEOUT_MS) {
            WebDebug_RouteEnd("FAULT_TIMEOUT");
        } else if ((uint32_t)(now-web_route_retry_ms)>=RX_TIMEOUT_MS) {
            web_route_retry_ms=now;
            WebDebug_RouteSend(web_route_vision_command);
        } else if (web_route_phase==ROUTE_WAIT_HELLO) {
            static uint32_t last_led_ms;
            if ((uint32_t)(now-last_led_ms)>=200U) {
                last_led_ms=now;
                LED_Toggle2();
            }
        }
        return;
    case ROUTE_WAIT_BUTTON:
        zone=Swith_GetStartArea();
        if (zone!=1U && zone!=2U) return;
        qitingflag=zone;
        (void)snprintf(web_reply,sizeof(web_reply),"ROUTE,ZONE,%u\r\n",(unsigned)zone);
        UART5_SendString(web_reply);
        route_planning_init();
        WebDebug_RouteStatus("CAMERA_ALIGN");
        move_all(0.0f,1000U,220U,0.0f,2000U,220U,zone==1U ? 94.0f : -8.0f,13.0f);
        if (!web_stop_requested)
            WebDebug_RouteRequest(ROUTE_WAIT_OBSTACLES,zone==1U ? 0x6BU : 0x6CU,"WAIT_OBSTACLE");
        return;
    case ROUTE_RUN_PATH:
        way=web_route_mode==ROUTE_SINGLE ? web_route_way : select_way[web_route_index];
        if (!WebDebug_ValidWay(web_route_index,way)) {
            WebDebug_RouteEnd("FAULT_WAY");
            return;
        }
        if (web_route_index==1U) {
            set_zhuashou_kai();
            move_all2(-118.0f,250U,0.0f,266.0f);
        } else if (web_route_index==7U) {
            move_all2(0.0f,250U,0.0f,web_route_mode==ROUTE_MATCH ? 49.0f : 49.5f);
        }
        if (web_stop_requested) return;
        WebDebug_RouteStatus("BEGIN");
        if (!chassis_path(web_route_index,way) || web_stop_requested) {
            if (web_stop_requested) return;
            Emm_V5_Stop_Now(5U,false);
            Emm_V5_Stop_Now(6U,false);
            WebDebug_RouteEnd("FAULT_PATH");
            return;
        }
        web_route_phase_ms=MotionClock_Millis();
        web_route_phase=ROUTE_SETTLE_PATH;
        WebDebug_RouteStatus("SETTLE_PATH");
        return;
    case ROUTE_SETTLE_PATH:
        if ((uint32_t)(now-web_route_phase_ms)<WEB_ROUTE_PAUSE_TICKS) return;
        if (web_route_index==7U) {
            WebDebug_FinishRoutePath();
        } else if (web_route_index==0U) {
            WebDebug_RouteRequest(ROUTE_WAIT_TASK1,0x31U,"WAIT_TASK1");
        } else if (web_route_mode==ROUTE_MATCH) {
            web_match_pass=1U;
            if (web_route_index==2U || web_route_index==3U || web_route_index==5U) {
                WebDebug_RouteStatus("CAMERA_ALIGN");
                move_all(-76.0f,1000U,220U,14.0f,2000U,240U,113.0f,13.0f);
                if (web_stop_requested) return;
                set_zhuashou_he();
                move_all(-76.0f,1000U,220U,0.0f,2000U,240U,113.0f,13.0f);
                if (web_stop_requested) return;
                move_all(-118.0f,1000U,220U,0.0f,2000U,240U,266.0f,13.0f);
                if (web_stop_requested) return;
            }
            if (web_route_index!=6U) TIM_SetCompare1(TIM3,300);
            WebDebug_MatchRequestPosition();
        } else {
            WebDebug_RouteRequest(ROUTE_WAIT_POSITION,
                                  (web_route_index==1U || web_route_index==4U) ? 0x78U : 0x37U,
                                  "WAIT_POSITION");
        }
        return;
    case ROUTE_APPLY_POSITION:
        WebDebug_RouteStatus("APPLY_POSITION");
        if (web_route_mode==ROUTE_MATCH && web_route_index==4U) set_zhuashou_kai();
        car_move_distance(direct_x,direct_y,100,80);
        if (web_stop_requested) return;
        web_route_phase_ms=MotionClock_Millis();
        web_route_phase=ROUTE_SETTLE_POSITION;
        WebDebug_RouteStatus("SETTLE_POSITION");
        return;
    case ROUTE_SETTLE_POSITION:
        if ((uint32_t)(now-web_route_phase_ms)<WEB_ROUTE_PAUSE_TICKS) return;
        if (web_route_mode==ROUTE_MATCH) {
            if (web_route_index==1U || web_route_index==4U) {
                web_match_return_x=xback;
                if (web_route_index==1U) set_zhuashou_kai();
                web_match_block=0U;
                WebDebug_MatchRequestBlock();
            } else if (web_match_pass==1U) {
                web_match_pass=2U;
                WebDebug_MatchRequestPosition();
            } else WebDebug_MatchStation();
            return;
        }
        if (web_route_index==1U || web_route_index==4U) {
            WebDebug_RouteStatus("RETURN_X");
            car_move_distance(-direct_x,0,100,80);
        }
        if (web_stop_requested) return;
        if (!web_stop_requested) WebDebug_FinishRoutePath();
        return;
    case ROUTE_PICK_BLOCK:
        WebDebug_RouteStatus("PICK_MATERIAL");
        set_wukuaipingtai_weizhi(web_match_block+1U);
        if (web_stop_requested) return;
        yuanpan(wukuaiplace);
        if (web_stop_requested) return;
        if (++web_match_block<3U) {
            WebDebug_MatchRequestBlock();
            return;
        }
        TIM_SetCompare1(TIM3,0);
        if (web_route_index==1U) set_wukuaipingtai_weizhi(0x01);
        WebDebug_RouteStatus("RETURN_X");
        car_move_distance(-web_match_return_x,0,100,80);
        if (web_stop_requested) return;
        if (web_route_index==4U) set_wukuaipingtai_weizhi(0x01);
        move_all2(-76.0f,250U,0.0f,113.0f);
        if (!web_stop_requested) WebDebug_FinishRoutePath();
        return;
    }
}
