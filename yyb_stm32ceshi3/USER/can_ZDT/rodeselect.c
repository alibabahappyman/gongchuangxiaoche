#include "stm32f4xx.h"
#include "rodeselect.h"

chassis_PathPoint *route; // 当前选中的动作数组
int route_len; // 动作数量
int timeall; // 当前路线总时长


/* 启停区由原有按键流程写入 qitingflag；选路和执行共用该值。 */
chassis_PathPoint path0way0[] = {{0,0,180,1500,0,PID_TURN1}};

/* 启停区1及两区共用的中间任务动作。 */
chassis_PathPoint path0way1_m1[] = { {-100,0,0,120,100,PID_STRAIGHT},
                                 {0,-150,0,1160,100,PID_STRAIGHT} };

chassis_PathPoint path0way2_m1[] = {{0,-150,0,80,100,PID_STRAIGHT},
                                {-150,0,0,1085,80,PID_STRAIGHT},
                                {0,-150,0,1170,50,PID_STRAIGHT},
                                {120,0,0,1500,100,PID_STRAIGHT}};

chassis_PathPoint path0way3_m1[]={{0,-150,0,80,100,PID_STRAIGHT},
                                {-150,0,0,2100,80,PID_STRAIGHT},
                                {0,-150,0,1180,50,PID_STRAIGHT},
                                {120,0,0,2000,100,PID_STRAIGHT}};

chassis_PathPoint path1way1_m1[] = {{0,150,0,990,100,PID_STRAIGHT},
                                 {-40,0,90,900,100,PID_TURN},
                                 {-150,0,90,345,100,PID_STRAIGHT}};

chassis_PathPoint path1way2_m1[] = { {-150,0,0,900,100,PID_STRAIGHT },
                                 {0,40,90,900,10,PID_TURN},
                                 {0,150,90,445,100,PID_STRAIGHT} };

chassis_PathPoint path2way1_m1[] = {{0,-170,90,2040,100,PID_STRAIGHT},
                                    {0,0,90,0,800,PID_STRAIGHT},     	
																		{0,0,270,1200,100,PID_TURN1}};

chassis_PathPoint path2way2_m1[] = {{150,0,90,860,50,PID_STRAIGHT},
                                {0,-167,90,2120,200,PID_STRAIGHT},
																{0,-10,90,10,10,PID_STRAIGHT},
                                {-150,0,90,1005,100,PID_STRAIGHT},
																{0,0,90,30,10,PID_STRAIGHT},
                                {0,0,270,1000,100,PID_TURN1}	};

chassis_PathPoint path2way3_m1[] = {{-150,0,90,800,50,PID_STRAIGHT},
                                {0,-167,90,2120,200,PID_STRAIGHT},
																{0,-10,90,10,10,PID_STRAIGHT},
                                {150,0,90,990,100,PID_STRAIGHT},
																{0,0,90,30,10,PID_STRAIGHT},
																{0,0,270,1000,100,PID_TURN1}};

chassis_PathPoint path3way1_m1[] = {{0,150,270,900,100,PID_STRAIGHT}, 
                               {-40,0,180,900,100,PID_TURN},
                                {-150,0,180,400,100,PID_STRAIGHT}};

chassis_PathPoint path3way2_m1[] = {{-150,0,270,930,50,PID_STRAIGHT},
                               {0,40,180,900,10,PID_TURN},
                                {0,140,180,480,100,PID_STRAIGHT}};

chassis_PathPoint path4way1_m1[] = {{150,0,180,895,100,PID_STRAIGHT}, 
                                   {0,40,90,900,100,PID_TURN},
                                   {0,150,90,520,100,PID_STRAIGHT}};

chassis_PathPoint path4way2_m1[] = {{0,150,180,980,100,PID_STRAIGHT},
                                 {40,0,90,900,50,PID_TURN},
                                 {140,0,90,375,100,PID_STRAIGHT}};

chassis_PathPoint path5way1_m1[] = {{0,-170,90,2040,100,PID_STRAIGHT},
                                    {0,0,90,0,800,PID_STRAIGHT},     	
																		{0,0,270,1200,100,PID_TURN1}};

chassis_PathPoint path5way2_m1[] = {{150,0,90,860,50,PID_STRAIGHT},
                                {0,-167,90,2120,200,PID_STRAIGHT},
																{0,-10,90,10,10,PID_STRAIGHT},
                                {-150,0,90,1005,100,PID_STRAIGHT},
																{0,0,90,30,10,PID_STRAIGHT},
                                {0,0,270,1000,100,PID_TURN1}	};

chassis_PathPoint path5way3_m1[] = {{-150,0,90,800,50,PID_STRAIGHT},
                                {0,-167,90,2120,200,PID_STRAIGHT},
																{0,-10,90,10,10,PID_STRAIGHT},
                                {150,0,90,990,100,PID_STRAIGHT},
																{0,0,90,30,10,PID_STRAIGHT},
																{0,0,270,1000,100,PID_TURN1}};

chassis_PathPoint path6way1_m1[] = {{0,150,270,900,100,PID_STRAIGHT}, 
                               {-40,0,180,900,100,PID_TURN},
                                {-150,0,180,400,100,PID_STRAIGHT}};

chassis_PathPoint path6way2_m1[] = {{-150,0,270,925,50,PID_STRAIGHT},
                                {0,40,180,900,10,PID_TURN},
                                {0,140,180,480,100,PID_STRAIGHT}};

chassis_PathPoint path7way1_m1[] = {{150,0,180,2200,100,PID_STRAIGHT},
                                {0,150,180,1400,100,PID_STRAIGHT}};

chassis_PathPoint path7way2_m1[] = {{150,0,180,930,200,PID_STRAIGHT},
                                   {15,0,180,20,10,PID_STRAIGHT},
                               {0,150,180,1030,100,PID_STRAIGHT},
                               {150,0,180,1330,100,PID_STRAIGHT},
                                {0,12,270,1000,100,PID_TURN}};                

chassis_PathPoint path7way3_m1[] = {{0,150,180,955,200,PID_STRAIGHT},
                                   {0,10,180,10,10,PID_STRAIGHT},
                                   {150,0,180,2420,100,PID_STRAIGHT},
                                   {0,12,270,1000,100,PID_TURN} };

/* 启停区2的出发和返程动作；中间任务复用区1。 */
chassis_PathPoint path0way1_m2[] = { {-100,0,0,134,100,PID_STRAIGHT},
                                 {0,150,0,1165,100,PID_STRAIGHT} };
chassis_PathPoint path0way2_m2[] = {{0,150,0,80,100,PID_STRAIGHT},
                                {-150,0,0,1085,80,PID_STRAIGHT},
                                {0,150,0,1170,50,PID_STRAIGHT},
                                {120,0,0,1500,100,PID_STRAIGHT}};

chassis_PathPoint path7way1_m2[] = {{150,0,180,2190,100,PID_STRAIGHT},
                                {0,-150,180,1330,100,PID_STRAIGHT}};

chassis_PathPoint path7way2_m2[] = {{150,0,180,955,200,PID_STRAIGHT},
                                  {15,0,180,20,20,PID_STRAIGHT},
                                {0,-150,180,960,100,PID_STRAIGHT},
																{15,0,180,20,20,PID_STRAIGHT},
                                {150,0,180,1290,100,PID_STRAIGHT},
                               {0,-15,90,1000,100,PID_TURN}};


chassis_PathPoint path7way3_m2[] = {{0,-150,180,935,100,PID_STRAIGHT},
                                   { -15,0,180,30,10,PID_STRAIGHT},
																	  {15,0,180,20,100,PID_STRAIGHT},
                               {150,0,180,2350,100,PID_STRAIGHT},
                                {0,-15,90,1000,100,PID_TURN}    };

#define SELECT_ROUTE(name) do { route = (name); route_len = sizeof(name) / sizeof((name)[0]); } while (0)

void chassis_startpath(int path, int way)
{
    int i;
    route = 0;
    route_len = 0;
    if (path == 0 && way == 0) {
        SELECT_ROUTE(path0way0);
    } else {
        switch (path * 10 + way) {
        case 1:
            if (qitingflag == 2) { SELECT_ROUTE(path0way1_m2); }
            else { SELECT_ROUTE(path0way1_m1); }
            break;
        case 2:
            if (qitingflag == 2) { SELECT_ROUTE(path0way2_m2); }
            else { SELECT_ROUTE(path0way2_m1); }
            break;
				case 3:
					 SELECT_ROUTE(path0way3_m1);
            break;
        case 11:
            SELECT_ROUTE(path1way1_m1);
            break;
        case 12:
            SELECT_ROUTE(path1way2_m1);
            break;
        case 21:
            SELECT_ROUTE(path2way1_m1);
            break;
        case 22:
            SELECT_ROUTE(path2way2_m1);
            break;
        case 23:
            SELECT_ROUTE(path2way3_m1);
            break;
        case 31:
            SELECT_ROUTE(path3way1_m1);
            break;
        case 32:
            SELECT_ROUTE(path3way2_m1);
            break;
        case 41:
            SELECT_ROUTE(path4way1_m1);
            break;
        case 42:
            SELECT_ROUTE(path4way2_m1);
            break;
        case 51:
            SELECT_ROUTE(path5way1_m1);
            break;
        case 52:
            SELECT_ROUTE(path5way2_m1);
            break;
        case 53:
            SELECT_ROUTE(path5way3_m1);
            break;
        case 61:
            SELECT_ROUTE(path6way1_m1);
            break;
        case 62:
            SELECT_ROUTE(path6way2_m1);
            break;
        case 71:
            if (qitingflag == 2) { SELECT_ROUTE(path7way1_m2); }
            else { SELECT_ROUTE(path7way1_m1); }
            break;
        case 72:
            if (qitingflag == 2) { SELECT_ROUTE(path7way2_m2); }
            else { SELECT_ROUTE(path7way2_m1); }
            break;
        case 73:
            if (qitingflag == 2) { SELECT_ROUTE(path7way3_m2); }
            else { SELECT_ROUTE(path7way3_m1); }
            break;
        default: return;
        }
    }
    for (i = 0; i < route_len; i++) {
        timeall += route[i].t + route[i].ramp_ms;
    }
}
