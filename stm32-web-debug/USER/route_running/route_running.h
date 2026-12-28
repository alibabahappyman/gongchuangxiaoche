/*
 * 小车路线执行层。
 *
 * route_planning.c负责规划格子路线；
 * 本文件负责把格子路线转换为12条主路线的有符号编号，
 * 再调用底盘的X/Y定距运动函数执行。
 */
#ifndef ROUTE_RUNNING_H
#define ROUTE_RUNNING_H

#include <stdint.h>
#include "../route_planning/route_planning.h"

/* 一条路线中最多保存12个有符号主路线编号。 */
#define ROUTE_RUNNING_MAX_SEGMENTS 12U

/*
 * 运行中按下按键急停时，执行层返回这个值。
 * 它和参数错误(-1)、路线识别失败(-2)区分开，方便上层显示不同提示。
 */
#define ROUTE_RUNNING_ABORTED (-3)

/*
 * 轴方向修正值。
 *
 * 这里只按地图坐标系说话，底盘x/y交叉的问题已经在route_running.c里处理：
 *   地图X轴正方向 = RIGHT = 0->1->2 = 1号主路线正方向
 *   地图Y轴正方向 = DOWN  = 0->5->10 = 3号主路线正方向
 *
 * Y_SIGN取-1.0f是上车实测结论：
 *   地图Y轴现在由car_move_distance_x输出，
 *   而car_move_distance_x(负数)才是地图DOWN方向，
 *   所以要给car_move_distance_x一个负距离。
 *
 * X_SIGN取-1.0f是暂定值：
 *   地图X轴现在由car_move_distance_y输出，
 *   若编号+1(0->02)走成了02->00方向(LEFT)，
 *   把X_SIGN改成+1.0f即可，其它代码都不用动。
 */
#define ROUTE_RUNNING_X_SIGN (-1.0f)
#define ROUTE_RUNNING_Y_SIGN (-1.0f)

/*
 * 将route_planning_route_t中的完整格子路线转换为有符号主路线编号。
 *
 * 例如：
 *   0->1->2                  转换为 +1
 *   2->1->0->5->10           转换为 -1、+3
 *   14->13->12->17->22       转换为 -7、+9
 *
 * 返回值：
 *   0  转换成功
 *  -1  参数无效
 *  -2  路线中出现不属于12条主路线的格子段
 */
int route_running_make_segments(const route_planning_route_t *route,
                                int8_t segment_ids[ROUTE_RUNNING_MAX_SEGMENTS],
                                uint8_t *segment_count);

/*
 * 查询一条主路线的实测长度，单位mm，不含轴方向修正。
 * road_id范围为1到12或-12到-1，符号只表示方向、不影响长度。
 * 编号无效时返回0.0f。
 */
float route_running_get_length_mm(int8_t road_id);

/*
 * 执行一个有符号主路线编号。
 *
 * road_id范围为-12到-1或1到12：
 *   正数：按照route_segment表中的正向行驶
 *   负数：按照route_segment表中的反向行驶
 *
 * 每段的实际行驶距离取自route_running.c中的route_length_mm表，
 * 场地不是等距栅格，调用方不需要再传格宽。
 *
 * 返回值：
 *   0                  执行完成
 *  -1                  参数无效
 *  ROUTE_RUNNING_ABORTED  运行中按下按键，已急停
 */
int route_running_execute_segment(int8_t road_id,
                                  uint16_t speed,
                                  uint8_t acceleration);

/*
 * 将一条规划路线转换并连续执行。
 * 走的是那12条主路线，路线里只要有绕行就会返回-2。
 * 如果转换失败，函数直接返回，不会执行任何运动。
 */
int route_running_execute_route(const route_planning_route_t *route,
                                uint16_t speed,
                                uint8_t acceleration);

/*
 * 规划并执行完整的8段任务。
 *
 * 该函数只负责小车行走，不包含二维码、抓取、放置等机构动作。
 * 只有route_planning_plan_all()全部成功后才开始运动。
 */
int route_running_plan_and_run(uint8_t start_zone,
                               uint16_t speed,
                               uint8_t acceleration);

#endif /* ROUTE_RUNNING_H */
