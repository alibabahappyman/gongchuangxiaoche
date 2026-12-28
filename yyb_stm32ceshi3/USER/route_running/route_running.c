/*
 * 小车路线执行层。
 *
 * route_planning.c输出的是完整的格子编号，例如：
 *     10、11、12、13、14
 *
 * 本文件提供两种执行方式：
 *   1) 逐格执行（推荐）：按格子序列一格一格走，同方向连续多格自动合并成
 *      一次定距移动。不依赖下面那12条主路线，所以绕开临时障碍也能走。
 *   2) 按主路线编号执行：只支持那12条预先标定过的三格直行段。
 */
#include "route_running.h"
#include "../../can_ZDT/yyb_move.h"

/*
 * 12条主路线的三个格子，表中顺序就是正方向。
 * 负编号表示按表中顺序反向行驶。
 */
static const uint8_t route_segment[12][3] = {
    {0U, 1U, 2U}, {2U, 3U, 4U}, {0U, 5U, 10U}, {2U, 7U, 12U},
    {4U, 9U, 14U}, {10U, 11U, 12U}, {12U, 13U, 14U}, {10U, 15U, 20U},
    {12U, 17U, 22U}, {14U, 19U, 24U}, {20U, 21U, 22U}, {22U, 23U, 24U}
};

/* 0表示X方向，1表示Y方向；路线编号与上面的表一一对应。 */
static const uint8_t route_axis[12] = {
    0U, 0U, 1U, 1U, 1U, 0U, 0U, 1U, 1U, 1U, 0U, 0U
};

/*
 * 12条主路线的实测长度，单位mm，顺序与route_segment一一对应。
 * 场地不是等距栅格：第一段列距1050、第二段列距900，
 * 第一段行距1050、第二段行距900，所以必须逐条给出，不能用格宽乘步数。
 */
static const float route_length_mm[12] = {
    1050.0f, 900.0f, 1050.0f, 1050.0f, 1050.0f, 1050.0f,
    900.0f, 900.0f, 900.0f, 900.0f, 1050.0f, 900.0f
};

/* 查找一个连续三格对应的主路线编号。 */
static int8_t find_segment_id(uint8_t first,
                              uint8_t middle,
                              uint8_t last)
{
    uint8_t i;

    for (i = 0U; i < 12U; ++i) {
        if ((route_segment[i][0] == first) &&
            (route_segment[i][1] == middle) &&
            (route_segment[i][2] == last)) {
            return (int8_t)(i + 1U);
        }

        if ((route_segment[i][2] == first) &&
            (route_segment[i][1] == middle) &&
            (route_segment[i][0] == last)) {
            return (int8_t)(-(int8_t)(i + 1U));
        }
    }

    return 0;
}

int route_running_make_segments(const route_planning_route_t *route,
                                int8_t segment_ids[ROUTE_RUNNING_MAX_SEGMENTS],
                                uint8_t *segment_count)
{
    uint8_t i;
    uint8_t count;
    int8_t id;

    if ((route == 0) || (segment_ids == 0) || (segment_count == 0)) {
        return -1;
    }

    *segment_count = 0U;

    /* 每条主路线跨两个网格步长，所以完整路线的步数必须是偶数。 */
    if ((route->length == 0U) ||
        (route->length > ROUTE_PLANNING_MAX_PATHS) ||
        (((route->length - 1U) % 2U) != 0U)) {
        return -2;
    }

    count = (uint8_t)((route->length - 1U) / 2U);
    if (count > ROUTE_RUNNING_MAX_SEGMENTS) {
        return -2;
    }

    /* 每次前进两个格子，三个格子中相邻的两个主路线可以重叠一个端点。 */
    for (i = 0U; i < count; ++i) {
        id = find_segment_id(route->grid_ids[(uint8_t)(2U * i)],
                             route->grid_ids[(uint8_t)(2U * i + 1U)],
                             route->grid_ids[(uint8_t)(2U * i + 2U)]);
        if (id == 0) {
            /* 出现绕行或编号错误时不返回部分结果，调用方也不应动车。 */
            *segment_count = 0U;
            return -2;
        }
        segment_ids[i] = id;
    }

    *segment_count = count;
    return 0;
}

float route_running_get_length_mm(int8_t road_id)
{
    int id = (int)road_id;

    if (id < 0) {
        id = -id;
    }

    if ((id < 1) || (id > 12)) {
        return 0.0f;
    }

    return route_length_mm[id - 1];
}

/*
 * 输出一次定距移动。
 *
 * map_distance是地图坐标系下的有符号距离：
 *   X轴正数=RIGHT（列号加1），Y轴正数=DOWN（行号加1）。
 * 轴方向修正（ROUTE_RUNNING_X_SIGN / Y_SIGN）只在这里做一次。
 *
 * 底盘的两个定距函数与地图坐标是交叉的，这是上车实测结论：
 * 第一段(0->1->2，地图RIGHT)如果直接调car_move_distance_x，
 * 车实际朝0->5->10(地图DOWN)走。
 * 所以地图X轴改由car_move_distance_y输出，
 * 地图Y轴改由car_move_distance_x输出。
 *
 * direct必须跟着函数走，不能只换函数不换direct：
 * 0对应car_move_distance_x的脉冲系数10.5，
 * 1对应car_move_distance_y的脉冲系数10.3。
 * 否则等待时间与实际走的距离对不上，误差会逐段累积。
 */
static int route_running_move(uint8_t axis,
                              float map_distance,
                              uint16_t speed,
                              uint8_t acceleration)
{
    float distance;
    uint8_t direct;

    if ((map_distance == 0.0f) || (speed == 0U) || (acceleration == 0U)) {
        return -1;
    }

    /* 上一段已经被按键急停，就不允许再输出新的运动指令。 */
    if (car_move_is_aborted() != 0U) {
        car_movestop();
        return ROUTE_RUNNING_ABORTED;
    }

    if (axis == 0U) {
        distance = map_distance * ROUTE_RUNNING_X_SIGN;
        direct = 1U;                 /* 与car_move_distance_y的10.3配对。 */
        change_SNA1((int)acceleration, (int)speed);
        car_move_distance_y(distance);
    } else {
        distance = map_distance * ROUTE_RUNNING_Y_SIGN;
        direct = 0U;                 /* 与car_move_distance_x的10.5配对。 */
        change_SNA1((int)acceleration, (int)speed);
        car_move_distance_x(distance);
    }

    /* 定距指令发出后等待本段运动完成，再执行下一段。 */
    if (distance < 0.0f) {
        car_move_delay(-distance, acceleration, speed, direct);
    } else {
        car_move_delay(distance, acceleration, speed, direct);
    }

    /* 等待期间按下了按键：车已经急停，本段不再算走完，向上报告。 */
    if (car_move_is_aborted() != 0U) {
        car_movestop();
        return ROUTE_RUNNING_ABORTED;
    }

    return 0;
}

/*
 * 逐格执行整条路线。
 *
 * 按route->grid_ids一格一格走，同方向连续多格合并成一次定距移动，
 * 所以直线段仍然是一次走完，不会因为逐格而在中途停车。
 *
 * 与route_running_execute_route()的区别：
 *   本函数不要求路线落在12条主路线上，绕开障碍的任意折线都能执行。
 */
int route_running_execute_segment(int8_t road_id,
                                  uint16_t speed,
                                  uint8_t acceleration)
{
    int id;
    float length;
    float map_distance;

    if ((road_id == 0) || (road_id < -12) || (road_id > 12) ||
        (speed == 0U) || (acceleration == 0U)) {
        return -1;
    }

    id = (int)road_id;
    if (id < 0) {
        id = -id;
    }

    /*
     * 12条主路线的正方向恰好都等于地图坐标的正方向
     * （上表里每条主路线的三个格子编号都是递增的），
     * 所以负编号取负距离即可。
     */
    length = route_length_mm[id - 1];
    map_distance = (road_id < 0) ? -length : length;

    return route_running_move(route_axis[id - 1], map_distance,
                              speed, acceleration);
}

int route_running_execute_route(const route_planning_route_t *route,
                                uint16_t speed,
                                uint8_t acceleration)
{
    int8_t segment_ids[ROUTE_RUNNING_MAX_SEGMENTS];
    uint8_t segment_count;
    uint8_t i;
    int result;

    /* 先完整转换，避免已经走了半条路线才发现后面的格子无法识别。 */
    result = route_running_make_segments(route, segment_ids, &segment_count);
    if (result != 0) {
        return result;
    }

    for (i = 0U; i < segment_count; ++i) {
        result = route_running_execute_segment(segment_ids[i],
                                               speed,
                                               acceleration);
        if (result != 0) {
            car_movestop();
            return result;
        }
    }

    return 0;
}

int route_running_plan_and_run(uint8_t start_zone,
                               uint16_t speed,
                               uint8_t acceleration)
{
    /*
     * 8段路线约1K字节，而startup_stm32f40_41xxx.s里的
     * Stack_Size只有0x400，放在栈上会溢出，因此改成静态变量。
     * 代价是本函数不可重入，与route_planning.c的静态搜索区一致。
     */
    static route_planning_route_t routes[ROUTE_PLANNING_ROUTE_COUNT];
    uint8_t i;
    int result;

    if ((start_zone != ROUTE_PLANNING_START_ZONE_1) &&
        (start_zone != ROUTE_PLANNING_START_ZONE_2)) {
        return -1;
    }

    if (route_planning_select_start_zone(start_zone) == 0) {
        return -1;
    }

    /* 八段全部规划成功后才允许小车开始运动。 */
    result = route_planning_plan_all(routes);
    if (result != 0) {
        return result;
    }

    /* 规划阶段就先转换一遍所有主路线编号，避免前几段已经走完才报错。 */
    for (i = 0U; i < ROUTE_PLANNING_ROUTE_COUNT; ++i) {
        int8_t segment_ids[ROUTE_RUNNING_MAX_SEGMENTS];
        uint8_t segment_count;

        result = route_running_make_segments(&routes[i],
                                             segment_ids,
                                             &segment_count);
        if (result != 0) {
            return result;
        }
    }

    for (i = 0U; i < ROUTE_PLANNING_ROUTE_COUNT; ++i) {
        result = route_running_execute_route(&routes[i], speed, acceleration);
        if (result != 0) {
            car_movestop();
            return result;
        }

        /* 这里可以按任务顺序加入二维码、取料、加工和暂存动作。 */
    }

    return 0;
}
