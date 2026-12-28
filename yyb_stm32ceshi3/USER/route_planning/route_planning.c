/*
 * 25区域网格路线规划实现。
 *
 * 文件中的搜索单位是网格步数，不是实际毫米距离；规划结果通过
 * route_planning_route_t 返回，供上层执行模块读取。
 */
#include "route_planning.h"
#include <string.h>

/*
 * 地图分成25个区域，保留我们原来的0~24编号。
 * 数组与网页图片只是旋转了显示方向，邻接关系相同。
 * grid_id_map[row][col]给出对应位置的区域编号。
 */
static const uint8_t grid_id_map[5][5] = {
    {0, 1, 2, 3, 4},
    {5, 6, 7, 8, 9},
    {10, 11, 12, 13, 14},
    {15, 16, 17, 18, 19},
    {20, 21, 22, 23, 24}
};

/*
 * 状态与编号分开保存：0表示通行，1表示封锁。
 * 初始6、8、16、18是建筑格；雷达障碍写入下面可修改的grid_state。
 * 这样修改障碍状态时不会改变区域编号。
 */
static const uint8_t initial_grid_state[5][5] = {
    {0, 0, 0, 0, 0},
    {0, 1, 0, 1, 0},
    {0, 0, 0, 0, 0},
    {0, 1, 0, 1, 0},
    {0, 0, 0, 0, 0}
};
static uint8_t grid_state[5][5];
static uint8_t map_ready;
static uint8_t start_zone = ROUTE_PLANNING_START_ZONE_1;

/*
 * 中间七个站点不变，首尾由所选启停区决定。
 * 八段任务的起点和终点由route_planning_get_route动态拼接。
 */
static const uint8_t task_points[ROUTE_PLANNING_ROUTE_COUNT - 1] = {
    ROUTE_GRID_QR, ROUTE_GRID_MATERIAL, ROUTE_GRID_ROUGH,
    ROUTE_GRID_STORAGE, ROUTE_GRID_MATERIAL, ROUTE_GRID_ROUGH,
    ROUTE_GRID_STORAGE
};

void route_planning_init(void)
{
    /* 将固定建筑障碍复制到运行时地图，并标记地图已经可用。 */
    memcpy(grid_state, initial_grid_state, sizeof(grid_state));
    map_ready = 1;
}

/*
 * 首次使用时自动初始化，防止遗漏初始化导致四个障碍格可通行。
 * 该函数只负责保证地图已初始化，不改变当前启停区选择。
 */
static void check_init(void)
{
    if (map_ready == 0) {
        route_planning_init();
    }
}

int route_planning_set_blocked(int grid_id, int blocked)
{
    /* 先检查编号和状态值，避免访问数组边界之外。 */
    if ((grid_id < 0) || (grid_id >= ROUTE_PLANNING_GRID_COUNT) ||
        ((blocked != 0) && (blocked != 1))) {
        return -1;
    }

    check_init();
    grid_state[grid_id / ROUTE_PLANNING_GRID_SIZE]
              [grid_id % ROUTE_PLANNING_GRID_SIZE] = (uint8_t)blocked;
    return 0;
}

int route_planning_is_blocked(int grid_id)
{
    /* 非法编号不读取数组，直接返回-1。 */
    if ((grid_id < 0) || (grid_id >= ROUTE_PLANNING_GRID_COUNT)) {
        return -1;
    }

    check_init();
    return grid_state[grid_id / ROUTE_PLANNING_GRID_SIZE]
                     [grid_id % ROUTE_PLANNING_GRID_SIZE];
}

/*
 * 单格上报会累计障碍；完整一帧上报请使用set_obstacles。
 * 这里等价于将指定格子的运行时状态设置为封锁。
 */
int route_planning_check_blocked(int grid_id)
{
    return route_planning_set_blocked(grid_id, 1);
}

int route_planning_set_obstacles(const int *grid_ids, int grid_count)
{
    int i;

    /* 先验证整帧输入，确保错误数据不会破坏当前地图。 */
    if ((grid_count < 0) || (grid_count > ROUTE_PLANNING_GRID_COUNT) ||
        ((grid_ids == 0) && (grid_count != 0))) {
        return -1;
    }
    /* 全部检查通过后才更新，错误数据不会清除已有障碍。 */
    for (i = 0; i < grid_count; ++i) {
        if ((grid_ids[i] < 0) || (grid_ids[i] >= ROUTE_PLANNING_GRID_COUNT)) {
            return -1;
        }
    }

    /* 整帧语义是“恢复固定障碍后，重新加入本帧动态障碍”。 */
    route_planning_init();
    for (i = 0; i < grid_count; ++i) {
        route_planning_set_blocked(grid_ids[i], 1);
    }
    return 0;
}

void route_planning_clear_obstacles(void)
{
    /* 清除所有动态障碍，保留初始建筑格。 */
    route_planning_init();
}

int route_planning_select_start_zone(uint8_t zone)
{
    /* zone是启停区选项1/2，不是实际网格编号。 */
    if ((zone != ROUTE_PLANNING_START_ZONE_1) &&
        (zone != ROUTE_PLANNING_START_ZONE_2)) {
        return 0;
    }
    start_zone = zone;
    return 1;
}

uint8_t route_planning_get_start_zone(void)
{
    return start_zone;
}

/*
 * A*的搜索状态 = 格子编号 × 4 + 到达方向。
 * 同一格子从不同方向到达，下一次转弯代价不同，不能合并成一个状态。
 * 25×4个状态之外，另设一个没有起步方向限制的起点状态。
 * 静态工作区节省STM32任务栈；必须串行调用规划函数。
 */
#define START_STATE (ROUTE_PLANNING_GRID_COUNT * 4)
#define STATE_COUNT (START_STATE + 1)
#define COST_MAX 65535U

typedef struct {
    uint16_t steps;       /* g的第一部分：起点到这里已经走了几步。 */
    uint16_t turns;       /* g的第二部分：累计90度转角数。 */
    int16_t previous;     /* 前一个搜索状态，用于回溯完整路线。 */
    uint8_t closed;       /* 1表示已处理，0表示仍可参与候选比较。 */
} search_state_t;
static search_state_t states[STATE_COUNT];

/*
 * 曼哈顿距离h：忽略障碍时，至少还要移动多少步。
 * 例如0号格到2号格：行差0、列差2，所以h=2。
 * h不估算转弯，不会把剩余最小代价估得过大。
 */
static int get_distance(int grid, int target)
{
    int row = grid / 5 - target / 5;
    int col = grid % 5 - target % 5;
    if (row < 0) row = -row;
    if (col < 0) col = -col;
    return row + col;
}

/*
 * 没有指定起步方向或继续直行时不增加转角；掉头算两个90度。
 * old_dir为4表示起点没有预设车头方向。
 */
static int get_turn_cost(int old_dir, int new_dir)
{
    if ((old_dir == 4) || (old_dir == new_dir)) return 0;
    if ((old_dir ^ 1) == new_dir) return 2;
    return 1;
}

int route_planning_get_direction(int current_grid, int next_grid)
{
    int row;
    int col;
    /* 只接受同一行或同一列的相邻格子，防止跨行编号被误判为相邻。 */
    if ((current_grid < 0) || (current_grid >= 25) ||
        (next_grid < 0) || (next_grid >= 25)) return -1;
    row = next_grid / 5 - current_grid / 5;
    col = next_grid % 5 - current_grid % 5;
    if ((row == -1) && (col == 0)) return ROUTE_DIR_UP;
    if ((row == 1) && (col == 0)) return ROUTE_DIR_DOWN;
    if ((row == 0) && (col == -1)) return ROUTE_DIR_LEFT;
    if ((row == 0) && (col == 1)) return ROUTE_DIR_RIGHT;
    return -1;
}

/*
 * 把完整格子路线合并成连续直行段。
 * 只合并同方向的相邻移动，不会跳过障碍或把折线变成斜线。
 * 起终点相同：length=1、step_count=0、segment_count=0。
 */
static void save_segments(route_planning_route_t *route)
{
    int i;
    int dir;
    int last_dir = 4;
    route_planning_segment_t *segment;

    route->step_count = (uint8_t)(route->length - 1);
    for (i = 1; i < route->length; ++i) {
        dir = route_planning_get_direction(route->grid_ids[i - 1],
                                           route->grid_ids[i]);
        if (dir != last_dir) {
            if (last_dir != 4) ++route->turn_count;
            route->turn_units = (uint8_t)(route->turn_units +
                                         get_turn_cost(last_dir, dir));
            segment = &route->segments[route->segment_count++];
            segment->start_grid = route->grid_ids[i - 1];
            segment->direction = (uint8_t)dir;
            segment->steps = 0;
        } else {
            segment = &route->segments[route->segment_count - 1];
        }
        segment->target_grid = route->grid_ids[i];
        ++segment->steps;
        last_dir = dir;
    }
}

int route_planning_find_path(int start_grid, int target_grid,
                             route_planning_route_t *route)
{
    static const int8_t row_step[4] = {-1, 1, 0, 0};
    static const int8_t col_step[4] = {0, 0, -1, 1};
    uint8_t reverse_path[ROUTE_PLANNING_MAX_PATHS];
    int current;
    int current_grid;
    int old_dir;
    int next;
    int next_grid;
    int row;
    int col;
    int dir;
    int i;
    int count;
    unsigned int f;
    unsigned int best_f;
    unsigned int best_turns;
    unsigned int new_steps;
    unsigned int new_turns;

    /* 无论后续成功或失败，先清空输出，避免残留旧路线。 */
    if (route == 0) return -1;
    /* 先清空结果：参数错误、封锁或无路时，不会留下上次的旧路线。 */
    memset(route, 0, sizeof(*route));
    if ((start_grid < 0) || (start_grid >= 25) ||
        (target_grid < 0) || (target_grid >= 25)) return -1;
    if (route_planning_is_blocked(start_grid) ||
        route_planning_is_blocked(target_grid)) return -2;

    /* 初始化所有“格子+到达方向”状态；起点状态单独设为零代价。 */
    for (i = 0; i < STATE_COUNT; ++i) {
        states[i].steps = COST_MAX;
        states[i].turns = COST_MAX;
        states[i].previous = -1;
        states[i].closed = 0;
    }
    states[START_STATE].steps = 0;
    states[START_STATE].turns = 0;

    for (;;) {
        /*
         * A*从候选状态中选择最小的f=g+h。
         * 第一层比较：已走步数+预计剩余步数。
         * 第一层相同时，第二层比较：已累计的转角代价。
         * 这样先保证移动步数最短，再在最短路线中选少转弯的。
         * 这里只扫描101个状态，不需要复杂的优先队列。
         */
        current = -1;
        best_f = COST_MAX;
        best_turns = COST_MAX;
        for (i = 0; i < STATE_COUNT; ++i) {
            if (states[i].closed || (states[i].steps == COST_MAX)) continue;
            current_grid = (i == START_STATE) ? start_grid : i / 4;
            f = states[i].steps + get_distance(current_grid, target_grid);
            if ((f < best_f) ||
                ((f == best_f) && (states[i].turns < best_turns))) {
                current = i;
                best_f = f;
                best_turns = states[i].turns;
            }
        }
        /* 没有候选状态，说明所有可通行区域都找过了，仍到不了目标。 */
        if (current < 0) return -2;
        current_grid = (current == START_STATE) ? start_grid : current / 4;
        if (current_grid == target_grid) break;
        states[current].closed = 1;
        old_dir = (current == START_STATE) ? 4 : current % 4;

        /* 检查四个相邻区域，越界或被封锁的区域不能进入。 */
        for (dir = 0; dir < 4; ++dir) {
            row = current_grid / 5 + row_step[dir];
            col = current_grid % 5 + col_step[dir];
            if ((row < 0) || (row >= 5) || (col < 0) || (col >= 5)) continue;
            if (grid_state[row][col] != 0) continue;
            next_grid = grid_id_map[row][col];
            next = next_grid * 4 + dir;
            new_steps = states[current].steps + 1U;
            new_turns = states[current].turns + get_turn_cost(old_dir, dir);

            /*
             * 这就是实际比较两条走法的位置：
             * 新路线步数更少，或者步数相同但转角更少，才更新记录。
             * previous记录的是“格子+方向”状态，不只是格子编号。
             */
            if ((new_steps < states[next].steps) ||
                ((new_steps == states[next].steps) &&
                 (new_turns < states[next].turns))) {
                states[next].steps = (uint16_t)new_steps;
                states[next].turns = (uint16_t)new_turns;
                states[next].previous = (int16_t)current;
                states[next].closed = 0;
            }
        }
    }

    /*
     * 已选出最优终点状态：沿前驱回溯，再反转成实际行驶顺序。
     * 回溯数组先得到终点到起点，写入route时再倒序。
     */
    count = 0;
    for (;;) {
        if ((current < 0) || (current >= STATE_COUNT) ||
            (count >= ROUTE_PLANNING_MAX_PATHS)) return -2;
        reverse_path[count++] = (uint8_t)((current == START_STATE) ?
                                          start_grid : current / 4);
        if (current == START_STATE) break;
        current = states[current].previous;
    }
    route->length = (uint8_t)count;
    route->start_grid = (uint8_t)start_grid;
    route->target_grid = (uint8_t)target_grid;
    for (i = 0; i < count; ++i) route->grid_ids[i] = reverse_path[count - 1 - i];
    save_segments(route);
    return 0;
}

int route_planning_get_route(uint8_t route_index,
                             route_planning_route_t *route)
{
    int start;
    int target;
    int home;

    /* route_index决定任务段，首尾启停区由当前start_zone决定。 */
    if (route == 0) {
        return -1;
    }
    if (route_index >= ROUTE_PLANNING_ROUTE_COUNT) {
        memset(route, 0, sizeof(*route));
        return -1;
    }
    home = (start_zone == ROUTE_PLANNING_START_ZONE_1) ?
           ROUTE_GRID_START_1 : ROUTE_GRID_START_2;
    start = (route_index == 0) ? home : task_points[route_index - 1];
    target = (route_index == ROUTE_PLANNING_ROUTE_COUNT - 1) ?
             home : task_points[route_index];
    return route_planning_find_path(start, target, route);
}

int route_planning_plan_all(
    route_planning_route_t routes[ROUTE_PLANNING_ROUTE_COUNT])
{
    int i;
    int result = 0;

    /* 每段独立规划；即使某段失败，也继续填写后续段结果。 */
    if (routes == 0) {
        return -1;
    }
    for (i = 0; i < ROUTE_PLANNING_ROUTE_COUNT; ++i) {
        if (route_planning_get_route((uint8_t)i, &routes[i]) != 0) {
            result = -2;
        }
    }
    return result;
}
