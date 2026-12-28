/*
 * 25区域网格路线规划接口。
 *
 * 本头文件只描述数据结构、编号约定和函数接口；实际搜索算法位于
 * route_planning.c。调用方应按这里的编号和返回值解释结果。
 */
#ifndef ROUTE_PLANNING_H
#define ROUTE_PLANNING_H

/* uint8_t、uint16_t 等定宽整数类型来自标准头文件。 */
#include <stdint.h>

/* 地图是5×5网格，共25个区域；每次相邻区域移动按一步计算。 */
#define ROUTE_PLANNING_GRID_SIZE   5
#define ROUTE_PLANNING_GRID_COUNT  25
/* 一次完整任务固定分为8段。 */
#define ROUTE_PLANNING_ROUTE_COUNT 8
/* 路径数组最多保存25个格子，包含起点和终点。 */
#define ROUTE_PLANNING_MAX_PATHS   ROUTE_PLANNING_GRID_COUNT
/* 最多保存24段连续移动，等于相邻格子移动的最大数量。 */
#define ROUTE_PLANNING_MAX_SEGMENTS (ROUTE_PLANNING_GRID_COUNT - 1)

/* 启停区选项：传入1或2，不是格子编号0或4。 */
#define ROUTE_PLANNING_START_ZONE_1 1U
#define ROUTE_PLANNING_START_ZONE_2 2U

/* 各功能区域所在的格子编号，值就是5×5数组中的区域编号。 */
#define ROUTE_GRID_START_1  0
#define ROUTE_GRID_START_2  4
#define ROUTE_GRID_QR       2
#define ROUTE_GRID_MATERIAL 10
#define ROUTE_GRID_ROUGH    14
#define ROUTE_GRID_STORAGE  22

/* 方向以代码中的5×5数组为准，不是小车车头的前后左右。
 * 例如：0->5为DOWN，0->1为RIGHT。
 * 网页将数组旋转显示，实际电机方向需要执行层结合车头航向转换。
 */
typedef enum {
    ROUTE_DIR_UP = 0,     /* 行号减1 */
    ROUTE_DIR_DOWN = 1,   /* 行号加1 */
    ROUTE_DIR_LEFT = 2,   /* 列号减1 */
    ROUTE_DIR_RIGHT = 3   /* 列号加1 */
} route_planning_direction_t;

/*
 * 一条连续直行段：从start_grid到target_grid，方向不变，共走steps格。
 * 例如格子序列10、11、12、13、14可合并成：10->14，RIGHT，4步。
 * steps是相邻格移动次数，不是毫米数；格子尺寸需要现场标定。
 */
typedef struct {
    uint8_t start_grid;    /* 本段开始时所在的区域编号。 */
    uint8_t target_grid;   /* 本段结束后所在的区域编号。 */
    uint8_t direction;     /* route_planning_direction_t中的方向值。 */
    uint8_t steps;         /* 本段经过的相邻格移动次数。 */
} route_planning_segment_t;

/*
 * 每一段任务同时保存两种结果：
 * grid_ids：完整格子序列，用于查看路线和检查经过哪些障碍区域。
 * segments：将同方向移动合并成直行段，用于执行连续移动。
 * length：有效格子数（包含起点和终点）；step_count：移动步数。
 * turn_count：行驶方向发生变化的次数；turn_units：累计90度转角数。
 * 上述转向统计不含起步前车头调整或工位对接转向。
 * 失败时整个结构体清零，length和segment_count均为0。
 */
typedef struct {
    uint8_t grid_ids[ROUTE_PLANNING_MAX_PATHS]; /* 完整格子序列。 */
    uint8_t length;                             /* grid_ids中的有效元素个数。 */
    uint8_t start_grid;                         /* 路线起点编号。 */
    uint8_t target_grid;                        /* 路线终点编号。 */
    uint8_t step_count;                         /* length减1，即实际移动步数。 */
    uint8_t turn_count;                         /* 方向发生变化的次数。 */
    uint8_t turn_units;                         /* 累计90度转角单位数。 */
    uint8_t segment_count;                      /* segments中的有效段数。 */
    route_planning_segment_t segments[ROUTE_PLANNING_MAX_SEGMENTS];
} route_planning_route_t;

/*
 * 恢复初始地图（封锁6、8、16、18），保留已选启停区；默认选1区。
 * 函数不会清除start_zone，重新上电后的默认值才是1区。
 */
void route_planning_init(void);

/*
 * 格子编号为0~24；blocked为0表示通行，1表示封锁。
 * 设置成功返回0，参数无效返回-1；查询返回0、1或-1。
 * 本接口可以修改任意格子，包括初始封锁格。
 */
int route_planning_set_blocked(int grid_id, int blocked);
int route_planning_is_blocked(int grid_id);
/* 单格上报接口只会在当前地图上追加一个封锁格，不会恢复其他状态。 */
int route_planning_check_blocked(int grid_id);

/*
 * 用一帧雷达结果替换动态障碍，同时恢复四个初始障碍。
 * 清空动态障碍可传(0, 0)；参数错误返回-1，原地图保持不变。
 */
int route_planning_set_obstacles(const int *grid_ids, int grid_count);
/* 清除动态障碍并恢复固定初始障碍。 */
void route_planning_clear_obstacles(void);

/*
 * 规划前选择启停区：成功返回1；选项无效返回0且保留原选择。
 * 参数1对应0号格，参数2对应4号格。
 */
int route_planning_select_start_zone(uint8_t zone);
/* 读取当前启停区选项，返回值为1或2。 */
uint8_t route_planning_get_start_zone(void);

/* A*寻找任意两格之间的路线，只走上下左右，不走斜线。
 * 借鉴gongxun_v4的f=g+h、到达方向状态、前驱回溯。
 * 首先比较移动步数，同样短时比较转向代价；90度转弯算1，180度算2。
 * 每格按等长一步处理，不直接采用原工程毫米坐标和道路封锁表。
 * 每段独立规划，起步方向不受限，不承诺八段合计转弯最少。
 * 返回0表示成功，-1表示参数无效，-2表示没有可行路线。
 * 搜索使用静态工作区，不能从中断或多个任务并发调用。
 */
int route_planning_find_path(int start_grid, int target_grid,
                             route_planning_route_t *route);

/* 查询两个相邻格子的地图方向；不相邻或编号错误返回-1。
 * 执行时可读取segments[].direction，或用此函数逐格取方向。
 */
int route_planning_get_direction(int current_grid, int next_grid);

/* 读取任务第0~7段；返回值与find_path相同。
 * 0:启停区->二维码，1:二维码->原料，2:原料->粗加工，3:粗加工->暂存，
 * 4:暂存->原料，5:原料->粗加工，6:粗加工->暂存，7:暂存->所选启停区。
 */
int route_planning_get_route(uint8_t route_index,
                             route_planning_route_t *route);

/* 一次计算八段；全部成功返回0，任一段不通返回-2，空指针返回-1。
 * 失败段length为0，成功段仍保留；只有返回0才应启动完整任务。
 */
int route_planning_plan_all(
    route_planning_route_t routes[ROUTE_PLANNING_ROUTE_COUNT]);

#endif /* ROUTE_PLANNING_H */
