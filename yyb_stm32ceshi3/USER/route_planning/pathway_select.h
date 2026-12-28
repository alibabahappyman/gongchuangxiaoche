/*
 * 底盘预设路线与网格格子的对应关系。
 *
 * 整体分工：
 *   rodeselect.c     负责实际执行（chassis_PathPoint 的 vx/vy/时间走法）。
 *   route_planning.c 负责 A* 判断哪些格子被封锁、能否通行。
 *   本文件负责存储“每条 path/way 路线在地图上经过哪些格子”，
 *   作为两者的桥梁：执行前把路线格子拿去问 route_planning，
 *   只要经过任意一个封锁格，就认为这条路不可用。
 *
 * 这里只描述数据结构和查询接口，具体每条路线的格子写在
 * pathway_select.c 的 pathway_table 表里。
 */
#ifndef PATHWAY_SELECT_H
#define PATHWAY_SELECT_H

#include <stdint.h>

/* 与按键选择、底盘执行共用启停区：1或2。 */
extern uint8_t qitingflag;

/* 一条预设路线最多经过的格子数。
 * 目前最长是 path2way2/path2way3/path5way2/path5way3 共 9 格，
 * 这里取 12 留 3 格余量，避免以后再超。 */
#define PATHWAY_MAX_GRIDS 12U
/* 每组路线最多包含的 way 数（way1~way3）。 */
#define PATHWAY_MAX_WAY 3U

/*
 * 一条底盘预设路线（rodeselect.c 里的 pathN_wayM）覆盖的格子序列。
 * path 范围 0~7；way 范围 1~3（way0 仅 path0 的原地转向测试使用，不记格子）。
 * grids 按行驶顺序保存格子编号 0~24，grid_count 是有效个数。
 * 表里没有的 path/way 组合表示该路线暂未登记格子。
 */
typedef struct {
    uint8_t path;                       /* 路线组编号 0~7 */
    uint8_t way;                        /* 组内路线编号 1~3 */
    uint8_t grid_count;                 /* 本路线经过的格子个数 */
    uint8_t grids[PATHWAY_MAX_GRIDS];   /* 按行驶顺序的格子编号 */
} pathway_route_t;

/*
 * 查询 path/way 经过的格子序列。
 * 成功返回 0，*grids 指向内部表、*grid_count 为格子个数；
 * 表里没有这条路线时返回 -1。
 */
int pathway_select_get_grids(int path, int way,
                             const uint8_t **grids, uint8_t *grid_count);

/*
 * 判断 path/way 是否会经过被封锁的格子（建筑格或雷达上报的障碍）。
 * 内部逐格调用 route_planning_is_blocked()，是“route_planning 帮
 * rodeselect 判断路线”的入口。
 * 返回 0 表示整条路可通行；1 表示至少经过一个封锁格；-1 表示路线不存在。
 */
int pathway_select_blocked(int path, int way);

/*
 * 根据当前地图的障碍情况，为某一组路线（path）选出第一条可通行的 way。
 * 从 way1 开始依次判断，遇到第一条不经过封锁格的路线就选中。
 * 成功返回 0 并写入 *way_out；该组所有已登记 way 都被堵或未登记时返回 -1。
 */
int pathway_select_resolve(int path, uint8_t *way_out);

/*
 * 一次为 8 段任务各选一条可通行路线，结果按任务段顺序写入 way_out[0..7]。
 * 8 段全部选通返回 0；任一段无路可走返回 -1（此时 way_out 内容不完整）。
 * 无障时结果就是全 way1。
 */
int pathway_select_plan(uint8_t way_out[8]);

#endif /* PATHWAY_SELECT_H */
