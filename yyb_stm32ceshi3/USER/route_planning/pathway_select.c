/* 双启停区路线表来自新工程；仅启用已有实际动作的候选路线。
 * 新增的全零占位动作不参与选路；path7的way2/3保留原工程动作。
 */
/*
 * 底盘预设路线与网格格子的对应关系实现。
 *
 * 下面的 pathway_table_m1 是关键数据：每一行记录一条 path/way 路线经过的格子。
 *
 * 站点编号（5x5 网格，行优先编号）：
 *   启停1=0、启停2=4、二维码=2、原料=10、粗加工=14、暂存=22
 *
 * 路线含义（以现场标定为准）：
 *   path0 = 启停区1 -> 二维码区
 *   path1 = 二维码区 -> 原料区
 *   path2 = 原料区  -> 粗加工区
 *   path3 = 粗加工区 -> 暂存区
 *   path4 = 暂存区  -> 原料区
 *   path5 = 原料区  -> 粗加工区（与 path2 路线一致）
 *   path6 = 粗加工区 -> 暂存区（与 path3 路线一致）
 *   path7 = 暂存区  -> 启停区1
 *
 * 注意：
 *   - 这些格子是“粗粒度”路线，不含抓取/放置时的工位微调；
 *   - 如果现场标定发现某条路实际经过的格子不同，只改本表即可，
 *     不用动 rodeselect.c 和 route_planning.c。
 */
#include "pathway_select.h"
#include "route_planning.h"

static const pathway_route_t pathway_table_m1[] = {
    /* path, way, 格子个数, 经过的格子序列 */

    /* ================== path0：启停区1 -> 二维码区（终点2） ================== */
    {0U, 1U, 3U, {0U, 1U, 2U}},
    {0U, 2U, 7U, {0U, 5U, 10U, 11U, 12U, 7U, 2U}},

    /* ================== path1：二维码区 -> 原料区（终点10） ================== */
    {1U, 1U, 5U, {2U, 1U, 0U, 5U, 10U}},
    {1U, 2U, 5U, {2U, 7U, 12U, 11U, 10U}},

    /* ================== path2：原料区 -> 粗加工区（终点14） ================== */
    {2U, 1U, 5U, {10U, 11U, 12U, 13U, 14U}},
    {2U, 2U, 9U, {10U, 5U, 0U, 1U, 2U, 3U, 4U, 9U, 14U}},
    {2U, 3U, 9U, {10U, 15U, 20U, 21U, 22U, 23U, 24U, 19U, 14U}},

    /* ================== path3：粗加工区 -> 暂存区（终点22） ================== */
    {3U, 1U, 5U, {14U, 13U, 12U, 17U, 22U}},
    {3U, 2U, 5U, {14U, 19U, 24U, 23U, 22U}},

    /* ================== path4：暂存区 -> 原料区（终点10） ================== */
    {4U, 1U, 5U, {22U, 17U, 12U, 11U, 10U}},
    {4U, 2U, 5U, {22U, 21U, 20U, 15U, 10U}},

    /* ================== path5：原料区 -> 粗加工区（与 path2 一致） ================== */
    {5U, 1U, 5U, {10U, 11U, 12U, 13U, 14U}},
    {5U, 2U, 9U, {10U, 5U, 0U, 1U, 2U, 3U, 4U, 9U, 14U}},
    {5U, 3U, 9U, {10U, 15U, 20U, 21U, 22U, 23U, 24U, 19U, 14U}},

    /* ================== path6：粗加工区 -> 暂存区（与 path3 一致） ================== */
    {6U, 1U, 5U, {14U, 13U, 12U, 17U, 22U}},
    {6U, 2U, 5U, {14U, 19U, 24U, 23U, 22U}},

    /* ================== path7：暂存区 -> 启停区1（终点0） ================== */
    {7U, 1U, 7U, {22U, 17U, 12U, 7U, 2U, 1U, 0U}},
    {7U, 2U, 7U, {22U, 17U, 12U, 11U, 10U, 5U, 0U}},
    {7U, 3U, 7U, {22U, 21U, 20U, 15U, 10U, 5U, 0U}},
};
/* ================== 模式2（run_mode == 2）路线格子表 ==================
 * 模式2从启停区2出发：path0 和 path7 使用下面的专用路线；
 * path1~path6 与模式1完全一致，复用相同的格子序列。 */
static const pathway_route_t pathway_table_m2[] = {
    /* path, way, 格子个数, 经过的格子序列 */

    /* ================== path0：启停区2 -> 二维码区（终点2） ================== */
    {0U, 1U, 3U, {4U, 3U, 2U}},
    {0U, 2U, 7U, {4U, 9U, 14U, 13U, 12U, 7U, 2U}},

    /* ================== path1：二维码区 -> 原料区（终点10） ================== */
    {1U, 1U, 5U, {2U, 1U, 0U, 5U, 10U}},
    {1U, 2U, 5U, {2U, 7U, 12U, 11U, 10U}},

    /* ================== path2：原料区 -> 粗加工区（终点14） ================== */
    {2U, 1U, 5U, {10U, 11U, 12U, 13U, 14U}},
    {2U, 2U, 9U, {10U, 5U, 0U, 1U, 2U, 3U, 4U, 9U, 14U}},
    {2U, 3U, 9U, {10U, 15U, 20U, 21U, 22U, 23U, 24U, 19U, 14U}},

    /* ================== path3：粗加工区 -> 暂存区（终点22） ================== */
    {3U, 1U, 5U, {14U, 13U, 12U, 17U, 22U}},
    {3U, 2U, 5U, {14U, 19U, 24U, 23U, 22U}},

    /* ================== path4：暂存区 -> 原料区（终点10） ================== */
    {4U, 1U, 5U, {22U, 17U, 12U, 11U, 10U}},
    {4U, 2U, 5U, {22U, 21U, 20U, 15U, 10U}},

    /* ================== path5：原料区 -> 粗加工区（与 path2 一致） ================== */
    {5U, 1U, 5U, {10U, 11U, 12U, 13U, 14U}},
    {5U, 2U, 9U, {10U, 5U, 0U, 1U, 2U, 3U, 4U, 9U, 14U}},
    {5U, 3U, 9U, {10U, 15U, 20U, 21U, 22U, 23U, 24U, 19U, 14U}},

    /* ================== path6：粗加工区 -> 暂存区（与 path3 一致） ================== */
    {6U, 1U, 5U, {14U, 13U, 12U, 17U, 22U}},
    {6U, 2U, 5U, {14U, 19U, 24U, 23U, 22U}},

    /* ================== path7：暂存区 -> 启停区2（终点4） ================== */
    {7U, 1U, 7U, {22U, 17U, 12U, 7U, 2U, 3U, 4U}},
    {7U, 2U, 7U, {22U, 17U, 12U, 13U, 14U, 9U, 4U}},
    {7U, 3U, 7U, {22U, 23U, 24U, 19U, 14U, 9U, 4U}},
};


#define PATHWAY_TABLE_M1_COUNT \
    (sizeof(pathway_table_m1) / sizeof(pathway_table_m1[0]))

#define PATHWAY_TABLE_M2_COUNT \
    (sizeof(pathway_table_m2) / sizeof(pathway_table_m2[0]))

int pathway_select_get_grids(int path, int way,
                             const uint8_t **grids, uint8_t *grid_count)
{
    const pathway_route_t *table;
    unsigned int count;
    unsigned int i;

    if ((grids == 0) || (grid_count == 0)) {
        return -1;
    }

    if (qitingflag != 2) {
        table = pathway_table_m1;
        count = PATHWAY_TABLE_M1_COUNT;
    } else {
        table = pathway_table_m2;
        count = PATHWAY_TABLE_M2_COUNT;
    }

    for (i = 0U; i < count; ++i) {
        if ((table[i].path == (uint8_t)path) &&
            (table[i].way == (uint8_t)way)) {
            *grids = table[i].grids;
            *grid_count = table[i].grid_count;
            return 0;
        }
    }

    return -1;
}

int pathway_select_blocked(int path, int way)
{
    const uint8_t *grids = 0;
    uint8_t grid_count = 0U;
    uint8_t i;
    int state;

    if (pathway_select_get_grids(path, way, &grids, &grid_count) != 0) {
        return -1;
    }

    for (i = 0U; i < grid_count; ++i) {
        state = route_planning_is_blocked((int)grids[i]);
        if (state == 1) {
            return 1;
        }
    }

    return 0;
}

int pathway_select_resolve(int path, uint8_t *way_out)
{
    uint8_t way;

    if (way_out == 0) {
        return -1;
    }

    /* 从 way1 开始依次判断，选第一条不经过封锁格的路线。 */
    for (way = 1U; way <= PATHWAY_MAX_WAY; ++way) {
        if (pathway_select_blocked(path, (int)way) == 0) {
            *way_out = way;
            return 0;
        }
    }

    /* 该组所有 way 都被堵，或根本没有登记。 */
    return -1;
}

int pathway_select_plan(uint8_t way_out[8])
{
    int path;

    if (way_out == 0) {
        return -1;
    }

    for (path = 0; path < 8; ++path) {
        if (pathway_select_resolve(path, &way_out[path]) != 0) {
            return -1;
        }
    }

    return 0;
}
