/*
  程序说明: 九节点最短路、停车扫描及四方向平移跑图流程。
  软件环境: Keil MDK / ARM Compiler 5.06u7，STM32Cube HAL，FreeRTOS CMSIS-RTOS2。
  硬件环境: STM32F407ZET6 机械臂与麦克纳姆移动平台。
  日    期: 2026-10-23
*/

#include "Route.h"
#include "chassis_control.h"
#include "cmsis_os.h"
#include "main.h"
#include "ultrasonic_task.h"

#include <math.h>
#include <stddef.h>

/* 路网、底盘动作与测距参数。对外可配置的起点、障碍数和路段长度在 Route.h。 */
#define ROUTE_HEADING_STATE_COUNT (ROUTE_NODE_COUNT * 4U)
#define ROUTE_EDGE_MM ((float)ROUTE_EDGE_LENGTH_MM)
#define ROUTE_B_DOCK_MM (100.0f) /* B 路口中心向北靠近物料盘 10 cm。 */
#define ROUTE_ACC_RPM_S (100.0f)
#define ROUTE_DEC_RPM_S (150.0f)
#define ROUTE_MAX_RPM (800.0f)
#define ROUTE_SCAN_TIMEOUT_MS (1800U)
#define ROUTE_MAX_DECISIONS (48U)

/* 底盘函数返回后，用 OPS9 连续两次位姿稳定来确认已经停稳。 */
#define ROUTE_SENSOR_IDLE_WAIT_MS (150U)
#define ROUTE_SETTLE_WAIT_MS (1200U)
#define ROUTE_SETTLE_POLL_MS (40U)
#define ROUTE_SETTLE_STABLE_SAMPLES (2U)
#define ROUTE_SETTLE_POSITION_MM (3.0f)
#define ROUTE_SETTLE_YAW_DEG (1.0f)

/* 场地 2400 mm 正方形，850 mm 九宫格居中；仅回波过滤边界内缩 150 mm。
 * 探头相对车中心的安装偏移暂按 140 mm，装车后需实测。 */
#define ROUTE_FIELD_MM (2400.0f)
#define ROUTE_GRID_MARGIN_MM ((ROUTE_FIELD_MM - 2.0f * ROUTE_EDGE_MM) * 0.5f)
#define ROUTE_BOUNDARY_INSET_MM (150.0f)
#define ROUTE_FRONT_SENSOR_OFFSET_MM (140.0f)
#define ROUTE_LEFT_SENSOR_OFFSET_MM (140.0f)
#define ROUTE_REAR_SENSOR_OFFSET_MM (140.0f)
#define ROUTE_BOUNDARY_TOLERANCE_MM (60.0f)

typedef struct { RouteNode_t a; RouteNode_t b; } RouteEdge_t;

/* 路口扫描结果：不确定、可走、路段有障碍、相邻节点有障碍。 */
typedef enum
{
    SCAN_UNCERTAIN = 0U,
    SCAN_CLEAR,
    SCAN_EDGE_BLOCKED,
    SCAN_NODE_BLOCKED
} ScanClass_t;

/* 9 个节点、12 条相邻路段；双向通行，路段长度暂按 850 mm。 */
static const RouteEdge_t edges[12] = {
    {ROUTE_A, ROUTE_B}, {ROUTE_B, ROUTE_C},
    {ROUTE_D, ROUTE_E}, {ROUTE_E, ROUTE_F},
    {ROUTE_G, ROUTE_H}, {ROUTE_H, ROUTE_I},
    {ROUTE_A, ROUTE_D}, {ROUTE_D, ROUTE_G},
    {ROUTE_B, ROUTE_E}, {ROUTE_E, ROUTE_H},
    {ROUTE_C, ROUTE_F}, {ROUTE_F, ROUTE_I}
};

/* 跑图状态集中放在文件开头，Keil Watch 可查看 route_nav_status。 */
volatile Route_Status_t route_nav_status;
static RouteGraph_t graph;
static RouteNode_t current_node;
static RouteHeading_t heading;
static uint8_t route_b_docked; /* 逻辑节点仍为 B，实车中心位于 B 北侧 100 mm。 */
static uint16_t confirmed_edge_mask;
static uint16_t confirmed_node_mask;

/* 地图查询与最短路实现。 */
/*
  函数说明: 查找两个相邻地图节点之间的无向边下标。
  调用示例: RouteGraph_EdgeIndex(a, b);
  参数意义: a 为道路第一个端点。
            b 为道路第二个端点。
*/
static int8_t RouteGraph_EdgeIndex(RouteNode_t a, RouteNode_t b)
{
    uint8_t i;
    for (i = 0U; i < 12U; ++i)
    {
        if (((edges[i].a == a) && (edges[i].b == b)) ||
            ((edges[i].a == b) && (edges[i].b == a)))
        {
            return (int8_t)i;
        }
    }
    return -1;
}

/*
  函数说明: 初始化九节点地图的节点状态和十二条边的通行状态。
  调用示例: RouteGraph_Init(graph);
  参数意义: graph 为九节点地图及占用状态。
*/
void RouteGraph_Init(RouteGraph_t *graph)
{
    /* 开始一轮任务时清空占用图：未知不等于已确认可走。 */
    uint8_t i;
    if (graph == NULL) return;
    for (i = 0U; i < ROUTE_NODE_COUNT; ++i) graph->node[i] = ROUTE_UNKNOWN;
    for (i = 0U; i < 12U; ++i) graph->edge[i] = ROUTE_UNKNOWN;
}

/*
  函数说明: 取得指定节点在某一朝向上的相邻节点；越界返回 0。
  调用示例: RouteGraph_Neighbor(from, direction, neighbor);
  参数意义: from 为路径起点节点。
            direction 为方向枚举。
            neighbor 为输出相邻地图节点。
*/
uint8_t RouteGraph_Neighbor(RouteNode_t from, RouteHeading_t direction,
                            RouteNode_t *neighbor)
{
    /* 九宫格边缘朝场外没有相邻节点，外围栏不应登记成地图节点。 */
    uint8_t row;
    uint8_t col;
    if ((from >= ROUTE_NODE_COUNT) || (neighbor == NULL)) return 0U;
    row = (uint8_t)from / 3U;
    col = (uint8_t)from % 3U;
    switch (direction)
    {
    case ROUTE_NORTH: if (row == 0U) return 0U; *neighbor = (RouteNode_t)(from - 3U); break;
    case ROUTE_EAST:  if (col == 2U) return 0U; *neighbor = (RouteNode_t)(from + 1U); break;
    case ROUTE_SOUTH: if (row == 2U) return 0U; *neighbor = (RouteNode_t)(from + 3U); break;
    case ROUTE_WEST:  if (col == 0U) return 0U; *neighbor = (RouteNode_t)(from - 1U); break;
    default: return 0U;
    }
    return 1U;
}

/*
  函数说明: 更新地图中一条无向边的占用状态。
  调用示例: RouteGraph_SetEdge(graph, a, b, state);
  参数意义: graph 为九节点地图及占用状态。
            a 为道路第一个端点。
            b 为道路第二个端点。
            state 为状态值或状态快照。
*/
void RouteGraph_SetEdge(RouteGraph_t *graph, RouteNode_t a,
                        RouteNode_t b, RouteOccupancy_t state)
{
    int8_t index = RouteGraph_EdgeIndex(a, b);
    if ((graph != NULL) && (index >= 0)) graph->edge[(uint8_t)index] = state;
}

/*
  函数说明: 查询两个节点之间的通行状态。
  调用示例: RouteGraph_GetEdge(graph, a, b);
  参数意义: graph 为九节点地图及占用状态。
            a 为道路第一个端点。
            b 为道路第二个端点。
*/
RouteOccupancy_t RouteGraph_GetEdge(const RouteGraph_t *graph,
                                    RouteNode_t a, RouteNode_t b)
{
    int8_t index = RouteGraph_EdgeIndex(a, b);
    if ((graph == NULL) || (index < 0)) return ROUTE_BLOCKED;
    return graph->edge[(uint8_t)index];
}

/*
  函数说明: 更新一个地图节点的占用状态。
  调用示例: RouteGraph_SetNode(graph, node, state);
  参数意义: graph 为九节点地图及占用状态。
            node 为地图节点。
            state 为状态值或状态快照。
*/
void RouteGraph_SetNode(RouteGraph_t *graph, RouteNode_t node,
                        RouteOccupancy_t state)
{
    if ((graph != NULL) && (node < ROUTE_NODE_COUNT)) graph->node[node] = state;
}

/*
  函数说明: 求相邻两节点之间的地图行进朝向。
  调用示例: RouteGraph_Direction(from, to, direction);
  参数意义: from 为路径起点节点。
            to 为路径终点节点。
            direction 为方向枚举。
*/
uint8_t RouteGraph_Direction(RouteNode_t from, RouteNode_t to,
                             RouteHeading_t *direction)
{
    uint8_t d;
    RouteNode_t neighbor;
    if (direction == NULL) return 0U;
    for (d = 0U; d < 4U; ++d)
    {
        if ((RouteGraph_Neighbor(from, (RouteHeading_t)d, &neighbor) != 0U) &&
            (neighbor == to))
        {
            *direction = (RouteHeading_t)d;
            return 1U;
        }
    }
    return 0U;
}

/*
  函数说明: 执行最短路搜索，输出当前位置走向目标的下一节点。
  调用示例: RouteGraph_Next(graph, from, goal, next);
  参数意义: graph 为九节点地图及占用状态。
            from 为路径起点节点。
            goal 为路径目标节点。
            next 为下一地图节点。
*/
uint8_t RouteGraph_Next(const RouteGraph_t *graph, RouteNode_t from,
                        RouteNode_t goal, RouteNode_t *next)
{
    /* 朴素 Dijkstra：过滤已封闭的节点和路段，返回最短路的第一跳。
     * 是否扫描未知路，由执行层根据已识别障碍数量决定。 */
    uint16_t distance[ROUTE_NODE_COUNT];
    uint8_t used[ROUTE_NODE_COUNT] = {0};
    RouteNode_t first[ROUTE_NODE_COUNT];
    uint8_t i;
    uint8_t j;
    uint8_t k;
    uint8_t best;
    uint16_t candidate;
    RouteNode_t other;

    if ((graph == NULL) || (next == NULL) || (from >= ROUTE_NODE_COUNT) ||
        (goal >= ROUTE_NODE_COUNT) || (graph->node[goal] == ROUTE_BLOCKED) ||
        (from == goal)) return 0U;
    for (i = 0U; i < ROUTE_NODE_COUNT; ++i)
    {
        distance[i] = 0xFFFFU;
        first[i] = ROUTE_NODE_COUNT;
    }
    distance[from] = 0U;
    for (i = 0U; i < ROUTE_NODE_COUNT; ++i)
    {
        best = ROUTE_NODE_COUNT;
        for (j = 0U; j < ROUTE_NODE_COUNT; ++j)
        {
            if ((used[j] == 0U) && (distance[j] != 0xFFFFU) &&
                ((best == ROUTE_NODE_COUNT) || (distance[j] < distance[best])))
            {
                best = j;
            }
        }
        if (best == ROUTE_NODE_COUNT) break;
        if (best == goal) break;
        used[best] = 1U;
        for (k = 0U; k < 12U; ++k)
        {
            if ((graph->edge[k] == ROUTE_BLOCKED) ||
                ((edges[k].a != best) && (edges[k].b != best))) continue;
            other = (edges[k].a == best) ? edges[k].b : edges[k].a;
            if ((used[other] != 0U) || (graph->node[other] == ROUTE_BLOCKED)) continue;
            /* 距离代价只取道路长度；不再给外圈人为加 1，保证最短路。 */
            candidate = (uint16_t)(distance[best] + ROUTE_EDGE_LENGTH_MM);
            if (candidate < distance[other])
            {
                distance[other] = candidate;
                first[other] = (best == from) ? other : first[best];
            }
        }
    }
    if (first[goal] == ROUTE_NODE_COUNT) return 0U;
    *next = first[goal];
    return 1U;
}

/* 位置和车头朝向共同作为搜索状态；每条边都允许前后左右平移。
 * 路程优先，等长时才比较转角和动作次数；任务点朝向在最后一段平移中完成。 */
static uint8_t Route_QuarterTurns(RouteHeading_t from, RouteHeading_t to)
{
    uint8_t delta = (uint8_t)(((uint8_t)to + 4U - (uint8_t)from) % 4U);
    return delta <= 2U ? delta : (uint8_t)(4U - delta);
}

typedef struct
{
    uint16_t distance;
    uint8_t turns;
    uint8_t actions;
    uint8_t first_turn;
    uint8_t outer;
} RouteCost_t;

static uint8_t Route_CostLess(const RouteCost_t *a, const RouteCost_t *b)
{
    /* 路程绝对优先；等长时才依次比较总转角、转向次数和起步转角。 */
    if (a->distance != b->distance) return a->distance < b->distance;
    if (a->turns != b->turns) return a->turns < b->turns;
    if (a->actions != b->actions) return a->actions < b->actions;
    if (a->first_turn != b->first_turn) return a->first_turn < b->first_turn;
    return a->outer < b->outer;
}

/* B 是本次任务的终点或已靠站的出发点时，把实际多走的距离计入最短路。
 * 从 E 进出是直行 950 mm；从 A/C 侧向进出是横向 850 mm 加北向 100 mm。 */
static uint16_t Route_StepDistance(RouteNode_t search_start,
    RouteNode_t node, RouteNode_t other, RouteNode_t goal)
{
    if (((other == ROUTE_B) && (goal == ROUTE_B)) ||
        ((node == ROUTE_B) && (node == search_start) &&
         (route_b_docked != 0U)))
    {
        if ((node == ROUTE_E) || (other == ROUTE_E))
            return (uint16_t)(ROUTE_EDGE_MM + ROUTE_B_DOCK_MM);
        return (uint16_t)(sqrtf(ROUTE_EDGE_MM * ROUTE_EDGE_MM +
                                 ROUTE_B_DOCK_MM * ROUTE_B_DOCK_MM) + 0.5f);
    }
    return ROUTE_EDGE_LENGTH_MM;
}

static uint8_t RouteGraph_NextWithHeading(const RouteGraph_t *map,
    RouteNode_t from, RouteHeading_t from_heading, RouteNode_t goal,
    RouteHeading_t goal_heading, RouteNode_t *next,
    RouteHeading_t *scan_heading, RouteHeading_t *end_heading)
{
    RouteCost_t cost[ROUTE_HEADING_STATE_COUNT];
    RouteCost_t candidate;
    uint8_t used[ROUTE_HEADING_STATE_COUNT] = {0U};
    RouteNode_t first[ROUTE_HEADING_STATE_COUNT];
    RouteHeading_t first_scan[ROUTE_HEADING_STATE_COUNT];
    RouteHeading_t first_end[ROUTE_HEADING_STATE_COUNT];
    RouteHeading_t scan_options[2];
    uint8_t i, j, k, option, wanted_index;
    uint8_t best, start, candidate_state, goal_state, option_count;
    uint8_t scan_turn, move_turn;
    RouteNode_t node, other;
    RouteHeading_t travel, body_heading, wanted;

    if (map == NULL || next == NULL || scan_heading == NULL ||
        end_heading == NULL ||
        from >= ROUTE_NODE_COUNT ||
        goal >= ROUTE_NODE_COUNT || from == goal ||
        map->node[goal] == ROUTE_BLOCKED) return 0U;
    start = (uint8_t)((uint8_t)from * 4U + (uint8_t)from_heading);
    for (i = 0U; i < ROUTE_HEADING_STATE_COUNT; ++i)
    {
        cost[i].distance = 0xFFFFU;
        cost[i].turns = 0xFFU;
        cost[i].actions = 0xFFU;
        cost[i].first_turn = 0xFFU;
        cost[i].outer = 0xFFU;
        first[i] = ROUTE_NODE_COUNT;
        first_scan[i] = ROUTE_NORTH;
        first_end[i] = ROUTE_NORTH;
    }
    cost[start].distance = 0U;
    cost[start].turns = 0U;
    cost[start].actions = 0U;
    cost[start].first_turn = 0U;
    cost[start].outer = 0U;
    for (i = 0U; i < ROUTE_HEADING_STATE_COUNT; ++i)
    {
        best = ROUTE_HEADING_STATE_COUNT;
        for (j = 0U; j < ROUTE_HEADING_STATE_COUNT; ++j)
        {
            if (used[j] == 0U && cost[j].distance != 0xFFFFU &&
                (best == ROUTE_HEADING_STATE_COUNT ||
                 Route_CostLess(&cost[j], &cost[best]) != 0U))
                best = j;
        }
        if (best == ROUTE_HEADING_STATE_COUNT) break;
        used[best] = 1U;
        node = (RouteNode_t)(best / 4U);
        body_heading = (RouteHeading_t)(best % 4U);
        for (k = 0U; k < 12U; ++k)
        {
            if (map->edge[k] == ROUTE_BLOCKED ||
                (edges[k].a != node && edges[k].b != node)) continue;
            other = edges[k].a == node ? edges[k].b : edges[k].a;
            if (map->node[other] == ROUTE_BLOCKED ||
                RouteGraph_Direction(node, other, &travel) == 0U) continue;
            /* 仅候选路在车身右侧且尚需扫描时，才为看路原地转 90 度。
             * 转后可用前探头或后探头，选后续总转角较小的一种。 */
            option_count = 1U;
            scan_options[0] = body_heading;
            if (map->edge[k] == ROUTE_UNKNOWN &&
                route_nav_status.active_scan_suppressed == 0U &&
                travel == (RouteHeading_t)(((uint8_t)body_heading + 1U) % 4U))
            {
                scan_options[0] = travel;
                scan_options[1] =
                    (RouteHeading_t)(((uint8_t)travel + 2U) % 4U);
                option_count = 2U;
            }
            for (option = 0U; option < option_count; ++option)
            {
                scan_turn = Route_QuarterTurns(body_heading, scan_options[option]);
                for (wanted_index = 0U; wanted_index < 4U; ++wanted_index)
                {
                    wanted = (RouteHeading_t)wanted_index;
                    candidate_state =
                        (uint8_t)((uint8_t)other * 4U + wanted_index);
                    move_turn = Route_QuarterTurns(scan_options[option], wanted);
                    candidate = cost[best];
                    candidate.distance = (uint16_t)(candidate.distance +
                        Route_StepDistance(from, node, other, goal));
                    candidate.turns =
                        (uint8_t)(candidate.turns + scan_turn + move_turn);
                    candidate.actions = (uint8_t)(candidate.actions +
                        (scan_turn != 0U) + (move_turn != 0U));
                    if (best == start)
                        candidate.first_turn =
                            scan_turn != 0U ? scan_turn : move_turn;
                    candidate.outer = (uint8_t)(candidate.outer +
                        ((k == 2U || k == 3U || k == 8U || k == 9U) ? 0U : 1U));
                    if (Route_CostLess(&candidate, &cost[candidate_state]) != 0U)
                    {
                        cost[candidate_state] = candidate;
                        first[candidate_state] = best == start ? other : first[best];
                        first_scan[candidate_state] =
                            best == start ? scan_options[option] : first_scan[best];
                        first_end[candidate_state] =
                            best == start ? wanted : first_end[best];
                    }
                }
            }
        }
    }
    goal_state = (uint8_t)((uint8_t)goal * 4U + (uint8_t)goal_heading);
    if (cost[goal_state].distance == 0xFFFFU ||
        first[goal_state] >= ROUTE_NODE_COUNT)
        return 0U;
    *next = first[goal_state];
    *scan_heading = first_scan[goal_state];
    *end_heading = first_end[goal_state];
    return 1U;
}
/* 底盘跑图主流程：C 或 I 启停位出发，按 F→B→H→D→B→H→D→原启停位行驶。
 * 只在停稳的节点检查准备进入的未知路段；
 * 本文件暂不控制机械臂和二维码识别。 */

static void Route_UpdateObstacleCount(void)
{
    uint8_t i, count = 0U;
    for (i = 0U; i < ROUTE_NODE_COUNT; ++i)
        if ((confirmed_node_mask & (uint16_t)(1U << i)) != 0U) ++count;
    for (i = 0U; i < 12U; ++i)
        if ((confirmed_edge_mask & (uint16_t)(1U << i)) != 0U) ++count;
    route_nav_status.confirmed_obstacles = count;
    /* 达到本轮设置的数量后，路口不再启动探头；行驶中始终不测距。 */
    route_nav_status.active_scan_suppressed =
        count >= route_nav_status.expected_obstacles;
    if (route_nav_status.active_scan_suppressed != 0U)
        UltrasonicTask_SetScanEnabled(0U);
}

static void Route_RecordEdgeObstacle(RouteNode_t a, RouteNode_t b)
{
    int8_t index = RouteGraph_EdgeIndex(a, b);
    if (index < 0) return;
    /* 已确认在端点的同一个障碍，不因入口路段也被封闭而重复计数。 */
    if ((confirmed_node_mask & (uint16_t)((1U << a) | (1U << b))) == 0U)
        confirmed_edge_mask |= (uint16_t)(1U << (uint8_t)index);
    Route_UpdateObstacleCount();
}

static void Route_RecordNodeObstacle(RouteNode_t node)
{
    uint8_t i;
    if (node >= ROUTE_NODE_COUNT) return;
    confirmed_node_mask |= (uint16_t)(1U << node);
    /* 相邻路段若先被误归为路段障碍，归并到这个已确认节点。
     * 归并最多使扫描多做几次，不会提前宣布已找齐全部障碍。 */
    for (i = 0U; i < 12U; ++i)
        if (edges[i].a == node || edges[i].b == node)
            confirmed_edge_mask &= (uint16_t)~(1U << i);
    Route_UpdateObstacleCount();
}

static float Route_NodeX(RouteNode_t node)
{
    return ROUTE_GRID_MARGIN_MM + (float)((uint8_t)node % 3U) * ROUTE_EDGE_MM;
}

static float Route_NodeY(RouteNode_t node)
{
    return ROUTE_FIELD_MM - ROUTE_GRID_MARGIN_MM -
           (float)((uint8_t)node / 3U) * ROUTE_EDGE_MM;
}

static float Route_BoundaryDistance(float x, float y, RouteHeading_t direction)
{
    if (direction == ROUTE_NORTH) return ROUTE_FIELD_MM - ROUTE_BOUNDARY_INSET_MM - y;
    if (direction == ROUTE_EAST) return ROUTE_FIELD_MM - ROUTE_BOUNDARY_INSET_MM - x;
    if (direction == ROUTE_SOUTH) return y - ROUTE_BOUNDARY_INSET_MM;
    return x - ROUTE_BOUNDARY_INSET_MM;
}

static float Route_SensorOffset(HCSR04_Channel_t channel)
{
    if (channel == HCSR04_FRONT) return ROUTE_FRONT_SENSOR_OFFSET_MM;
    if (channel == HCSR04_LEFT) return ROUTE_LEFT_SENSOR_OFFSET_MM;
    return ROUTE_REAR_SENSOR_OFFSET_MM;
}

/* HC-SR04 没有回波角度；用内缩后的虚拟边界排除围栏回波。
 * 近于物理围栏最小可能距离的回波仍按障碍处理，避免内缩后漏掉近障。
 * 外侧方向无地图邻居时在扫描入口直接忽略。 */
static uint8_t Route_IsBoundaryEcho(float car_x, float car_y,
    RouteHeading_t direction, HCSR04_Channel_t channel, uint16_t distance_mm)
{
    float remaining = Route_BoundaryDistance(car_x, car_y, direction) -
                      Route_SensorOffset(channel);
    float nearest_real_wall = ROUTE_GRID_MARGIN_MM - Route_SensorOffset(channel);
    if ((float)distance_mm < nearest_real_wall - ROUTE_BOUNDARY_TOLERANCE_MM)
        return 0U;
    return remaining <= ROUTE_BOUNDARY_TOLERANCE_MM ||
           (float)distance_mm >= remaining - ROUTE_BOUNDARY_TOLERANCE_MM;
}

/* 地图朝向按北、东、南、西；底盘 yaw 正值为逆时针。 */
static float Route_TurnYaw(RouteHeading_t from, RouteHeading_t to)
{
    uint8_t clockwise = (uint8_t)(((uint8_t)to + 4U - (uint8_t)from) % 4U);
    if (clockwise == 1U) return -90.0f;
    if (clockwise == 2U) return 180.0f;
    if (clockwise == 3U) return 90.0f;
    return 0.0f;
}

/* 物料盘靠站方向固定为地图北方；换算成发令瞬间车体的 X/Y。 */
static void Route_AddNorthOffset(float north_mm, RouteHeading_t body_heading,
    float *x, float *y)
{
    if (body_heading == ROUTE_NORTH) *y += north_mm;
    else if (body_heading == ROUTE_EAST) *x -= north_mm;
    else if (body_heading == ROUTE_SOUTH) *y -= north_mm;
    else *x += north_mm; /* 车头朝西时，车体右方就是地图北方。 */
}

/* 顺序动作结束后检查实际位姿，停稳才允许下一次扫描。 */
static uint8_t Route_WaitForSettle(void)
{
    ChassisControlState_t state;
    ChassisPose_t previous = {0.0f, 0.0f, 0.0f};
    uint32_t started = HAL_GetTick();
    uint8_t have_previous = 0U, stable = 0U;
    float yaw_delta;
    while ((uint32_t)(HAL_GetTick() - started) < ROUTE_SETTLE_WAIT_MS)
    {
        ChassisControl_GetState(&state);
        if (state.mode == CHASSIS_CONTROL_FAULT) return 0U;
        if (state.origin_valid != 0U &&
            state.ops9_age_ms <= CHASSIS_SENSOR_FRESH_MS &&
            state.hw101_age_ms <= CHASSIS_SENSOR_FRESH_MS &&
            (state.mode == CHASSIS_CONTROL_POSE ||
             state.mode == CHASSIS_CONTROL_STOP))
        {
            yaw_delta = state.current_pose.yaw_deg - previous.yaw_deg;
            if (yaw_delta > 180.0f) yaw_delta -= 360.0f;
            if (yaw_delta < -180.0f) yaw_delta += 360.0f;
            if (have_previous != 0U &&
                fabsf(state.current_pose.x_mm - previous.x_mm) <=
                    ROUTE_SETTLE_POSITION_MM &&
                fabsf(state.current_pose.y_mm - previous.y_mm) <=
                    ROUTE_SETTLE_POSITION_MM &&
                fabsf(yaw_delta) <= ROUTE_SETTLE_YAW_DEG)
            {
                if (++stable >= ROUTE_SETTLE_STABLE_SAMPLES) return 1U;
            }
            else stable = 0U;
            previous = state.current_pose;
            have_previous = 1U;
        }
        else { stable = 0U; have_previous = 0U; }
        osDelay(ROUTE_SETTLE_POLL_MS);
    }
    return 0U;
}

/* 一次命令同时控制 X/Y/yaw；移动中停止测距，结束后等待车体停稳。 */
static uint8_t Route_Move(float x, float y, float yaw)
{
    uint32_t started = HAL_GetTick();
    UltrasonicTask_SetScanEnabled(0U);
    while (UltrasonicTask_IsIdle() == 0U)
    {
        if ((uint32_t)(HAL_GetTick() - started) >=
            ROUTE_SENSOR_IDLE_WAIT_MS)
        {
            route_nav_status.result = ROUTE_NAV_SCAN_FAULT;
            ChassisControl_Stop();
            return 0U;
        }
        osDelay(5U);
    }
    if (ChassisControl_MoveRelativeSequential(x, y, yaw,
            ROUTE_ACC_RPM_S, ROUTE_DEC_RPM_S, ROUTE_MAX_RPM) == 0U ||
        Route_WaitForSettle() == 0U)
    {
        route_nav_status.result = ROUTE_NAV_MOVE_FAILED;
        ChassisControl_Stop();
        return 0U;
    }
    return 1U;
}

/*
  函数说明: 通过底盘相对转向接口将车头转到所需地图朝向。
  调用示例: Route_Face(wanted);
  参数意义: wanted 为期望地图朝向。
*/
static uint8_t Route_Face(RouteHeading_t wanted)
{
    float yaw = Route_TurnYaw(heading, wanted);
    if ((yaw != 0.0f) && (Route_Move(0.0f, 0.0f, yaw) == 0U)) return 0U;
    heading = wanted;
    route_nav_status.heading = heading;
    return 1U;
}

/*
  函数说明: 根据测距状态和距离门限将扫描结果分类为可通行、受阻或无效。
  调用示例: Route_Classify(reading);
  参数意义: reading 为测距结果、状态、采样时刻与序号。
*/
static ScanClass_t Route_Classify(const HCSR04_Reading_t *reading)
{
    /* 距离单位为 mm：20～50 cm 归入路段；55～75 cm 归入相邻节点。
     * 50～55 cm 留作模糊区。近于 20 cm 也按路段封闭，避免漏掉近障碍。
     * 无回波只作为暂时未发现近障；必须实测能否稳定识别黑色圆柱。 */
    if (reading->status == HCSR04_NO_ECHO) return SCAN_CLEAR;
    if (reading->status != HCSR04_VALID) return SCAN_UNCERTAIN;
    if (reading->distance_mm <= 500U) return SCAN_EDGE_BLOCKED;
    if (reading->distance_mm < 550U) return SCAN_UNCERTAIN;
    if (reading->distance_mm <= 750U) return SCAN_NODE_BLOCKED;
    return SCAN_CLEAR;
}

/* 只在停车路口对候选方向应用边界与距离分类规则。 */
static ScanClass_t Route_ClassifyAtNode(RouteNode_t at, RouteHeading_t direction,
    HCSR04_Channel_t channel, const HCSR04_Reading_t *reading)
{
    HCSR04_Reading_t adjusted = *reading;
    float car_y = Route_NodeY(at);
    if ((at == ROUTE_B) && (route_b_docked != 0U))
        car_y += ROUTE_B_DOCK_MM;
    if (reading->status == HCSR04_VALID &&
        Route_IsBoundaryEcho(Route_NodeX(at), car_y, direction,
                             channel, reading->distance_mm) != 0U)
    {
        ++route_nav_status.boundary_filtered_count;
        return SCAN_CLEAR;
    }
    /* B 已向北靠站 100 mm；南北方向读数换算回节点中心的距离门限。 */
    if ((at == ROUTE_B) && (route_b_docked != 0U) &&
        (reading->status == HCSR04_VALID))
    {
        if (direction == ROUTE_SOUTH)
            adjusted.distance_mm = reading->distance_mm >
                (uint16_t)ROUTE_B_DOCK_MM ?
                (uint16_t)(reading->distance_mm - (uint16_t)ROUTE_B_DOCK_MM) : 0U;
        else if (direction == ROUTE_NORTH &&
                 reading->distance_mm <= (uint16_t)(65535U - (uint16_t)ROUTE_B_DOCK_MM))
            adjusted.distance_mm =
                (uint16_t)(reading->distance_mm + (uint16_t)ROUTE_B_DOCK_MM);
    }
    return Route_Classify(&adjusted);
}

/*
  函数说明: 等待指定探头的多次新测量，按既定扫描规则判断道路状态。
  调用示例: Route_SampleDirection(at, direction, channel);
  参数意义: at/direction 为扫描的当前节点和道路方向。
            channel 为当前朝向的前、左或后方探头。
*/
static ScanClass_t Route_SampleDirection(RouteNode_t at,
    RouteHeading_t direction, HCSR04_Channel_t channel)
{
    /* 只取本次调用后产生的新测量，最多三次；前两次相同就提前结束。 */
    uint8_t count[4] = {0U, 0U, 0U, 0U};
    uint8_t samples = 0U;
    uint32_t last_sequence;
    uint32_t start_ms = HAL_GetTick();
    HCSR04_Reading_t reading;
    ScanClass_t category;
    uint8_t i;

    UltrasonicTask_SetFocus(channel, 1U);
    UltrasonicTask_SetScanEnabled(1U);
    UltrasonicTask_GetReading(channel, &reading);
    last_sequence = reading.sequence;
    while ((samples < 3U) &&
           ((uint32_t)(HAL_GetTick() - start_ms) < ROUTE_SCAN_TIMEOUT_MS))
    {
        UltrasonicTask_GetReading(channel, &reading);
        if (reading.sequence != last_sequence)
        {
            last_sequence = reading.sequence;
            category = Route_ClassifyAtNode(at, direction, channel, &reading);
            if (reading.status == HCSR04_VALID)
                route_nav_status.last_scan_distance_mm = reading.distance_mm;
            ++count[category];
            ++samples;
            if (category != SCAN_UNCERTAIN && count[category] >= 2U)
            {
                UltrasonicTask_SetScanEnabled(0U);
                UltrasonicTask_SetFocus(channel, 0U);
                return category;
            }
        }
        else
        {
            osDelay(5U);
        }
    }
    UltrasonicTask_SetScanEnabled(0U);
    UltrasonicTask_SetFocus(channel, 0U);
    if (samples < 3U) return SCAN_UNCERTAIN;
    for (i = 1U; i < 4U; ++i)
    {
        if (count[i] >= 2U) return (ScanClass_t)i;
    }
    return SCAN_UNCERTAIN;
}

/*
  函数说明: 把指定节点朝向的探头扫描结果写入地图。
  调用示例: Route_ApplyScan(at, direction, channel);
  参数意义: at 为执行扫描的地图节点。
            direction 为方向枚举。
            channel 为前方、左侧或后方探头枚举。
*/
static void Route_ApplyScan(RouteNode_t at, RouteHeading_t direction,
                                HCSR04_Channel_t channel)
{
    RouteNode_t neighbor;
    ScanClass_t observed;
    /* 朝地图外的方向没有邻居，不把外围挡板登记成障碍节点。 */
    if (RouteGraph_Neighbor(at, direction, &neighbor) == 0U) return;
    observed = Route_SampleDirection(at, direction, channel);
    if (observed == SCAN_NODE_BLOCKED)
    {
        RouteGraph_SetNode(&graph, neighbor, ROUTE_BLOCKED);
        RouteGraph_SetEdge(&graph, at, neighbor, ROUTE_BLOCKED);
        Route_RecordNodeObstacle(neighbor);
    }
    else if (observed == SCAN_EDGE_BLOCKED)
    {
        RouteGraph_SetEdge(&graph, at, neighbor, ROUTE_BLOCKED);
        Route_RecordEdgeObstacle(at, neighbor);
    }
    else if (observed == SCAN_CLEAR)
    {
        /* 比赛障碍物视为本轮静止：之前判为封闭的节点或边不因一次空读重开。 */
        if (graph.node[neighbor] == ROUTE_UNKNOWN)
            RouteGraph_SetNode(&graph, neighbor, ROUTE_CLEAR);
        if ((graph.node[neighbor] != ROUTE_BLOCKED) &&
            (RouteGraph_GetEdge(&graph, at, neighbor) != ROUTE_BLOCKED))
        {
            RouteGraph_SetEdge(&graph, at, neighbor, ROUTE_CLEAR);
        }
    }
    else
    {
        /* 模糊读数采取保守处理：本次不走这条边。 */
        ++route_nav_status.uncertain_scan_count;
        RouteGraph_SetEdge(&graph, at, neighbor, ROUTE_BLOCKED);
    }
}

/*
  函数说明: 只检查最短路准备进入的那条路；已确认畅通的路不重复扫描。
  车头、左侧或车尾探头已对准时直接测；右侧才转到目标方向。
  调用示例: Route_ScanSelectedEdge(direction, scan_heading);
  参数意义: direction 为道路方向；scan_heading 为需要转向扫描时的车头朝向。
*/
static uint8_t Route_ScanSelectedEdge(RouteHeading_t direction,
    RouteHeading_t scan_heading)
{
    HCSR04_Channel_t channel;
    RouteHeading_t left =
        (RouteHeading_t)(((uint8_t)heading + 3U) % 4U);
    RouteHeading_t rear =
        (RouteHeading_t)(((uint8_t)heading + 2U) % 4U);

    if (direction == heading) channel = HCSR04_FRONT;
    else if (direction == left) channel = HCSR04_LEFT;
    else if (direction == rear) channel = HCSR04_REAR;
    else
    {
        /* 候选路在车体右侧：只转 90 度，选转后朝向决定前探头或后探头。 */
        if (Route_Face(scan_heading) == 0U) return 0U;
        channel = scan_heading == direction ? HCSR04_FRONT : HCSR04_REAR;
    }
    ++route_nav_status.selected_scan_count;
    Route_ApplyScan(current_node, direction, channel);
    return 1U;
}

static RouteHeading_t Route_ServiceHeading(RouteNode_t node)
{
    if (node == ROUTE_B) return ROUTE_NORTH;
    if (node == ROUTE_H || node == ROUTE_F) return ROUTE_SOUTH;
    return ROUTE_WEST; /* D 和最终返回的 C/I 都朝西。 */
}

/* 同一直线最多跨两个相邻路段。未找齐障碍时，第二段必须已确认畅通；
 * 找齐后允许免扫直行。若第一段末需要转向，则仍分段执行。 */
static void Route_ExtendStraightRun(RouteNode_t target, RouteNode_t first,
    RouteHeading_t direction, RouteHeading_t start_heading,
    RouteHeading_t first_end_heading, RouteNode_t *end, uint8_t *count,
    RouteHeading_t *end_heading)
{
    RouteNode_t candidate;
    RouteHeading_t candidate_direction, scan_heading, candidate_end;
    *end = first;
    *count = 1U;
    *end_heading = first_end_heading;
    if (first == target || first_end_heading != start_heading) return;
    if (RouteGraph_NextWithHeading(&graph, first, start_heading, target,
            Route_ServiceHeading(target), &candidate, &scan_heading,
            &candidate_end) == 0U) return;
    if (RouteGraph_Direction(first, candidate, &candidate_direction) == 0U ||
        candidate_direction != direction ||
        graph.node[candidate] == ROUTE_BLOCKED ||
        RouteGraph_GetEdge(&graph, first, candidate) == ROUTE_BLOCKED)
        return;
    if (route_nav_status.active_scan_suppressed == 0U &&
        RouteGraph_GetEdge(&graph, first, candidate) != ROUTE_CLEAR)
        return;
    *end = candidate;
    *count = 2U;
    *end_heading = candidate_end;
}

/*
  函数说明: 只在已停稳的节点扫描下一候选路；畅通后沿灰色道路行驶。
            车身可前后左右平移，终点 yaw 与本段 X/Y 一次完成。
*/
static uint8_t Route_GoTo(RouteNode_t target)
{
    RouteNode_t next, run_end, passed, following;
    RouteHeading_t direction, scan_heading, first_end, run_end_heading;
    RouteOccupancy_t edge_state;
    uint8_t relative_direction, run_count, i, decisions = 0U;
    float dx, dy, length, yaw;
    route_nav_status.target = target;

    while (current_node != target)
    {
        if (++decisions > ROUTE_MAX_DECISIONS)
        {
            route_nav_status.result = ROUTE_NAV_NO_PATH;
            return 0U;
        }
        RouteGraph_SetNode(&graph, current_node, ROUTE_CLEAR);
        if (RouteGraph_NextWithHeading(&graph, current_node, heading, target,
                Route_ServiceHeading(target), &next, &scan_heading,
                &first_end) == 0U ||
            RouteGraph_Direction(current_node, next, &direction) == 0U)
        {
            route_nav_status.result = ROUTE_NAV_NO_PATH;
            return 0U;
        }
        edge_state = RouteGraph_GetEdge(&graph, current_node, next);
        if (edge_state == ROUTE_UNKNOWN &&
            route_nav_status.active_scan_suppressed == 0U)
        {
            /* 扫描若使车身转向，重新规划会把新的实际朝向算进去。 */
            if (Route_ScanSelectedEdge(direction, scan_heading) == 0U) return 0U;
            if (RouteGraph_GetEdge(&graph, current_node, next) != ROUTE_CLEAR ||
                graph.node[next] == ROUTE_BLOCKED)
            {
                route_nav_status.last_blocked_from = current_node;
                route_nav_status.last_blocked_to = next;
                ++route_nav_status.replan_count;
            }
            continue;
        }

        Route_ExtendStraightRun(target, next, direction, heading, first_end,
                                &run_end, &run_count, &run_end_heading);
        length = ROUTE_EDGE_MM * (float)run_count;
        relative_direction =
            (uint8_t)(((uint8_t)direction + 4U - (uint8_t)heading) % 4U);
        dx = 0.0f;
        dy = 0.0f;
        if (relative_direction == 0U) dy = length;       /* 前进 */
        else if (relative_direction == 1U) dx = length;  /* 右横移 */
        else if (relative_direction == 2U) dy = -length; /* 后退 */
        else dx = -length;                                /* 左横移 */
        if ((current_node == ROUTE_B) && (route_b_docked != 0U))
            Route_AddNorthOffset(-ROUTE_B_DOCK_MM, heading, &dx, &dy);
        if ((run_end == ROUTE_B) && (target == ROUTE_B))
            Route_AddNorthOffset(ROUTE_B_DOCK_MM, heading, &dx, &dy);
        yaw = Route_TurnYaw(heading, run_end_heading);
        route_nav_status.move_axis = relative_direction;
        route_nav_status.run_edges = run_count;
        if (Route_Move(dx, dy, yaw) == 0U) return 0U;
        heading = run_end_heading;
        route_nav_status.heading = heading;
        route_b_docked = (run_end == ROUTE_B) && (target == ROUTE_B);
        route_nav_status.b_docked = route_b_docked;

        /* 合并直行后的每条边、每个经过节点都确认可走。 */
        passed = current_node;
        for (i = 0U; i < run_count; ++i)
        {
            if (RouteGraph_Neighbor(passed, direction, &following) == 0U)
            {
                route_nav_status.result = ROUTE_NAV_NO_PATH;
                ChassisControl_Stop();
                return 0U;
            }
            RouteGraph_SetEdge(&graph, passed, following, ROUTE_CLEAR);
            RouteGraph_SetNode(&graph, following, ROUTE_CLEAR);
            passed = following;
        }
        current_node = run_end;
        route_nav_status.current = current_node;
    }
    return 1U;
}

/*
  函数说明: 到达任务节点后确认车头方向；B 的 100 mm 靠站已并入到达动作。
  调用示例: Route_ServicePose(node);
  参数意义: node 为地图节点。
*/
static uint8_t Route_ServicePose(RouteNode_t node)
{
    /* B 的 100 mm 已并入最后一段 X/Y；H、D 仅确认所需朝向。 */
    RouteHeading_t face;
    if (node == ROUTE_B) face = ROUTE_NORTH;
    else if (node == ROUTE_H) face = ROUTE_SOUTH;
    else face = ROUTE_WEST; /* D 点精加工区 */
    if ((node == ROUTE_B) && (route_b_docked == 0U))
    {
        route_nav_status.result = ROUTE_NAV_MOVE_FAILED;
        ChassisControl_Stop();
        return 0U;
    }
    return Route_Face(face);
}

/*
  函数说明: 按配置从启停区 1(C) 或 2(I) 出发并返回，机械臂暂不动作。
  调用示例: Route_RunConfigured(ROUTE_I, 2U);
  参数意义: start_node 为 C 或 I；expected_obstacles 为 0、1 或 2。
*/
uint8_t Route_RunConfigured(RouteNode_t start_node, uint8_t expected_obstacles)
{
    /* 任务顺序固定，最后一站使用本轮起点，不将返程写死为 I。 */
    static const RouteNode_t mission[] = {
        ROUTE_F, ROUTE_B, ROUTE_H, ROUTE_D,
        ROUTE_B, ROUTE_H, ROUTE_D
    };
    uint8_t step;
    float start_x;

    if ((start_node != ROUTE_C && start_node != ROUTE_I) ||
        expected_obstacles > 2U)
    {
        route_nav_status.result = ROUTE_NAV_CONFIG_ERROR;
        return 0U;
    }
    if (UltrasonicTask_Ready() == 0U && UltrasonicTask_Init() == 0U)
    {
        route_nav_status.result = ROUTE_NAV_SCAN_FAULT;
        ChassisControl_Stop();
        return 0U;
    }

    confirmed_node_mask = 0U;
    confirmed_edge_mask = 0U;
    UltrasonicTask_SetScanEnabled(0U);
    UltrasonicTask_SetFocus(HCSR04_FRONT, 0U);
    UltrasonicTask_SetFrontPriority(0U);
    UltrasonicTask_SetFrontOnly(0U);
    RouteGraph_Init(&graph);
    current_node = start_node;
    heading = ROUTE_WEST; /* 两个启停位起步时车头均朝西。 */
    route_b_docked = 0U;
    route_nav_status.result = ROUTE_NAV_RUNNING;
    route_nav_status.current = ROUTE_NODE_COUNT; /* 对中之前还未进入九节点路网。 */
    route_nav_status.heading = heading;
    route_nav_status.start_node = start_node;
    route_nav_status.expected_obstacles = expected_obstacles;
    route_nav_status.active_scan_suppressed = 0U;
    route_nav_status.boundary_filtered_count = 0U;
    route_nav_status.move_axis = 0U;
    route_nav_status.run_edges = 0U;
    route_nav_status.b_docked = 0U;
    route_nav_status.uncertain_scan_count = 0U;

    route_nav_status.selected_scan_count = 0U;
    route_nav_status.replan_count = 0U;
    route_nav_status.last_scan_distance_mm = 0U;
    route_nav_status.last_blocked_from = ROUTE_NODE_COUNT;
    route_nav_status.last_blocked_to = ROUTE_NODE_COUNT;
    Route_UpdateObstacleCount();

    /* 停车位先一次斜行到道路中心，随后才允许地图选路和路口扫描。 */
    start_x = start_node == ROUTE_I ? 190.0f : -190.0f;
    if (Route_Move(start_x, 190.0f, 0.0f) == 0U) return 0U;
    route_nav_status.current = start_node;

    for (step = 0U; step < (uint8_t)(sizeof(mission) / sizeof(mission[0])); ++step)
    {
        route_nav_status.mission_step = step;
        if (Route_GoTo(mission[step]) == 0U)
        {
            ChassisControl_Stop();
            return 0U;
        }
        if ((mission[step] == ROUTE_B) || (mission[step] == ROUTE_H) ||
            (mission[step] == ROUTE_D))
        {
            if (Route_ServicePose(mission[step]) == 0U) return 0U;
        }
        else if (mission[step] == ROUTE_F)
        {
            /* 左侧扫码相机须朝场地东侧二维码挡板，车头在 F 必须朝南。 */
            if (Route_Face(ROUTE_SOUTH) == 0U) return 0U;
        }
        /* 二维码识别和机械臂抓放还未接入本次跑图。 */
    }
    route_nav_status.mission_step = (uint8_t)(sizeof(mission) / sizeof(mission[0]));
    if (Route_GoTo(start_node) == 0U)
    {
        ChassisControl_Stop();
        return 0U;
    }
    if (Route_Face(ROUTE_WEST) == 0U) return 0U;
    /* 返回原启停位：与起步对中动作严格互逆。 */
    if (Route_Move(-start_x, -190.0f, 0.0f) == 0U) return 0U;
    route_nav_status.result = ROUTE_NAV_COMPLETE;
    return 1U;
}

uint8_t Route_Run(void)
{
    return Route_RunConfigured(ROUTE_START_AREA == 1U ? ROUTE_C : ROUTE_I,
                               ROUTE_EXPECTED_OBSTACLES);
}

/*
  函数说明: 执行重构前 paotu_alone 的 14 段固定底盘动作，保留坐标、转角与速度参数。
            此入口沿固定顺序行走；使用超声波避障时调用 Route_Run。
  调用示例: if (!Route_RunFixedSequence()) { ChassisControl_Stop(); }
  参数意义: 无；全部动作成功返回 1，任一步失败则停止并返回 0。
*/
uint8_t Route_RunFixedSequence(void)
{
    static const float actions[][3] = {
        { 190.0f,   190.0f, 0.0f }, /* 启停区到扫码区。 */
				{ 850.0f,   0.0f, -90.0f },
        { -850.0f,     0.0f,   0.0f },
        {    0.0f,  950.0f,   0.0f }, /* 第一次物料盘。 */

        {    0.0f, -1800.0f, 180.0f }, /* 粗加工区。 */
        {    0.0f,  -850.0f,   0.0f },
        {  850.0f,     0.0f, -90.0f }, /* 精加工区。 */
        {    0.0f,  -850.0f,   0.0f },
        { 950.0f,     0.0f, -90.0f }, /* 第二次物料盘。 */
        {    0.0f, -1800.0f, 180.0f },
        {    0.0f,  -850.0f,   0.0f },
        {  850.0f,     0.0f, -90.0f },
        {    0.0f, -1700.0f,   0.0f },
        { -850.0f,     0.0f,   0.0f },
      { -150.0f,  -150.0f,   0.0f }  /* 返回启停区。 */
    };

    uint8_t index;
    uint32_t started = HAL_GetTick();
    /* 固定跑图同样关闭探头，并等最后一帧测距结束后再起步。 */
    UltrasonicTask_SetScanEnabled(0U);
    while (UltrasonicTask_IsIdle() == 0U)
    {
        if ((uint32_t)(HAL_GetTick() - started) >=
            ROUTE_SENSOR_IDLE_WAIT_MS) return 0U;
        osDelay(5U);
    }
    for (index = 0U; index < sizeof(actions) / sizeof(actions[0]); ++index)
    {
        if (!ChassisControl_MoveRelativeSequential(actions[index][0], actions[index][1],
                actions[index][2], 200.0f, 350.0f, 3000.0f))
        {
            ChassisControl_Stop();
            return 0U;
        }
    }
    return 1U;

}
