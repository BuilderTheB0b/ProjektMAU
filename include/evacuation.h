#ifndef EVACUATION_H
#define EVACUATION_H

#include <stdbool.h>
#include <stdint.h>

#define EVAC_NUM_NODES 19
#define EVAC_BUFFER_PENALTY 15.0f
#define EVAC_PEOPLE_FACTOR 0.5f

typedef enum {
    EVAC_NODE_NORMAL = 0,
    EVAC_NODE_FIRE,
    EVAC_NODE_OFFLINE
} evac_node_status_t;

typedef enum {
    EVAC_LEFT = 0,
    EVAC_RIGHT = 1,
    EVAC_STRAIGHT = 2,
    EVAC_EXIT = 3,
    EVAC_NO_ROUTE = 255
} evac_direction_t;

typedef struct {
    evac_node_status_t status;
    uint16_t people_count;
} evac_node_state_t;

typedef struct {
    bool route_found;
    int next_node;
    int target_exit;
    float total_cost;
    evac_direction_t direction;
} evacuation_result_t;

evacuation_result_t evacuation_calculate_route(
    int start_node,
    const evac_node_state_t states[EVAC_NUM_NODES]);

#endif