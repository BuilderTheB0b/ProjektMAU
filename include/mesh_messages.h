#ifndef MESH_MESSAGES_H
#define MESH_MESSAGES_H
#define MESH_MESSAGE_MAX_PAYLOAD_SIZE 128

#include <stdint.h>

typedef enum {
    MSG_HEARTBEAT = 0,
    MSG_ALARM_ON,
    MSG_ALARM_OFF,
    MSG_ACK,
    MSG_NODE_REGISTER,
    MSG_PEER_DIRECTORY,
    MSG_NODE_STATUS,
    MSG_APP_DATA,
    MSG_TYPE_COUNT
} message_type_t;

typedef uint16_t mesh_app_message_type_t;

#define MESH_APP_MESSAGE_TYPE_INVALID 0
#define MESH_MESSAGE_FLAG_ACK_REQUIRED 0x01
#define MESH_BROADCAST_NODE_ID 0xFF

typedef enum { PRIORITY_LOW = 0, PRIORITY_MEDIUM, PRIORITY_HIGH } message_priority_t;
typedef struct {
    uint8_t node_id;
    uint8_t mac[6];
} mesh_peer_directory_entry_t;

typedef struct {
    uint8_t node_id;
    uint8_t online;
} mesh_node_status_t;

typedef struct {
    uint32_t message_id;
    uint8_t source_node;
    uint8_t destination_node;
    message_type_t msg_type;
    mesh_app_message_type_t app_type;
    uint8_t flags;
    message_priority_t priority;
    int64_t timestamp;
    uint16_t payload_size;
    uint8_t payload[MESH_MESSAGE_MAX_PAYLOAD_SIZE];
} mesh_message_t;

#endif