#ifndef HOST_V2_TASK_H
#define HOST_V2_TASK_H

#include <stdint.h>

/* 与 docs/serial_protocol.md 对应；Watch 中可直接观察握手、扫描及回包计数。 */
typedef struct
{
    uint32_t hello_count;
    uint32_t scan_request_count;
    uint32_t sample_count;
    uint32_t result_count;
    uint32_t rejected_count;
    uint32_t replay_count;
    uint32_t tx_errors;
    uint32_t session_id;
    uint16_t active_seq;
    uint8_t active_scan;
    uint8_t active_channel;
    uint8_t last_result_status;
} HostV2_Diagnostics_t;

extern volatile HostV2_Diagnostics_t host_v2_diagnostics;

/* V2 只执行握手和停车采样；底盘、机械臂、夹爪仍使用 V1。 */
void HostV2_Init(void);
void HostV2_Service(void);
uint8_t HostV2_Scanning(void);

#endif
