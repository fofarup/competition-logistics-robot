/*
 * STM32 串口 V2 业务层。正式协议：docs/serial_protocol.md。
 * 只启用 HELLO、SCAN_REQ、HELLO_ACK、SENSOR_SAMPLE、RESULT。
 * 其他 V2 TYPE 尚未启用，完整收帧后静默丢弃；V1 动作始终可用。
 */

#include "host_v2_task.h"
#include "TX_RX.h"
#include "ultrasonic_task.h"
#include "chassis_task.h"

#include <string.h>

#define HOST_V2_CAPABILITY_VERSION  (2U)
#define HOST_V2_CAP_SCAN            (1UL)
#define HOST_V2_HELLO_LENGTH        (6U)
#define HOST_V2_SCAN_LENGTH         (11U)
#define HOST_V2_SAMPLE_LENGTH       (14U)
#define HOST_V2_RESULT_LENGTH       (6U)
#define HOST_V2_MAX_SAMPLES         (3U)

#define HOST_V2_RESULT_DONE         (0U)
#define HOST_V2_RESULT_SENSOR_FAULT (2U)
#define HOST_V2_RESULT_CANCELLED    (3U)
#define HOST_V2_RESULT_ARGUMENT     (4U)

typedef struct
{
    uint8_t active;
    uint8_t channel;
    uint8_t max_samples;
    uint8_t count;
    uint16_t seq;
    uint16_t timeout_ms;
    uint32_t session_id;
    uint32_t start_ms;
    uint32_t last_sensor_sequence;
    uint8_t request[HOST_V2_SCAN_LENGTH];
    uint8_t samples[HOST_V2_MAX_SAMPLES][HOST_V2_SAMPLE_LENGTH];
} HostV2_Scan_t;

/* 最近一次扫描用于同 seq 重发时回放，不重新触发探头。 */
typedef struct
{
    uint8_t valid;
    uint8_t count;
    uint8_t status;
    uint16_t seq;
    uint32_t session_id;
    uint8_t request[HOST_V2_SCAN_LENGTH];
    uint8_t samples[HOST_V2_MAX_SAMPLES][HOST_V2_SAMPLE_LENGTH];
} HostV2_Replay_t;

static HostV2_Scan_t host_v2_scan;
static HostV2_Replay_t host_v2_replay;
volatile HostV2_Diagnostics_t host_v2_diagnostics;

static uint16_t HostV2_ReadU16(const uint8_t *bytes)
{
    return (uint16_t)(((uint16_t)bytes[0] << 8U) | bytes[1]);
}

static void HostV2_WriteU16(uint8_t *bytes, uint16_t value)
{
    bytes[0] = (uint8_t)(value >> 8U);
    bytes[1] = (uint8_t)value;
}

static void HostV2_WriteU32(uint8_t *bytes, uint32_t value)
{
    bytes[0] = (uint8_t)(value >> 24U);
    bytes[1] = (uint8_t)(value >> 16U);
    bytes[2] = (uint8_t)(value >> 8U);
    bytes[3] = (uint8_t)value;
}

static uint8_t HostV2_Send(uint8_t type, uint16_t seq, uint32_t session_id,
                           const uint8_t *payload, uint16_t length)
{
    if (TX_RX_V2_Send(type, seq, session_id, payload, length) == HAL_OK)
        return 1U;
    ++host_v2_diagnostics.tx_errors;
    return 0U;
}

/* RESULT 固定 6 字节：操作类型、状态、实际回传样本数。 */
static void HostV2_SendResult(uint16_t seq, uint32_t session_id,
                              uint8_t status, uint32_t count)
{
    uint8_t payload[HOST_V2_RESULT_LENGTH] = {0U};
    payload[0] = TX_RX_V2_SCAN_REQ;
    payload[1] = status;
    HostV2_WriteU32(&payload[2], count);
    host_v2_diagnostics.last_result_status = status;
    if (HostV2_Send(TX_RX_V2_RESULT, seq, session_id,
                    payload, HOST_V2_RESULT_LENGTH))
        ++host_v2_diagnostics.result_count;
}

/* 停止本次探头发射并缓存结果；超时按协议第 8 节回 DONE+实际样本数。 */
static void HostV2_FinishScan(uint8_t status)
{
    uint8_t index;
    if (host_v2_scan.active == 0U) return;
    UltrasonicTask_CancelRequest();
    host_v2_replay.valid = 1U;
    host_v2_replay.seq = host_v2_scan.seq;
    host_v2_replay.session_id = host_v2_scan.session_id;
    host_v2_replay.count = host_v2_scan.count;
    host_v2_replay.status = status;
    memcpy(host_v2_replay.request, host_v2_scan.request, HOST_V2_SCAN_LENGTH);
    for (index = 0U; index < host_v2_scan.count; ++index)
        memcpy(host_v2_replay.samples[index], host_v2_scan.samples[index],
               HOST_V2_SAMPLE_LENGTH);
    HostV2_SendResult(host_v2_scan.seq, host_v2_scan.session_id,
                      status, host_v2_scan.count);
    host_v2_scan.active = 0U;
    host_v2_diagnostics.active_scan = 0U;
    host_v2_diagnostics.active_channel = 0xFFU;
}

/* 只有底盘停止或位置动作实际到位后才允许发出超声波脉冲。 */
static uint8_t HostV2_ChassisStopped(void)
{
    ChassisControlState_t state;
    if (ChassisTask_GetStartupState() != CHASSIS_TASK_READY) return 0U;
    ChassisControl_GetState(&state);
    if (state.mode == CHASSIS_CONTROL_STOP) return 1U;
    if (state.mode != CHASSIS_CONTROL_POSE || state.sequence_done == 0U)
        return 0U;
    return state.sequence_phase == CHASSIS_SEQUENCE_DONE ||
           state.sequence_phase == CHASSIS_SEQUENCE_STRAIGHT_TURN_DONE;
}

static void HostV2_HandleHello(const TX_RX_V2_Message_t *message)
{
    uint8_t payload[HOST_V2_HELLO_LENGTH] = {0U};
    uint8_t valid;
    uint32_t capabilities = 0U;
    ++host_v2_diagnostics.hello_count;
    valid = message->length == HOST_V2_HELLO_LENGTH &&
            message->session_id != 0U &&
            message->payload[0] == TX_RX_V2_VERSION &&
            message->payload[1] == HOST_V2_CAPABILITY_VERSION;
    if (valid)
    {
        if (TX_RX_V2_GetSession() != message->session_id)
        {
            /* 新会话接管时只结束旧扫描；V1 动作与按键事件不受影响。 */
            if (host_v2_scan.active) HostV2_FinishScan(HOST_V2_RESULT_CANCELLED);
            host_v2_replay.valid = 0U;
            TX_RX_V2_SetSession(message->session_id);
        }
        if (UltrasonicTask_Ready() &&
            ChassisTask_GetStartupState() == CHASSIS_TASK_READY)
            capabilities = HOST_V2_CAP_SCAN;
        host_v2_diagnostics.session_id = message->session_id;
    }
    else ++host_v2_diagnostics.rejected_count;
    payload[0] = TX_RX_V2_VERSION;
    payload[1] = HOST_V2_CAPABILITY_VERSION;
    HostV2_WriteU32(&payload[2], capabilities);
    /* 版本/载荷不符时回零能力位，使上位机在运动前拒绝握手。 */
    (void)HostV2_Send(TX_RX_V2_HELLO_ACK, message->seq, message->session_id,
                      payload, HOST_V2_HELLO_LENGTH);
}

static void HostV2_ReplayScan(const TX_RX_V2_Message_t *message)
{
    uint8_t index;
    for (index = 0U; index < host_v2_replay.count; ++index)
        if (!HostV2_Send(TX_RX_V2_SENSOR_SAMPLE, message->seq,
                         message->session_id, host_v2_replay.samples[index],
                         HOST_V2_SAMPLE_LENGTH)) return;
    HostV2_SendResult(message->seq, message->session_id,
                      host_v2_replay.status, host_v2_replay.count);
    ++host_v2_diagnostics.replay_count;
}

static void HostV2_HandleScan(const TX_RX_V2_Message_t *message)
{
    uint8_t channel, max_samples;
    uint16_t timeout_ms;
    uint32_t baseline_sequence;
    ++host_v2_diagnostics.scan_request_count;
    if (message->session_id == 0U ||
        message->session_id != TX_RX_V2_GetSession())
    {
        /* 旧会话请求不回包，避免另一个上位机进程把它当成本轮结果。 */
        ++host_v2_diagnostics.rejected_count;
        return;
    }
    if (message->length != HOST_V2_SCAN_LENGTH)
    {
        ++host_v2_diagnostics.rejected_count;
        HostV2_SendResult(message->seq, message->session_id,
                          HOST_V2_RESULT_ARGUMENT, 0U);
        return;
    }
    if (host_v2_scan.active && host_v2_scan.seq == message->seq &&
        host_v2_scan.session_id == message->session_id &&
        memcmp(host_v2_scan.request, message->payload, HOST_V2_SCAN_LENGTH) == 0)
        return; /* 同一请求还在测量，不重复启动。 */
    if (host_v2_replay.valid && host_v2_replay.seq == message->seq &&
        host_v2_replay.session_id == message->session_id)
    {
        if (memcmp(host_v2_replay.request, message->payload,
                   HOST_V2_SCAN_LENGTH) == 0)
            HostV2_ReplayScan(message);
        else
        {
            ++host_v2_diagnostics.rejected_count;
            HostV2_SendResult(message->seq, message->session_id,
                              HOST_V2_RESULT_ARGUMENT, 0U);
        }
        return;
    }
    if (host_v2_scan.active)
    {
        /* 并发扫描采用协议第 8 节的“直接返回参数错误”策略。 */
        ++host_v2_diagnostics.rejected_count;
        HostV2_SendResult(message->seq, message->session_id,
                          HOST_V2_RESULT_ARGUMENT, 0U);
        return;
    }
    channel = message->payload[3];
    max_samples = message->payload[4];
    timeout_ms = HostV2_ReadU16(&message->payload[5]);
    if (channel >= HCSR04_CHANNEL_COUNT || max_samples == 0U ||
        max_samples > HOST_V2_MAX_SAMPLES || timeout_ms == 0U ||
        !HostV2_ChassisStopped())
    {
        ++host_v2_diagnostics.rejected_count;
        HostV2_SendResult(message->seq, message->session_id,
                          HOST_V2_RESULT_ARGUMENT, 0U);
        return;
    }
    if (!UltrasonicTask_Ready())
    {
        ++host_v2_diagnostics.rejected_count;
        HostV2_SendResult(message->seq, message->session_id,
                          HOST_V2_RESULT_SENSOR_FAULT, 0U);
        return;
    }
    if (!UltrasonicTask_BeginRequest((HCSR04_Channel_t)channel,
                                     max_samples, &baseline_sequence))
    {
        ++host_v2_diagnostics.rejected_count;
        HostV2_SendResult(message->seq, message->session_id,
                          HOST_V2_RESULT_ARGUMENT, 0U);
        return;
    }
    memset(&host_v2_scan, 0, sizeof(host_v2_scan));
    host_v2_scan.active = 1U;
    host_v2_scan.channel = channel;
    host_v2_scan.max_samples = max_samples;
    host_v2_scan.seq = message->seq;
    host_v2_scan.timeout_ms = timeout_ms;
    host_v2_scan.session_id = message->session_id;
    host_v2_scan.start_ms = HAL_GetTick();
    host_v2_scan.last_sensor_sequence = baseline_sequence;
    memcpy(host_v2_scan.request, message->payload, HOST_V2_SCAN_LENGTH);
    host_v2_replay.valid = 0U;
    host_v2_diagnostics.active_scan = 1U;
    host_v2_diagnostics.active_seq = message->seq;
    host_v2_diagnostics.active_channel = channel;
}

static void HostV2_PollScan(void)
{
    HCSR04_Reading_t reading;
    uint8_t payload[HOST_V2_SAMPLE_LENGTH] = {0U};
    if (!host_v2_scan.active) return;
    if (!HostV2_ChassisStopped())
    {
        /* 本地操作打断停稳条件时，停止发射并报告未完成。 */
        HostV2_FinishScan(HOST_V2_RESULT_CANCELLED);
        return;
    }
    while (host_v2_scan.count < host_v2_scan.max_samples &&
           UltrasonicTask_TakeRequestReading(&reading))
    {
        if (reading.sequence == host_v2_scan.last_sensor_sequence) continue;
        host_v2_scan.last_sensor_sequence = reading.sequence;
        payload[0] = host_v2_scan.channel;
        payload[1] = host_v2_scan.count;
        payload[2] = (uint8_t)reading.status;
        payload[3] = 0U;
        HostV2_WriteU16(&payload[4], reading.status == HCSR04_VALID ?
                        reading.distance_mm : 0U);
        HostV2_WriteU32(&payload[6], reading.sequence);
        HostV2_WriteU32(&payload[10], reading.timestamp_ms);
        if (!HostV2_Send(TX_RX_V2_SENSOR_SAMPLE, host_v2_scan.seq,
                         host_v2_scan.session_id, payload, HOST_V2_SAMPLE_LENGTH))
        {
            HostV2_FinishScan(HOST_V2_RESULT_SENSOR_FAULT);
            return;
        }
        memcpy(host_v2_scan.samples[host_v2_scan.count], payload,
               HOST_V2_SAMPLE_LENGTH);
        ++host_v2_scan.count;
        ++host_v2_diagnostics.sample_count;
    }
    if (host_v2_scan.count >= host_v2_scan.max_samples ||
        (uint32_t)(HAL_GetTick() - host_v2_scan.start_ms) >=
            host_v2_scan.timeout_ms)
        HostV2_FinishScan(HOST_V2_RESULT_DONE);
}

void HostV2_Init(void)
{
    memset(&host_v2_scan, 0, sizeof(host_v2_scan));
    memset(&host_v2_replay, 0, sizeof(host_v2_replay));
    memset((void *)&host_v2_diagnostics, 0, sizeof(host_v2_diagnostics));
    host_v2_diagnostics.active_channel = 0xFFU;
    TX_RX_V2_SetSession(0U);
}

uint8_t HostV2_Scanning(void)
{
    return host_v2_scan.active;
}

void HostV2_Service(void)
{
    TX_RX_V2_Message_t message;
    HostV2_PollScan();
    if (!TX_RX_V2_PopCommand(&message)) return;
    if (message.type == TX_RX_V2_HELLO) HostV2_HandleHello(&message);
    else if (message.type == TX_RX_V2_SCAN_REQ) HostV2_HandleScan(&message);
    /* HEARTBEAT/MOVE_REL/STOP/ARM_MOVE 等目前均为预留，不发送错误 ACK。 */
}
