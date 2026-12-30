/**
 * @file    can2_handover.h
 * @brief   Pure C11 state machine for CAN2 Classic 1 Mbps master-slave Yaw handover.
 *
 * Protocol (Classic CAN 1 Mbps, Standard 11-bit ID, DLC = 8):
 *   Master -> Slave (0x303): {0xA5, 0x5A, 0x01, 0x01, 0x00, 0x00, 0x00, 0x55}
 *   Slave  -> Master (0x403): {0x5A, 0xA5, 0x01, 0x01, 0x00, 0x00, 0x00, 0xAA}
 *
 * This module is hardware-independent (no HAL/RTOS headers). It is owned by a
 * single task (GimbalBenchTask). Only Yaw waits for ownership; other motors
 * start normally.
 */
#ifndef CAN2_HANDOVER_H
#define CAN2_HANDOVER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CAN2_HANDOVER_TX_ID 0x303U
#define CAN2_HANDOVER_RX_ID 0x403U
#define CAN2_HANDOVER_DLC   8U

typedef enum
{
    CAN2_HANDOVER_IDLE = 0,
    CAN2_HANDOVER_WAIT_ACK = 1,
    CAN2_HANDOVER_SETTLING = 2,
    CAN2_HANDOVER_MASTER_OWNS = 3,
} Can2HandoverState_e;

typedef struct
{
    uint32_t initial_delay_ms; /**< Delay after init before first 0x303 TX */
    uint32_t tx_period_ms;     /**< Period between 0x303 requests [10..1000] ms */
    uint32_t settle_quiet_ms;  /**< Quiet bus window after 0x403 [5..500] ms */
    uint32_t settle_max_ms;    /**< Max settle time before aborting back to WAIT_ACK */
    bool manual_trigger;       /**< If true, start in IDLE and wait for RequestTakeover() */
    bool direct_takeover;      /**< If true, emit 0x303 then take over after settle_quiet_ms without 0x403 */
} Can2HandoverConfig_s;

typedef struct
{
    bool send_303;                /**< Caller should transmit 0x303 request this step */
    bool yaw_tx_allowed;          /**< Master is allowed to send Yaw frames */
    bool yaw_rx_allowed;          /**< Master is allowed to process Yaw RX frames */
    bool takeover_just_completed; /**< One-shot pulse on transition into MASTER_OWNS */
} Can2HandoverStepResult_s;

typedef struct
{
    Can2HandoverConfig_s cfg;
    Can2HandoverState_e state;
    bool initialized;
    bool bypassed;
    bool pending_bypass;
    bool have_tx;
    uint32_t init_ms;
    uint32_t last_tx_ms;
    uint32_t settle_start_ms;
    uint32_t last_motor_rx_ms;
    uint32_t tx_303_count;
    uint32_t rx_403_valid_count;
    uint32_t rx_403_invalid_count;
    uint32_t motor_rx_during_wait;
    uint32_t settle_abort_count;
    uint8_t last_rx_403[CAN2_HANDOVER_DLC];
    uint8_t last_rx_len;
} Can2Handover_s;

/**
 * @brief Copy the fixed 8-byte 0x303 handover request payload.
 */
void Can2HandoverGetTxPayload(uint8_t out[CAN2_HANDOVER_DLC]);

/**
 * @brief Initialize handover state machine in WAIT_ACK state.
 * @return false if pointers are null or config ranges are invalid.
 */
bool Can2HandoverInit(Can2Handover_s *ho, const Can2HandoverConfig_s *cfg, uint32_t now_ms);

/**
 * @brief Feed a received 0x403 frame into the state machine.
 * @return true if payload exactly matched the agreed 8-byte ACK frame.
 */
bool Can2HandoverOnRx403(Can2Handover_s *ho, const uint8_t *data, uint8_t len, uint32_t rx_ms);

/**
 * @brief Record a Yaw motor (HT5036) RX frame observed before master owns the bus.
 *        During SETTLING, this restarts the quiet settle timer.
 */
void Can2HandoverObserveMotorRx(Can2Handover_s *ho, uint32_t rx_ms);

/**
 * @brief Manually request Yaw handover from IDLE state (starts sending 0x303 immediately).
 * @return true if transitioned IDLE -> WAIT_ACK.
 */
bool Can2HandoverRequestTakeover(Can2Handover_s *ho, uint32_t now_ms);

/**
 * @brief Manually bypass the slave handover (single-board test mode).
 *        Takes effect on the next Can2HandoverStep() call.
 */
void Can2HandoverForceMaster(Can2Handover_s *ho);

/**
 * @brief Advance the handover state machine at current timestamp.
 */
Can2HandoverStepResult_s Can2HandoverStep(Can2Handover_s *ho, uint32_t now_ms);

/**
 * @brief Return true once the master owns Yaw control.
 */
bool Can2HandoverMasterOwns(const Can2Handover_s *ho);

/**
 * @brief Return short printable state name ("IDLE", "WAIT_ACK", "SETTLING", "MASTER").
 */
const char *Can2HandoverStateName(Can2HandoverState_e state);

#ifdef __cplusplus
}
#endif

#endif /* CAN2_HANDOVER_H */
