/**
 * @file    can2_handover.c
 * @brief   Implementation of CAN2 Classic 1 Mbps master-slave Yaw handover.
 */
#include "can2_handover.h"

#include <string.h>

static const uint8_t kHandoverTxPayload[CAN2_HANDOVER_DLC] = {
    0xA5U, 0x5AU, 0x01U, 0x01U, 0x00U, 0x00U, 0x00U, 0x55U
};

static const uint8_t kHandoverRxPayload[CAN2_HANDOVER_DLC] = {
    0x5AU, 0xA5U, 0x01U, 0x01U, 0x00U, 0x00U, 0x00U, 0xAAU
};

static bool ConfigValid(const Can2HandoverConfig_s *cfg)
{
    if (cfg == NULL)
    {
        return false;
    }
    if (cfg->tx_period_ms < 10U || cfg->tx_period_ms > 1000U)
    {
        return false;
    }
    if (cfg->settle_quiet_ms < 5U || cfg->settle_quiet_ms > 500U)
    {
        return false;
    }
    if (cfg->settle_max_ms < cfg->settle_quiet_ms || cfg->settle_max_ms > 5000U)
    {
        return false;
    }
    return true;
}

void Can2HandoverGetTxPayload(uint8_t out[CAN2_HANDOVER_DLC])
{
    if (out != NULL)
    {
        (void)memcpy(out, kHandoverTxPayload, CAN2_HANDOVER_DLC);
    }
}

bool Can2HandoverInit(Can2Handover_s *ho, const Can2HandoverConfig_s *cfg, uint32_t now_ms)
{
    if (ho == NULL || !ConfigValid(cfg))
    {
        return false;
    }
    (void)memset(ho, 0, sizeof(*ho));
    ho->cfg = *cfg;
    ho->state = cfg->manual_trigger ? CAN2_HANDOVER_IDLE : CAN2_HANDOVER_WAIT_ACK;
    ho->init_ms = now_ms;
    ho->initialized = true;
    return true;
}

bool Can2HandoverOnRx403(Can2Handover_s *ho, const uint8_t *data, uint8_t len, uint32_t rx_ms)
{
    if (ho == NULL || !ho->initialized || data == NULL)
    {
        return false;
    }

    const uint8_t copy_len = (len > CAN2_HANDOVER_DLC) ? CAN2_HANDOVER_DLC : len;
    (void)memset(ho->last_rx_403, 0, sizeof(ho->last_rx_403));
    if (copy_len > 0U)
    {
        (void)memcpy(ho->last_rx_403, data, copy_len);
    }
    ho->last_rx_len = len;

    if (len != CAN2_HANDOVER_DLC || memcmp(data, kHandoverRxPayload, CAN2_HANDOVER_DLC) != 0)
    {
        ho->rx_403_invalid_count++;
        return false;
    }

    ho->rx_403_valid_count++;
    if (ho->state == CAN2_HANDOVER_WAIT_ACK)
    {
        ho->state = CAN2_HANDOVER_SETTLING;
        ho->settle_start_ms = rx_ms;
        ho->last_motor_rx_ms = rx_ms;
    }
    return true;
}

void Can2HandoverObserveMotorRx(Can2Handover_s *ho, uint32_t rx_ms)
{
    if (ho == NULL || !ho->initialized)
    {
        return;
    }
    if (ho->state != CAN2_HANDOVER_MASTER_OWNS)
    {
        ho->motor_rx_during_wait++;
    }
    if (ho->state == CAN2_HANDOVER_SETTLING)
    {
        ho->last_motor_rx_ms = rx_ms;
    }
}

bool Can2HandoverRequestTakeover(Can2Handover_s *ho, uint32_t now_ms)
{
    if (ho == NULL || !ho->initialized || ho->state != CAN2_HANDOVER_IDLE)
    {
        return false;
    }
    ho->have_tx = false;
    if (ho->cfg.direct_takeover)
    {
        ho->state = CAN2_HANDOVER_SETTLING;
        ho->settle_start_ms = now_ms;
        ho->last_motor_rx_ms = now_ms;
        return true;
    }
    ho->state = CAN2_HANDOVER_WAIT_ACK;
    ho->init_ms = now_ms - ho->cfg.initial_delay_ms;
    return true;
}

void Can2HandoverForceMaster(Can2Handover_s *ho)
{
    if (ho == NULL || !ho->initialized)
    {
        return;
    }
    if (ho->state != CAN2_HANDOVER_MASTER_OWNS)
    {
        ho->bypassed = true;
        ho->pending_bypass = true;
    }
}

Can2HandoverStepResult_s Can2HandoverStep(Can2Handover_s *ho, uint32_t now_ms)
{
    Can2HandoverStepResult_s out;
    (void)memset(&out, 0, sizeof(out));

    if (ho == NULL || !ho->initialized)
    {
        return out;
    }

    if (ho->pending_bypass)
    {
        ho->pending_bypass = false;
        if (ho->state != CAN2_HANDOVER_MASTER_OWNS)
        {
            ho->state = CAN2_HANDOVER_MASTER_OWNS;
            out.takeover_just_completed = true;
        }
    }

    switch (ho->state)
    {
    case CAN2_HANDOVER_IDLE:
        break;

    case CAN2_HANDOVER_WAIT_ACK:
        if ((int32_t)(now_ms - ho->init_ms) >= (int32_t)ho->cfg.initial_delay_ms)
        {
            if (!ho->have_tx || (int32_t)(now_ms - ho->last_tx_ms) >= (int32_t)ho->cfg.tx_period_ms)
            {
                ho->have_tx = true;
                ho->last_tx_ms = now_ms;
                ho->tx_303_count++;
                out.send_303 = true;
            }
        }
        break;

    case CAN2_HANDOVER_SETTLING:
        if (ho->cfg.direct_takeover)
        {
            if (!ho->have_tx)
            {
                ho->have_tx = true;
                ho->last_tx_ms = now_ms;
                ho->tx_303_count++;
                out.send_303 = true;
            }
            if ((int32_t)(now_ms - ho->settle_start_ms) >= (int32_t)ho->cfg.settle_quiet_ms)
            {
                ho->state = CAN2_HANDOVER_MASTER_OWNS;
                out.takeover_just_completed = true;
            }
            break;
        }
        if ((int32_t)(now_ms - ho->last_motor_rx_ms) >= (int32_t)ho->cfg.settle_quiet_ms)
        {
            ho->state = CAN2_HANDOVER_MASTER_OWNS;
            out.takeover_just_completed = true;
        }
        else if ((int32_t)(now_ms - ho->settle_start_ms) >= (int32_t)ho->cfg.settle_max_ms)
        {
            ho->state = CAN2_HANDOVER_WAIT_ACK;
            ho->settle_abort_count++;
            ho->have_tx = false;
        }
        break;

    case CAN2_HANDOVER_MASTER_OWNS:
    default:
        break;
    }

    if (ho->state == CAN2_HANDOVER_MASTER_OWNS)
    {
        out.yaw_tx_allowed = true;
        out.yaw_rx_allowed = true;
    }
    return out;
}

bool Can2HandoverMasterOwns(const Can2Handover_s *ho)
{
    return (ho != NULL && ho->initialized && ho->state == CAN2_HANDOVER_MASTER_OWNS);
}

const char *Can2HandoverStateName(Can2HandoverState_e state)
{
    switch (state)
    {
    case CAN2_HANDOVER_IDLE:
        return "IDLE";
    case CAN2_HANDOVER_WAIT_ACK:
        return "WAIT_ACK";
    case CAN2_HANDOVER_SETTLING:
        return "SETTLING";
    case CAN2_HANDOVER_MASTER_OWNS:
        return "MASTER";
    default:
        return "UNKNOWN";
    }
}
