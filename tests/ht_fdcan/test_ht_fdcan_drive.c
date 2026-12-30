#include "ht_fdcan_drive.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static int32_t ReadI32LE(const uint8_t *src)
{
    uint32_t raw = (uint32_t)src[0] | ((uint32_t)src[1] << 8U) |
                   ((uint32_t)src[2] << 16U) | ((uint32_t)src[3] << 24U);
    int32_t value;
    memcpy(&value, &raw, sizeof(value));
    return value;
}

static void WriteI32LE(uint8_t *dst, int32_t value)
{
    uint32_t raw;
    memcpy(&raw, &value, sizeof(raw));
    dst[0] = (uint8_t)(raw & 0xFFU);
    dst[1] = (uint8_t)((raw >> 8U) & 0xFFU);
    dst[2] = (uint8_t)((raw >> 16U) & 0xFFU);
    dst[3] = (uint8_t)((raw >> 24U) & 0xFFU);
}

typedef struct
{
    uint8_t id;
    char model[17];
    uint8_t mode;
    uint8_t fault_code;
    bool ever_enabled;
    uint8_t transition_ticks; /* Simulates bench-observed mode=0x06 startup frames. */
    double position_rad;
    double velocity_rad_s;
    double torque_nm;
    double boot_bias_nm;      /* Real bench boot STOP reading (~-295 mNm). */
    double rest_bias_nm;      /* Post-enable resting reading (~0 mNm). */
    double inertia;
    double damping;
    double p_des_rad;
    double v_des_rad_s;
    double tqe_ff_nm;
    double kp_si;
    double kd_si;
    bool respond_to_query;
} VirtualS2Motor_s;

static void VirtualMotorInit(VirtualS2Motor_s *m, const char *model)
{
    memset(m, 0, sizeof(*m));
    m->id = 1U;
    strncpy(m->model, model, sizeof(m->model) - 1U);
    m->mode = HT_MODE_STOP;
    m->fault_code = HT_ERR_NONE;
    m->boot_bias_nm = -0.295;
    m->rest_bias_nm = 0.002;
    m->torque_nm = m->boot_bias_nm;
    m->inertia = 0.05;
    m->damping = 0.25;
    m->respond_to_query = true;
}

static void VirtualMotorStep(VirtualS2Motor_s *m, double dt_s)
{
    if (m->fault_code != HT_ERR_NONE)
    {
        m->velocity_rad_s = 0.0;
        m->torque_nm = m->rest_bias_nm;
        return;
    }
    if (m->mode == HT_MODE_TRANSITION_06)
    {
        m->velocity_rad_s = 0.0;
        m->torque_nm = -0.312; /* Bench-observed transient pulse during mode=0x06. */
        return;
    }
    if (m->mode == HT_MODE_VEL)
    {
        m->velocity_rad_s = m->v_des_rad_s;
        m->position_rad += m->velocity_rad_s * dt_s;
        m->torque_nm = 0.20 + 0.02 * m->velocity_rad_s;
        return;
    }
    if (m->mode == HT_MODE_MIT)
    {
        double tau = m->kp_si * (m->p_des_rad - m->position_rad) +
                     m->kd_si * (m->v_des_rad_s - m->velocity_rad_s) +
                     m->tqe_ff_nm;
        if (tau > 6.0) tau = 6.0;
        if (tau < -6.0) tau = -6.0;
        double acc = (tau - m->damping * m->velocity_rad_s) / m->inertia;
        m->velocity_rad_s += acc * dt_s;
        m->position_rad += m->velocity_rad_s * dt_s;
        m->torque_nm = tau;
        return;
    }
    m->velocity_rad_s = 0.0;
    m->torque_nm = m->ever_enabled ? m->rest_bias_nm : m->boot_bias_nm;
}

static bool VirtualMotorHandleTx(VirtualS2Motor_s *m, const HtFdcanFrame_s *tx,
                                 HtFdcanFrame_s *rx)
{
    memset(rx, 0, sizeof(*rx));
    if (!m->respond_to_query || !tx->fd_frame)
    {
        return false;
    }
    if (tx->id == HtFdcanTxId(HT_FDCAN_TYPE_TINT16, m->id) &&
        tx->length == 2U && tx->data[0] == HT_MODE_QUERY && tx->data[1] == HT_QUERY_MODEL)
    {
        uint8_t len = (uint8_t)strlen(m->model);
        rx->id = HtFdcanRxId(HT_FDCAN_TYPE_TINT16, m->id);
        rx->length = 12U;
        rx->fd_frame = true;
        rx->brs = tx->brs;
        rx->data[0] = HT_QUERY_MODEL;
        rx->data[1] = len;
        memcpy(&rx->data[2], m->model, len);
        return true;
    }
    if (tx->id == HtFdcanTxId(HT_FDCAN_TYPE_TINT32, m->id))
    {
        if (tx->length == 2U && tx->data[1] == HT_QUERY_STATE)
        {
            if (tx->data[0] == HT_MODE_STOP)
            {
                m->mode = HT_MODE_STOP;
                m->transition_ticks = 0U;
                m->kp_si = 0.0;
                m->kd_si = 0.0;
                m->tqe_ff_nm = 0.0;
                m->v_des_rad_s = 0.0;
                m->torque_nm = m->ever_enabled ? m->rest_bias_nm : m->boot_bias_nm;
            }
            else if (tx->data[0] != HT_MODE_QUERY)
            {
                return false;
            }
        }
        else if (tx->length == 6U && tx->data[0] == HT_MODE_VEL && tx->data[1] == HT_QUERY_STATE)
        {
            m->v_des_rad_s = ((double)ReadI32LE(&tx->data[2]) / HT_FDCAN_TINT32_VEL_SCALE) * HT_FDCAN_TWO_PI;
            if (m->fault_code == HT_ERR_NONE)
            {
                if (!m->ever_enabled)
                {
                    m->ever_enabled = true;
                    m->transition_ticks = 2U;
                }
                if (m->transition_ticks > 0U)
                {
                    --m->transition_ticks;
                    m->mode = HT_MODE_TRANSITION_06;
                    m->torque_nm = -0.312;
                }
                else
                {
                    m->mode = HT_MODE_VEL;
                }
            }
        }
        else if (tx->length == 24U && tx->data[0] == HT_MODE_MIT && tx->data[1] == HT_QUERY_STATE)
        {
            m->p_des_rad = ((double)ReadI32LE(&tx->data[2]) / HT_FDCAN_TINT32_POS_SCALE) * HT_FDCAN_TWO_PI;
            m->v_des_rad_s = ((double)ReadI32LE(&tx->data[6]) / HT_FDCAN_TINT32_VEL_SCALE) * HT_FDCAN_TWO_PI;
            m->tqe_ff_nm = (double)ReadI32LE(&tx->data[10]) / HT_FDCAN_TINT32_TQE_SCALE;
            /* Invert SDK v4.1.0 turn-based wire gain back to SI Nm/rad. */
            m->kp_si = ((double)ReadI32LE(&tx->data[14]) / HT_FDCAN_TINT32_GAIN_SCALE) / HT_FDCAN_TWO_PI;
            m->kd_si = ((double)ReadI32LE(&tx->data[18]) / HT_FDCAN_TINT32_GAIN_SCALE) / HT_FDCAN_TWO_PI;
            if (m->fault_code == HT_ERR_NONE)
            {
                if (!m->ever_enabled)
                {
                    m->ever_enabled = true;
                    m->transition_ticks = 2U;
                }
                if (m->transition_ticks > 0U)
                {
                    --m->transition_ticks;
                    m->mode = HT_MODE_TRANSITION_06;
                    m->torque_nm = -0.312;
                }
                else
                {
                    m->mode = HT_MODE_MIT;
                }
            }
        }
        else
        {
            return false;
        }
        rx->id = HtFdcanRxId(HT_FDCAN_TYPE_TINT32, m->id);
        rx->length = 16U;
        rx->fd_frame = true;
        rx->brs = tx->brs;
        rx->data[0] = HT_QUERY_STATE;
        rx->data[1] = m->mode;
        rx->data[2] = m->fault_code;
        WriteI32LE(&rx->data[3], (int32_t)llround((m->position_rad / HT_FDCAN_TWO_PI) * HT_FDCAN_TINT32_POS_SCALE));
        WriteI32LE(&rx->data[7], (int32_t)llround((m->velocity_rad_s / HT_FDCAN_TWO_PI) * HT_FDCAN_TINT32_VEL_SCALE));
        WriteI32LE(&rx->data[11], (int32_t)llround(m->torque_nm * HT_FDCAN_TINT32_TQE_SCALE));
        return true;
    }
    return false;
}

static HtFdcanDriveConfig_s MakeDriveConfig(HtFdcanControlMode_e mode, bool confirmed)
{
    HtFdcanDriveConfig_s c = {
        .control_mode = mode,
        .protocol = {
            .motor_id = 1U,
            .expected_model = "5036_02",
            .control_format = HT_FORMAT_TINT32,
            .use_brs = true,
            .motor_rad_per_joint_rad = 1.0f,
            .direction = 1,
            .velocity_limit_rad_s = HT_FDCAN_RATED_SPEED_RAD_S,
            .torque_ff_limit_nm = 2.0f,
            .kp_limit = 20.0f,
            .kd_limit = 2.0f,
            .command_timeout_ms = 20U,
            .transport_confirmed = true,
            .velocity_protocol_confirmed = confirmed,
            .mit_protocol_confirmed = confirmed,
            .global_torque_limit_confirmed = confirmed,
            .comm_timeout_confirmed = confirmed
        },
        .power_up_delay_ms = 500U,
        .feedback_timeout_ms = 50U,
        .setup_timeout_ms = 2000U,
        .retry_ms = 10U,
        .stop_velocity_limit_rad_s = 0.2f,
        .stop_torque_limit_nm = 0.50f,
        .run_velocity_limit_rad_s = 12.0f,
        .run_torque_limit_nm = 6.0f,
        .max_position_error_rad = 1.0f,
        .position_zero_rad = 0.0f,
        .encoder_confirmed = confirmed
    };
    return c;
}

static bool StepDrive(HtFdcanDrive_s *d, bool enable, float vel, const HtFdcanMitCommand_s *cmd,
                      uint32_t command_ms, uint32_t now_ms, HtFdcanFrame_s *tx)
{
    if (d->config.control_mode == HT_CTRL_VELOCITY)
    {
        return HtFdcanDriveStepVelocity(d, enable, vel, command_ms, now_ms, tx);
    }
    return HtFdcanDriveStepMit(d, enable, cmd, command_ms, now_ms, tx);
}

static void DriveToReady(HtFdcanDrive_s *d, VirtualS2Motor_s *m, uint32_t *now_ms)
{
    HtFdcanFrame_s tx, rx;
    for (uint32_t i = 0U; i < 499U; ++i)
    {
        assert(!StepDrive(d, false, 0.0f, NULL, *now_ms, *now_ms, &tx));
        assert(d->state == HT_DRIVE_POWER_WAIT);
        ++(*now_ms);
    }
    assert(!StepDrive(d, false, 0.0f, NULL, *now_ms, *now_ms, &tx));
    ++(*now_ms);

    bool saw_model_query = false;
    bool saw_stop_cmd = false;
    bool saw_post_stop_query = false;
    for (uint32_t step = 0U; step < 60U && d->state != HT_DRIVE_READY; ++step)
    {
        if (StepDrive(d, false, 0.0f, NULL, *now_ms, *now_ms, &tx))
        {
            if (tx.id == 0x00018001UL && tx.data[0] == HT_MODE_QUERY && tx.data[1] == HT_QUERY_MODEL)
            {
                saw_model_query = true;
            }
            if (tx.id == 0x00028001UL && tx.data[0] == HT_MODE_STOP)
            {
                saw_stop_cmd = true;
            }
            if (saw_stop_cmd && tx.id == 0x00028001UL && tx.data[0] == HT_MODE_QUERY)
            {
                saw_post_stop_query = true;
            }
            if (VirtualMotorHandleTx(m, &tx, &rx))
            {
                HtFdcanDriveReceive(d, &rx, *now_ms + 1U, *now_ms + 1U);
            }
        }
        *now_ms += 2U;
    }
    assert(saw_model_query && saw_stop_cmd && saw_post_stop_query);
    assert(d->state == HT_DRIVE_READY && d->model_confirmed && d->fault == 0U);
    /* Initial boot STOP reading (-295 mNm) must NEVER be flagged torque-valid. */
    assert(!HtFdcanDriveTorqueValid(d, *now_ms));
}

static void TestC2VelocityLifecycleAndMode06(void)
{
    HtFdcanDrive_s d;
    VirtualS2Motor_s m;
    HtFdcanDriveConfig_s c = MakeDriveConfig(HT_CTRL_VELOCITY, true);
    HtFdcanFrame_s tx, rx;
    uint32_t now = 0U;

    VirtualMotorInit(&m, "5036_02");
    assert(HtFdcanDriveInit(&d, &c, now));
    assert(HtFdcanDriveOutputAllowed(&d));
    DriveToReady(&d, &m, &now);

    /* READY -> STARTING: first 0x1C frame primes at 0.0 rad/s. */
    assert(HtFdcanDriveStepVelocity(&d, true, 2.0f, now, now, &tx));
    assert(d.state == HT_DRIVE_STARTING && tx.data[0] == HT_MODE_VEL && ReadI32LE(&tx.data[2]) == 0);
    assert(VirtualMotorHandleTx(&m, &tx, &rx) && rx.data[1] == HT_MODE_TRANSITION_06);
    HtFdcanDriveReceive(&d, &rx, now + 1U, now + 1U);
    assert(d.state == HT_DRIVE_STARTING && d.fault == 0U);
    assert(!HtFdcanDriveTorqueValid(&d, now + 1U)); /* Torque invalid during mode=0x06! */

    /* Second transition frame stays in STARTING with torque invalid. */
    now += 10U;
    assert(HtFdcanDriveStepVelocity(&d, true, 2.0f, now, now, &tx));
    assert(VirtualMotorHandleTx(&m, &tx, &rx) && rx.data[1] == HT_MODE_TRANSITION_06);
    HtFdcanDriveReceive(&d, &rx, now + 1U, now + 1U);
    assert(d.state == HT_DRIVE_STARTING && !HtFdcanDriveTorqueValid(&d, now + 1U));

    /* Third frame settles into mode=0x1C -> RUNNING with valid torque! */
    now += 10U;
    assert(HtFdcanDriveStepVelocity(&d, true, 2.0f, now, now, &tx));
    assert(VirtualMotorHandleTx(&m, &tx, &rx) && rx.data[1] == HT_MODE_VEL);
    HtFdcanDriveReceive(&d, &rx, now + 1U, now + 1U);
    assert(d.state == HT_DRIVE_RUNNING && HtFdcanDriveTorqueValid(&d, now + 1U));

    /* Track 3.0 rad/s cleanly. */
    for (int i = 0; i < 5; ++i)
    {
        now += 2U;
        assert(HtFdcanDriveStepVelocity(&d, true, 3.0f, now, now, &tx));
        assert(VirtualMotorHandleTx(&m, &tx, &rx));
        VirtualMotorStep(&m, 0.002);
        HtFdcanDriveReceive(&d, &rx, now, now);
    }
    assert(fabsf(d.mechanical_velocity_rad_s - 3.0f) < 0.05f);

    /* Seeing mode=0x06 inside steady RUNNING must immediately fault HT_FAULT_MODE. */
    m.mode = HT_MODE_TRANSITION_06;
    now += 2U;
    assert(HtFdcanDriveStepVelocity(&d, true, 3.0f, now, now, &tx));
    assert(VirtualMotorHandleTx(&m, &tx, &rx));
    rx.data[1] = HT_MODE_TRANSITION_06;
    HtFdcanDriveReceive(&d, &rx, now, now);
    assert(d.state == HT_DRIVE_FAULT && (d.fault & HT_FAULT_MODE) != 0U);
    assert(!HtFdcanDriveTorqueValid(&d, now));

    /* Wrong Step function mismatch latches HT_FAULT_CONFIG and emits STOP. */
    HtFdcanMitCommand_s dummy = {0};
    assert(HtFdcanDriveStepMit(&d, false, &dummy, now, now, &tx));
    assert((d.fault & HT_FAULT_CONFIG) != 0U && tx.data[0] == HT_MODE_STOP);
}

static void TestP0TimeoutAndModelGates(void)
{
    HtFdcanDrive_s d;
    VirtualS2Motor_s m;
    HtFdcanFrame_s tx, rx;
    uint32_t now = 0U;

    /* TINT16 rejected by drive state machine. */
    HtFdcanDriveConfig_s bad_fmt = MakeDriveConfig(HT_CTRL_VELOCITY, true);
    bad_fmt.protocol.control_format = HT_FORMAT_TINT16;
    assert(!HtFdcanDriveInit(&d, &bad_fmt, now) && d.fault == HT_FAULT_CONFIG);

    /* Missing comm_timeout_confirmed locks out BOTH C2 (0x1C) and C1 (0x21). */
    for (int mode = HT_CTRL_VELOCITY; mode <= HT_CTRL_MIT; ++mode)
    {
        HtFdcanDriveConfig_s c = MakeDriveConfig((HtFdcanControlMode_e)mode, true);
        c.protocol.comm_timeout_confirmed = false;
        VirtualMotorInit(&m, "5036_02");
        now = 0U;
        assert(HtFdcanDriveInit(&d, &c, now));
        assert(!HtFdcanDriveOutputAllowed(&d));
        DriveToReady(&d, &m, &now);

        HtFdcanMitCommand_s cmd = {.position_rad = 0.0f, .kp = 1.0f, .kd = 0.1f};
        assert(StepDrive(&d, true, 1.0f, &cmd, now, now, &tx));
        assert(d.state == HT_DRIVE_FAULT && (d.fault & HT_FAULT_OUTPUT_LOCKED) != 0U);
        assert(tx.data[0] == HT_MODE_STOP);
    }

    /* Model mismatch unrecoverable. */
    HtFdcanDriveConfig_s c = MakeDriveConfig(HT_CTRL_VELOCITY, true);
    VirtualMotorInit(&m, "5036_01");
    now = 0U;
    assert(HtFdcanDriveInit(&d, &c, now));
    now = 500U;
    assert(HtFdcanDriveStepVelocity(&d, false, 0.0f, now, now, &tx));
    assert(VirtualMotorHandleTx(&m, &tx, &rx));
    HtFdcanDriveReceive(&d, &rx, now, now);
    assert(d.state == HT_DRIVE_FAULT && (d.fault & HT_FAULT_MODEL) != 0U);
    assert(!HtFdcanDriveRecoverOff(&d, now));
}

static void TestC1MitMultiTurnAndFaultRecovery(void)
{
    HtFdcanDrive_s d;
    VirtualS2Motor_s m;
    HtFdcanDriveConfig_s c = MakeDriveConfig(HT_CTRL_MIT, true);
    HtFdcanFrame_s tx, rx;
    uint32_t now = UINT32_MAX - 250U;

    VirtualMotorInit(&m, "5036_02");
    assert(HtFdcanDriveInit(&d, &c, now));
    DriveToReady(&d, &m, &now);

    /* Zero-gain zero-torque prime transitions through 2 mode=0x06 frames -> RUNNING. */
    HtFdcanMitCommand_s cmd = {.position_rad = 0.0f, .kp = 4.0f, .kd = 0.4f};
    for (int i = 0; i < 3; ++i)
    {
        assert(HtFdcanDriveStepMit(&d, true, &cmd, now, now, &tx));
        assert(tx.id == 0x00028001UL && tx.length == 24U && tx.data[0] == HT_MODE_MIT);
        assert(ReadI32LE(&tx.data[10]) == 0 && ReadI32LE(&tx.data[14]) == 0 && ReadI32LE(&tx.data[18]) == 0);
        assert(VirtualMotorHandleTx(&m, &tx, &rx));
        HtFdcanDriveReceive(&d, &rx, now + 1U, now + 1U);
        now += 10U;
    }
    assert(d.state == HT_DRIVE_RUNNING && HtFdcanDriveTorqueValid(&d, now));

    /* Track smooth multi-turn Yaw ramp past +4.2 rev without int16 wrap. */
    double target = 0.0;
    const double goal = 4.2 * HT_FDCAN_TWO_PI;
    for (uint32_t i = 0U; i < 3200U; ++i)
    {
        now += 2U;
        if (target < goal)
        {
            target += 0.01;
            if (target > goal) target = goal;
        }
        cmd = (HtFdcanMitCommand_s){
            .position_rad = (float)target,
            .velocity_rad_s = (target < goal) ? 5.0f : 0.0f,
            .torque_ff_nm = 0.0f,
            .kp = 6.0f,
            .kd = 0.8f
        };
        assert(HtFdcanDriveStepMit(&d, true, &cmd, now, now, &tx));
        assert(VirtualMotorHandleTx(&m, &tx, &rx));
        VirtualMotorStep(&m, 0.002);
        HtFdcanDriveReceive(&d, &rx, now, now);
    }
    assert(fabs(d.mechanical_rad - goal) < 0.05);

    /* Tracking window violation -> HT_FAULT_TRACKING -> recover after healthy STOP. */
    cmd.position_rad = (float)(goal + 2.0);
    assert(HtFdcanDriveStepMit(&d, true, &cmd, now, now, &tx));
    assert(d.state == HT_DRIVE_FAULT && (d.fault & HT_FAULT_TRACKING) != 0U && tx.data[0] == HT_MODE_STOP);
    assert(VirtualMotorHandleTx(&m, &tx, &rx));
    HtFdcanDriveReceive(&d, &rx, now, now);
    assert(HtFdcanDriveRecoverOff(&d, now) && d.state == HT_DRIVE_READY);

    /* Motor errors 0x15 / 0x0F preserved, recoverable only when fault_code clears in STOP. */
    m.fault_code = HT_ERR_COMM_TIMEOUT;
    assert(HtFdcanDriveStepMit(&d, false, NULL, now + 10U, now + 10U, &tx));
    assert(VirtualMotorHandleTx(&m, &tx, &rx));
    HtFdcanDriveReceive(&d, &rx, now + 10U, now + 10U);
    assert(d.last_motor_fault_code == HT_ERR_COMM_TIMEOUT && !HtFdcanDriveRecoverOff(&d, now + 10U));

    m.fault_code = HT_ERR_NONE;
    assert(HtFdcanDriveStepMit(&d, false, NULL, now + 20U, now + 20U, &tx));
    assert(VirtualMotorHandleTx(&m, &tx, &rx));
    HtFdcanDriveReceive(&d, &rx, now + 20U, now + 20U);
    assert(HtFdcanDriveRecoverOff(&d, now + 20U));

    /* Impossible position jump -> unrecoverable HT_FAULT_POSITION. */
    m.position_rad += 5.0;
    assert(HtFdcanDriveStepMit(&d, false, NULL, now + 30U, now + 30U, &tx));
    assert(VirtualMotorHandleTx(&m, &tx, &rx));
    HtFdcanDriveReceive(&d, &rx, now + 30U, now + 30U);
    assert(d.state == HT_DRIVE_FAULT && (d.fault & HT_FAULT_POSITION) != 0U);
    assert(!HtFdcanDriveRecoverOff(&d, now + 30U));
}

static void TestLatchedTimeoutOneFrameStopClear(void)
{
    HtFdcanDrive_s d;
    VirtualS2Motor_s m;
    HtFdcanDriveConfig_s c = MakeDriveConfig(HT_CTRL_VELOCITY, true);
    HtFdcanFrame_s tx, rx;
    uint32_t now = 0U;

    VirtualMotorInit(&m, "5036_02");
    assert(HtFdcanDriveInit(&d, &c, now));
    DriveToReady(&d, &m, &now);

    /* Transition through CALIB_CUR_ZERO (0x06) into RUNNING. */
    for (int i = 0; i < 3; ++i)
    {
        assert(HtFdcanDriveStepVelocity(&d, true, 1.0f, now, now, &tx));
        assert(VirtualMotorHandleTx(&m, &tx, &rx));
        HtFdcanDriveReceive(&d, &rx, now + 1U, now + 1U);
        now += 10U;
    }
    assert(d.state == HT_DRIVE_RUNNING && HtFdcanDriveTorqueValid(&d, now));

    /* Motor trips latched timeout: mode=0x04 (HT_MODE_FAULT), fault=0x15. */
    m.mode = HT_MODE_FAULT;
    m.fault_code = HT_ERR_COMM_TIMEOUT;
    m.velocity_rad_s = 0.0;
    m.torque_nm = 0.0;
    assert(HtFdcanDriveStepVelocity(&d, true, 1.0f, now, now, &tx));
    assert(VirtualMotorHandleTx(&m, &tx, &rx));
    assert(rx.data[1] == HT_MODE_FAULT && rx.data[2] == HT_ERR_COMM_TIMEOUT);
    HtFdcanDriveReceive(&d, &rx, now, now);
    assert(d.state == HT_DRIVE_FAULT && d.last_motor_fault_code == HT_ERR_COMM_TIMEOUT);
    assert(!HtFdcanDriveTorqueValid(&d, now));
    assert(!HtFdcanDriveRecoverOff(&d, now));

    /* Step 1 in FAULT emits STOP (0x01/0x0B). Simulate S2 v0.8.1 1-frame status latency:
     * reply to STOP still reports 0x04/0x15, while motor clears internally to 0x01/0x00. */
    now += 10U;
    assert(HtFdcanDriveStepVelocity(&d, false, 0.0f, now, now, &tx));
    assert(tx.data[0] == HT_MODE_STOP && tx.data[1] == HT_QUERY_STATE);
    HtFdcanFrame_s lagged = {
        .id = HtFdcanRxId(HT_FDCAN_TYPE_TINT32, m.id),
        .length = 16U, .fd_frame = true, .brs = tx.brs,
        .data = {HT_QUERY_STATE, HT_MODE_FAULT, HT_ERR_COMM_TIMEOUT}
    };
    m.mode = HT_MODE_STOP;
    m.fault_code = HT_ERR_NONE;
    HtFdcanDriveReceive(&d, &lagged, now, now);
    assert(d.state == HT_DRIVE_FAULT && !HtFdcanDriveRecoverOff(&d, now));

    /* Step 2 MUST emit QUERY_STATE (0x00/0x0B) — lagged 0x15 must not break alternation. */
    now += 10U;
    assert(HtFdcanDriveStepVelocity(&d, false, 0.0f, now, now, &tx));
    assert(tx.data[0] == HT_MODE_QUERY && tx.data[1] == HT_QUERY_STATE);
    assert(VirtualMotorHandleTx(&m, &tx, &rx));
    assert(rx.data[1] == HT_MODE_STOP && rx.data[2] == HT_ERR_NONE);
    HtFdcanDriveReceive(&d, &rx, now, now);
    assert(HtFdcanDriveRecoverOff(&d, now) && d.state == HT_DRIVE_READY);

    /* Persistent fault must strictly alternate STOP -> QUERY_STATE -> STOP -> QUERY_STATE. */
    m.mode = HT_MODE_FAULT;
    m.fault_code = HT_ERR_COMM_TIMEOUT;
    now += 10U;
    assert(HtFdcanDriveStepVelocity(&d, false, 0.0f, now, now, &tx));
    assert(VirtualMotorHandleTx(&m, &tx, &rx));
    HtFdcanDriveReceive(&d, &rx, now, now);
    assert(d.state == HT_DRIVE_FAULT);

    const uint8_t expected_modes[4] = {HT_MODE_STOP, HT_MODE_QUERY, HT_MODE_STOP, HT_MODE_QUERY};
    for (int i = 0; i < 4; ++i)
    {
        now += 10U;
        assert(HtFdcanDriveStepVelocity(&d, false, 0.0f, now, now, &tx));
        assert(tx.data[0] == expected_modes[i] && tx.data[1] == HT_QUERY_STATE);
        assert(VirtualMotorHandleTx(&m, &tx, &rx));
        HtFdcanDriveReceive(&d, &rx, now, now);
        assert(!HtFdcanDriveRecoverOff(&d, now));
    }
}

static void WriteI16LE(uint8_t *dst, int16_t value)
{
    uint16_t raw;
    memcpy(&raw, &value, sizeof(raw));
    dst[0] = (uint8_t)(raw & 0xFFU);
    dst[1] = (uint8_t)((raw >> 8U) & 0xFFU);
}

static void TestClassic1MDriveIdentityAndUnwrap(void)
{
    HtFdcanDrive_s d;
    HtFdcanDriveConfig_s c = MakeDriveConfig(HT_CTRL_VELOCITY, true);
    c.protocol.classic_can = true;
    c.protocol.control_format = HT_FORMAT_TINT16;
    c.protocol.use_brs = false;
    c.protocol.mit_protocol_confirmed = false;
    c.max_position_error_rad = 1.0f;

    HtFdcanFrame_s tx, rx;
    uint32_t now = 0U;
    assert(HtFdcanDriveInit(&d, &c, now));
    assert(HtFdcanDriveOutputAllowed(&d));

    for (uint32_t i = 0U; i < 500U; ++i)
    {
        (void)HtFdcanDriveStepVelocity(&d, false, 0.0f, now, now, &tx);
        ++now;
    }
    assert(HtFdcanDriveStepVelocity(&d, false, 0.0f, now, now, &tx));
    assert(d.state == HT_DRIVE_CHECK_MODEL && !tx.fd_frame && tx.data[1] == HT_QUERY_FW_VERSION);

    /* Classic FW reply: v0.8.1 */
    rx = (HtFdcanFrame_s){.id = 0x00010100UL, .length = 4U, .fd_frame = false,
                          .data = {HT_QUERY_FW_VERSION, 0x01U, 0x08U, 0x00U}};
    HtFdcanDriveReceive(&d, &rx, now, now);
    assert(d.state == HT_DRIVE_STOPPING && d.model_confirmed);

    /* Alternate STOP -> QUERY_STATE to reach READY. */
    now += 20U;
    assert(HtFdcanDriveStepVelocity(&d, false, 0.0f, now, now, &tx));
    assert(!tx.fd_frame && tx.data[0] == HT_MODE_STOP);
    now += 20U;
    assert(HtFdcanDriveStepVelocity(&d, false, 0.0f, now, now, &tx));
    assert(!tx.fd_frame && tx.data[0] == HT_MODE_QUERY);
    rx = (HtFdcanFrame_s){.id = 0x00010100UL, .length = 8U, .fd_frame = false,
                          .data = {HT_QUERY_STATE, HT_MODE_STOP, HT_ERR_NONE, 0, 0, 0, 0, 0}};
    WriteI16LE(&rx.data[3], 32700);
    HtFdcanDriveReceive(&d, &rx, now, now);
    assert(d.state == HT_DRIVE_READY && !HtFdcanDriveTorqueValid(&d, now));

    /* Enable -> RUNNING on Classic; torque validity must stay false on 8B reply. */
    now += 20U;
    assert(HtFdcanDriveStepVelocity(&d, true, 0.0f, now, now, &tx));
    assert(d.state == HT_DRIVE_STARTING && !tx.fd_frame && tx.length == 4U && tx.data[0] == HT_MODE_VEL);
    rx.data[1] = HT_MODE_VEL;
    WriteI16LE(&rx.data[3], 32750);
    HtFdcanDriveReceive(&d, &rx, now + 1U, now + 1U);
    assert(d.state == HT_DRIVE_RUNNING && !HtFdcanDriveTorqueValid(&d, now + 1U));

    /* Wrap across +32767 -> -32700 cleanly (+136 LSB = +0.0136 rev = +0.0855 rad). */
    now += 20U;
    WriteI16LE(&rx.data[3], -32700);
    HtFdcanDriveReceive(&d, &rx, now, now);
    assert(d.fault == 0U && d.unwrapped_pos_raw_i16 == 32836);
    assert(fabs(d.mechanical_rad - (32836.0 / 10000.0) * HT_FDCAN_TWO_PI) < 1e-4);
}

static int16_t WrapSingleTurn10000(int64_t raw)
{
    int64_t mod = (raw + 5000) % 10000;
    if (mod < 0)
    {
        mod += 10000;
    }
    return (int16_t)(mod - 5000);
}

static void ClassicDriveToRunning(HtFdcanDrive_s *d, int16_t init_pos_raw, uint32_t *now_ms)
{
    HtFdcanDriveConfig_s c = MakeDriveConfig(HT_CTRL_VELOCITY, true);
    c.protocol.classic_can = true;
    c.protocol.control_format = HT_FORMAT_TINT16;
    c.protocol.use_brs = false;
    c.protocol.mit_protocol_confirmed = false;
    c.max_position_error_rad = 1.0f;

    HtFdcanFrame_s tx, rx;
    *now_ms = 0U;
    assert(HtFdcanDriveInit(d, &c, *now_ms));
    for (uint32_t i = 0U; i < 500U; ++i)
    {
        (void)HtFdcanDriveStepVelocity(d, false, 0.0f, *now_ms, *now_ms, &tx);
        ++(*now_ms);
    }
    assert(HtFdcanDriveStepVelocity(d, false, 0.0f, *now_ms, *now_ms, &tx));
    rx = (HtFdcanFrame_s){.id = 0x00010100UL, .length = 4U, .fd_frame = false,
                          .data = {HT_QUERY_FW_VERSION, 0x01U, 0x08U, 0x00U}};
    HtFdcanDriveReceive(d, &rx, *now_ms, *now_ms);

    *now_ms += 20U;
    assert(HtFdcanDriveStepVelocity(d, false, 0.0f, *now_ms, *now_ms, &tx));
    *now_ms += 20U;
    assert(HtFdcanDriveStepVelocity(d, false, 0.0f, *now_ms, *now_ms, &tx));
    rx = (HtFdcanFrame_s){.id = 0x00010100UL, .length = 8U, .fd_frame = false,
                          .data = {HT_QUERY_STATE, HT_MODE_STOP, HT_ERR_NONE, 0, 0, 0, 0, 0}};
    WriteI16LE(&rx.data[3], init_pos_raw);
    HtFdcanDriveReceive(d, &rx, *now_ms, *now_ms);
    assert(d->state == HT_DRIVE_READY);

    *now_ms += 20U;
    assert(HtFdcanDriveStepVelocity(d, true, 0.0f, *now_ms, *now_ms, &tx));
    rx.data[1] = HT_MODE_VEL;
    WriteI16LE(&rx.data[3], init_pos_raw);
    HtFdcanDriveReceive(d, &rx, *now_ms + 1U, *now_ms + 1U);
    *now_ms += 1U;
    assert(d->state == HT_DRIVE_RUNNING && d->fault == 0U);
}

static void TestClassic1MSingleTurn5000Wrap(void)
{
    HtFdcanDrive_s d;
    uint32_t now = 0U;
    HtFdcanFrame_s rx = {.id = 0x00010100UL, .length = 8U, .fd_frame = false,
                         .data = {HT_QUERY_STATE, HT_MODE_VEL, HT_ERR_NONE, 0, 0, 0, 0, 0}};

    /* Start at +4915 (+176.9 deg), matching live robot state before turning past +180 deg. */
    ClassicDriveToRunning(&d, 4915, &now);

    /* Approach seam to +4990, then cross forward +4990 -> -4990 (+20 LSB -> 5010). */
    now += 20U;
    WriteI16LE(&rx.data[3], 4990);
    HtFdcanDriveReceive(&d, &rx, now, now);
    assert(d.fault == 0U && d.unwrapped_pos_raw_i16 == 4990);

    now += 20U;
    WriteI16LE(&rx.data[3], -4990);
    HtFdcanDriveReceive(&d, &rx, now, now);
    assert(d.fault == 0U && d.unwrapped_pos_raw_i16 == 5010);
    assert(fabs(d.mechanical_rad - (5010.0 / 10000.0) * HT_FDCAN_TWO_PI) < 1e-6);

    /* Cross backward -4990 -> +4990 (-20 LSB -> 4990). */
    now += 20U;
    WriteI16LE(&rx.data[3], 4990);
    HtFdcanDriveReceive(&d, &rx, now, now);
    assert(d.fault == 0U && d.unwrapped_pos_raw_i16 == 4990);

    /* 1-LSB float rounding overshoot past +/-5000: +5001 -> -4998 (+1 LSB net -> 5002). */
    now += 20U;
    WriteI16LE(&rx.data[3], 5001);
    HtFdcanDriveReceive(&d, &rx, now, now);
    assert(d.fault == 0U && d.unwrapped_pos_raw_i16 == 5001);

    now += 20U;
    WriteI16LE(&rx.data[3], -4998);
    HtFdcanDriveReceive(&d, &rx, now, now);
    assert(d.fault == 0U && d.unwrapped_pos_raw_i16 == 5002);

    /* Sweep continuously +2.5 rev forward then -2.5 rev backward at ~0.8 rad/s (2 ms steps). */
    double pos_raw_f = 5002.0;
    const double step_lsb = (0.8 / HT_FDCAN_TWO_PI) * HT_FDCAN_TINT16_POS_SCALE * 0.002;
    const int64_t fwd_steps = (int64_t)llround(25000.0 / step_lsb);
    for (int64_t i = 0; i < fwd_steps; ++i)
    {
        now += 2U;
        pos_raw_f += step_lsb;
        WriteI16LE(&rx.data[3], WrapSingleTurn10000((int64_t)llround(pos_raw_f)));
        HtFdcanDriveReceive(&d, &rx, now, now);
        assert(d.fault == 0U);
    }
    double exp_fwd_rad = ((double)llround(pos_raw_f) / HT_FDCAN_TINT16_POS_SCALE) * HT_FDCAN_TWO_PI;
    assert(fabs(d.mechanical_rad - exp_fwd_rad) < 1e-3);

    for (int64_t i = 0; i < fwd_steps; ++i)
    {
        now += 2U;
        pos_raw_f -= step_lsb;
        WriteI16LE(&rx.data[3], WrapSingleTurn10000((int64_t)llround(pos_raw_f)));
        HtFdcanDriveReceive(&d, &rx, now, now);
        assert(d.fault == 0U);
    }
    double exp_back_rad = ((double)llround(pos_raw_f) / HT_FDCAN_TINT16_POS_SCALE) * HT_FDCAN_TWO_PI;
    assert(fabs(d.mechanical_rad - exp_back_rad) < 1e-3);

    /* Genuine abrupt jump across seam (+4500 -> -4500 = +1000 LSB = 0.628 rad in 2 ms) MUST fault. */
    ClassicDriveToRunning(&d, 4500, &now);
    now += 2U;
    WriteI16LE(&rx.data[3], -4500);
    HtFdcanDriveReceive(&d, &rx, now, now);
    assert(d.state == HT_DRIVE_FAULT && (d.fault & HT_FAULT_POSITION) != 0U);
    assert(!HtFdcanDriveRecoverOff(&d, now));

    /* Genuine abrupt jump mid-range (+1000 -> +2500 in 2 ms) MUST fault. */
    ClassicDriveToRunning(&d, 1000, &now);
    now += 2U;
    WriteI16LE(&rx.data[3], 2500);
    HtFdcanDriveReceive(&d, &rx, now, now);
    assert(d.state == HT_DRIVE_FAULT && (d.fault & HT_FAULT_POSITION) != 0U);
    assert(!HtFdcanDriveRecoverOff(&d, now));
}

static void TestClassic1MPositionHoldLifecycleAndRunawayGuard(void)
{
    HtFdcanDrive_s d;
    uint32_t now = 0U;
    ClassicDriveToRunning(&d, -2500, &now);

    HtFdcanFrame_s tx;
    HtFdcanFrame_s rx = {
        .id = 0x00010100UL, .length = 8U, .fd_frame = false, .brs = false,
        .data = {HT_QUERY_STATE, HT_MODE_VEL, HT_ERR_NONE, 0U, 0U, 0U, 0U, 0U}
    };
    WriteI16LE(&rx.data[3], -2500);

    /* 1. Normal hold=false delegates to 0x1C velocity. */
    now += 2U;
    assert(HtFdcanDriveStepPositionHold(&d, true, false, 0.25f, now, now, &tx));
    assert(tx.length == 4U && tx.data[0] == HT_MODE_VEL && d.pos_hold_phase == HT_POS_HOLD_OFF);

    /* 2. hold=true -> STOP_TO_POS -> emits STOP -> motor replies STOP -> captures raw target. */
    now += 2U;
    assert(HtFdcanDriveStepPositionHold(&d, true, true, 0.0f, now, now, &tx));
    assert(tx.length == 2U && tx.data[0] == HT_MODE_STOP && d.pos_hold_phase == HT_POS_HOLD_STOP_TO_POS);
    rx.data[1] = HT_MODE_STOP;
    WriteI16LE(&rx.data[3], -2490);
    HtFdcanDriveReceive(&d, &rx, now, now);
    assert(d.fault == 0U && d.pos_hold_phase == HT_POS_HOLD_ENTER_POS && d.pos_hold_target_raw == -2490);

    /* 3. ENTER_POS emits 0x1D with captured raw LSB, tolerates CALIB_CUR_ZERO (0x06). */
    now += 2U;
    assert(HtFdcanDriveStepPositionHold(&d, true, true, 0.0f, now, now, &tx));
    assert(tx.length == 4U && tx.data[0] == HT_MODE_POSITION && tx.data[1] == HT_QUERY_STATE);
    int16_t sent_raw = (int16_t)((uint16_t)tx.data[2] | ((uint16_t)tx.data[3] << 8U));
    assert(sent_raw == -2490);
    rx.data[1] = HT_MODE_CALIB_CUR_ZERO;
    HtFdcanDriveReceive(&d, &rx, now, now);
    assert(d.fault == 0U && d.pos_hold_phase == HT_POS_HOLD_ENTER_POS);

    /* 4. Motor enters 0x1D -> HOLDING; small disturbance stays healthy. */
    now += 2U;
    rx.data[1] = HT_MODE_POSITION;
    WriteI16LE(&rx.data[3], -2480);
    HtFdcanDriveReceive(&d, &rx, now, now);
    assert(d.fault == 0U && d.pos_hold_phase == HT_POS_HOLD_HOLDING && !d.torque_feedback_valid);
    assert(HtFdcanDriveStepPositionHold(&d, true, true, 0.0f, now, now, &tx));
    assert(tx.length == 4U && tx.data[0] == HT_MODE_POSITION);

    /* 5. hold=false -> STOP_TO_VEL -> emits STOP -> ENTER_VEL -> emits 0x1C -> HT_POS_HOLD_OFF. */
    now += 2U;
    assert(HtFdcanDriveStepPositionHold(&d, true, false, 0.0f, now, now, &tx));
    assert(tx.length == 2U && tx.data[0] == HT_MODE_STOP && d.pos_hold_phase == HT_POS_HOLD_STOP_TO_VEL);
    rx.data[1] = HT_MODE_STOP;
    HtFdcanDriveReceive(&d, &rx, now, now);
    assert(d.fault == 0U && d.pos_hold_phase == HT_POS_HOLD_ENTER_VEL);
    now += 2U;
    assert(HtFdcanDriveStepPositionHold(&d, true, false, 0.0f, now, now, &tx));
    assert(tx.length == 4U && tx.data[0] == HT_MODE_VEL);
    rx.data[1] = HT_MODE_VEL;
    HtFdcanDriveReceive(&d, &rx, now, now);
    assert(d.fault == 0U && d.pos_hold_phase == HT_POS_HOLD_OFF && d.state == HT_DRIVE_RUNNING);

    /* 6. Runaway guard (> 0.25 rad excursion in 0x1D) latches HT_FAULT_POSITION & emits STOP. */
    now += 2U;
    assert(HtFdcanDriveStepPositionHold(&d, true, true, 0.0f, now, now, &tx));
    rx.data[1] = HT_MODE_STOP;
    WriteI16LE(&rx.data[3], -2480);
    HtFdcanDriveReceive(&d, &rx, now, now);
    now += 2U;
    assert(HtFdcanDriveStepPositionHold(&d, true, true, 0.0f, now, now, &tx));
    rx.data[1] = HT_MODE_POSITION;
    HtFdcanDriveReceive(&d, &rx, now, now);
    assert(d.pos_hold_phase == HT_POS_HOLD_HOLDING);

    for (int i = 1; i <= 50 && d.fault == 0U; ++i)
    {
        now += 2U;
        WriteI16LE(&rx.data[3], (int16_t)(-2480 + i * 10)); /* smooth 0.314 rad drift > 0.25 rad */
        HtFdcanDriveReceive(&d, &rx, now, now);
    }
    assert(d.state == HT_DRIVE_FAULT && (d.fault & HT_FAULT_POSITION) != 0U);
    assert(d.pos_hold_phase == HT_POS_HOLD_OFF);

    /* 7. Runaway guard (> 2.0 rad/s in 0x1D) latches HT_FAULT_POSITION. */
    ClassicDriveToRunning(&d, 0, &now);
    now += 2U;
    assert(HtFdcanDriveStepPositionHold(&d, true, true, 0.0f, now, now, &tx));
    rx.data[1] = HT_MODE_STOP;
    WriteI16LE(&rx.data[3], 0);
    WriteI16LE(&rx.data[5], 0);
    HtFdcanDriveReceive(&d, &rx, now, now);
    now += 2U;
    assert(HtFdcanDriveStepPositionHold(&d, true, true, 0.0f, now, now, &tx));
    rx.data[1] = HT_MODE_POSITION;
    WriteI16LE(&rx.data[5], 1500); /* 0.375 rps = 2.356 rad/s > 2.0 rad/s */
    HtFdcanDriveReceive(&d, &rx, now, now);
    assert(d.state == HT_DRIVE_FAULT && (d.fault & HT_FAULT_POSITION) != 0U);
    assert(d.pos_hold_phase == HT_POS_HOLD_OFF);
}

int main(void)
{
    TestC2VelocityLifecycleAndMode06();
    TestP0TimeoutAndModelGates();
    TestC1MitMultiTurnAndFaultRecovery();
    TestLatchedTimeoutOneFrameStopClear();
    TestClassic1MDriveIdentityAndUnwrap();
    TestClassic1MSingleTurn5000Wrap();
    TestClassic1MPositionHoldLifecycleAndRunawayGuard();
    puts("PASS ht_fdcan_drive: C2 primary, CALIB_CUR_ZERO guard, torque validity, P0 timeout lockout, 1-frame STOP clear, C1 multi-turn, Classic 1M multi-turn, +/-5000 wrap & 0x1D pos hold");
    return 0;
}
