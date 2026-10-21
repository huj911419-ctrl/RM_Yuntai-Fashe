#include "virtual_hardware.h"
#include "crc_ref.h"
#include <assert.h>
#include <math.h>
#include <string.h>

enum { EVENT_CAPACITY = 512U, HISTORY_CAPACITY = 256U };

DualRuntimeConfig_s VirtualRuntimeConfig(void)
{
    DualRuntimeConfig_s c = {0};
    c.control = (DualGimbalConfig_s){.max_step_ms = 10U, .remote_timeout_ms = 100U,
        .imu_timeout_ms = 20U, .motor_timeout_ms = 50U, .vision_timeout_ms = 80U,
        .hardware_confirmed = true, .velocity_feedforward = true};
    c.remote = (DualRemoteConfig_s){.channel = {0U, 1U}, .direction = {1, 1}, .max_rate_rad_s = {2.0f, 2.0f},
        .deadband = 80.0f / 660.0f, .expo = 0.5f, .timeout_ms = 100U};
    c.vision = (GimbalVisionConfig_s){.radians_per_angle_unit = 1.0f, .radians_per_rate_unit = 1.0f,
        .timeout_ms = 80U, .reference_id = 1U, .contract_confirmed = true, .yaw_rate_trusted = true, .yaw_wrapped = true};
    c.minimum_cos_pitch = 0.2f;
    c.installation_confirmed = true;
    c.output_enabled = true; /* Virtual backend only; never included in ARM. */
    for (unsigned i = 0U; i < 2U; ++i)
    {
        c.control.axis[i] = (DualGimbalAxisConfig_s){
            .servo = {.angle_kp_s = 8.0f, .rate_kp_nm_s = 0.12f, .rate_ki_nm = 0.8f,
                .integral_limit_nm = 0.2f, .torque_limit_nm = 0.5f, .rate_limit_rad_s = 3.0f,
                .inertia_kg_m2 = 0.02f},
            .trajectory = {.max_rate_rad_s = 2.0f, .acceleration_rad_s2 = 5.0f,
                .deceleration_rad_s2 = 10.0f, .tracking_window_rad = 0.4f},
            .limit_enabled = i == 1U, .mechanical_min_rad = -1.0f, .mechanical_max_rad = 1.0f,
            .soft_margin_rad = 0.1f, .maximum_measured_rate_rad_s = 10.0f,
            .maximum_temperature_c = 70.0f, .maximum_tracking_error_rad = 3.0f};
        c.drive[i] = (DmMitDriveConfig_s){
            .protocol = {.esc_id = (uint16_t)(i + 1U), .master_id = (uint16_t)(i + 17U),
                .pmax_rad = 12.5f, .vmax_rad_s = 30.0f, .tmax_nm = 10.0f,
                .motor_torque_limit_nm = 0.5f, .joint_torque_limit_nm = 0.5f,
                .motor_rad_per_joint_rad = 1.0f, .direction = 1, .command_timeout_ms = 10U, .protocol_confirmed = true},
            .feedback_timeout_ms = 50U, .setup_timeout_ms = 1000U, .retry_ms = 10U,
            .temperature_limit_c = 70.0f, .position_wrap_rad = 25.0f, .encoder_confirmed = true};
    }
    c.control.axis[1].servo.gravity = (GimbalGravityConfig_s){.gain_nm = 0.05f, .offset_rad = 1.5707963268f, .limit_nm = 0.1f};
    return c;
}

VirtualPlantConfig_s VirtualPlantConfig(void)
{
    return (VirtualPlantConfig_s){.inertia = {0.02, 0.02}, .damping = {0.05, 0.05},
        .coulomb = {0.008, 0.008}, .gravity_nm = 0.05, .torque_limit_nm = 0.5,
        .torque_time_constant_s = 0.004, .tx_delay_ms = 1U, .feedback_delay_ms = 1U,
        .feedback_period_ms = 2U, .seed = 20261021U};
}

static double Noise(VirtualHardware_s *v, double amplitude)
{
    v->random = v->random * 1664525U + 1013904223U;
    return amplitude * (2.0 * ((v->random >> 8) / 16777215.0) - 1.0);
}

static VirtualEvent_s *Queue(VirtualHardware_s *v, VirtualEventKind_e kind, uint32_t delay)
{
    for (unsigned i = 0U; i < EVENT_CAPACITY; ++i)
    {
        if (!v->events[i].used)
        {
            v->events[i] = (VirtualEvent_s){.kind = kind, .due_ms = v->now_ms + delay,
                .sequence = ++v->event_sequence, .used = true};
            return &v->events[i];
        }
    }
    assert(false && "bounded virtual event queue exhausted");
    return NULL;
}

bool VirtualSend(void *context, const DmMitFrame_s frames[2], uint8_t mask, bool emergency)
{
    VirtualHardware_s *v = context;
    if (v->tx_fail)
    {
        return false;
    }
    if (emergency)
    {
        for (unsigned j = 0U; j < EVENT_CAPACITY; ++j)
        {
            if (v->events[j].kind == VIRTUAL_TX)
            {
                v->events[j].used = false;
            }
        }
    }
    for (unsigned i = 0U; i < 2U; ++i)
    {
        if (mask & (1U << i))
        {
            assert(frames[i].length == 4U || frames[i].length == 8U);
            VirtualEvent_s *e = Queue(v, VIRTUAL_TX, v->config.tx_delay_ms);
            e->axis = (uint8_t)i;
            e->id = frames[i].id;
            e->length = frames[i].length;
            memcpy(e->bytes, frames[i].data, e->length);
            ++v->tx_frames;
        }
    }
    return true;
}

bool VirtualInit(VirtualHardware_s *v, const DualRuntimeConfig_s *r, const VirtualPlantConfig_s *p)
{
    memset(v, 0, sizeof(*v));
    v->config = *p;
    v->random = p->seed;
    FakeBmi088Init(&v->bmi);
    ImuPipelineConfig_s imu = {.attitude = {.axis_map = {1, 2, 3}, .gravity_m_s2 = 9.80665f,
        .accel_gate_m_s2 = 1.0f, .correction_gain_s = 2.0f, .stationary_gyro_rad_s = 0.05f,
        .stationary_gyro_span = 0.01f, .stationary_accel_span = 0.2f, .max_gyro_rad_s = 35.0f,
        .calibration_samples = 1000U, .max_step_ms = 10U, .stale_ms = 20U},
        .attitude_enabled = true, .mounting_confirmed = true};
    bool initialized = ImuPipelineInit(&v->imu, &imu, FakeBmi088Transfer, &v->bmi, 1U, 0U);
    for (unsigned i = 0U; i < 2U; ++i)
    {
        v->motor[i].temperature = 25.0;
    }
    return DualRuntimeInit(&v->runtime, r, VirtualSend, v, 0U) && initialized;
}

static uint16_t Encode(double value, double range, unsigned codes)
{
    double bounded = fmax(-range, fmin(range, value));
    return (uint16_t)lround((bounded / range + 1.0) * (0.5 * codes));
}

static void Feedback(VirtualHardware_s *v, unsigned axis)
{
    ++v->feedback_sent[axis];
    if (v->feedback_loss[axis] || (v->config.drop_every_feedback &&
        v->feedback_sent[axis] % v->config.drop_every_feedback == 0U))
    {
        ++v->feedback_dropped[axis];
        return;
    }
    VirtualEvent_s *e = Queue(v, VIRTUAL_RX, v->config.feedback_delay_ms);
    const DmMitConfig_s *c = &v->runtime.config.drive[axis].protocol;
    VirtualMotor_s *m = &v->motor[axis];
    e->id = c->master_id;
    e->length = 8U;
    uint16_t position = Encode(remainder(m->angle, 2.0 * c->pmax_rad), c->pmax_rad, 65535U);
    uint16_t rate = Encode(m->rate, c->vmax_rad_s, 4095U);
    uint16_t torque = Encode(m->torque, c->tmax_nm, 4095U);
    e->bytes[0] = (uint8_t)((v->inject_motor_error ? 8U : m->enabled ? 1U : 0U) << 4) | (c->esc_id & 0xFU);
    e->bytes[1] = (uint8_t)(position >> 8);
    e->bytes[2] = (uint8_t)position;
    e->bytes[3] = (uint8_t)(rate >> 4);
    e->bytes[4] = (uint8_t)((rate << 4) | (torque >> 8));
    e->bytes[5] = (uint8_t)torque;
    e->bytes[6] = e->bytes[7] = v->inject_hot ? 80U : (uint8_t)m->temperature;
}

static void MotorReceive(VirtualHardware_s *v, const VirtualEvent_s *e)
{
    unsigned axis = e->axis;
    const DmMitConfig_s *c = &v->runtime.config.drive[axis].protocol;
    VirtualMotor_s *m = &v->motor[axis];
    if (e->id == 0x7FFU)
    {
        assert(e->length == 4U && e->bytes[2] == 0x33U && e->bytes[3] == 0x0AU);
        VirtualEvent_s *reply = Queue(v, VIRTUAL_RX, v->config.feedback_delay_ms);
        reply->id = c->master_id;
        reply->length = 8U;
        memcpy(reply->bytes, e->bytes, 4U);
        reply->bytes[4] = v->malformed_mode ? 3U : 1U;
        return;
    }
    assert(e->id == c->esc_id && e->length == 8U);
    bool special = true;
    for (unsigned j = 0U; j < 7U; ++j)
    {
        special = special && e->bytes[j] == 0xFFU;
    }
    m->last_command_ms = v->now_ms;
    if (special)
    {
        assert(e->bytes[7] == 0xFCU || e->bytes[7] == 0xFDU); /* No clear/zero/flash commands. */
        m->enabled = e->bytes[7] == 0xFCU;
        m->commanded_torque = 0.0;
        if (m->enabled)
        {
            ++v->enable_frames;
        }
        else
        {
            ++v->disable_frames;
        }
    }
    else
    {
        unsigned kp = ((e->bytes[3] & 0xFU) << 8) | e->bytes[4];
        unsigned kd = (e->bytes[5] << 4) | (e->bytes[6] >> 4);
        assert(kp == 0U && kd == 0U);
        unsigned torque = ((e->bytes[6] & 0xFU) << 8) | e->bytes[7];
        m->commanded_torque = ((2.0 * torque) / 4095.0 - 1.0) * c->tmax_nm;
        assert(fabs(m->commanded_torque) <= c->motor_torque_limit_nm + 1e-6);
        ++v->torque_frames;
    }
}

static void Deliver(VirtualHardware_s *v)
{
    /* Stable due-time/creation order also when free slots are reused. */
    for (;;)
    {
        unsigned chosen = EVENT_CAPACITY;
        for (unsigned i = 0U; i < EVENT_CAPACITY; ++i)
        {
            if (v->events[i].used && v->now_ms - v->events[i].due_ms < 0x80000000U &&
                (chosen == EVENT_CAPACITY || v->events[i].due_ms < v->events[chosen].due_ms ||
                 (v->events[i].due_ms == v->events[chosen].due_ms && v->events[i].sequence < v->events[chosen].sequence)))
            {
                chosen = i;
            }
        }
        if (chosen == EVENT_CAPACITY)
        {
            break;
        }
        VirtualEvent_s e = v->events[chosen];
        v->events[chosen].used = false;
        if (e.kind == VIRTUAL_TX)
        {
            MotorReceive(v, &e);
        }
        else if (v->receive != NULL)
        {
            v->receive(v->receive_context, &e);
        }
        else if (e.kind == VIRTUAL_RX)
        {
            DmMitFrame_s frame = {.id = e.id, .length = e.length};
            memcpy(frame.data, e.bytes, e.length);
            DualRuntimeCan(&v->runtime, &frame, e.due_ms, v->now_ms);
        }
        else
        {
            for (unsigned j = 0U; j < e.length; ++j)
            {
                if (e.kind == VIRTUAL_REMOTE)
                {
                    DualRuntimeRemoteByte(&v->runtime, e.bytes[j], e.due_ms);
                }
                else
                {
                    DualRuntimeVisionByte(&v->runtime, e.bytes[j], e.due_ms);
                }
            }
        }
    }
}

static void SensorRegisters(VirtualHardware_s *v)
{
    unsigned old = (v->now_ms - (v->now_ms >= v->config.imu_delay_ms ? v->config.imu_delay_ms : 0U)) % HISTORY_CAPACITY;
    const VirtualPose_s *p = &v->history[old];
    double pitch = p->angle[1];
    double yaw_rate = p->rate[0] + p->base_rate;
    double gyro[3] = {-sin(pitch) * yaw_rate, p->rate[1], cos(pitch) * yaw_rate};
    double accel[3] = {-9.80665 * sin(pitch), 0.0, 9.80665 * cos(pitch)};
    for (unsigned i = 0U; i < 3U; ++i)
    {
        double g = (gyro[i] + Noise(v, v->config.gyro_noise_rad_s)) / (2000.0 * 0.017453292519943295 / 32768.0);
        double a = (accel[i] + Noise(v, v->config.accel_noise_m_s2)) / (6.0 * 9.80665 / 32768.0);
        FakeBmi088Raw(&v->bmi, BMI088_SENSOR_GYRO, i, (int16_t)lround(fmax(-32750.0, fmin(32750.0, g))));
        FakeBmi088Raw(&v->bmi, BMI088_SENSOR_ACCEL, i, (int16_t)lround(fmax(-32750.0, fmin(32750.0, a))));
    }
}

void VirtualTick(VirtualHardware_s *v)
{
    ++v->now_ms;
    Deliver(v);
    for (unsigned i = 0U; i < 2U; ++i)
    {
        VirtualMotor_s *m = &v->motor[i];
        if (v->now_ms - m->last_command_ms > 80U)
        {
            m->enabled = false; /* HYPOTHETICAL drive watchdog, not verified on actual DM. */
        }
        double requested = m->enabled ? m->commanded_torque : 0.0;
        double limited = fmax(-v->config.torque_limit_nm, fmin(v->config.torque_limit_nm, requested));
        v->actuator_saturated[i] = limited != requested;
        m->torque += (limited - m->torque) * (1.0 - exp(-0.001 / v->config.torque_time_constant_s));
        /* Virtual lab fixture supports a disabled Pitch. No assertion that a real
         * disabled gimbal can hold itself against gravity. */
        if (!m->enabled || v->jam[i])
        {
            m->rate = 0.0;
        }
        else
        {
            double friction = v->config.damping[i] * m->rate + v->config.coulomb[i] * tanh(m->rate / 0.02);
            double gravity = i == 1U ? v->config.gravity_nm * cos(m->angle) : 0.0;
            double acceleration = (m->torque - friction - gravity + v->external_torque[i]) / v->config.inertia[i];
            if (i == 0U)
            {
                /* Inertial angular acceleration = joint acceleration + base
                 * acceleration. Viscous/Coulomb friction remains joint-relative. */
                acceleration -= (v->base_rate - v->history[(v->now_ms - 1U) % HISTORY_CAPACITY].base_rate) / 0.001;
            }
            m->rate += acceleration * 0.001;
            m->angle += m->rate * 0.001;
        }
        m->temperature += (0.02 * m->torque * m->torque - 0.01 * (m->temperature - 25.0)) * 0.001;
        assert(isfinite(m->angle) && isfinite(m->rate));
        if (v->now_ms % v->config.feedback_period_ms == 0U)
        {
            Feedback(v, i);
        }
    }
    VirtualPose_s *p = &v->history[v->now_ms % HISTORY_CAPACITY];
    *p = (VirtualPose_s){.angle = {v->motor[0].angle, v->motor[1].angle},
        .rate = {v->motor[0].rate, v->motor[1].rate}, .base_yaw = v->base_yaw, .base_rate = v->base_rate};
    if (v->now_ms % 2U == 0U && !v->imu_freeze)
    {
        SensorRegisters(v);
        ImuPipelineStep(&v->imu, v->now_ms, !v->motor[0].enabled && !v->motor[1].enabled);
    }
}

void VirtualControl(VirtualHardware_s *v, bool invalid_imu)
{
    AttitudeOutput_s attitude = v->imu.attitude.output;
    if (invalid_imu)
    {
        attitude.gyro_rad_s[0] = NAN;
    }
    DualRuntimeAttitude(&v->runtime, &attitude, v->imu.reference_id, ImuPipelineControlValid(&v->imu, v->now_ms));
    DualRuntimeStep(&v->runtime, v->now_ms);
}

void VirtualRemote(VirtualHardware_s *v, uint8_t mode, uint8_t axes, float yaw, float pitch)
{
    uint16_t channels[2] = {(uint16_t)lround(1024.0 + fmax(-1.0, fmin(1.0, yaw)) * 660.0),
                            (uint16_t)lround(1024.0 + fmax(-1.0, fmin(1.0, pitch)) * 660.0)};
    uint64_t bits = channels[0] | ((uint64_t)channels[1] << 11) | ((uint64_t)1024U << 22) |
        ((uint64_t)1024U << 33) | ((uint64_t)mode << 44) | ((uint64_t)axes << 46);
    VirtualEvent_s *e = Queue(v, VIRTUAL_REMOTE, v->config.remote_delay_ms);
    e->length = 18U;
    for (unsigned i = 0U; i < 6U; ++i)
    {
        e->bytes[i] = (uint8_t)(bits >> (8U * i));
    }
}

static void FloatLE(uint8_t *out, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    for (unsigned i = 0U; i < 4U; ++i)
    {
        out[i] = (uint8_t)(bits >> (8U * i));
    }
}

void VirtualVision(VirtualHardware_s *v, uint8_t sequence, double yaw, double pitch, double yaw_rate, bool target)
{
    ++v->vision_sent;
    if (v->config.drop_every_vision && v->vision_sent % v->config.drop_every_vision == 0U)
    {
        ++v->vision_dropped;
        return;
    }
    VirtualEvent_s *e = Queue(v, VIRTUAL_VISION, v->config.vision_delay_ms);
    e->length = 34U;
    uint8_t *b = e->bytes;
    b[0] = 0x55U;
    b[1] = 25U;
    b[3] = sequence;
    b[4] = Get_CRC8_Check_Sum(b, 4U, 0xFFU);
    b[5] = 1U;
    b[7] = 0xAAU;
    FloatLE(b + 8U, (float)pitch);
    FloatLE(b + 12U, (float)yaw);
    FloatLE(b + 16U, (float)yaw_rate);
    b[24] = target ? 1U : 0U;
    b[31] = 0xA5U;
    uint16_t crc = Get_CRC16_Check_Sum(b, 32U, 0xFFFFU);
    b[32] = (uint8_t)crc;
    b[33] = (uint8_t)(crc >> 8);
    if (v->corrupt_vision)
    {
        b[15] ^= 1U;
    }
}
