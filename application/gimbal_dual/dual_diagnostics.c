#include "dual_diagnostics.h"
#include "gimbal.h"
#include "dual_gimbal_port.h"
#include "diagnostics.h"
#include "bench_features.h"

void DualDiagnosticsReport(TextConsole_s *console, uint32_t now)
{
    DualRuntimeStatus_s s;
    DualPortStats_s port;
    GimbalGetStatus(&s);
    DualPortGetStats(&port);
    TextConsolePrint(console, "[dual] t=%lu cycles=%lu config=%u gate=%u port_tx=%u en=%u on=%u fault=%lu age_ms=%lu\r\n",
        (unsigned long)now, (unsigned long)s.cycles, s.configuration_valid, s.output_gate, port.output_allowed,
        s.control.enabled_mask, s.motor_on_mask, (unsigned long)s.control.fault,
        (unsigned long)(now - s.control.sample_ms));
    TextConsolePrint(console, "[dual_inputs] rc=%u mode=%u axes=%u centered=%u vision_bound=%u vision=%u frames=%lu imu=%u imu_control=%u imu_ref=%lu vision_ref=%lu\r\n",
        s.remote.valid, s.remote.mode, s.remote.axes, s.remote.centered, port.vision_bound, s.vision.valid,
        (unsigned long)s.vision_updates, s.attitude.valid, s.attitude_valid_for_control,
        (unsigned long)s.attitude_reference_id, (unsigned long)s.vision.reference_id);
    TextConsolePrint(console, "[dual_modules] yaw=%s pitch=%s remote=%s vision=%s imu=%s attitude=%s\r\n",
        BENCH_ENABLE_YAW ? "ENABLED" : "DISABLED", BENCH_ENABLE_PITCH ? "ENABLED" : "DISABLED",
        BENCH_ENABLE_REMOTE ? "ENABLED" : "DISABLED", BENCH_ENABLE_VISION ? "ENABLED" : "DISABLED",
        BENCH_ENABLE_IMU ? "ENABLED" : "DISABLED", BENCH_ATTITUDE_ACTIVE ? "ENABLED" : "DISABLED");
    for (unsigned i = 0U; i < GIMBAL_AXES; ++i)
    {
        TextConsolePrint(console, "[dual_axis%u] stage=%u fault=%lu pos_mrad=%ld target_mrad=%ld torque_mNm=%ld temp=%u/%u\r\n",
            i, s.drive_state[i], (unsigned long)s.drive_fault[i], (long)TextConsoleScaled(s.mechanical_rad[i], 1000.0),
            (long)TextConsoleScaled(s.control.reference[i].angle_rad, 1000.0),
            (long)TextConsoleScaled(s.control.axis[i].torque_nm, 1000.0),
            s.motor[i].mos_temperature_c, s.motor[i].rotor_temperature_c);
    }
    DiagnosticsPrintTiming(console, "dual", &s.timing);
}
