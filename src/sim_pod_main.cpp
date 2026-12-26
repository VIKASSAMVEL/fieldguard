#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <deque>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>

#include "config.h"
#include "FallDetector.h"
#include "HeatStressEstimator.h"
#include "SosController.h"
#include "FakeBleService.h"
#include "FakeCellularModem.h"
#include "FakeHapticFeedback.h"
#include "FakeLed.h"
#include "FakePowerSource.h"

using namespace fieldguard;

namespace {

enum class SimScenario { kNormal, kFall, kStumble, kHeatwave };

std::mutex g_cmd_mutex;
std::deque<std::string> g_cmd_queue;
std::atomic<bool> g_running{true};

void stdinReaderLoop() {
    std::string line;
    while (g_running.load() && std::getline(std::cin, line)) {
        while (!line.empty() && (line.back() == '\r' || line.back() == '\n' || line.back() == ' ')) {
            line.pop_back();
        }
        if (line.empty()) continue;
        std::lock_guard<std::mutex> lock(g_cmd_mutex);
        g_cmd_queue.push_back(line);
    }
    g_running.store(false);
}

const char* sosStateName(SosState s) {
    switch (s) {
        case SosState::kNormal: return "NORMAL";
        case SosState::kSuspect: return "SUSPECT";
        case SosState::kPreAlert: return "PRE_ALERT";
        case SosState::kAlert: return "DISPATCHED";
        case SosState::kSending: return "DISPATCHED";
        case SosState::kCooldown: return "DISPATCHED";
    }
    return "NORMAL";
}

const char* heatTierName(HeatRiskTier t) {
    switch (t) {
        case HeatRiskTier::kNormal: return "NORMAL";
        case HeatRiskTier::kElevatedStrain: return "ELEVATED_STRAIN";
        case HeatRiskTier::kHighWarning: return "HIGH_WARNING";
        case HeatRiskTier::kCriticalAlarm: return "CRITICAL_ALARM";
    }
    return "NORMAL";
}

std::string toUpper(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
    return s;
}

}  // namespace

int main() {
    std::setvbuf(stdout, nullptr, _IONBF, 0);

    Config cfg;
    cfg.sos_enable_pre_alert = true;
    cfg.sos_suspect_debounce_ms = 600;
    cfg.sos_pre_alert_window_ms = 15000;
    cfg.sos_cooldown_ms = 25000;
    cfg.heat_averaging_window_ms = 4000;  // Fast responsive window for interactive demo

    FakeCellularModem modem;
    modem.gnss_fix = {13.1852, 80.1042, true};
    modem.network_available = true;
    FakeLed led;
    FakeHapticFeedback haptic;
    FakePowerSource power;
    power.status = {88.0f, false};
    FakeBleService ble;
    ble.begin(cfg.ble_device_name);

    FallDetector fall_detector(cfg);
    HeatStressEstimator heat_estimator(cfg);
    SosController sos(cfg, modem, led, haptic, power);
    sos.attachBle(&ble);

    bool sensor_sht = true;
    bool sensor_tmp = true;
    bool sensor_mpu = true;
    bool sensor_max = true;

    SimScenario scenario = SimScenario::kNormal;
    uint32_t scenario_start_ms = 0;
    bool heel_tap_active = false;
    uint32_t heel_tap_start_ms = 0;
    bool manual_sos_pulse = false;
    HeatRiskTier prev_heat_tier = HeatRiskTier::kNormal;
    SosState prev_sos_state = SosState::kNormal;

    std::thread reader_thread(stdinReaderLoop);
    std::printf("[SIM_POD] FieldGuard C++17 Virtual Pod Ready (%s | 50Hz IMU + 2Hz BLE)\n",
                cfg.ble_device_name);

    uint32_t sim_ms = 0;
    uint32_t last_telemetry_ms = 0;

    while (g_running.load()) {
        // Drain incoming commands from backend / BLE RX
        while (true) {
            std::string raw_cmd;
            {
                std::lock_guard<std::mutex> lock(g_cmd_mutex);
                if (g_cmd_queue.empty()) break;
                raw_cmd = g_cmd_queue.front();
                g_cmd_queue.pop_front();
            }
            std::string cmd = toUpper(raw_cmd);
            if (cmd == "QUIT" || cmd == "EXIT") {
                g_running.store(false);
                break;
            } else if (cmd == "SIM_NORMAL" || cmd == "RESET") {
                scenario = SimScenario::kNormal;
                scenario_start_ms = sim_ms;
                sos.cancel("Reset", sim_ms);
                heat_estimator.reset();
                fall_detector.resetHeelTapDetector();
                manual_sos_pulse = false;
                heel_tap_active = false;
                prev_heat_tier = HeatRiskTier::kNormal;
                std::printf("[INFO:RESET] System returned to NORMAL.\n");
            } else if (cmd == "SIM_FALL") {
                scenario = SimScenario::kFall;
                scenario_start_ms = sim_ms;
                sos.cancel("NewFallScenario", sim_ms);
                modem.sms_results.assign(4, SmsResult::kSent);
                std::printf("[SIM_POD] Injecting kinematic fall sequence...\n");
            } else if (cmd == "SIM_STUMBLE") {
                scenario = SimScenario::kStumble;
                scenario_start_ms = sim_ms;
                sos.cancel("NewStumbleScenario", sim_ms);
                std::printf("[SIM_POD] Injecting stumble + walking recovery (false-alarm test)...\n");
            } else if (cmd == "SIM_HEAT") {
                scenario = SimScenario::kHeatwave;
                scenario_start_ms = sim_ms;
                modem.sms_results.assign(4, SmsResult::kSent);
                std::printf("[SIM_POD] Injecting afternoon heatwave physiological stress...\n");
            } else if (cmd == "HEEL_TAP") {
                heel_tap_active = true;
                heel_tap_start_ms = sim_ms;
                std::printf("[SIM_POD] Injecting hands-free heel double-tap gesture...\n");
            } else if (cmd == "SOS") {
                manual_sos_pulse = true;
                modem.sms_results.assign(4, SmsResult::kSent);
            } else if (cmd == "CANCEL" || cmd == "ABORT") {
                scenario = SimScenario::kNormal;
                manual_sos_pulse = false;
                heel_tap_active = false;
                sos.cancel("Mobile/Relay Command", sim_ms);
            } else if (cmd == "BUZZ") {
                haptic.buzz(400);
                haptic.vibrate(400);
                std::printf("[INFO:BUZZ] Hardware Buzzer & Vibrator Test Triggered!\n");
            } else if (cmd == "PING") {
                std::printf("[PONG] %s Online | Sensors(SHT:%d,TMP:%d,MPU:%d,MAX:%d)\n",
                            cfg.ble_device_name, sensor_sht ? 1 : 0, sensor_tmp ? 1 : 0,
                            sensor_mpu ? 1 : 0, sensor_max ? 1 : 0);
            } else if (cmd.rfind("SENSORS:", 0) == 0 && cmd.size() >= 15) {
                sensor_sht = (cmd[8] == '1');
                sensor_tmp = (cmd[10] == '1');
                sensor_mpu = (cmd[12] == '1');
                sensor_max = (cmd[14] == '1');
                std::printf("[INFO:SENSORS] Active mask -> SHT:%d TMP:%d MPU:%d MAX:%d\n",
                            sensor_sht ? 1 : 0, sensor_tmp ? 1 : 0, sensor_mpu ? 1 : 0,
                            sensor_max ? 1 : 0);
            }
        }
        if (!g_running.load()) break;

        // Synthesize 50Hz IMU sample matching active scenario
        ImuSample imu;
        imu.timestamp_ms = sim_ms;
        uint32_t dt_scen = sim_ms - scenario_start_ms;

        if (heel_tap_active) {
            uint32_t dt_tap = sim_ms - heel_tap_start_ms;
            if (dt_tap < 100) {
                imu.accel_z_g = 2.15f;
            } else if (dt_tap < 320) {
                imu.accel_z_g = 1.0f;
            } else if (dt_tap < 420) {
                imu.accel_z_g = 2.20f;
            } else {
                imu.accel_z_g = 1.0f;
                heel_tap_active = false;
            }
        } else if (scenario == SimScenario::kFall) {
            if (dt_scen < 250) {
                imu.accel_x_g = 0.05f;
                imu.accel_z_g = 1.01f;
            } else if (dt_scen < 450) {
                // Freefall weightlessness
                imu.accel_x_g = 0.12f;
                imu.accel_z_g = 0.20f;
            } else if (dt_scen < 550) {
                // High-G tibia impact
                imu.accel_x_g = 2.95f;
                imu.accel_z_g = 1.85f;
            } else {
                // Post-impact stillness on ground (horizontal posture -> ~88 deg tilt)
                imu.accel_x_g = 0.99f;
                imu.accel_z_g = 0.03f;
            }
        } else if (scenario == SimScenario::kStumble) {
            if (dt_scen < 200) {
                imu.accel_z_g = 1.15f;
            } else if (dt_scen < 320) {
                // Brief stumble shock spike
                imu.accel_x_g = 2.65f;
                imu.accel_z_g = 1.10f;
            } else if (dt_scen < 3500) {
                // Continued walking motion (prevents stillness confirmation!)
                float step_wave = 0.65f * std::sin(sim_ms * 0.015f);
                imu.accel_x_g = 0.35f + step_wave;
                imu.accel_z_g = 1.15f + 0.45f * std::cos(sim_ms * 0.015f);
            } else {
                scenario = SimScenario::kNormal;
            }
        } else {
            // Routine farming walk / bending
            float sway = 0.04f * std::sin(sim_ms * 0.004f);
            imu.accel_x_g = sway;
            imu.accel_y_g = 0.03f * std::cos(sim_ms * 0.005f);
            imu.accel_z_g = 1.0f + 0.03f * std::sin(sim_ms * 0.008f);
        }

        bool fall_detected = false;
        if (sensor_mpu) {
            if (sos.state() == SosState::kPreAlert && fall_detector.detectHeelDoubleTap(imu)) {
                scenario = SimScenario::kNormal;
                sos.cancel("Heel Double-Tap Gesture", sim_ms);
            } else {
                fall_detected = fall_detector.update(imu);
            }
        }

        // Synthesize environmental & physiological telemetry
        float amb_temp = 33.4f + 0.3f * std::sin(sim_ms * 0.0005f);
        float amb_rh = 58.0f;
        float skin_temp = 35.4f + 0.1f * std::sin(sim_ms * 0.0004f);
        float hr = 78.0f + 3.0f * std::sin(sim_ms * 0.001f);
        int spo2 = 98;

        if (scenario == SimScenario::kHeatwave) {
            float ramp = std::min(1.0f, dt_scen / 5000.0f);
            amb_temp = 34.0f + ramp * 9.5f;   // -> 43.5 C
            amb_rh = 58.0f + ramp * 14.0f;    // -> 72%
            skin_temp = 35.4f + ramp * 3.3f;  // -> 38.7 C
            hr = 82.0f + ramp * 58.0f;        // -> 140 bpm
            spo2 = 95;
        }

        HeatEvalResult heat = heat_estimator.updateWithMetrics(
            sensor_sht ? amb_temp : 0.0f, sensor_sht ? amb_rh : 0.0f,
            sensor_tmp ? skin_temp : 0.0f, sensor_max ? hr : 0.0f, sim_ms, sensor_max, sensor_sht,
            sensor_tmp);

        bool heat_critical = heat.alert || heat.tier == HeatRiskTier::kCriticalAlarm;
        sos.update(fall_detected, heat_critical, manual_sos_pulse, sim_ms);
        manual_sos_pulse = false;

        // Flush any newly emitted BLE notifications from SosController
        while (!ble.tx_messages.empty()) {
            std::printf("%s", ble.tx_messages.front().c_str());
            ble.tx_messages.erase(ble.tx_messages.begin());
        }

        if (heat.tier == HeatRiskTier::kCriticalAlarm &&
            prev_heat_tier != HeatRiskTier::kCriticalAlarm) {
            std::printf(
                "[ALERT:HEAT_DANGER] CRITICAL HEAT STRESS! Amb=%.1fC HI=%.1fC Skin=%.2fC "
                "HR=%.0fbpm PSI=%.1f. Rest & Hydrate!\n",
                sensor_sht ? amb_temp : 0.0f, heat.heat_index_c,
                sensor_tmp ? heat.avg_skin_c : 0.0f, sensor_max ? heat.avg_hr_bpm : 0.0f,
                heat.psi);
        }
        prev_heat_tier = heat.tier;

        if (sos.state() == SosState::kSending ||
            (sos.state() == SosState::kCooldown && prev_sos_state != SosState::kCooldown &&
             prev_sos_state != SosState::kSending)) {
            if (!modem.sms_messages.empty()) {
                std::printf("[MODEM:SMS] To:%s | %s\n", modem.sms_recipients.back().c_str(),
                            modem.sms_messages.back().c_str());
            }
        }
        prev_sos_state = sos.state();

        // Emit 2Hz telemetry JSON packet matching hardware format
        if (sim_ms - last_telemetry_ms >= 500) {
            last_telemetry_ms = sim_ms;
            float countdown_s = sos.preAlertRemainingMs(sim_ms) / 1000.0f;
            const char* fall_str = sosStateName(sos.state());
            if (sos.state() == SosState::kNormal && fall_detector.isTrackingImpact()) {
                fall_str = "SUSPECT";
            }
            std::printf(
                "JSON:{\"device\":\"%s\",\"amb_temp\":%.2f,\"amb_rh\":%.1f,\"heat_index\":%.2f,"
                "\"skin_temp\":%.2f,\"hr\":%.1f,\"spo2\":%d,\"accel_g\":%.2f,\"tilt_deg\":%.1f,"
                "\"fall_state\":\"%s\",\"heat_state\":\"%s\",\"psi\":%.2f,\"countdown\":%.1f,"
                "\"battery\":%.0f,\"sensors\":{\"sht\":%d,\"tmp\":%d,\"mpu\":%d,\"max\":%d},"
                "\"ble\":1,\"uptime_s\":%lu}\n",
                cfg.ble_device_name, sensor_sht ? amb_temp : 0.0f, sensor_sht ? amb_rh : 0.0f,
                sensor_sht ? heat.heat_index_c : 0.0f, sensor_tmp ? skin_temp : 0.0f,
                sensor_max ? hr : 0.0f, sensor_max ? spo2 : 0,
                sensor_mpu ? fall_detector.lastMagnitudeG() : 1.0f,
                sensor_mpu ? fall_detector.lastTiltDeg() : 0.0f, fall_str,
                heatTierName(heat.tier), heat.psi, countdown_s, power.status.percentage,
                sensor_sht ? 1 : 0, sensor_tmp ? 1 : 0, sensor_mpu ? 1 : 0, sensor_max ? 1 : 0,
                static_cast<unsigned long>(sim_ms / 1000));
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        sim_ms += 20;
    }

    if (reader_thread.joinable()) reader_thread.detach();
    return 0;
}
