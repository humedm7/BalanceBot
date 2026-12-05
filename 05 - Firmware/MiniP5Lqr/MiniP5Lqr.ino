#include <Arduino.h>
#include <atomic>
#include <driver/i2c_master.h>
#include <soc/rtc_cntl_reg.h>
#include <driver/gpio.h>
#include <driver/pcnt.h>
#include <driver/rmt.h>
#include <driver/temperature_sensor.h>
#include <esp_timer.h>
#include <hal/gpio_ll.h>
#include "robot_config.h"
#include "lift_start.h"
#include "run_log.h"
#include "bluetooth_link.h"
#include "drive_reference.h"

using namespace balancebot;

constexpr gpio_num_t kDisable = GPIO_NUM_9;
constexpr gpio_num_t kStepPins[] = {GPIO_NUM_5, GPIO_NUM_7};
constexpr gpio_num_t kDirPins[] = {GPIO_NUM_6, GPIO_NUM_8};
constexpr uint8_t kImuIdentity = 0x68;
constexpr uint8_t kWhoAmI = 0x75, kPowerManagement = 0x6B;
constexpr uint8_t kInterruptStatus = 0x3A, kAccelOutput = 0x3B;
constexpr float kAccelScale = 1.f / 16384.f;
constexpr float kGyroScale = kRad / 131.f;
constexpr int kStaleUs = kImuStaleUs;
constexpr int kHeartbeatUs = 750000;
// Do not squeeze a new STEP burst into the shortened interval after a late frame.
constexpr int kMinFrameSpacingUs = kControlPeriodUs - 500;
constexpr float kFallAngle = kControllerFallDeg * kRad;

enum Mode { idle, signals, staleTest, jog, armed, tiltTest };
enum class Restart { none, normal, bootloader };
enum class StepCheck { ready, late, invalid };
const char *const kModes[] = {"idle", "signals", "stale-test", "jog", "armed", "tilt-test"};

struct Command {
    char line[190];
};

struct Telemetry {
    int64_t now;
    Vec accel, gyro;
    float pitch, rate, target, speed, x, trim;
    int gyroAge, accelAge, gyroSamples, accelSamples, errors, late, maxGap;
    int net[2], edges[2], direction[2], dis;
    Mode mode;
    int imuTemp, chipTemp;
    uint64_t runId;
    int64_t runElapsed;
    int forwardInput, turnInput;
};

QueueHandle_t commands, telemetry, events;
SemaphoreHandle_t modeLock;
TaskHandle_t controlTask;
esp_timer_handle_t ticker;
uint8_t imuAddress;
Vec accelRaw{}, gyroRaw{}, up{}, forward{}, pitchAxis{}, gyroBias{}, trimGravityAxis{};
Estimator estimator;
Drive drive;
Drive wheelPulse[2];
DriveReference reference;
const Profile *profile = &kProfiles[1];  // Disarmed diagnostic fallback.
float measuredTrim = profile->trim;
float flatPitch = 0;
float startPitch = 0, startLag = 0;
bool configReady = false;
StepCheck stepStatus = StepCheck::ready;
bool benchInterlock = false;
LiftStart liftStart;
RunLog runLog;
BluetoothLink bluetooth;
std::atomic<Restart> restartRequest{Restart::none};
char configStatus[100] = "CONFIG pending";
char controllerStatus[48];
int directionLevel[2] = {0, 0};
rmt_item32_t symbols[2][18];
int expected[2] = {}, netSteps[2] = {}, countedEdges[2] = {};
int64_t lastGyro = 0, lastAccel = 0, heartbeat = 0, benchHeartbeat = 0, began = 0;
int64_t lastFrame = 0, lastReport = 0;
int64_t nextTemperature = 0;
int16_t imuTemp = INT16_MIN, chipTemp = INT16_MIN;
temperature_sensor_handle_t temperatureSensor;
int gyroSamples = 0, accelSamples = 0, imuErrors = 0, lateFrames = 0, maxFrameGap = 0;
int jogSide, jogLevel;
bool imuGap = false;
float pitch = 0, target = 0, position = 0;
Mode mode = idle;
bool ioReady = false;
const char *initFailure = "FAULT initialization";
char imuDiagnostic[120];
char rawDiagnostic[120];
char stepDiagnostic[100];
i2c_master_bus_handle_t i2cBus;
i2c_master_dev_handle_t imu;
bool stepReady = false;

void event(const char *message) {
    xQueueSend(events, &message, 0);
}

void loadRobotConfig() {
    if (!kRobotCommissioned) return;
    snprintf(configStatus, sizeof(configStatus), "CONFIG invalid");
    const Profile *selected = nullptr;
    for (const Profile &candidate : kProfiles) {
        if (!strcmp(kRobotMount, candidate.name)) selected = &candidate;
    }
    const Vec axis = kRobotUp.cross(kRobotForward);
    if (!(selected && fabsf(kRobotTrim) < kFallAngle && fabsf(kRobotUp.norm() - 1.f) < .02f &&
            fabsf(kRobotForward.norm() - 1.f) < .02f && fabsf(kRobotUp.dot(kRobotForward)) < .02f &&
            kRobotGyroBias.norm() < 3.f * kRad && fabsf(kRobotFlat.norm() - 1.f) < .02f &&
            fabsf(kRobotFlat.dot(kRobotUp)) < .5f && fabsf(kRobotFlat.dot(axis)) < .2f &&
            kRobotAccelTau >= .025f && kRobotAccelTau <= 5.f &&
            kRobotRateHz >= 4.f && kRobotRateHz <= 100.f)) return;
    for (int dir : kRobotForwardDir) {
        if (dir != 0 && dir != 1) return;
    }
    profile = selected;
    measuredTrim = kRobotTrim;
    up = kRobotUp.unit();
    forward = (kRobotForward - up * kRobotForward.dot(up)).unit();
    pitchAxis = up.cross(forward);
    flatPitch = atan2f(-kRobotFlat.dot(forward), kRobotFlat.dot(up));
    trimGravityAxis = up * cosf(measuredTrim) - forward * sinf(measuredTrim);
    gyroBias = kRobotGyroBias;
    configReady = true;
    snprintf(configStatus, sizeof(configStatus), "CONFIG ready %s", kRobotConfigId);
}

bool readReg(uint8_t reg, uint8_t *data, size_t size) {
    return i2c_master_transmit_receive(imu, &reg, 1, data, size, 3) == ESP_OK;
}

bool configureImu() {
    i2c_master_bus_config_t bus{};
    bus.i2c_port = I2C_NUM_0;
    bus.sda_io_num = GPIO_NUM_11;
    bus.scl_io_num = GPIO_NUM_12;
    bus.clk_source = I2C_CLK_SRC_DEFAULT;
    bus.glitch_ignore_cnt = 7;
    bus.flags.enable_internal_pullup = true;
    initFailure = "FAULT I2C configuration";
    if (i2c_new_master_bus(&bus, &i2cBus) != ESP_OK) return false;
    esp_err_t probes[2];
    int i = 0;
    for (uint8_t address : {0x68, 0x69}) {
        i2c_device_config_t device{};
        device.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        device.device_address = address;
        device.scl_speed_hz = 400000;
        probes[i] = i2c_master_probe(i2cBus, address, 20);
        if (probes[i++] != ESP_OK || i2c_master_bus_add_device(i2cBus, &device, &imu) != ESP_OK) continue;
        uint8_t value = 0;
        if (readReg(kWhoAmI, &value, 1) && value == kImuIdentity) {
            imuAddress = address;
            break;
        }
        i2c_master_bus_rm_device(imu);
        imu = nullptr;
    }
    if (!imuAddress) {
        snprintf(imuDiagnostic, sizeof(imuDiagnostic),
                 "FAULT IMU SDA=%d SCL=%d 0x68=%s 0x69=%s",
                 gpio_get_level(GPIO_NUM_11), gpio_get_level(GPIO_NUM_12),
                 esp_err_to_name(probes[0]), esp_err_to_name(probes[1]));
        initFailure = imuDiagnostic;
        return false;
    }
    initFailure = "FAULT IMU software reset";
    const uint8_t reset[] = {kPowerManagement, 0x80};
    if (i2c_master_transmit(imu, reset, sizeof(reset), 10) != ESP_OK) return false;
    vTaskDelay(pdMS_TO_TICKS(100));
    uint8_t control = 0;
    if (!readReg(kPowerManagement, &control, 1) || (control & 0x80)) return false;
    initFailure = "FAULT IMU register readback";
    // Match commissioning: 200 Hz, DLPF setting 2, ±250 deg/s and ±2 g.
    constexpr uint8_t registers[][2] = {{kPowerManagement, 0x01}, {0x6C, 0},
        {0x1A, 2}, {0x19, 4}, {0x1B, 0}, {0x1C, 0}, {0x37, 0}, {0x38, 1}};
    for (const auto &reg : registers) {
        uint8_t value = 0;
        if (i2c_master_transmit(imu, reg, 2, 3) != ESP_OK ||
                !readReg(reg[0], &value, 1) || value != reg[1]) return false;
    }
    return true;
}

int16_t readSignedWord(const uint8_t *bytes) {
    return static_cast<int16_t>((uint16_t(bytes[0]) << 8) | bytes[1]);
}

Vec vectorFrom(const uint8_t *bytes, float scale) {
    return {readSignedWord(bytes) * scale, readSignedWord(bytes + 2) * scale,
            readSignedWord(bytes + 4) * scale};
}

void sampleImu() {
    uint8_t ready;
    if (!readReg(kInterruptStatus, &ready, 1)) {
        ++imuErrors;
        return;
    }
    if (!(ready & 1)) return;
    const int64_t sampleTime = esp_timer_get_time();
    uint8_t raw[14];
    if (!readReg(kAccelOutput, raw, sizeof(raw))) {
        ++imuErrors;
        return;
    }

    accelRaw = vectorFrom(raw, kAccelScale);
    gyroRaw = vectorFrom(raw + 8, kGyroScale);
    const int64_t gap = sampleTime - lastGyro;
    if (configReady) {
        if (gap > kStaleUs) {
            imuGap |= mode == armed || mode == tiltTest;
            estimator.initialized = false;
        }
        estimator.sample(*profile, fmaxf(.0001f, gap * 1.e-6f), accelRaw.dot(forward),
                         accelRaw.dot(up), accelRaw.norm(), (gyroRaw - gyroBias).dot(pitchAxis),
                         kRobotAccelTau, kRobotUsePd ? kPdRateHz : kRobotRateHz);
    }
    lastGyro = lastAccel = sampleTime;
    ++gyroSamples;
    ++accelSamples;

    if (sampleTime >= nextTemperature) {
        const float celsius = readSignedWord(raw + 6) / 340.f + 36.53f;
        // Keep the historical USB and log temperature encoding (25 °C + value / 256).
        imuTemp = lroundf((celsius - 25.f) * 256.f);
        float chipCelsius;
        if (temperatureSensor && temperature_sensor_get_celsius(temperatureSensor, &chipCelsius) == ESP_OK) {
            chipTemp = lroundf(chipCelsius * 100.f);
        }
        nextTemperature = sampleTime + 1000000;
    }
}

bool setupAxis(int axis) {
    const auto channel = static_cast<rmt_channel_t>(axis);
    const auto counter = static_cast<pcnt_unit_t>(axis);
    pcnt_config_t input{};
    input.pulse_gpio_num = kStepPins[axis];
    input.ctrl_gpio_num = PCNT_PIN_NOT_USED;
    input.pos_mode = PCNT_COUNT_INC;
    input.neg_mode = PCNT_COUNT_DIS;
    input.lctrl_mode = input.hctrl_mode = PCNT_MODE_KEEP;
    input.counter_h_lim = 30000;
    input.counter_l_lim = -30000;
    input.unit = counter;
    input.channel = PCNT_CHANNEL_0;
    initFailure = "FAULT STEP PCNT configuration";
    if (pcnt_unit_config(&input) != ESP_OK) return false;
    rmt_config_t output = RMT_DEFAULT_CONFIG_TX(kStepPins[axis], channel);
    output.clk_div = 80;
    output.tx_config.idle_output_en = true;
    output.tx_config.idle_level = RMT_IDLE_LEVEL_LOW;
    initFailure = "FAULT STEP RMT configuration";
    if (rmt_config(&output) != ESP_OK || rmt_driver_install(channel, 0, 0) != ESP_OK) return false;
    // PCNT observes the STEP pad through its input buffer while RMT drives it.
    gpio_ll_input_enable(&GPIO, kStepPins[axis]);
    // MP6500 requires a 1 us STEP pulse. Reject shorter pad transients
    // while continuing to count complete 4 us pulses from RMT.
    initFailure = "FAULT STEP PCNT filter";
    return pcnt_set_filter_value(counter, 64) == ESP_OK &&
        pcnt_filter_enable(counter) == ESP_OK && pcnt_counter_clear(counter) == ESP_OK;
}

void stop(const char *reason) {
    // DIS takes effect immediately. Any in-flight STEP frame finishes with
    // the drivers disabled and is accounted for at the next control frame.
    gpio_set_level(kDisable, 1);
    const Mode previous = mode;
    if (previous == armed) runLog.finish(esp_timer_get_time() - began, reason);
    mode = idle;
    liftStart = {};
    drive = Drive{};
    estimator.accel = 0;
    estimator.shaft = 0;
    target = 0;
    if (previous != idle) xSemaphoreGive(modeLock);
    event(reason);
}

StepCheck verifyPulses() {
    for (int i = 0; i < 2; ++i) {
        const auto channel = static_cast<rmt_channel_t>(i);
        const auto counter = static_cast<pcnt_unit_t>(i);
        int16_t count = 0;
        if (expected[i]) {
            const auto tx = rmt_wait_tx_done(channel, 0);
            if (tx != ESP_OK) {
                snprintf(stepDiagnostic, sizeof(stepDiagnostic), "FAULT STEP axis=%d %s", i,
                         tx == ESP_ERR_TIMEOUT ? "TX still busy" : "TX status error");
                return tx == ESP_ERR_TIMEOUT ? StepCheck::late : StepCheck::invalid;
            }
        }
        if (pcnt_get_counter_value(counter, &count) != ESP_OK ||
                count != std::abs(expected[i]) || pcnt_counter_clear(counter) != ESP_OK) {
            snprintf(stepDiagnostic, sizeof(stepDiagnostic), "FAULT STEP axis=%d expected=%d read=%d",
                     i, std::abs(expected[i]), count);
            return StepCheck::invalid;
        }
        countedEdges[i] += count;
        netSteps[i] += expected[i];
        expected[i] = 0;
    }
    return StepCheck::ready;
}

void setDirection(int axis, int level) {
    gpio_set_level(kDirPins[axis], level);
    directionLevel[axis] = level;
}

bool sendPulses(int axis, int signedCount, const uint16_t *edges) {
    const int count = std::abs(signedCount);
    if (!count) return true;
    rmt_item32_t *items = symbols[axis];
    items[0].val = 0;
    items[0].duration0 = edges[0] - 1;
    items[0].duration1 = 1;
    for (int i = 0; i < count; ++i) {
        items[i + 1].val = 0;
        items[i + 1].level0 = 1;
        items[i + 1].duration0 = 4;
        items[i + 1].duration1 = i + 1 < count ? edges[i + 1] - edges[i] - 4 : 6;
    }
    const bool sent = rmt_write_items(static_cast<rmt_channel_t>(axis), items, count + 1, false) == ESP_OK;
    if (sent) expected[axis] = signedCount;
    return sent;
}

bool fresh(int64_t now) {
    return lastGyro && lastAccel && now - lastGyro < kStaleUs && now - lastAccel < kStaleUs;
}

bool beginMode(Mode next, int64_t now) {
    if (restartRequest.load() != Restart::none) return false;
    if (xSemaphoreTake(modeLock, 0) != pdTRUE) return false;
    if (runLog.pending) {
        xSemaphoreGive(modeLock);
        return false;
    }
    for (int i = 0; i < 2; ++i) netSteps[i] = countedEdges[i] = 0;
    drive = Drive{};
    wheelPulse[0] = wheelPulse[1] = Drive{};
    reference = DriveReference{};
    position = 0;
    maxFrameGap = 0;
    startPitch = pitch;
    startLag = estimator.lag;
    mode = next;
    began = now;
    if (next == armed) runLog.start(kRobotConfigId);
    gpio_set_level(kDisable, next == jog || next == armed ? 0 : 1);
    return true;
}

void receive(const char *line, int64_t now) {
    if (!strcmp(line, "ping")) {
        heartbeat = now;
        return;
    }
    if (!strcmp(line, "bench ping")) {
        heartbeat = benchHeartbeat = now;
        if (mode == idle && !benchInterlock) {
            benchInterlock = true;
            liftStart = {};
        }
        return;
    }
    if (!strcmp(line, "stop")) {
        stop("STOP operator");
        return;
    }
    if (!strcmp(line, "reset")) {
        restartRequest.store(Restart::normal);
        stop("STOP reset");
        return;
    }
    if (!strncmp(line, "drive ", 6)) {
        float forwardCommand, turnCommand;
        char extra;
        if (sscanf(line + 6, "%f %f %c", &forwardCommand, &turnCommand, &extra) != 2 ||
                !isfinite(forwardCommand) || !isfinite(turnCommand) ||
                fabsf(forwardCommand) > 1 || fabsf(turnCommand) > 1) {
            event("REJECT invalid drive command");
        } else if (mode == armed && !kRobotUsePd) {
            reference.set(forwardCommand, turnCommand, now);
        }
        return;
    }
    if (!strcmp(line, "bench") && mode == idle) {
        benchInterlock = true;
        heartbeat = benchHeartbeat = now;
        liftStart = {};
        event("OK bench drivers disabled");
        return;
    }
    if (!strcmp(line, "config")) {
        event(configStatus);
        return;
    }
    if (!strcmp(line, "controller")) {
        snprintf(controllerStatus, sizeof(controllerStatus), "CONTROLLER %s %s",
                 kRobotUsePd ? "PD" : "LQR", kControllerProfileId);
        event(controllerStatus);
        return;
    }
    if (!strcmp(line, "status")) {
        if (stepStatus == StepCheck::late) event("FAULT STEP busy; leave robot flat to recover");
        else if (stepStatus == StepCheck::invalid) event("FAULT STEP readback; reboot with battery off");
        else event(ioReady ? (imuAddress == 0x68 ? "READY imu=0x68 id=0x68" : "READY imu=0x69 id=0x68") : initFailure);
        return;
    }
    if (!strcmp(line, "bootloader battery-off") && mode == idle) {
        restartRequest.store(Restart::bootloader);
        stop("STOP bootloader");
        return;
    }
    if (!strcmp(line, "scan") && stepReady && mode == idle && !expected[0] && !expected[1]) {
        if (imu) i2c_master_bus_rm_device(imu);
        if (i2cBus) i2c_del_master_bus(i2cBus);
        imu = nullptr;
        i2cBus = nullptr;
        imuAddress = 0;
        lastAccel = lastGyro = 0;
        liftStart = {};
        estimator = Estimator{};
        ioReady = configureImu();
        event(ioReady ? "READY IMU recovered" : initFailure);
        return;
    }
    if (stepReady && stepStatus == StepCheck::ready && mode == idle && !expected[0] && !expected[1] &&
            heartbeat && now - heartbeat < kHeartbeatUs && !strcmp(line, "signals")) {
        event(beginMode(signals, now) ? "OK signals D6 high" : "REJECT saving run");
        return;
    }
    if (!ioReady || stepStatus != StepCheck::ready || mode != idle || expected[0] || expected[1]) {
        event("REJECT requires initialized idle");
        return;
    }
    if (!strcmp(line, "raw")) {
        uint8_t raw[6], z[2];
        if (!readReg(kAccelOutput, raw, sizeof(raw)) || !readReg(kAccelOutput + 4, z, sizeof(z))) {
            event("FAULT IMU raw read");
        } else {
            const Vec xyz = vectorFrom(raw, kAccelScale);
            const int16_t code = readSignedWord(z);
            snprintf(rawDiagnostic, sizeof(rawDiagnostic),
                     "RAW accel g %.4f %.4f %.4f; separate Z %.4f",
                     xyz.x, xyz.y, xyz.z, code * kAccelScale);
            event(rawDiagnostic);
        }
        return;
    }
    int left, right;
    if (!fresh(now) || !heartbeat || now - heartbeat > kHeartbeatUs) {
        event("REJECT needs fresh IMU and USB heartbeat");
    } else if (!strcmp(line, "faultcheck")) {
        event(beginMode(staleTest, now) ? "OK stale-test D6 high" : "REJECT saving run");
    } else if (!strcmp(line, "tilt wheels")) {
        if (!benchInterlock || !configReady || !estimator.initialized ||
                fabsf(pitch - measuredTrim) >= kFallAngle) {
            event("REJECT tilt test requires bench mode within fall angle");
        } else {
            event(beginMode(tiltTest, now) ? "OK tilt wheels" : "REJECT saving run");
        }
    } else if (sscanf(line, "jog %d %d", &left, &right) == 2 &&
            (left == 0 || left == 1) && (right == 0 || right == 1)) {
        jogSide = left;
        jogLevel = right;
        event(beginMode(jog, now) ? "OK jog" : "REJECT saving run");
    } else {
        event("REJECT unknown command");
    }
}

void frame(int64_t now, int gap) {
    if (stepStatus == StepCheck::ready && (mode != idle || expected[0] || expected[1])) {
        stepStatus = verifyPulses();
        if (stepStatus != StepCheck::ready) return stop(stepDiagnostic);
    }
    if (mode != idle && gap > 7000) return stop("FAULT control deadline");
    if (imuGap || ((mode == armed || mode == jog || mode == staleTest || mode == tiltTest) && !fresh(now))) {
        imuGap = false;
        return stop("FAULT stale IMU");
    }
    if (benchInterlock && now - benchHeartbeat > kHeartbeatUs) benchInterlock = false;
    if (mode != idle && mode != armed && now - heartbeat > kHeartbeatUs) return stop("STOP USB heartbeat");
    const float age = fminf(.025f, fmaxf(0.f, (now - lastGyro) * 1.e-6f));
    pitch = estimator.theta + age * estimator.q;
    const float error = pitch - measuredTrim;
    const float gravity = accelRaw.norm();
    const float spin = (gyroRaw - gyroBias).norm();
    const bool clipped = fmaxf(fabsf(accelRaw.x), fmaxf(fabsf(accelRaw.y), fabsf(accelRaw.z))) > 1.99f;

    uint16_t edges[17];
    const int64_t elapsed = now - began;
    if (mode == armed || mode == tiltTest) {
        if (clipped) return stop("FAULT accelerometer clipped");
        if (fabsf(error) >= kFallAngle ||
                (fabsf(gravity - 1.f) < .12f && accelRaw.dot(trimGravityAxis) <= .7071f * gravity))
            return stop("FAULT fall");
    }
    if (mode == armed) {
        position = kRadius * (.5f * (netSteps[0] + netSteps[1]) * kStep
                               - (estimator.lag - startLag) + pitch - startPitch);
        estimator.observeCommand(drive.speed, drive.accel);
        reference.update(now, position, error);
        // Lead the balance target with the lean needed to track the drive ramp.
        const float movingError = error - profile->leanPerAcceleration * reference.acceleration;
        target = drive.update(*profile, position - reference.position,
                              kRadius * (estimator.shaft + estimator.q) - reference.velocity,
                              movingError, estimator.q, estimator.lag, kRobotUsePd, reference.velocity);
        const float turn = reference.differential(drive.speed);
        const float speeds[] = {drive.speed + turn, drive.speed - turn};
        for (int i = 0; i < 2; ++i) {
            const int steps = wheelPulse[i].plan(speeds[i] / kStep, edges);
            if (steps) setDirection(i, steps < 0 ? 1 - kRobotForwardDir[i] : kRobotForwardDir[i]);
            if (!sendPulses(i, steps, edges)) return stop("FAULT STEP transmit");
        }
        const auto forwardInput = int16_t(now < reference.expires ? lroundf(1000 * reference.requestedForward) : 0);
        const auto turnInput = int16_t(now < reference.expires ? lroundf(1000 * reference.requestedTurn) : 0);
        runLog.append({uint64_t(elapsed), accelRaw, gyroRaw, pitch, estimator.q, target, drive.speed, position,
                       {netSteps[0], netSteps[1]}, uint16_t(now - lastGyro), uint16_t(now - lastAccel),
                       uint16_t(gap), imuTemp, chipTemp, {uint8_t(directionLevel[0]), uint8_t(directionLevel[1])},
                       {int8_t(expected[0]), int8_t(expected[1])}, forwardInput, turnInput, {}});
    } else if (mode == tiltTest) {
        gpio_set_level(kDisable, 0);
        // Display the correction near rest. Wheel counts on a stand do not measure axle travel.
        Drive preview;
        target = preview.update(*profile, 0, 0, error, estimator.q, estimator.lag, kRobotUsePd);
        drive.speed = clamp(.02f * target, -kMaxSpeed, kMaxSpeed);
        const int steps = drive.plan(drive.speed / kStep, edges);
        if (steps) {
            for (int i = 0; i < 2; ++i) {
                setDirection(i, steps < 0 ? 1 - kRobotForwardDir[i] : kRobotForwardDir[i]);
            }
        }
        if (!sendPulses(0, steps, edges) || !sendPulses(1, steps, edges))
            return stop("FAULT STEP transmit");
    } else if (mode == jog) {
        if (elapsed >= 1000000) return stop("STOP jog complete");
        setDirection(jogSide, jogLevel);
        if (!sendPulses(jogSide, drive.plan(200, edges), edges))
            return stop("FAULT STEP transmit");
    } else if (mode == signals || mode == staleTest) {
        if (elapsed >= 3000000) return stop("STOP signals complete");
        const int segment = elapsed / 500000;
        constexpr int rates[] = {200, -200, 800, -800, 3200, -3200};
        const int count = drive.plan(rates[segment], edges);
        if (count) {
            setDirection(0, count > 0);
            setDirection(1, count < 0);
        }
        if (!sendPulses(0, count, edges) || !sendPulses(1, count, edges))
            return stop("FAULT STEP transmit");
    } else {
        const bool imuUsable = estimator.initialized && fresh(now) && !clipped && gap < kStaleUs;
        const float accelPitch = atan2f(-accelRaw.dot(forward), accelRaw.dot(up));
        const float sideways = accelRaw.dot(pitchAxis);
        const bool flat = LiftStart::flatPose(accelPitch, flatPitch, gravity, spin, sideways);
        if (stepStatus == StepCheck::late && imuUsable && flat) {
            // Re-enable only if the outstanding bursts finished and their counts agree.
            stepStatus = verifyPulses();
            if (stepStatus == StepCheck::ready) event("READY STEP recovered");
            else if (stepStatus == StepCheck::invalid) event(stepDiagnostic);
        }
        const bool startAllowed = configReady && !benchInterlock && stepStatus == StepCheck::ready;
        const bool upright = LiftStart::uprightPose(error, accelPitch - pitch, gravity, spin, sideways);
        const auto before = liftStart.stage;
        if (liftStart.update(now, startAllowed, imuUsable, flat, upright) && beginMode(armed, now)) {
            event("START balancing");
            return;
        }
        if (before != liftStart.stage && liftStart.stage == LiftStart::readyToLift) {
            // Rebase pitch from gravity once the robot has settled on the floor.
            estimator = Estimator{};
            estimator.sample(*profile, kPeriod, accelRaw.dot(forward), accelRaw.dot(up), gravity,
                             (gyroRaw - gyroBias).dot(pitchAxis));
            event("READY lift from flat");
        }
        // Preview the LQR correction from rest without transmitting any STEP edges.
        Drive preview;
        target = configReady && estimator.initialized ?
            preview.update(*profile, 0, kRadius * estimator.q, error, estimator.q, estimator.lag) : 0;
    }
}

void controller(void *) {
    int64_t nextFrame = esp_timer_get_time() + kControlPeriodUs;
    lastFrame = nextFrame - kControlPeriodUs;
    while (true) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        int64_t now = esp_timer_get_time();
        if (ioReady && !(mode == staleTest && now - began >= 150000)) sampleImu();
        now = esp_timer_get_time();
        if (now >= nextFrame && now - lastFrame >= kMinFrameSpacingUs) {
            const int gap = now - lastFrame;
            if (gap > 6000) ++lateFrames;
            if (gap > maxFrameGap) maxFrameGap = gap;
            lastFrame = now;
            nextFrame += kControlPeriodUs * (1 + (now - nextFrame) / kControlPeriodUs);
            if (stepReady) frame(now, gap);
        }
        Command command;
        if (xQueueReceive(commands, &command, 0)) receive(command.line, now);
        if (now >= lastReport + 20000) {
            lastReport = now;
            Telemetry row{now, accelRaw, gyroRaw * (1.f/kRad), pitch/kRad, estimator.q/kRad,
                          target, drive.speed, position, measuredTrim/kRad,
                          lastGyro ? int(now - lastGyro) : -1, lastAccel ? int(now - lastAccel) : -1,
                          gyroSamples, accelSamples, imuErrors, lateFrames, maxFrameGap,
                          {netSteps[0], netSteps[1]}, {countedEdges[0], countedEdges[1]},
                          {directionLevel[0], directionLevel[1]}, gpio_get_level(kDisable), mode, imuTemp, chipTemp,
                          mode == armed ? runLog.identifier() : 0, mode == armed ? now - began : 0,
                          mode == armed && now < reference.expires ? int(lroundf(reference.requestedForward * 1000)) : 0,
                          mode == armed && now < reference.expires ? int(lroundf(reference.requestedTurn * 1000)) : 0};
            xQueueOverwrite(telemetry, &row);
        }
    }
}

void tick(void *) {
    xTaskNotifyGive(controlTask);
}

void setup() {
    gpio_set_level(kDisable, 1);
    gpio_set_direction(kDisable, GPIO_MODE_INPUT_OUTPUT);
    for (int i = 0; i < 2; ++i) {
        gpio_set_level(kStepPins[i], 0);
        gpio_set_direction(kStepPins[i], GPIO_MODE_OUTPUT);
        gpio_set_level(kDirPins[i], 0);
        gpio_set_direction(kDirPins[i], GPIO_MODE_OUTPUT);
    }
    Serial.begin(115200);
    commands = xQueueCreate(8, sizeof(Command));
    telemetry = xQueueCreate(1, sizeof(Telemetry));
    events = xQueueCreate(8, sizeof(const char *));
    modeLock = xSemaphoreCreateMutex();
    if (!commands || !telemetry || !events || !modeLock) return;
    loadRobotConfig();
    runLog.setup(kRobotConfigId);
    temperature_sensor_config_t temp = TEMPERATURE_SENSOR_CONFIG_DEFAULT(0, 80);
    if (temperature_sensor_install(&temp, &temperatureSensor) == ESP_OK &&
            temperature_sensor_enable(temperatureSensor) != ESP_OK) temperatureSensor = nullptr;
    stepReady = setupAxis(0) && setupAxis(1);
    ioReady = stepReady && configureImu();
    bluetooth.begin();
    if (xTaskCreatePinnedToCore(controller, "balance", 8192, nullptr, 8, &controlTask, 0) != pdPASS) return;
    esp_timer_create_args_t timer{};
    timer.callback = tick;
    timer.name = "balance-tick";
    if (esp_timer_create(&timer, &ticker) == ESP_OK) esp_timer_start_periodic(ticker, 1000);
}

void loop() {
    static Command input{};
    static unsigned used = 0;
    static bool overflow = false;
    if (!commands || !telemetry || !events || !modeLock) {
        delay(100);
        return;
    }
    runLog.serviceJournal();
    for (int i = 0; i < 256 && Serial.available(); ++i) {
        const char c = Serial.read();
        if (c == '\n') {
            input.line[used] = '\0';
            if (used && !overflow) {
                if (!strcmp(input.line, "ble pin")) {
                    Serial.println("E BLE no PIN required");
                } else if (!strncmp(input.line, "log ", 4)) {
                    if (xSemaphoreTake(modeLock, 0) == pdTRUE) {
                        runLog.command(input.line, Serial);
                        xSemaphoreGive(modeLock);
                    } else {
                        Serial.println("E LOG busy");
                    }
                } else if (!xQueueSend(commands, &input, 0)) {
                    Serial.println("E REJECT queue full");
                }
            }
            used = 0;
            overflow = false;
        } else if (c != '\r') {
            if (used < sizeof(input.line) - 1) input.line[used++] = c;
            else overflow = true;
        }
    }
    BluetoothLink::Request remote;
    if (bluetooth.receive(remote)) {
        auto *separator = strchr(remote.message, ' ');
        if (separator == remote.message + 8 && strspn(remote.message, "0123456789abcdef") == 8) {
            *separator = '\0';
            const char *line = separator + 1;
            BluetoothLink::Response out;
            out.printf("%s ", remote.message);
            if (!strcmp(line, "stop") || !strncmp(line, "drive ", 6)) {
                Command driveCommand{};
                snprintf(driveCommand.line, sizeof(driveCommand.line), "%s", line);
                if (xQueueSend(commands, &driveCommand, 0) == pdTRUE) out.printf("E OK %s\n", !strcmp(line, "stop") ? "stop" : "drive");
                else out.println("E REJECT queue full");
            } else if (!strncmp(line, "log burst ", 10)) {
                char id[17]{};
                unsigned long offset;
                if (sscanf(line, "log burst %16s %lu", id, &offset) == 2 &&
                        xSemaphoreTake(modeLock, 0) == pdTRUE) {
                    bluetooth.startFile(remote.peer, strtoul(remote.message, nullptr, 16), offset,
                        [&](uint8_t *data, size_t size) { return runLog.readBlock(id, offset, data, size); });
                    xSemaphoreGive(modeLock);
                }
            } else if (!strncmp(line, "log proof ", 10)) {
                if (xSemaphoreTake(modeLock, 0) == pdTRUE) {
                    runLog.proof(line + 10, out);
                    xSemaphoreGive(modeLock);
                } else out.println("E LOG busy");
            } else if (!strcmp(line, "config")) {
                out.printf("E %s\n", configStatus);
            } else if (!strcmp(line, "log next") || !strcmp(line, "log status") ||
                       !strncmp(line, "log read ", 9) || !strncmp(line, "log ack ", 8) ||
                       !strncmp(line, "log queue ", 10)) {
                if (xSemaphoreTake(modeLock, 0) == pdTRUE) {
                    runLog.command(line, out, 224);
                    xSemaphoreGive(modeLock);
                } else {
                    out.println("E LOG busy");
                }
            } else {
                out.println("E REJECT Bluetooth supports telemetry and log transfer");
            }
            if (strncmp(line, "log burst ", 10)) bluetooth.reply(out);
        }
    }
    if (xSemaphoreTake(modeLock, 0) == pdTRUE) {
        if (runLog.pending) runLog.save();
        runLog.serviceProof();
        bluetooth.pumpFile();
        const auto restart = restartRequest.load();
        if (restart != Restart::none) {
            if (restart == Restart::bootloader) REG_WRITE(RTC_CNTL_OPTION1_REG, RTC_CNTL_FORCE_DOWNLOAD_BOOT);
            esp_restart();
        }
        xSemaphoreGive(modeLock);
    }
    const bool usb = static_cast<bool>(Serial);
    const bool wireless = bluetooth.telemetryDue();
    const char *eventMessage;
    while (xQueueReceive(events, &eventMessage, 0)) {
        if (usb) Serial.printf("E %s\n", eventMessage);
    }
    if (usb || wireless) {
        Telemetry t;
        if (xQueueReceive(telemetry, &t, 0)) {
            char message[384];
            const int size = snprintf(message, sizeof(message), "T %lld,%s,%d,%.6f,%.6f,%.6f,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%.4f,%.5f,%.4f,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%016llx,%lld,%d,%d\n",
                t.now, kModes[t.mode], t.dis, t.accel.x, t.accel.y, t.accel.z, t.gyro.x, t.gyro.y, t.gyro.z,
                t.pitch, t.rate, t.target, t.speed, t.x, t.trim, t.gyroAge, t.accelAge, t.gyroSamples,
                t.accelSamples, t.errors, t.late, t.maxGap, t.net[0], t.net[1],
                t.edges[0], t.edges[1], t.direction[0], t.direction[1], t.imuTemp, t.chipTemp, static_cast<unsigned long long>(t.runId), t.runElapsed,
                t.forwardInput, t.turnInput);
            if (size > 0 && static_cast<size_t>(size) < sizeof(message)) {
                if (usb) Serial.write(reinterpret_cast<const uint8_t *>(message), size);
                if (wireless) bluetooth.publishTelemetry(message, size);
            }
        }
    }
    delay(2);
}
