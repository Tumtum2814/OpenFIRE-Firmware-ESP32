/*!
 * @file OpenFIRECameraOV2640.cpp
 * @brief OV2640 camera backend: tracks the lit screen itself, without IR emitters.
 *
 * @copyright GNU Lesser General Public License
 *
 * A task takes the frames and finds the screen corners (OpenFIREScreenQuad); Read() hands over the
 * latest ones as if they were four IR emitters at the corners of the monitor, so everything after the
 * camera layer is shared with the IR cameras. The exposure is short and fixed: the lit screen stays
 * bright, the room goes dark.
 */

#ifdef OV2640_CAM

#include <Arduino.h>
#include <Wire.h>
#include <atomic>
#include <esp_camera.h>
#include <OpenFIREScreenQuad.h>
#include "OpenFIRECamera.h"

namespace {
#if defined(ARDUINO_FREENOVE_ESP32_S3_CAM)
// Same wiring as the Espressif ESP32-S3-EYE.
constexpr int PIN_XCLK = 15, PIN_SDA = 4, PIN_SCL = 5, PIN_VSYNC = 6, PIN_HREF = 7, PIN_PCLK = 13;
constexpr int PIN_D[8] = {11, 9, 8, 10, 12, 18, 17, 16};
#else
#error "OV2640_CAM: camera pins not defined for this board"
#endif

constexpr int FRAME_WIDTH = 320;
constexpr int FRAME_HEIGHT = 240;
constexpr uint32_t SCCB_CLOCK = 100000U;
// Without a new frame for this long the camera is reported as failed.
constexpr uint32_t FRAME_TIMEOUT_MS = 500U;

// Exposure in sensor lines (about 0.06 ms each) and gain step of the three sensitivity levels.
// Starting points, to be tuned on the hardware: about 2, 5 and 17 ms.
struct Exposure { int lines, gain; };
constexpr Exposure EXPOSURES[3] = {{34, 0}, {84, 0}, {280, 2}};

struct Corners {
    int x[4];
    int y[4];
    unsigned int seen;
};

OpenFIREScreenQuad finder;
portMUX_TYPE cornersLock = portMUX_INITIALIZER_UNLOCKED;
Corners shared;              // written by the task, under cornersLock
uint32_t sharedFrame = 0;    // frames finished, under cornersLock

uint32_t readFrame = 0;
uint32_t readTime = 0;
int cornersX[4] = {0};
int cornersY[4] = {0};

std::atomic<bool> taskRun{false};
SemaphoreHandle_t taskEnded = nullptr;
int coordinateMaxX = 0;
int coordinateResX = 0;
int coordinateResY = 0;
bool cameraStarted = false;
bool wireStarted = false;

void VisionTask(void*) {
    while (taskRun) {
        camera_fb_t* frame = esp_camera_fb_get();
        if (frame == nullptr) {
            vTaskDelay(1);
            continue;
        }

        OpenFIREScreenQuad::Result found = {};
        if (frame->width == FRAME_WIDTH && frame->height == FRAME_HEIGHT &&
            frame->len >= (size_t)(FRAME_WIDTH * FRAME_HEIGHT))
            finder.detect(frame->buf, found);
        esp_camera_fb_return(frame);

        Corners corners = {};
        for (int i = 0; i < found.count; ++i) {
            // The IR cameras give a mirrored X, which the tracking code turns back.
            corners.x[i] = coordinateMaxX - (int)lroundf((found.x[i] + 0.5f) * coordinateResX / FRAME_WIDTH);
            corners.y[i] = (int)lroundf((found.y[i] + 0.5f) * coordinateResY / FRAME_HEIGHT);
            corners.seen |= 1U << i;
        }

        portENTER_CRITICAL(&cornersLock);
        shared = corners;
        ++sharedFrame;
        portEXIT_CRITICAL(&cornersLock);
    }
    xSemaphoreGive(taskEnded);
    vTaskDelete(nullptr);
}
}

bool OpenFIRECamera::BeginOV2640(uint8_t sensitivity) {
    if (!psramFound()) {
        log_e("OV2640: PSRAM not found");
        return false;
    }
    if (!finder.begin(FRAME_WIDTH, FRAME_HEIGHT)) {
        log_e("OV2640: not enough memory");
        return false;
    }

    // The control bus uses Wire, free because the I2C IR camera is not the selected one. Left alone,
    // the driver would take the port of Wire1, which belongs to the display.
    wireStarted = Wire.begin(PIN_SDA, PIN_SCL, SCCB_CLOCK);
    if (!wireStarted) {
        EndOV2640();
        return false;
    }

    camera_config_t config = {};
    config.pin_pwdn = -1;
    config.pin_reset = -1;
    config.pin_xclk = PIN_XCLK;
    config.pin_sccb_sda = -1;
    config.pin_sccb_scl = -1;
    config.sccb_i2c_port = 0;
    config.pin_d0 = PIN_D[0];
    config.pin_d1 = PIN_D[1];
    config.pin_d2 = PIN_D[2];
    config.pin_d3 = PIN_D[3];
    config.pin_d4 = PIN_D[4];
    config.pin_d5 = PIN_D[5];
    config.pin_d6 = PIN_D[6];
    config.pin_d7 = PIN_D[7];
    config.pin_vsync = PIN_VSYNC;
    config.pin_href = PIN_HREF;
    config.pin_pclk = PIN_PCLK;
    config.xclk_freq_hz = (int)activeProfile->busClock;
    // The last timer and channel: Arduino hands them out from the first.
    config.ledc_timer = LEDC_TIMER_3;
    config.ledc_channel = LEDC_CHANNEL_7;
    config.pixel_format = PIXFORMAT_GRAYSCALE;
    config.frame_size = FRAMESIZE_QVGA;
    config.fb_count = 2;
    config.fb_location = CAMERA_FB_IN_PSRAM;
    config.grab_mode = CAMERA_GRAB_LATEST;

    const esp_err_t error = esp_camera_init(&config);
    if (error != ESP_OK) {
        log_e("OV2640: esp_camera_init 0x%x", (unsigned int)error);
        EndOV2640();
        return false;
    }
    cameraStarted = true;

    sensor_t* sensor = esp_camera_sensor_get();
    if (sensor == nullptr) {
        EndOV2640();
        return false;
    }
    if (sensor->id.PID != OV2640_PID)
        log_w("OV2640: another sensor is fitted (0x%x), exposure and frame rate will differ", sensor->id.PID);
    sensor->set_exposure_ctrl(sensor, 0);
    sensor->set_aec2(sensor, 0);
    sensor->set_gain_ctrl(sensor, 0);
    SensitivityOV2640(sensitivity);

    coordinateMaxX = activeProfile->camMaxX;
    coordinateResX = activeProfile->camResX;
    coordinateResY = activeProfile->camResY;
    shared = {};
    readFrame = sharedFrame;
    readTime = millis();

    if (taskEnded == nullptr) taskEnded = xSemaphoreCreateBinary();
    taskRun = taskEnded != nullptr;
    // On the core of the position code, just above it: that code has nothing to do until the corners
    // are ready, while the other core polls the buttons and runs the radio and the camera driver.
    if (!taskRun || xTaskCreatePinnedToCore(VisionTask, "vision", 6144, nullptr, 2, nullptr,
                                            ARDUINO_RUNNING_CORE) != pdPASS) {
        taskRun = false;
        EndOV2640();
        return false;
    }

    activeX = cornersX;
    activeY = cornersY;
    activeSeen = 0;
    return true;
}

int OpenFIRECamera::ReadOV2640Basic() {
    Corners corners;
    portENTER_CRITICAL(&cornersLock);
    const uint32_t frame = sharedFrame;
    corners = shared;
    portEXIT_CRITICAL(&cornersLock);

    // The same frame again: nothing to use, and no error unless the camera has stopped.
    if (frame == readFrame)
        return millis() - readTime > FRAME_TIMEOUT_MS ? Error_Communication : Error_DataMismatch;

    readFrame = frame;
    readTime = millis();
    for (int i = 0; i < 4; i++) {
        cornersX[i] = corners.x[i];
        cornersY[i] = corners.y[i];
    }
    activeSeen = corners.seen;
    return Error_Success;
}

int OpenFIRECamera::ReadOV2640Extended() {
    const int error = ReadOV2640Basic();
    if (error != Error_Success)
        return error;

    // Corners have no size or brightness: neutral values for the IR test view, as drawn for a
    // middle-sized emitter.
    for (int i = 0; i < 4; i++) {
        objectData[i].valid = (activeSeen & (1U << i)) != 0U;
        if (!objectData[i].valid) continue;
        objectData[i].x = cornersX[i];
        objectData[i].y = cornersY[i];
        objectData[i].size = 10;
        objectData[i].area = 52;
        objectData[i].averageBrightness = 190;
        objectData[i].maxBrightness = 255;
    }
    return error;
}

void OpenFIRECamera::DataFormatOV2640(DataFormat_e format) {
    (void)format;   // selected by the bound read function
}

void OpenFIRECamera::SensitivityOV2640(uint8_t sensitivity) {
    sensor_t* sensor = esp_camera_sensor_get();
    if (sensor == nullptr) return;
    const Exposure& exposure = EXPOSURES[ClampSensitivity(sensitivity)];
    sensor->set_aec_value(sensor, exposure.lines);
    sensor->set_agc_gain(sensor, exposure.gain);
}

void OpenFIRECamera::EndOV2640() {
    if (taskRun) {
        taskRun = false;
        // The driver gives up on a missing frame after 4 seconds, so this always ends.
        xSemaphoreTake(taskEnded, portMAX_DELAY);
    }
    if (cameraStarted) {
        esp_camera_deinit();
        cameraStarted = false;
    }
    if (wireStarted) {
        Wire.end();
        wireStarted = false;
    }
    finder.end();
}

#endif // OV2640_CAM
