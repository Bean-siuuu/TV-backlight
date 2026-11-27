#include <Arduino.h>
#include <string.h>

#include "FastLED.h"

#include "esp_camera.h"
#include <esp_log.h>
#include "sensor.h"

#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

//-------------------------------------
// LED strip settings
#define LED_PIN 14 // no #CS(GPIO14) required

constexpr uint16_t MaxLEDS = 300;

// Clockwise order as viewed from the front of the screen.
enum class StartEdge : uint8_t {
    top,
    right,
    bottom,
    left
};

enum class StripDirection : uint8_t {
    clockwise,
    counterclockwise
};

struct LedLayoutConfig {
    uint16_t sideCount;
    uint16_t horizontalCount;
    StartEdge startEdge;
    StripDirection direction;
};

constexpr LedLayoutConfig defaultV = {
    45,
    84,
    StartEdge::right,
    StripDirection::counterclockwise
};
constexpr uint32_t totalCount = 2u * (defaultV.sideCount + defaultV.horizontalCount);
static_assert(totalCount > 0 && totalCount <= MaxLEDS, "Configure between 1 and 300 LEDs");

constexpr int EDGE_SAMPLES = 2;
constexpr int INWARD_SAMPLES = 4;

#define CHIPSET WS2812B
#define COLOR_ORDER GRB
#define BRIGHTNESS 212
float GAMMA_R = 2.0f;
float GAMMA_G = 2.0f;
float GAMMA_B = 2.0f;
CRGB leds[MaxLEDS]; // arry for store the RGB data for strip
CRGB previousLeds[MaxLEDS]; // Store the previously displayed LED colors for smooth transition
uint8_t smoothAmount = 128; //Portion of previousLeds

//Camera settings
#define IMG_WIDTH 160
#define IMG_HEIGHT 120
#define FRAME_PIXELS (IMG_WIDTH * IMG_HEIGHT)
#define FRAME_BYTES  (FRAME_PIXELS * sizeof(uint16_t))

// Double buffer for dual-core
uint16_t *bufferA = nullptr;
uint16_t *bufferB = nullptr;
uint16_t *writeBuffer = nullptr;
uint16_t *readBuffer = nullptr;

bool newFrameReady = false;

SemaphoreHandle_t frameMutex = nullptr;

// FreeRTOS task handles
TaskHandle_t cameraTaskHandle = nullptr;

// Freenove ESP32-S3 WROOM CAM PIN Map
#define CAM_PIN_PWDN  -1
#define CAM_PIN_RESET -1
#define CAM_PIN_XCLK  15
#define CAM_PIN_SIOD  4
#define CAM_PIN_SIOC  5
#define CAM_PIN_D7    16  // CSI_Y9
#define CAM_PIN_D6    17  // CSI_Y8
#define CAM_PIN_D5    18  // CSI_Y7
#define CAM_PIN_D4    12  // CSI_Y6
#define CAM_PIN_D3    10  // CSI_Y5
#define CAM_PIN_D2    8   // CSI_Y4
#define CAM_PIN_D1    9   // CSI_Y3
#define CAM_PIN_D0    11  // CSI_Y2
#define CAM_PIN_VSYNC 6
#define CAM_PIN_HREF  7
#define CAM_PIN_PCLK  13

// Log module tag
static const char *TAG = "ambilight";

static camera_config_t camera_config = {
    .pin_pwdn = CAM_PIN_PWDN,
    .pin_reset = CAM_PIN_RESET,
    .pin_xclk = CAM_PIN_XCLK,
    .pin_sccb_sda = CAM_PIN_SIOD,
    .pin_sccb_scl = CAM_PIN_SIOC,
    .pin_d7 = CAM_PIN_D7,
    .pin_d6 = CAM_PIN_D6,
    .pin_d5 = CAM_PIN_D5,
    .pin_d4 = CAM_PIN_D4,
    .pin_d3 = CAM_PIN_D3,
    .pin_d2 = CAM_PIN_D2,
    .pin_d1 = CAM_PIN_D1,
    .pin_d0 = CAM_PIN_D0,
    .pin_vsync = CAM_PIN_VSYNC,
    .pin_href = CAM_PIN_HREF,
    .pin_pclk = CAM_PIN_PCLK,

    //XCLK 20MHz or 10MHz for OV2640 double FPS (Experimental)
    .xclk_freq_hz = 10000000,
    .ledc_timer = LEDC_TIMER_0,
    .ledc_channel = LEDC_CHANNEL_0,
 
    .pixel_format = PIXFORMAT_RGB565, //YUV422,GRAYSCALE,RGB565,JPEG
    
    .frame_size = FRAMESIZE_QQVGA,    //QQVGA-UXGA, For ESP32, do not use sizes above QVGA when not JPEG. The performance of the ESP32-S series has improved a lot, but JPEG mode always gives better frame rates.

    .fb_count = 1,       //When jpeg mode is used, if fb_count more than one, the driver will work in continuous mode.
    .fb_location = CAMERA_FB_IN_PSRAM,
	.grab_mode = CAMERA_GRAB_LATEST, //For this project skipping some frames is acceptable, but getting the latest frame is important.
    
};

struct PictureBounds {
    int left;
    int top;
    int right;
    int bottom;
};

struct BlackBars {
    int crop = 0;
    int candidate = 0;
    uint8_t consecutiveFrames = 0;
};

constexpr int BAR_DARK_LEVEL = 24;
constexpr int BAR_MAX_FRACTION = 4;
constexpr int BAR_MIN_THICKNESS = 2;
constexpr uint8_t BAR_CONFIRM_FRAMES = 5;

BlackBars horizontalBars;
BlackBars verticalBars;

bool isValidFrame(const camera_fb_t* frame) {
    return frame != nullptr && frame->buf != nullptr
        && frame->width == IMG_WIDTH && frame->height == IMG_HEIGHT
        && frame->format == PIXFORMAT_RGB565 && frame->len == FRAME_BYTES;
}

void whiteBalance(sensor_t* sensor) {
    // Use the camera's AWB so the RGB565 stream already carries the correction.
    if (sensor->set_whitebal == nullptr || sensor->set_awb_gain == nullptr
        || sensor->set_wb_mode == nullptr
        || sensor->set_whitebal(sensor, 1) != 0
        || sensor->set_awb_gain(sensor, 1) != 0
        || sensor->set_wb_mode(sensor, 0) != 0) {
        ESP_LOGW(TAG, "Could not configure automatic white balance on this sensor.");
        return;
    }
    ESP_LOGI(TAG, "Automatic white balance enabled.");
}

bool initFrameBuffers() {
	if (psramFound())
	{
		ESP_LOGI(TAG, "PSRAM found. Allocating frame buffers in PSRAM.");
		bufferA = (uint16_t*)heap_caps_malloc(
			FRAME_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT
		);
		bufferB = (uint16_t*)heap_caps_malloc(
			FRAME_BYTES,
			MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT
		);
	}
	else
	{
		ESP_LOGW(TAG, "PSRAM not found. Allocating frame buffers in internal RAM.");

		bufferA = (uint16_t*)heap_caps_malloc(
			FRAME_BYTES,
			MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT
		);

		bufferB = (uint16_t*)heap_caps_malloc(
			FRAME_BYTES,
			MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT
		);
	}

	if (bufferA == nullptr || bufferB == nullptr)
	{
		ESP_LOGE(TAG, "Frame buffer allocation failed.");

		if (bufferA != nullptr)
		{
			heap_caps_free(bufferA);
			bufferA = nullptr;
		}

		if (bufferB != nullptr)
		{
			heap_caps_free(bufferB);
			bufferB = nullptr;
		}

		writeBuffer = nullptr;
		readBuffer = nullptr;

		return false;
	}

	memset(bufferA, 0, FRAME_BYTES);
	memset(bufferB, 0, FRAME_BYTES);

	writeBuffer = bufferA;
	readBuffer = bufferB;

	ESP_LOGI(TAG, "Frame buffers initialized successfully.");
	ESP_LOGI(TAG, "Free heap: %u", (unsigned int)ESP.getFreeHeap());
	ESP_LOGI(TAG, "PSRAM size: %u", (unsigned int)ESP.getPsramSize());
	ESP_LOGI(TAG, "Free PSRAM: %u", (unsigned int)ESP.getFreePsram());

	return true;
}
bool initCamera() {
	ESP_LOGI(TAG, "Initializing camera...");
	camera_config.fb_location = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
	esp_err_t err = esp_camera_init(&camera_config);

	if (err != ESP_OK)
	{
		ESP_LOGE(TAG, "Camera initialization failed. Error code: 0x%x", err);
		return false;
	}
	ESP_LOGI(TAG, "Camera driver initialized.");
	sensor_t* sensor = esp_camera_sensor_get();

	if (sensor == nullptr)
	{
		ESP_LOGE(TAG, "Failed to get camera sensor.");
		return false;
	}

	// Basic sensor settings.
	// Keep them simple for the first version.
	sensor->set_framesize(sensor, FRAMESIZE_QQVGA);
	sensor->set_brightness(sensor, 0);
	sensor->set_contrast(sensor, 0);
	sensor->set_saturation(sensor, 0);
	whiteBalance(sensor);

	// Test whether the camera can capture one frame.
	camera_fb_t* testFrame = esp_camera_fb_get();

	if (!isValidFrame(testFrame))
	{
		if (testFrame != nullptr)
		{
			esp_camera_fb_return(testFrame);
		}
		ESP_LOGE(TAG, "Camera test did not return a complete %dx%d RGB565 frame.", IMG_WIDTH, IMG_HEIGHT);
		return false;
	}

	ESP_LOGI(TAG, "Camera test frame captured.");
	ESP_LOGI(TAG, "Frame width: %u", (unsigned int)testFrame->width);
	ESP_LOGI(TAG, "Frame height: %u", (unsigned int)testFrame->height);
	ESP_LOGI(TAG, "Frame length: %u bytes", (unsigned int)testFrame->len);

	esp_camera_fb_return(testFrame);

	ESP_LOGI(TAG, "Camera initialized successfully.");

	return true;
}
void initLedStrip() {
	ESP_LOGI(TAG, "Initializing LED strip...");

	FastLED.addLeds<CHIPSET, LED_PIN, COLOR_ORDER>(
		leds,
		totalCount
	);
	FastLED.setBrightness(BRIGHTNESS);
	FastLED.clear();
	fill_solid(previousLeds, totalCount, CRGB::Black); // Start from black to the first frame captured
	FastLED.show();

	ESP_LOGI(TAG, "LED strip initialized.");
	ESP_LOGI(TAG, "LED pin: %d", LED_PIN);
	ESP_LOGI(TAG, "Number of LEDs: %d", totalCount);
	ESP_LOGI(TAG, "Brightness: %d", BRIGHTNESS);
}
bool copyFrameToBuffer(const camera_fb_t* frame) {
    if (!isValidFrame(frame) || writeBuffer == nullptr) {
        return false;
    }

    for (uint32_t i = 0; i < FRAME_PIXELS; i++) {
        const uint32_t byteIndex = i * 2;
        writeBuffer[i] = (static_cast<uint16_t>(frame->buf[byteIndex]) << 8)
            | frame->buf[byteIndex + 1];
    }
    return true;
}

void swapFrameBuffers() {
    if (xSemaphoreTake(frameMutex, portMAX_DELAY) == pdTRUE) {
        uint16_t* previousReadBuffer = readBuffer;
        readBuffer = writeBuffer;
        writeBuffer = previousReadBuffer;
        newFrameReady = true;
        xSemaphoreGive(frameMutex);
    }
}

void cameraTask(void*) {
    ESP_LOGI(TAG, "Camera task started on Core %d", xPortGetCoreID());
    while (true) {
        camera_fb_t* frame = esp_camera_fb_get();
        const bool copied = copyFrameToBuffer(frame);
        if (frame != nullptr) {
            esp_camera_fb_return(frame);
        }
        if (copied) {
            swapFrameBuffers();
        } else {
            ESP_LOGW(TAG, "Camera frame dropped because it was missing or invalid.");
        }
        vTaskDelay(1);
    }
}

CRGB rgb565ToCRGB(uint16_t pixel) {
    const uint8_t r = (pixel >> 11) & 0x1F;
    const uint8_t g = (pixel >> 5) & 0x3F;
    const uint8_t b = pixel & 0x1F;
    // Replicate the high bits so the brightest 565 value becomes 255.
    return CRGB((r << 3) | (r >> 2), (g << 2) | (g >> 4), (b << 3) | (b >> 2));
}

bool isDarkLine(bool horizontal, int position) {
    const int length = horizontal ? IMG_WIDTH : IMG_HEIGHT;
    int darkPixels = 0;
    int samples = 0;
    // Ignore the ends of each line, where perpendicular bars and corners may overlap.
    for (int along = length / 8; along < length - length / 8; along += 2) {
        const int index = horizontal ? position * IMG_WIDTH + along : along * IMG_WIDTH + position;
        const CRGB color = rgb565ToCRGB(readBuffer[index]);
        darkPixels += color.r <= BAR_DARK_LEVEL && color.g <= BAR_DARK_LEVEL && color.b <= BAR_DARK_LEVEL;
        samples++;
    }
    return darkPixels * 100 >= samples * 95;
}

int detectBarCrop(bool horizontal) {
    const int length = horizontal ? IMG_HEIGHT : IMG_WIDTH;
    const int maxCrop = length / BAR_MAX_FRACTION;

    for (int depth = 0; depth <= maxCrop; depth++) {
        const bool firstDark = isDarkLine(horizontal, depth);
        const bool lastDark = isDarkLine(horizontal, length - 1 - depth);
        if (firstDark && lastDark) {
            continue;
        }
        if (depth == 0) {
            return 0;
        }
        if (firstDark || lastDark) {
            return -1; // A bar pair must end together.
        }
        return depth >= BAR_MIN_THICKNESS ? depth : 0;
    }
    // A dark scene or an over-wide crop provides no reliable picture boundary.
    return -1;
}

void updateBarCrop(BlackBars& bars, int candidate, const char* axis) {
    if (candidate < 0 || candidate == bars.crop) {
        bars.consecutiveFrames = 0;
        return;
    }
    if (candidate != bars.candidate) {
        bars.candidate = candidate;
        bars.consecutiveFrames = 0;
    }
    if (++bars.consecutiveFrames == BAR_CONFIRM_FRAMES) {
        bars.crop = candidate;
        ESP_LOGI(TAG, "%s black bar crop: %d pixels per side", axis, bars.crop);
    }
}

PictureBounds blackBarDetection() {
    updateBarCrop(horizontalBars, detectBarCrop(true), "Horizontal");
    updateBarCrop(verticalBars, detectBarCrop(false), "Vertical");
    return {
        verticalBars.crop,
        horizontalBars.crop,
        IMG_WIDTH - 1 - verticalBars.crop,
        IMG_HEIGHT - 1 - horizontalBars.crop
    };
}

int mapLedToPixel(uint16_t ledIndex, uint16_t ledCount, int pixelLength) {
    // Each LED samples around the midpoint of its segment along this edge.
    return ((2u * ledIndex + 1u) * pixelLength) / (2u * ledCount);
}

StartEdge nearestEdge(const PictureBounds& picture, int x, int y) {
    const int distances[] = {
        y - picture.top, picture.right - x, picture.bottom - y, x - picture.left
    };
    int nearest = 0;
    for (int edge = 1; edge < 4; edge++) {
        // A tie belongs to the first edge in clockwise order starting at the top.
        if (distances[edge] < distances[nearest]) {
            nearest = edge;
        }
    }
    return static_cast<StartEdge>(nearest);
}

CRGB sampleAverageColor(const PictureBounds& picture, StartEdge edge, int center, int length) {
    const bool horizontal = edge == StartEdge::top || edge == StartEdge::bottom;
    const bool fromFarSide = edge == StartEdge::right || edge == StartEdge::bottom;
    const int alongStart = horizontal ? picture.left : picture.top;
    const int nearSide = horizontal ? picture.top : picture.left;
    const int farSide = horizontal ? picture.bottom : picture.right;
    const int tangentStep = center < length / 2 ? 1 : -1;

    uint16_t rSum = 0;
    uint16_t gSum = 0;
    uint16_t bSum = 0;
    uint8_t samples = 0;

    for (int along = 0; along < EDGE_SAMPLES; along++) {
        const int tangent = alongStart + center + along * tangentStep;
        for (int depth = 0; depth < INWARD_SAMPLES; depth++) {
            const int inward = fromFarSide ? farSide - depth : nearSide + depth;
            const int x = horizontal ? tangent : inward;
            const int y = horizontal ? inward : tangent;
            if (nearestEdge(picture, x, y) != edge) {
                continue;
            }
            const CRGB color = rgb565ToCRGB(readBuffer[y * IMG_WIDTH + x]);
            rSum += color.r;
            gSum += color.g;
            bSum += color.b;
            samples++;
        }
    }

    if (samples == 0) {
        return CRGB::Black;
    }
    return CRGB(rSum / samples, gSum / samples, bSum / samples);
}

void calculateEdgeColors(const PictureBounds& picture, StartEdge edge, uint16_t firstLed, bool clockwise) {
    const bool horizontal = edge == StartEdge::top || edge == StartEdge::bottom;
    const uint16_t count = horizontal ? defaultV.horizontalCount : defaultV.sideCount;
    const int length = horizontal ? picture.right - picture.left + 1 : picture.bottom - picture.top + 1;
    // Increasing image coordinates follow clockwise strip order on the top and right.
    const bool increasingWithClockwise = edge == StartEdge::top || edge == StartEdge::right;
    const bool reverse = clockwise != increasingWithClockwise;

    for (uint16_t i = 0; i < count; i++) {
        const uint16_t ledIndex = firstLed + (reverse ? count - 1 - i : i);
        const int center = mapLedToPixel(i, count, length);
        leds[ledIndex] = sampleAverageColor(picture, edge, center, length);
    }
}

void gammaCorrection(){
	for (int i = 0; i < totalCount; i++)
	{
		leds[i] = applyGamma_video(leds[i], GAMMA_R, GAMMA_G, GAMMA_B);
	}
}
void smoothTransition(){
	for (int i = 0; i < totalCount; i++)
	{
		CRGB targetColor = leds[i];

		leds[i] = blend(
			previousLeds[i],
			targetColor,
			smoothAmount
		);

		previousLeds[i] = leds[i]; // Prepare for next loop
	}
}
void calculateLEDColors() {
    const PictureBounds picture = blackBarDetection();
    const bool clockwise = defaultV.direction == StripDirection::clockwise;
    const int step = clockwise ? 1 : -1;
    const int start = static_cast<int>(defaultV.startEdge);
    uint16_t firstLed = 0;

    for (int offset = 0; offset < 4; offset++) {
        const auto edge = static_cast<StartEdge>((start + 4 + step * offset) % 4);
        calculateEdgeColors(picture, edge, firstLed, clockwise);
        const bool horizontal = edge == StartEdge::top || edge == StartEdge::bottom;
        firstLed += horizontal ? defaultV.horizontalCount : defaultV.sideCount;
    }

    gammaCorrection();
    smoothTransition();
}

void setup(){
	delay(1000);

	esp_log_level_set(TAG, ESP_LOG_INFO);
	ESP_LOGI(TAG, "System starting...");
	initLedStrip();

	while (frameMutex == nullptr)
	{
		frameMutex = xSemaphoreCreateMutex();
		if (frameMutex == nullptr)
		{
			ESP_LOGE(TAG, "Failed to create frameMutex. Retrying...");
			delay(2000);
		}
	}
	ESP_LOGI(TAG, "frameMutex created successfully.");

	while (!initFrameBuffers())
	{
		ESP_LOGE(TAG, "initFrameBuffers failed. Retrying...");
		delay(2000);
	}
	ESP_LOGI(TAG, "Frame buffers initialized successfully.");

	while (!initCamera())
	{
		ESP_LOGE(TAG, "initCamera failed. Retrying...");
		esp_camera_deinit();
		delay(2000);
	}
	ESP_LOGI(TAG, "Camera initialized successfully.");

	BaseType_t taskResult = pdFAIL;
	while (taskResult != pdPASS)
	{
		taskResult = xTaskCreatePinnedToCore(cameraTask, "CameraTask", 8192, nullptr, 2, &cameraTaskHandle, 0);
		if (taskResult != pdPASS)
		{
			ESP_LOGE(TAG, "Failed to create camera task. Retrying...");
			delay(2000);
		}
	}
	ESP_LOGI(TAG, "Camera task created successfully.");

	ESP_LOGI(TAG, "Setup completed.");
}

void loop() {
    bool processedFrame = false;
    if (xSemaphoreTake(frameMutex, portMAX_DELAY) == pdTRUE) {
        if (newFrameReady) {
            calculateLEDColors();
            newFrameReady = false;
            processedFrame = true;
        }
        xSemaphoreGive(frameMutex);
    }
    if (processedFrame) {
        FastLED.show();
    } else {
        delay(1);
    }
}
