# TV Backlight Project

The project was originally designed around a standard ESP32-CAM board (seen in the `esp32-cam` branch). However, considering that this is a student coursework project and that the university (UoL) may need to order components in batches, the development board was changed to the Freenove ESP32-S3 WROOM CAM. This board provides a more modern ESP32-S3 platform while keeping the same general project concept. Other main components, including the WS2812B LED strip, external 5V power supply, capacitor, resistor, and logic-level shifting circuit, remain unchanged.

## LED layout

Edit `defaultV` in `src/main.cpp` before building. Set `sideCount` for each vertical edge and `horizontalCount` for each horizontal edge. Set `startEdge` and `direction` as viewed from the front of the screen. The default layout is 45 LEDs per vertical edge and 84 per horizontal edge, starting on the right and going counterclockwise. The firmware drives exactly the configured number of LEDs on GPIO 14 and rejects configurations with zero or more than 300 LEDs at compile time.

## LED self-test

Open the board's UART serial port at 115200 baud in the PlatformIO serial monitor and send `t`. The test runs at brightness 16/255.

1. The first four LEDs cycle through red, green, and blue. If the displayed colors are swapped, check `COLOR_ORDER`.
2. The configured edges light up one at a time. The serial monitor prints each edge and its LED index range. With the default layout, the order is right, top, left, bottom. If a segment ends on the wrong side of a corner, check both per-edge counts.
3. A red light stops briefly at LED 0, then travels along the strip one LED at a time. Check whether the first LED and direction match `startEdge` and `direction`.

The strip clears and resumes normal operation after the test. A camera initialization failure still allows the self-test during startup retries.

## Backlight workflow

1. The camera starts with automatic white balance and checks that it can capture a complete 160 × 120 RGB565 frame.
2. A background task captures frames into a double buffer. Frames with the wrong size or format are dropped.
3. The firmware starts with the full frame and detects top/bottom and left/right black bars separately. Opposite bars may differ by up to four pixels. A new crop requires five consecutive frames within two pixels per side of the first measurement. The detector holds the active crop when it cannot see a reliable boundary, including during full-black frames. When a smaller crop is confirmed, the sampling area expands by up to two pixels per side per frame until it reaches the new bounds.
4. Each LED samples around the center of its segment on the active picture edge. Each sampled pixel contributes only to its nearest edge, with a fixed tie order for diagonals at the corners.
5. Gamma correction and frame-to-frame color blending are applied before refreshing the WS2812B strip.

The `simulation` branch contains the earlier Wokwi prototype. The self-test, revised mapping, black-bar thresholds, and camera white balance still need real-hardware validation.
