# TV Backlight Project

The project was originally designed around a standard ESP32-CAM board (seen in the `esp32-cam` branch). However, considering that this is a student coursework project and that the university (UoL) may need to order components in batches, the development board was changed to the Freenove ESP32-S3 WROOM CAM. This board provides a more modern ESP32-S3 platform while keeping the same general project concept. Other main components, including the WS2812B LED strip, external 5V power supply, capacitor, resistor, and logic-level shifting circuit, remain unchanged.

## LED layout

Edit `defaultV` in `src/main.cpp` before building. Set `sideCount` for each vertical edge and `horizontalCount` for each horizontal edge. Set `startEdge` and `direction` as viewed from the front of the screen. The default layout is 45 LEDs per vertical edge and 84 per horizontal edge, starting on the right and going counterclockwise. The firmware drives exactly the configured number of LEDs on GPIO 14 and rejects configurations with zero or more than 300 LEDs at compile time.

## Backlight workflow

1. The camera starts with automatic white balance and checks that it can capture a complete 160 × 120 RGB565 frame.
2. A background task captures frames into a double buffer. Frames with the wrong size or format are dropped.
3. The firmware looks for opposing dark bands at the top and bottom or the left and right. It applies a symmetric crop after five consecutive frames indicate the same band thickness. It keeps the previous crop when a uniformly dark frame has no usable boundary.
4. Each LED samples around the center of its segment on the active picture edge. Each sampled pixel contributes only to its nearest edge, with a fixed tie order for diagonals at the corners.
5. Gamma correction and frame-to-frame color blending are applied before refreshing the WS2812B strip.

The `simulation` branch contains the earlier Wokwi prototype. The revised mapping, black-bar thresholds, and camera white balance still need real-hardware validation.
