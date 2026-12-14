#pragma once

#include <Arduino.h>

// A friendly name for the camera ("bench", "back garden"), set on its Wi-Fi page
// and kept in NVS. Uploads carry it (X-Camera-Name), and the upload server keeps
// it beside the camera's clips, where trailcam-review uses it as the camera's name.
// Empty until set: the camera is then known by its id.

constexpr size_t kCameraNameMax = 32;

const String& cameraName();
// 1-32 letters, digits, spaces, '.', '-' or '_', starting with a letter, digit or
// '_' (what the upload server accepts); empty clears it. False if not allowed.
bool setCameraName(const String& name);
