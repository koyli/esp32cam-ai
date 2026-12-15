#pragma once

#include <stddef.h>
#include <stdint.h>

// Whether a camera JPEG's image data decodes cleanly from the first block to the
// end marker. Data lost between the sensor and the board leaves frames that
// decoders accept but fill with garbage. Reads the codes only, without producing
// an image. Knows baseline JPEG without restart markers, as the OV2640 makes; any
// other kind counts as intact.
bool jpegIntact(const uint8_t* data, size_t len);
