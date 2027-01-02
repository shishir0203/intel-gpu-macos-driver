// SPDX-License-Identifier: MIT
// Read-only GMBUS EDID access for the HDMI/DVI output.
#ifndef INTELXEHDMI_H
#define INTELXEHDMI_H

#include <stdint.h>

namespace intelxehdmi {

enum { kEdidBlockSize = 128, kEdidMax = 512, kGmbusPinTc3 = 11 };
enum Result { kOk = 0, kPartial = 1, kInvalidArgument = -1, kBusy = -2, kNoAck = -3, kTimeout = -4, kInvalidEdid = -5 };
enum { kMinC20TmdsClockKHz = 25175, kMaxC20TmdsClockKHz = 600000, kSourceMaxTmdsClockKHz = 340000, kAviInfoframeSize = 17 };

struct C20TmdsPll {
	uint16_t tx[3], cmn[4], mpllb[11];
	uint8_t width, serdes, hdmiRate;
};

struct Io {
	void *ctx;
	uint32_t (*read32)(void *ctx, uint32_t offset);
	void (*write32)(void *ctx, uint32_t offset, uint32_t value);
	void (*delayUs)(void *ctx, uint32_t microseconds);
};

// Map TRANS_DDI_FUNC_CTL's DDI select (port + 1) to the PCH_MTL GMBUS DDC pin.
int gmbusPinForDdiSelect(uint32_t ddiSelect);

// Reads at most capacity bytes from EDID at 0x50. A valid base block is required; failed extensions
// return kPartial with the complete blocks already read. The controller is stopped/reset on errors.
Result readEdid(const Io &io, uint8_t pin, uint8_t *edid, uint32_t capacity, uint32_t *length);

bool validBaseEdid(const uint8_t *edid);
bool validEdidBlock(const uint8_t *block);

bool computeC20TmdsPll(uint32_t pixelClockKHz, C20TmdsPll *pll);
bool modeWithinTmdsLimit(uint32_t pixelClockKHz, uint32_t sinkMaxKHz, uint32_t sourceMaxKHz);
bool packAviInfoframe(uint32_t width, uint32_t height, uint8_t frame[kAviInfoframeSize]);

}  // namespace intelxehdmi

#endif
