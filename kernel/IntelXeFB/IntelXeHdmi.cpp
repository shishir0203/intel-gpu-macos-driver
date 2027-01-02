// SPDX-License-Identifier: MIT
/*
 * Contains material from Linux drivers/gpu/drm/i915/display/intel_gmbus.c
 * and intel_gmbus_regs.h (GMBUS transfer and register definitions).
 *
 * Copyright © 2022 Intel Corporation
 * Copyright (c) 2027 Yusuf İhsan Kılınç (this adaptation)
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
 * THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
 * FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
 * DEALINGS IN THE SOFTWARE.
 */
#include "IntelXeHdmi.h"

namespace intelxehdmi {
namespace {

constexpr uint32_t GMBUS0 = 0xC5100, GMBUS1 = 0xC5104, GMBUS2 = 0xC5108;
constexpr uint32_t GMBUS3 = 0xC510C, GMBUS4 = 0xC5110;
constexpr uint32_t HW_WAIT_PHASE = 1u << 14, HW_READY = 1u << 11;
constexpr uint32_t NAK = 1u << 10, ACTIVE = 1u << 9;
constexpr uint32_t CYCLE_WAIT = 1u << 25, CYCLE_INDEX = 2u << 25, CYCLE_STOP = 4u << 25;
constexpr uint32_t BYTE_COUNT_SHIFT = 16, INDEX_SHIFT = 8, ADDRESS_SHIFT = 1;
constexpr uint32_t READ = 1u, SW_READY = 1u << 30, SW_CLEAR_INTERRUPT = 1u << 31;
constexpr uint32_t kPollCount = 500, kPollDelayUs = 100;

bool validIo(const Io &io)
{
	return io.read32 && io.write32 && io.delayUs;
}

Result waitFor(const Io &io, uint32_t mask)
{
	for (uint32_t i = 0; i < kPollCount; i++) {
		const uint32_t status = io.read32(io.ctx, GMBUS2);
		if (status & NAK) return kNoAck;
		if (status & mask) return kOk;
		io.delayUs(io.ctx, kPollDelayUs);
	}
	return kTimeout;
}

Result waitIdle(const Io &io)
{
	for (uint32_t i = 0; i < kPollCount; i++) {
		if (!(io.read32(io.ctx, GMBUS2) & ACTIVE)) return kOk;
		io.delayUs(io.ctx, kPollDelayUs);
	}
	return kTimeout;
}

void reset(const Io &io)
{
	io.write32(io.ctx, GMBUS4, 0);
	io.write32(io.ctx, GMBUS0, 0);
	io.write32(io.ctx, GMBUS1, SW_CLEAR_INTERRUPT);
	io.write32(io.ctx, GMBUS1, 0);
}

Result stop(const Io &io)
{
	io.write32(io.ctx, GMBUS1, CYCLE_STOP | SW_READY);
	return waitIdle(io);
}

Result writeSegment(const Io &io, uint8_t segment)
{
	io.write32(io.ctx, GMBUS3, segment);
	io.write32(io.ctx, GMBUS1, CYCLE_WAIT | (1u << BYTE_COUNT_SHIFT) |
	           (0x30u << ADDRESS_SHIFT) | SW_READY);
	Result r = waitFor(io, HW_WAIT_PHASE);
	return r == kOk ? stop(io) : r;
}

Result readBlock(const Io &io, uint8_t segment, uint8_t offset, uint8_t *block)
{
	if (segment) {
		Result r = writeSegment(io, segment);
		if (r != kOk) return r;
	}
	const uint32_t command = CYCLE_INDEX | CYCLE_WAIT | (128u << BYTE_COUNT_SHIFT) |
	                         ((uint32_t)offset << INDEX_SHIFT) | (0x50u << ADDRESS_SHIFT) | READ | SW_READY;
	io.write32(io.ctx, GMBUS1, command);
	for (uint32_t pos = 0; pos < kEdidBlockSize; pos += 4) {
		Result r = waitFor(io, HW_READY);
		if (r != kOk) return r;
		uint32_t word = io.read32(io.ctx, GMBUS3);
		for (uint32_t i = 0; i < 4; i++) {
			block[pos + i] = (uint8_t)word;
			word >>= 8;
		}
	}
	Result r = waitFor(io, HW_WAIT_PHASE);
	return r == kOk ? stop(io) : r;
}

void fixBaseChecksum(uint8_t *edid, uint32_t blocks)
{
	edid[126] = (uint8_t)(blocks - 1);
	uint8_t sum = 0;
	for (uint32_t i = 0; i < 127; i++) sum = (uint8_t)(sum + edid[i]);
	edid[127] = (uint8_t)(0u - sum);
}

}  // namespace

int gmbusPinForDdiSelect(uint32_t sel)
{
	if (sel == 1) return 1;             // DDI A
	if (sel == 2) return 2;             // DDI B
	if (sel >= 4 && sel <= 7) return (int)sel + 5; // TC1-4 -> GMBUS 9-12
	return -1;
}

bool validEdidBlock(const uint8_t *block)
{
	if (!block) return false;
	uint8_t sum = 0;
	for (uint32_t i = 0; i < kEdidBlockSize; i++) sum = (uint8_t)(sum + block[i]);
	return sum == 0;
}

bool validBaseEdid(const uint8_t *edid)
{
	static const uint8_t header[8] = { 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00 };
	if (!edid) return false;
	for (uint32_t i = 0; i < sizeof header; i++) if (edid[i] != header[i]) return false;
	return validEdidBlock(edid);
}

namespace {

uint32_t floorLog2(uint64_t value)
{
	uint32_t result = 0;
	while (value > 1) { value >>= 1; result++; }
	return result;
}

}  // namespace

bool computeC20TmdsPll(uint32_t pixelClockKHz, C20TmdsPll *pll)
{
	if (!pll || pixelClockKHz < kMinC20TmdsClockKHz || pixelClockKHz > kMaxC20TmdsClockKHz) return false;

	const uint64_t dataRate = (uint64_t)pixelClockKHz * 10000;
	const uint32_t txClockDiv = floorLog2(9999999999ull / dataRate);
	const uint32_t vcoShift = floorLog2((4999999999ull * 256) / dataRate);
	const uint64_t vco = (dataRate << vcoShift) >> 8;
	const uint64_t multiplier = (vco << 28) / (38400000u >> 4);
	const uint32_t mpllMultiplier = 2u * (uint32_t)(multiplier >> 32);
	uint64_t divMultiplier = (vco * 16 + dataRate / 2) / dataRate;
	if (mpllMultiplier > 0xFFF || txClockDiv > 7) return false;
	if (divMultiplier > 255) divMultiplier = 255;

	uint32_t vcoRange;
	if (vco <= 3000000000ull) vcoRange = 3;
	else if (vco <= 3500000000ull) vcoRange = 2;
	else if (vco <= 4000000000ull) vcoRange = 1;
	else vcoRange = 0;

	*pll = {};
	pll->tx[0] = 0xBE88;
	pll->tx[1] = 0x5800;   // BMG: DCC range 8, bypass enabled, termination 2, TX_MISC 0
	pll->cmn[0] = 0x0500;
	pll->cmn[1] = 0x0005;
	pll->mpllb[0] = (uint16_t)(txClockDiv << 13 | mpllMultiplier);
	pll->mpllb[1] = (uint16_t)(31u << 10 | 1u << 8 | (uint32_t)divMultiplier);
	pll->mpllb[2] = (uint16_t)(vcoRange << 14 | 20u << 7 | 6u);
	pll->mpllb[3] = (uint16_t)(2u << 14 | 30u << 7 | 28u);
	pll->mpllb[6] = (1u << 13) | (1u << 9);   // C20_MPLLB_FRACEN | SSC_UP_SPREAD
	pll->mpllb[7] = 0xFFFF;
	pll->mpllb[8] = (uint16_t)(multiplier >> 16);
	pll->mpllb[9] = (uint16_t)multiplier;
	pll->mpllb[10] = 1;   // HDMI_DIV_1
	return true;
}

bool modeWithinTmdsLimit(uint32_t pixelClockKHz, uint32_t sinkMaxKHz, uint32_t sourceMaxKHz)
{
	return pixelClockKHz >= kMinC20TmdsClockKHz && sourceMaxKHz &&
	       pixelClockKHz <= sourceMaxKHz && (!sinkMaxKHz || pixelClockKHz <= sinkMaxKHz);
}

bool packAviInfoframe(uint32_t width, uint32_t height, uint8_t frame[kAviInfoframeSize])
{
	if (!frame || !width || !height) return false;
	for (uint32_t i = 0; i < kAviInfoframeSize; i++) frame[i] = 0;
	frame[0] = 0x82;   // HDMI AVI infoframe
	frame[1] = 0x02;
	frame[2] = 0x0D;
	frame[5] = (uint64_t)width * 9 == (uint64_t)height * 16 ? 0x28 : 0x18;   // 16:9 or 4:3, active format same
	uint8_t sum = 0;
	for (uint32_t i = 0; i < kAviInfoframeSize; i++) sum = (uint8_t)(sum + frame[i]);
	frame[3] = (uint8_t)(0u - sum);
	return true;
}

Result readEdid(const Io &io, uint8_t pin, uint8_t *edid, uint32_t capacity, uint32_t *length)
{
	if (!validIo(io) || !edid || !length || pin == 0 || pin > 15 || capacity < kEdidBlockSize) return kInvalidArgument;
	*length = 0;
	if (waitIdle(io) != kOk) {
		reset(io);
		return kBusy;
	}
	io.write32(io.ctx, GMBUS4, 0);
	io.write32(io.ctx, GMBUS0, pin);   // 100 kHz
	Result result = readBlock(io, 0, 0, edid);
	if (result != kOk || !validBaseEdid(edid)) {
		reset(io);
		return result == kOk ? kInvalidEdid : result;
	}

	*length = kEdidBlockSize;
	const uint32_t announced = (uint32_t)edid[126] + 1;
	const uint32_t boundedCapacity = capacity < kEdidMax ? capacity : kEdidMax;
	const uint32_t capacityBlocks = boundedCapacity / kEdidBlockSize;
	const uint32_t blocks = announced < capacityBlocks ? announced : capacityBlocks;
	for (uint32_t b = 1; b < blocks; b++) {
		result = readBlock(io, (uint8_t)(b / 2), (uint8_t)((b & 1) ? 128 : 0), edid + b * kEdidBlockSize);
		if (result != kOk || !validEdidBlock(edid + b * kEdidBlockSize)) {
			fixBaseChecksum(edid, *length / kEdidBlockSize);
			reset(io);
			return kPartial;
		}
		*length += kEdidBlockSize;
	}
	io.write32(io.ctx, GMBUS0, 0);
	if (blocks != announced) {
		fixBaseChecksum(edid, *length / kEdidBlockSize);
		return kPartial;
	}
	return kOk;
}

}  // namespace intelxehdmi
