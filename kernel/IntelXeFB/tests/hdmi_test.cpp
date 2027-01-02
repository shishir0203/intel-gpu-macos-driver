// SPDX-License-Identifier: MIT
// c++ -std=c++17 -Wall -Wextra -I.. -o hdmi_test hdmi_test.cpp ../IntelXeHdmi.cpp ../IntelXeEdid.cpp && ./hdmi_test
#include <stdio.h>
#include <string.h>
#include "IntelXeHdmi.h"
#include "IntelXeEdid.h"

using namespace intelxehdmi;

struct FakeGmbus {
	uint8_t edid[kEdidMax] = {};
	uint32_t command = 0;
	uint32_t readOffset = 0;
	uint32_t pin = 0;
	uint32_t delayCount = 0;
	uint32_t segmentWrites = 0;
	uint8_t segment = 0;
	uint32_t bytePos = 0;
	bool nak = false;
	bool busy = false;
	uint32_t unexpectedWrites = 0;
};

static uint32_t fakeRead(void *ctx, uint32_t off)
{
	FakeGmbus *g = (FakeGmbus *)ctx;
	if (off == 0xC5108) return g->busy ? 1u << 9 : (g->nak ? 1u << 10 : (1u << 11) | (1u << 14));
	if (off == 0xC510C) {
		uint32_t word = 0;
		for (uint32_t i = 0; i < 4; i++) {
			uint32_t at = g->readOffset + g->bytePos++;
			const uint8_t b = at < sizeof g->edid ? g->edid[at] : 0;
			word |= (uint32_t)b << (8 * i);
		}
		return word;
	}
	return 0;
}

static void fakeWrite(void *ctx, uint32_t off, uint32_t value)
{
	FakeGmbus *g = (FakeGmbus *)ctx;
	if (off == 0xC5100) { if (value) g->pin = value & 15; return; }
	if (off == 0xC510C) { g->segment = (uint8_t)value; return; }
	if (off != 0xC5104 && off != 0xC5110) { g->unexpectedWrites++; return; }
	if (off == 0xC5104) {
		g->command = value;
		if ((value & (1u << 25)) && !(value & (1u << 26)) && !(value & 1u) &&
		    ((value >> 1) & 0x7F) == 0x30) g->segmentWrites++;
		if ((value & (1u << 25)) && (value & (1u << 26)) && (value & 1u)) {
			const uint32_t offset = (value >> 8) & 0xFF;
			g->readOffset = (uint32_t)g->segment * 256 + offset;
			g->bytePos = 0;
		}
	}
}

static void fakeDelay(void *ctx, uint32_t) { ((FakeGmbus *)ctx)->delayCount++; }

static void setChecksum(uint8_t *block)
{
	uint8_t sum = 0;
	for (int i = 0; i < 127; i++) sum = (uint8_t)(sum + block[i]);
	block[127] = (uint8_t)(0u - sum);
}

static void makeEdid(uint8_t *edid)
{
	memset(edid, 0, kEdidMax);
	const uint8_t header[8] = { 0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0 };
	memcpy(edid, header, sizeof header);
	edid[18] = 1;
	edid[19] = 4;
	edid[126] = 3;
	setChecksum(edid);
	for (int block = 1; block < 4; block++) {
		edid[block * kEdidBlockSize] = block == 1 ? 0x02 : 0x70;
		setChecksum(edid + block * kEdidBlockSize);
	}
}

static void makeHdmiEdid(uint8_t *edid, uint8_t maxTmdsUnits)
{
	memset(edid, 0, intelxehdmi::kEdidBlockSize * 2);
	const uint8_t header[8] = { 0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0 };
	memcpy(edid, header, sizeof header);
	edid[18] = 1; edid[19] = 4; edid[20] = 0x80; edid[126] = 1;
	setChecksum(edid);
	uint8_t *cta = edid + intelxehdmi::kEdidBlockSize;
	cta[0] = 0x02; cta[1] = 3; cta[2] = 12;
	cta[4] = 0x67;                 // HDMI VSDB, seven payload bytes
	cta[5] = 0x03; cta[6] = 0x0C; cta[7] = 0x00;
	cta[8] = 0x10; cta[9] = 0x00; cta[10] = 0x00; cta[11] = maxTmdsUnits;
	setChecksum(cta);
}

static int fails;
#define CHECK(c, msg) do { if (!(c)) { fails++; printf("FAIL: %s\n", msg); } } while (0)

int main()
{
	CHECK(gmbusPinForDdiSelect(6) == 11, "TC3 DDI select maps to GMBUS pin 11");
	CHECK(gmbusPinForDdiSelect(4) == 9 && gmbusPinForDdiSelect(5) == 10 &&
	      gmbusPinForDdiSelect(7) == 12, "other TC ports map to MTP GMBUS pins");
	CHECK(gmbusPinForDdiSelect(0) == -1 && gmbusPinForDdiSelect(3) == -1, "unmapped DDI selects reject");
	FakeGmbus g;
	makeEdid(g.edid);
	Io io = { &g, fakeRead, fakeWrite, fakeDelay };
	uint8_t out[kEdidMax] = {};
	uint32_t len = 0;
	CHECK(readEdid(io, kGmbusPinTc3, out, sizeof out, &len) == kOk, "valid EDID reads");
	CHECK(len == kEdidMax && memcmp(out, g.edid, sizeof out) == 0, "all E-DDC blocks and segment pointer read");
	CHECK(g.segmentWrites == 2, "segment pointer written for blocks 2 and 3");
	CHECK(g.pin == kGmbusPinTc3 && g.unexpectedWrites == 0, "only GMBUS registers touched");

	C20TmdsPll pll60 = {}, pll100 = {};
	CHECK(computeC20TmdsPll(148500, &pll60), "C20 TMDS PLL accepts 1080p60");
	CHECK(computeC20TmdsPll(228800, &pll100), "C20 TMDS PLL accepts 1080p100");
	CHECK(pll60.width == 0 && pll60.hdmiRate == 0 && pll60.tx[0] == 0xBE88 &&
	      pll60.tx[1] == 0x5800 && pll60.mpllb[0] == 0x409A && pll60.mpllb[1] == 0x7D20 &&
	      pll60.mpllb[2] == 0xCA06 && pll60.mpllb[3] == 0x8F1C && pll60.mpllb[6] == 0x2200 &&
	      pll60.mpllb[7] == 0xFFFF && pll60.mpllb[8] == 0x5800 && pll60.mpllb[9] == 0 &&
	      pll60.mpllb[10] == 1, "1080p60 PLL matches Linux C20 TMDS field math");
	CHECK(pll100.width == 0 && pll100.hdmiRate == 0 && pll100.tx[0] == 0xBE88 &&
	      pll100.tx[1] == 0x5800 && pll100.mpllb[0] == 0x40EE && pll100.mpllb[1] == 0x7D20 &&
	      pll100.mpllb[2] == 0x0A06 && pll100.mpllb[3] == 0x8F1C && pll100.mpllb[6] == 0x2200 &&
	      pll100.mpllb[7] == 0xFFFF && pll100.mpllb[8] == 0x2AAA && pll100.mpllb[9] == 0xAAAA &&
	      pll100.mpllb[10] == 1, "1080p100 PLL matches Linux C20 TMDS field math");
	CHECK(!computeC20TmdsPll(0, &pll60) && !computeC20TmdsPll(601000, &pll60), "C20 TMDS PLL rejects out-of-range clocks");
	CHECK(modeWithinTmdsLimit(148500, 340000, kSourceMaxTmdsClockKHz) &&
	      modeWithinTmdsLimit(228800, 340000, kSourceMaxTmdsClockKHz), "1080p60/100 fit the 340 MHz TMDS limit");
	CHECK(!modeWithinTmdsLimit(340001, 340000, kSourceMaxTmdsClockKHz) &&
	      !modeWithinTmdsLimit(148500, 340000, 0), "TMDS filtering enforces sink and source limits");
	CHECK(!modeWithinTmdsLimit(228800, 220000, kSourceMaxTmdsClockKHz),
	      "1080p100 is filtered when the sink limit is below its pixel clock");

	uint8_t avi[kAviInfoframeSize] = {};
	CHECK(packAviInfoframe(1920, 1080, avi), "AVI infoframe packs 1080p");
	uint8_t aviSum = 0;
	for (uint32_t i = 0; i < kAviInfoframeSize; i++) aviSum = (uint8_t)(aviSum + avi[i]);
	CHECK(avi[0] == 0x82 && avi[1] == 0x02 && avi[2] == 0x0D && avi[5] == 0x28 && aviSum == 0,
	      "AVI header, 16:9 aspect and checksum are valid");

	uint8_t hdmiEdid[intelxehdmi::kEdidBlockSize * 2] = {};
	makeHdmiEdid(hdmiEdid, 68);   // HDMI VSDB max TMDS clock: 68 x 5 MHz = 340 MHz
	intelxeedid::Result parsed = {};
	CHECK(intelxeedid::parse(hdmiEdid, sizeof hdmiEdid, &parsed) && parsed.maxTmdsClock == 340000,
	      "EDID HDMI VSDB TMDS limit is parsed");
	intelxeedid::Mode mode = {};
	mode.clock = 148500; mode.hdisplay = 1920; mode.hsync_start = 2008; mode.hsync_end = 2052; mode.htotal = 2200;
	mode.vdisplay = 1080; mode.vsync_start = 1084; mode.vsync_end = 1089; mode.vtotal = 1125;
	intelxeedid::Sink sink = {};
	sink.maxDotclk = 1305600; sink.maxTmdsClock = parsed.maxTmdsClock; sink.displayVer = 14;
	CHECK(intelxeedid::modeValid(mode, sink) == intelxeedid::kOk, "parsed 340 MHz TMDS limit allows 148500 kHz mode without DP link caps");
	mode.clock = 228800;
	CHECK(intelxeedid::modeValid(mode, sink) == intelxeedid::kOk, "parsed 340 MHz TMDS limit allows 228800 kHz mode without DP link caps");
	mode.clock = 340001;
	CHECK(intelxeedid::modeValid(mode, sink) == intelxeedid::kClockHigh, "EDID/TMDS validation rejects a mode above the sink limit");
	makeHdmiEdid(hdmiEdid, 44);   // 220 MHz sink limit
	parsed = {};
	CHECK(intelxeedid::parse(hdmiEdid, sizeof hdmiEdid, &parsed) && parsed.maxTmdsClock == 220000,
	      "a lower HDMI VSDB TMDS limit is parsed");
	sink.maxTmdsClock = parsed.maxTmdsClock;
	mode.clock = 228800;
	CHECK(intelxeedid::modeValid(mode, sink) == intelxeedid::kClockHigh,
	      "EDID/TMDS validation rejects 1080p100 above the sink limit");

	FakeGmbus base;
	makeEdid(base.edid);
	Io baseIo = { &base, fakeRead, fakeWrite, fakeDelay };
	len = 0;
	CHECK(readEdid(baseIo, kGmbusPinTc3, out, kEdidBlockSize, &len) == kPartial, "base-only probe reports truncated extensions");
	CHECK(len == kEdidBlockSize && out[126] == 0 && validBaseEdid(out), "base-only read repairs extension count and checksum");

	g.nak = true;
	len = 0;
	CHECK(readEdid(io, kGmbusPinTc3, out, sizeof out, &len) == kNoAck && len == 0, "NAK fails without publishing EDID");
	g.nak = false;
	g.edid[0] = 1;
	setChecksum(g.edid);
	len = 0;
	CHECK(readEdid(io, kGmbusPinTc3, out, sizeof out, &len) == kInvalidEdid && len == 0, "invalid header is rejected");
	g.busy = true;
	g.delayCount = 0;
	CHECK(readEdid(io, kGmbusPinTc3, out, sizeof out, &len) == kBusy && len == 0 && g.delayCount == 500,
	      "busy controller times out after bounded polling");
	CHECK(fails == 0, "test failure count is zero");
	printf("%s\n", fails ? "FAILED" : "GMBUS EDID tests passed");
	return fails ? 1 : 0;
}
