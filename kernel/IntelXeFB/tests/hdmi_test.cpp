// SPDX-License-Identifier: MIT
// c++ -std=c++17 -Wall -Wextra -I.. -o hdmi_test hdmi_test.cpp ../IntelXeHdmi.cpp && ./hdmi_test
#include <stdio.h>
#include <string.h>
#include "IntelXeHdmi.h"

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
