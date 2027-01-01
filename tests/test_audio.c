// The G.726LE encoder's framing: 512 samples (64 ms at 8 kHz) pack
// LSB-first into the 192 bytes of a stock fmt 3 packet, and a reset
// encoder is deterministic. The byte vector pins the packing order
// (MSB-first is the other G.726 variant and would differ).
#include "check.h"

#include <stdint.h>
#include <string.h>

#include "audio/g726_enc.h"

void test_audio(void) {
    int16_t pcm[512];
    for (int i = 0; i < 512; i++) pcm[i] = (int16_t)(((i * 37) % 2000 - 1000) * 8);

    static const uint8_t want[16] = {
        0x24, 0x49, 0x92, 0x24, 0xc9, 0xda, 0xb6, 0x6d,
        0x18, 0x00, 0x10, 0x49, 0x92, 0x24, 0x49, 0x92,
    };
    g726_enc_t enc;
    uint8_t out[192], again[192];
    g726_enc_reset(&enc);
    CHECK(g726_encode_512(&enc, pcm, out) == 192);
    CHECK(memcmp(out, want, sizeof(want)) == 0);

    // A fresh session resets the state: same input, same bytes.
    g726_enc_reset(&enc);
    CHECK(g726_encode_512(&enc, pcm, again) == 192);
    CHECK(memcmp(out, again, sizeof(out)) == 0);

    // Silence encodes to zero codes.
    memset(pcm, 0, sizeof(pcm));
    g726_enc_reset(&enc);
    CHECK(g726_encode_512(&enc, pcm, out) == 192);
    for (unsigned i = 0; i < sizeof(out); i++) CHECK(out[i] == 0);
}
