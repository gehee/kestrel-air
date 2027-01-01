// SPDX-License-Identifier: GPL-3.0-only
// G.726 24 kbit/s encoder (3 bits/sample, 8 kHz mono), LSB-first packing
// (the AV_CODEC_ID_ADPCM_G726LE convention; MSB-first packing is the other
// G.726 variant and decodes as noise against stock). This is stock's
// fmt 3 audio: the stock ground inits its decoder at 8000 Hz / 24000 bit/s.
// State update mirrors that decoder exactly (ITU-T G.726 4.2); encoding
// picks the code whose reconstructed difference is closest to
// (pcm14 - signal estimate), then advances the shared state via the
// decoder update, so encoder/decoder states track. Reset per session
// (g726_enc_reset). Integer arithmetic only, no floating point, so it is
// safe in the unit's softfp binary. Host-checked: encode -> stock-format
// decode of a test signal at 31.4 dB SNR; tests/test_audio.c pins the
// packing and the 512-sample -> 192-byte framing.
#pragma once
#include <stdint.h>
#include <stddef.h>
typedef struct { uint32_t yu_,yl_,dms_,dml_,ap_,a1_,a2_,b_[6],pk1_,pk2_,dq_[6],sr1_,sr2_,td_; } g726_enc_t;
static inline void g726_enc_reset(g726_enc_t*s){ s->yu_=544;s->yl_=34816;s->dms_=s->dml_=s->ap_=0;s->a1_=s->a2_=0;
 for(int i=0;i<6;i++){s->b_[i]=0;s->dq_[i]=32;} s->pk1_=s->pk2_=0;s->sr1_=s->sr2_=32;s->td_=0; }
static uint32_t exp_of(uint32_t mag) {          // the Recommendation's EXP:
    uint32_t e = mag ? 1 : 0;                   // 14 for 8192..16383, 1 for 1,
    while (mag >>= 1) e++;                      // 0 for 0 (floor(log2)+1)
    return e;
}
// FLOAT: signed magnitude (sign, mag) -> 11-bit float (sign, 4e, 6m).
static uint32_t float11(uint32_t sign, uint32_t mag) {
    const uint32_t exp = exp_of(mag);
    const uint32_t mant = mag == 0 ? (1u << 5) : ((mag << 6) >> exp) & 63u;
    return (sign << 10) + (exp << 6) + mant;
}
// FMULT: predictor coefficient (16-bit TC, Q14) times a float11 sample.
static uint32_t fmult(uint32_t an, uint32_t srn) {
    const uint32_t ans = an >> 15;
    const uint32_t anmag = ans == 0 ? (an >> 2) : ((16384u - (an >> 2)) & 8191u);
    const uint32_t anexp = exp_of(anmag);
    const uint32_t anmant = anmag == 0 ? (1u << 5) : ((anmag << 6) >> anexp) & 63u;
    const uint32_t srns = srn >> 10, srnexp = (srn >> 6) & 15u, srnmant = srn & 63u;
    const uint32_t ws = srns ^ ans;
    const uint32_t wexp = srnexp + anexp;
    const uint32_t wmant = ((srnmant * anmant) + 48) >> 4;
    const uint32_t wmag = wexp <= 26 ? ((wmant << 7) >> (26 - wexp))
                                     : (((wmant << 7) << (wexp - 26)) & 32767u);
    return ws == 0 ? wmag : ((65536u - wmag) & 65535u);
}

static int16_t g726_step(g726_enc_t*s, unsigned code, int32_t*se_out, int32_t*y_out) {
    
    const uint32_t i = code & 7u;
    if (se_out) *se_out = 0;
    if (y_out) *y_out = 0;
    // Adaptation speed limit (LIMA) and scale factor mix (MIX).
    const uint32_t al = s->ap_ >= 256 ? 64u : (s->ap_ >> 2);
    uint32_t y;
    {
        const uint32_t dif = (s->yu_ + 16384u - (s->yl_ >> 6)) & 16383u;
        const uint32_t difs = dif >> 13;
        const uint32_t difm = difs == 0 ? dif : ((16384u - dif) & 8191u);
        const uint32_t prodm = (difm * al) >> 6;
        const uint32_t prod = difs == 0 ? prodm : ((16384u - prodm) & 16383u);
        y = ((s->yl_ >> 6) + prod) & 8191u;
    }
    // Signal estimate (ACCUM): sixth-order part SEZ, whole SE.
    const uint32_t wa1 = fmult(s->a1_, s->sr1_);
    const uint32_t wa2 = fmult(s->a2_, s->sr2_);
    uint32_t sezi = 0;
    for (int n = 0; n < 6; n++) sezi = (sezi + fmult(s->b_[n], s->dq_[n])) & 65535u;
    const uint32_t sei = (((sezi + wa2) & 65535u) + wa1) & 65535u;
    const int32_t sez = (int32_t)(int16_t)sezi >> 1;
    const int32_t se = (int32_t)(int16_t)sei >> 1;
    if (se_out) *se_out = se;
    if (y_out) *y_out = (int32_t)y;
    // Inverse adaptive quantizer (RECONST + ADDA + ANTILOG), 24 kbit/s.
    static const uint16_t kDqln[8] = {2048, 135, 273, 373, 373, 273, 135, 2048};
    const uint32_t dqs = i >> 2;
    const uint32_t dql = (kDqln[i] + (y >> 2)) & 4095u;
    uint32_t dqmag = 0;
    if ((dql >> 11) == 0) {
        const uint32_t dex = (dql >> 7) & 15u, dmn = dql & 127u;
        dqmag = (((128u + dmn) << 7) >> (14 - dex));
    }
    const int32_t dq = dqs ? -(int32_t)dqmag : (int32_t)dqmag;
    // Reconstructed signal (ADDB) and its sign against SEZ (ADDC).
    const uint32_t sr = (uint32_t)(dq + se) & 65535u;
    const uint32_t dqsez = (uint32_t)(dq + sez) & 65535u;
    const uint32_t pk0 = dqsez >> 15;
    const uint32_t sigpk = dqsez == 0 ? 1u : 0u;
    // Second-order predictor update (UPA1, UPA2, LIMC, LIMD).
    uint32_t a1t, a2t;
    {
        const uint32_t pks = pk0 ^ s->pk1_;
        const uint32_t uga1 = sigpk ? 0u : (pks == 0 ? 192u : 65344u);
        const uint32_t a1s = s->a1_ >> 15;
        const uint32_t ula1 = a1s == 0 ? ((65536u - (s->a1_ >> 8)) & 65535u)
                                       : ((65536u - ((s->a1_ >> 8) + 65280u)) & 65535u);
        a1t = (s->a1_ + ((uga1 + ula1) & 65535u)) & 65535u;
    }
    {
        const uint32_t pks1 = pk0 ^ s->pk1_, pks2 = pk0 ^ s->pk2_;
        const uint32_t uga2a = pks2 == 0 ? 16384u : 114688u;
        uint32_t fa1;
        if ((s->a1_ >> 15) == 0) fa1 = (s->a1_ <= 8191 ? s->a1_ : 8191u) << 2;
        else fa1 = s->a1_ >= 57345 ? ((s->a1_ << 2) & 131071u) : (24577u << 2);
        const uint32_t fa = pks1 == 1 ? fa1 : ((131072u - fa1) & 131071u);
        const uint32_t uga2b = (uga2a + fa) & 131071u;
        const uint32_t uga2s = uga2b >> 16;
        const uint32_t uga2 = sigpk ? 0u
                                    : (uga2s == 0 ? (uga2b >> 7) : ((uga2b >> 7) + 64512u));
        const uint32_t a2s = s->a2_ >> 15;
        const uint32_t ula2 = a2s == 0 ? ((65536u - (s->a2_ >> 7)) & 65535u)
                                       : ((65536u - ((s->a2_ >> 7) + 65024u)) & 65535u);
        a2t = (s->a2_ + ((uga2 + ula2) & 65535u)) & 65535u;
    }
    uint32_t a2p, a1p;
    if (a2t >= 32768u && a2t <= 53248u) a2p = 53248u;        // LIMC: -0.75
    else if (a2t >= 12288u && a2t <= 32767u) a2p = 12288u;   //       +0.75
    else a2p = a2t;
    {
        const uint32_t a1ul = (15360u + 65536u - a2p) & 65535u;
        const uint32_t a1ll = (a2p + 65536u - 15360u) & 65535u;
        if (a1t >= 32768u && a1t <= a1ll) a1p = a1ll;        // LIMD
        else if (a1ul <= a1t && a1t <= 32767u) a1p = a1ul;
        else a1p = a1t;
    }
    // Sixth-order predictor update (XOR + UPB, leak 1/256 below 40k).
    uint32_t bp[6];
    for (int n = 0; n < 6; n++) {
        const uint32_t un = dqs ^ (s->dq_[n] >> 10);
        const uint32_t ugb = dqmag == 0 ? 0u : (un == 0 ? 128u : 65408u);
        const uint32_t bns = s->b_[n] >> 15;
        const uint32_t ulb = bns == 0 ? ((65536u - (s->b_[n] >> 8)) & 65535u)
                                      : ((65536u - ((s->b_[n] >> 8) + 65280u)) & 65535u);
        bp[n] = (s->b_[n] + ((ugb + ulb) & 65535u)) & 65535u;
    }
    // Tone and transition detector (TONE, TRANS).
    const uint32_t tdp = (a2p >= 32768u && a2p < 53760u) ? 1u : 0u;
    uint32_t tr;
    {
        const uint32_t ylint = s->yl_ >> 15, ylfrac = (s->yl_ >> 10) & 31u;
        const uint32_t thr1 = (32u + ylfrac) << ylint;
        const uint32_t thr2 = ylint > 8 ? (31u << 9) : thr1;   // 15-bit SM DQ
        const uint32_t dqthr = (thr2 + (thr2 >> 1)) >> 1;
        tr = (dqmag > dqthr && s->td_ == 1) ? 1u : 0u;
    }
    // Adaptation speed control (FUNCTF, FILTA, FILTB, SUBTC, FILTC).
    static const uint8_t kFi[8] = {0, 1, 2, 7, 7, 2, 1, 0};
    const uint32_t fi = kFi[i];
    uint32_t dmsp, dmlp, app;
    {
        const uint32_t dif = ((fi << 9) + 8192u - s->dms_) & 8191u;
        const uint32_t difsx = (dif >> 12) == 0 ? (dif >> 5) : ((dif >> 5) + 3840u);
        dmsp = (difsx + s->dms_) & 4095u;
    }
    {
        const uint32_t dif = ((fi << 11) + 32768u - s->dml_) & 32767u;
        const uint32_t difsx = (dif >> 14) == 0 ? (dif >> 7) : ((dif >> 7) + 16128u);
        dmlp = (difsx + s->dml_) & 16383u;
    }
    {
        const uint32_t dif = ((dmsp << 2) + 32768u - dmlp) & 32767u;
        const uint32_t difm = (dif >> 14) == 0 ? dif : ((32768u - dif) & 16383u);
        const uint32_t ax = (y >= 1536u && difm < (dmlp >> 3) && tdp == 0) ? 0u : 1u;
        const uint32_t fdif = ((ax << 9) + 2048u - s->ap_) & 2047u;
        const uint32_t difsx = (fdif >> 10) == 0 ? (fdif >> 4) : ((fdif >> 4) + 896u);
        app = (difsx + s->ap_) & 1023u;
    }
    // Quantizer scale factor adaptation (FUNCTW, FILTD, LIMB, FILTE).
    static const int16_t kWi[8] = {-4, 30, 137, 582, 582, 137, 30, -4};
    const uint32_t wi = (uint32_t)(kWi[i] & 4095);
    uint32_t yup, ylp;
    {
        const uint32_t dif = ((wi << 5) + 131072u - y) & 131071u;
        const uint32_t difsx = (dif >> 16) == 0 ? (dif >> 5) : ((dif >> 5) + 4096u);
        const uint32_t yut = (y + difsx) & 8191u;
        const uint32_t geul = ((yut + 11264u) & 16383u) >> 13;
        const uint32_t gell = ((yut + 15840u) & 16383u) >> 13;
        yup = gell == 1 ? 544u : (geul == 0 ? 5120u : yut);   // LIMB 1.06..10.00
    }
    {
        const uint32_t dif = (yup + ((1048576u - s->yl_) >> 6)) & 16383u;
        const uint32_t difsx = (dif >> 13) == 0 ? dif : (dif + 507904u);
        ylp = (s->yl_ + difsx) & 524287u;
    }
    // Delays, with the transition trigger (TRIGB / TRIGA) applied.
    s->yu_ = yup;
    s->yl_ = ylp;
    s->dms_ = dmsp;
    s->dml_ = dmlp;
    s->ap_ = tr ? 256u : app;
    s->a1_ = tr ? 0u : a1p;
    s->a2_ = tr ? 0u : a2p;
    for (int n = 0; n < 6; n++) s->b_[n] = tr ? 0u : bp[n];
    s->td_ = tr ? 0u : tdp;
    s->pk2_ = s->pk1_;
    s->pk1_ = pk0;
    for (int n = 5; n > 0; n--) s->dq_[n] = s->dq_[n - 1];
    s->dq_[0] = float11(dqs, dqmag);                              // FLOATA
    s->sr2_ = s->sr1_;
    {
        const uint32_t srs = sr >> 15;
        const uint32_t mag = srs == 0 ? sr : ((65536u - sr) & 32767u);
        s->sr1_ = float11(srs, mag);                              // FLOATB
    }
    int32_t pcm = (int32_t)(int16_t)sr << 2;
    if (pcm > 32767) pcm = 32767;
    if (pcm < -32768) pcm = -32768;
    return (int16_t)pcm;

}
static unsigned g726_encode_sample(g726_enc_t*s, int16_t pcm) {
    // Peek se/y without advancing: run step on a copy with code 0.
    g726_enc_t tmp=*s; int32_t se=0,y=0; g726_step(&tmp,0,&se,&y);
    static const uint16_t kDqln[8]={2048,135,273,373,373,273,135,2048};
    int32_t d=((int32_t)pcm>>2)-se; unsigned best=0; int32_t besterr=1<<30;
    for(unsigned i=0;i<8;i++){ uint32_t dql=(kDqln[i]+((uint32_t)y>>2))&4095u; uint32_t mag=0;
        if((dql>>11)==0){uint32_t dex=(dql>>7)&15u,dmn=dql&127u; mag=(((128u+dmn)<<7)>>(14-dex));}
        int32_t dq=(i>>2)?-(int32_t)mag:(int32_t)mag; int32_t err=d-dq; if(err<0)err=-err;
        if(err<besterr){besterr=err;best=i;} }
    g726_step(s,best,NULL,NULL); return best;
}
// 512 samples -> 192 bytes LSB-first. Returns bytes written.
static size_t g726_encode_512(g726_enc_t*s,const int16_t*pcm,uint8_t*out){
    unsigned acc=0; int bits=0; size_t n=0;
    for(int i=0;i<512;i++){ acc|=g726_encode_sample(s,pcm[i])<<bits; bits+=3;
        while(bits>=8){ out[n++]=(uint8_t)acc; acc>>=8; bits-=8; } }
    return n;
}
