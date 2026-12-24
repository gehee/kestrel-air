// SPDX-License-Identifier: GPL-3.0-only
// Lite+ microphone audio: AI PCM capture -> software G.726LE 24 kbit/s
// encode -> stock fmt 3 packets on ground port 2 (com-msg type 6):
//   [0]=6 [1]=0x10 [2]=3 [3]=seq&0x3f [4..7]=pts_ms LE [8..199]=192 B
// 512 samples (64 ms) per packet, ~15.6 packets/s. This is what the stock
// Lite+ sends on the wire (1090/1090 packets fmt 3 in a stock capture);
// fmt 2 (AAC) exists in stock code but was never observed on the wire, so
// it is not sent here. Gated by ground cmd 0x2b, default off (audio.h).
//
// The shipped libss_mpi.so has no ss_mpi_ai_* symbols, so capture talks to
// the kernel directly: the ioctl numbers, struct layouts and call order
// below (including the aio_attr and acodec values, and the two read-and-
// discard calls SYS_GET_KERNEL_CFG / AI_GET_POOL_USER_CNT) mirror the stock
// air app ar_ldyhs_sky, reverse-engineered from it and verified on a Lite+
// (standalone capture 2026-12-15: intelligible 8 kHz PCM; then end to end
// into a ground DVR recording). No new driver work: the stock loader has
// already insmod'ed ot_aio/ai/ao/aenc/adec/acodec before kestrel-air
// starts, so /dev/ai, /dev/acodec, /dev/ab and /dev/sys exist at boot.
// The encoder is integer-only (g726_enc.h), so it adds no float-ABI need;
// the unit's binary must stay softfp (see README, How to Build).
#include "audio/audio.h"
#include "ground/ground.h"
#include "unit/model.h"
#include "common/clock.h"

#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#ifdef KA_PLATFORM_AR9311
void audio_set_enabled(int chn, int en) { (void)chn; (void)en; }
#else
#include "audio/g726_enc.h"

#define SYS_AUDIO_INIT     0x5924u
#define SYS_AUDIO_EXIT     0x5925u
#define SYS_GET_KERNEL_CFG 0x8008590eu
#define AB_INIT_POOL       0x7307u
#define AB_EXIT_POOL       0x7308u
#define AB_GET_POOL_INFO   0xc0287309u
#define AI_BIND_CHN        0x40045a00u
#define AI_SET_DEV_ATTR    0x40285a01u
#define AI_ENABLE_DEV      0x5a03u
#define AI_DISABLE_DEV     0x5a04u
#define AI_GET_POOL_ID     0x80045a05u
#define AI_GET_POOL_USER_CNT 0x80045a24u
#define AI_ENABLE_CHN      0x5a0cu
#define AI_DISABLE_CHN     0x5a0du
#define AI_GET_FRAME       0xc0785a08u
#define AI_RELEASE_FRAME   0x40705a09u
#define ACODEC_RESET       0x4100u
#define ACODEC_SET_FS      0xc0044101u
#define ACODEC_SET_MIXER   0xc0044102u
#define ACODEC_SET_IN_VOL  0xc0044103u

struct aio_attr {
    uint32_t sample_rate, bit_width, work_mode, sound_mode, expand_flag;
    uint32_t frame_num, point_num_per_frame, chn_cnt, clk_sel, i2s_type;
};
struct audio_frame {
    uint32_t bit_width, sound_mode;
    void *virt_addr[2];
    uint32_t phys_addr[2];
    uint64_t pts;
    uint32_t seq, len, pool_id[2];
};
struct ai_get_frame {
    struct audio_frame frm;
    uint8_t aec[0x40];
    int32_t milli_sec;
    uint32_t pad;
};
struct ai_release_frame {
    struct audio_frame frm;
    uint8_t aec[0x40];
};
_Static_assert(sizeof(struct aio_attr) == 0x28, "aio_attr");
_Static_assert(sizeof(struct audio_frame) == 0x30, "audio_frame");
_Static_assert(sizeof(struct ai_get_frame) == 0x78, "ai_get_frame");

static volatile int want_on;
static pthread_t thread;
static int thread_running;
static pthread_mutex_t mtx = PTHREAD_MUTEX_INITIALIZER;

static void *mmz_mmap(uint32_t phys, uint32_t size, uint32_t *map_len)
{
    static int fd = -1;
    if (fd < 0) fd = open("/dev/mmz_userdev", 0x101002);
    if (fd < 0) return NULL;
    uint32_t off = phys & 0xfff, len = (size + off + 0xfff) & ~0xfffu;
    void *base = mmap(NULL, len, PROT_READ | PROT_WRITE, MAP_SHARED, fd, phys & ~0xfffu);
    if (base == MAP_FAILED) return NULL;
    *map_len = len;
    return (uint8_t *)base + off;
}

// One enable session: init AI like stock, capture/encode/send until
// disabled, then tear down in stock order. Returns on disable or error.
static void audio_session(void)
{
    int sysfd = open("/dev/sys", O_RDWR);
    int abfd = open("/dev/ab", O_RDWR);
    int aifd = open("/dev/ai", O_RDWR);
    if (sysfd < 0 || abfd < 0 || aifd < 0) {
        printf("audio: open sys/ab/ai failed errno=%d\n", errno);
        goto out_close;
    }
    ioctl(abfd, AB_INIT_POOL, NULL);
    ioctl(sysfd, SYS_AUDIO_INIT, NULL);
    uint32_t kcfg[2] = {0, 0};
    ioctl(sysfd, SYS_GET_KERNEL_CFG, kcfg);
    int gchn = 0;
    ioctl(aifd, AI_BIND_CHN, &gchn);
    struct aio_attr attr = {8000, 1, 0, 0, 0, 5, 1024, 1, 1, 0};
    if (ioctl(aifd, AI_SET_DEV_ATTR, &attr)) {
        printf("audio: set_dev_attr failed errno=%d\n", errno);
        goto out_exit;
    }
    ioctl(aifd, AI_ENABLE_DEV, NULL);
    int pool_id = -1;
    ioctl(aifd, AI_GET_POOL_ID, &pool_id);
    uint32_t pinfo[10] = {0};
    pinfo[0] = (uint32_t)pool_id;
    ioctl(abfd, AB_GET_POOL_INFO, pinfo);
    uint32_t pool_size = pinfo[6], pool_phys = pinfo[8], map_len = 0;
    void *pool_virt = mmz_mmap(pool_phys, pool_size, &map_len);
    if (!pool_virt) {
        printf("audio: pool mmap failed phys=0x%x size=%u\n", pool_phys, pool_size);
        goto out_disable;
    }
    int acfd = open("/dev/acodec", O_RDWR);
    if (acfd >= 0) {
        int v;
        ioctl(acfd, ACODEC_RESET, NULL);
        v = 1;  ioctl(acfd, ACODEC_SET_FS, &v);
        v = 2;  ioctl(acfd, ACODEC_SET_MIXER, &v);
        v = 30; ioctl(acfd, ACODEC_SET_IN_VOL, &v);
        close(acfd);
    }
    // Stock init disables AI, the enable path re-enables + enable_chn.
    ioctl(aifd, AI_DISABLE_DEV, NULL);
    ioctl(aifd, AI_ENABLE_DEV, NULL);
    ioctl(aifd, AI_ENABLE_CHN, NULL);
    printf("audio: capture on (pool phys=0x%x size=%u)\n", pool_phys, pool_size);

    {
        g726_enc_t enc;
        g726_enc_reset(&enc);
        int16_t pcm[512];
        int have = 0;
        uint8_t seq = 0;
        uint64_t pkts = 0, samples_sent = 0;
        uint32_t pts0_ms = mono_ms32();
        while (want_on) {
            struct ai_get_frame g;
            memset(&g, 0, sizeof(g));
            g.milli_sec = 200;
            int r = ioctl(aifd, AI_GET_FRAME, &g);
            if (r != 0) {
                if (r == (int)0xa0158016 || errno == ETIMEDOUT || errno == EAGAIN)
                    continue;
                printf("audio: get_frame -> %d errno=%d, stopping\n", r, errno);
                break;
            }
            struct audio_frame *f = &g.frm;
            uint32_t len = f->len;
            if (f->phys_addr[0] >= pool_phys &&
                f->phys_addr[0] + len <= pool_phys + pool_size && len <= 65536) {
                const int16_t *src = (const int16_t *)((uint8_t *)pool_virt +
                                                       (f->phys_addr[0] - pool_phys));
                uint32_t nsamp = len / 2;
                for (uint32_t i = 0; i < nsamp; i++) {
                    pcm[have++] = src[i];
                    if (have == 512) {
                        uint8_t pkt[8 + 192];
                        pkt[0] = 6; pkt[1] = 0x10; pkt[2] = 3;
                        pkt[3] = seq++ & 0x3f;
                        uint32_t pts_ms = pts0_ms + (uint32_t)(samples_sent / 8);
                        memcpy(pkt + 4, &pts_ms, 4);
                        g726_encode_512(&enc, pcm, pkt + 8);
                        ground_send(pkt, sizeof(pkt));
                        samples_sent += 512;
                        if (++pkts == 1 || pkts % 200 == 0)
                            printf("audio: sent %llu fmt3 packets\n",
                                   (unsigned long long)pkts);
                        have = 0;
                    }
                }
            }
            struct ai_release_frame rel;
            memset(&rel, 0, sizeof(rel));
            rel.frm = *f;
            ioctl(aifd, AI_RELEASE_FRAME, &rel);
        }
        printf("audio: capture off (%llu packets)\n", (unsigned long long)pkts);
    }

    ioctl(aifd, AI_DISABLE_CHN, NULL);
    uint32_t user_cnt = 0;
    ioctl(aifd, AI_GET_POOL_USER_CNT, &user_cnt);
    ioctl(aifd, AI_DISABLE_DEV, NULL);
    munmap((uint8_t *)pool_virt - (pool_phys & 0xfff), map_len);
    goto out_exit;
out_disable:
    ioctl(aifd, AI_DISABLE_DEV, NULL);
out_exit:
    ioctl(abfd, AB_EXIT_POOL, NULL);
    ioctl(sysfd, SYS_AUDIO_EXIT, NULL);
out_close:
    if (aifd >= 0) close(aifd);
    if (abfd >= 0) close(abfd);
    if (sysfd >= 0) close(sysfd);
}

static void *audio_thread(void *arg)
{
    (void)arg;
    while (want_on) {
        audio_session();
        if (want_on) sleep(1);   // error path: retry while still wanted
    }
    pthread_mutex_lock(&mtx);
    thread_running = 0;
    pthread_mutex_unlock(&mtx);
    return NULL;
}

void audio_set_enabled(int chn, int en)
{
    printf("ground: audio chn %d on %d\n", chn, en);
    if (!model_lite_plus()) return;   // Lite has an IMU, no microphone
    pthread_mutex_lock(&mtx);
    want_on = en != 0;
    if (want_on && !thread_running) {
        thread_running = 1;
        pthread_create(&thread, NULL, audio_thread, NULL);
        pthread_detach(thread);
    }
    pthread_mutex_unlock(&mtx);
}
#endif
