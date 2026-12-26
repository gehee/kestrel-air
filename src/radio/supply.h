// The GT Pro 4W's low-supply cut-off, as stock has it: four readings in a row
// at or under 6 V switch the radio board's supply off, for good. USB alone
// (5 V) cannot feed its amplifier. Ours: never while flying, where a radio
// that browns out is still better than none; and a reading that failed counts
// for nothing.
#ifndef SUPPLY_H
#define SUPPLY_H

#define SUPPLY_LOW_MV    6000
#define SUPPLY_LOW_COUNT 4

// One channel's five ADC reads as one: the mean without the lowest and the
// highest. Stock takes all five, and one of them now and then comes back 0: a
// 12.1 V battery then read 9.7 V, a fifth low, about once in 20 (GT Pro 4W).
#define LSADC_READS 5
static inline int lsadc_middle(const int v[LSADC_READS]) {
    int sum = 0, lo = v[0], hi = v[0];
    for (int i = 0; i < LSADC_READS; i++) {
        sum += v[i];
        if (v[i] < lo) lo = v[i];
        if (v[i] > hi) hi = v[i];
    }
    return (sum - lo - hi) / (LSADC_READS - 2);
}

// Stock's scale from the SoC ADC's millivolts to the supply's.
static inline int supply_mv_from_adc(int adc_mv) { return adc_mv < 0 ? -1 : adc_mv * 10000 / 704 + 500; }

// One reading; 1 once: switch it off now. *low is the count so far.
static inline int supply_cut_step(int mv, int flying, int *low) {
    if (*low >= SUPPLY_LOW_COUNT || mv < 0) return 0;
    if (mv > SUPPLY_LOW_MV || flying) { *low = 0; return 0; }
    return ++*low == SUPPLY_LOW_COUNT;
}

#endif
