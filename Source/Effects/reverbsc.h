/*
Copyright (c) 2023 Electrosmith, Corp, Sean Costello, Istvan Varga, Paul Batchelor

Use of this source code is governed by the LGPL V2.1
license that can be found in the LICENSE file or at
https://opensource.org/license/lgpl-2-1/
*/

#pragma once
#ifndef DSYSP_REVERBSC_H
#define DSYSP_REVERBSC_H

// versio-dejavu local patch: bumped from 98936 to 262144 (2^18) as
// rate-independent defensive headroom against a real ordering bug in
// ReverbSc::Init(). The library sums DelayLineMaxSamples (= int(t*sr+16))
// across 8 delay lines into n_bytes and assigns
// delay_lines_[i].buf = aux_ + n_bytes BEFORE its bound check
// `if (n_bytes > DSY_REVERBSC_MAX_SIZE) return 1` fires, so when the
// total overruns the fixed aux_[] array the early-return error code
// doesn't prevent corruption -- subsequent Process() writes through the
// over-budget pointers land past the end of aux_[] and trample whatever
// sits adjacent in memory. The stock 98936 fits at 48 kHz with the stock
// delay parameters, but the ordering bug is rate-independent: any future
// delay-line lengthening or sample-rate change surfaces the same overflow.
// 262144 (~1 MB, power-of-two aligned) is generous defensive headroom.
// (Bug was first hit during a versio-dejavu 96 kHz experiment that was
// later abandoned at the 48 kHz baseline; the patch is retained because
// the bug it guards against is real at any rate.) If DaisySP is ever
// re-vendored, restore this bump intentionally.
#define DSY_REVERBSC_MAX_SIZE 262144

namespace daisysp
{
/**Delay line for internal reverb use
*/
typedef struct
{
    int    write_pos;         /**< write position */
    int    buffer_size;       /**< buffer size */
    int    read_pos;          /**< read position */
    int    read_pos_frac;     /**< fractional component of read pos */
    int    read_pos_frac_inc; /**< increment for fractional */
    int    dummy;             /**<  dummy var */
    int    seed_val;          /**< randseed */
    int    rand_line_cnt;     /**< number of random lines */
    float  filter_state;      /**< state of filter */
    float *buf;               /**< buffer ptr */
} ReverbScDl;

/** Stereo Reverb */
class ReverbSc
{
  public:
    ReverbSc() {}
    ~ReverbSc() {}
    /** Initializes the reverb module, and sets the sample_rate at which the Process function will be called.
        Returns 0 if all good, or 1 if it runs out of delay times exceed maximum allowed.
    */
    int Init(float sample_rate);

    /** Process the input through the reverb, and updates values of out1, and out2 with the new processed signal.
    */
    int Process(const float &in1, const float &in2, float *out1, float *out2);

    /** controls the reverb time. reverb tail becomes infinite when set to 1.0
        \param fb - sets reverb time. range: 0.0 to 1.0
    */
    inline void SetFeedback(const float &fb) { feedback_ = fb; }
    /** controls the internal dampening filter's cutoff frequency.
        \param freq - low pass frequency. range: 0.0 to sample_rate / 2
    */
    inline void SetLpFreq(const float &freq) { lpfreq_ = freq; }

  private:
    void       NextRandomLineseg(ReverbScDl *lp, int n);
    int        InitDelayLine(ReverbScDl *lp, int n);
    float      feedback_, lpfreq_;
    float      i_sample_rate_, i_pitch_mod_, i_skip_init_;
    float      sample_rate_;
    float      damp_fact_;
    float      prv_lpfreq_;
    int        init_done_;
    ReverbScDl delay_lines_[8];
    float      aux_[DSY_REVERBSC_MAX_SIZE];
};


} // namespace daisysp
#endif
