// fpvDROID front end, demod()'s half: IQ at the stream's rate in, discriminator output (MHz) out. See video.h.
// fpvDROID: block-wise and branch-free so the compiler vectorises it (the spike's per-sample loop used a whole
// phone core at 40 MS/s). Per chunk of <= kTab samples: DC removal (block mean, smoothed), mix by a
// precomputed rotation table, halfband /2 over the even and the odd places of the mixed samples (arrays of their
// own, which the mixer fills, each with the places before the chunk in front), the channel filter while the sync
// is noisy (channel_filter.h), discriminator.
#include <algorithm>
#include <cmath>
#include <cstring>

#include "carrier_track.h"
#include "channel_filter.h"
#include "discriminator.h"
#include "half_demod.h"
#include "sums.h"
#include "vec.h"
#include "video.h"

namespace kp {

void FrontEnd::set_shift(double s) {
  _shift = s;
  tune(_shift + (_chan ? _chan->centre() : 0.f) * 1e6);
}

// The mixer brings hz to 0.
void FrontEnd::tune(double hz) {
  _tr.resize(kTab);
  _ti.resize(kTab);
  for (int i = 0; i < kTab; i++) {
    const double a = -2 * M_PI * hz / _fs_in * i;
    _tr[i] = static_cast<float>(std::cos(a));
    _ti[i] = static_cast<float>(std::sin(a));
  }
  const double a = -2 * M_PI * hz / _fs_in * kTab;
  _stepN = cf(static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a)));
  _rot = cf(1, 0);
#if defined(__aarch64__)
  if (_half_demod) _half_demod->tune(hz, _fs_in);
#endif
}

// A demod() of n samples begins. The channel filter is as decode() last wanted it: its middle goes to 0 (the mixer), and
// comes back onto the discriminator's output: that much, in MHz, is what this returns.
// The output is sized once, and not emptied first: a vector that comes in this long, as the radio's blocks do (their
// buffers go round, analog_queue.h), is then not filled with zeros ahead of the discriminator's own writes. (Grown
// chunk by chunk from nothing, it would be 16 KiB of zeros a bank.)
float FrontEnd::begin(size_t n, Demodulated &out, const StreamCut &cut) {
  if (_chan && _chan->retune()) tune(_shift + _chan->centre() * 1e6);
  // One output a sample, or at 40 MS/s one for each even place of the halfband's windows among the n (the first of
  // those is sample _phase)
  const size_t made = _decimate ? (n + 1 - static_cast<size_t>(_phase)) / 2 : n;
  out.d.resize(made);
  out.noisy.clear();
  out.holes.clear();
  out.cut = cut;
  out.t_end = 0;
  if (!_chan) return 0;
  const bool wanted = _picture.load(std::memory_order_relaxed).follow_carrier && _chan->in();
  _follow = wanted ? _period.load(std::memory_order_relaxed) : 0;
  if (_follow > 0) {
    out.noisy.assign((made + Demodulated::kMark - 1) / Demodulated::kMark, 0);
    _track->lost(cut.lost, _follow);
  } else {
    _track->stop();
  }
  return _chan->centre();
}

// The discriminator's output, rad a sample, in MHz.
float FrontEnd::to_mhz() const { return static_cast<float>(_fs_out / (2 * M_PI) / 1e6); }

// A chunk of m samples of mean `mean` begins: the DC (the chunks' mean, smoothed across them: the adapter's DC line) is
// moved on to it, and the mixer's turn to where the next chunk starts. Returns the turn this one starts at.
cf FrontEnd::next_chunk(int m, cf mean) {
  _dc += (mean - _dc) * 0.3f;
  const cf rot = _rot;
  _rot = m < kTab ? rot * cf(_tr[m], _ti[m]) : rot * _stepN;  // (after a short chunk: at step^m, not step^kTab)
  _rot /= std::abs(_rot);
  return rot;
}

// The marks of the ny outputs from `at` on, by the one in the middle of each kMark.
void FrontEnd::mark(size_t at, int ny, Demodulated &out) const {
  constexpr size_t kMark = Demodulated::kMark;
  if (_follow <= 0) return;
  const uint8_t *noisy = _track->noisy();
  const size_t end = at + static_cast<size_t>(ny);
  for (size_t m = at / kMark; m < out.noisy.size() && m * kMark + kMark / 2 < end; m++)
    if (const size_t i = m * kMark + kMark / 2; i >= at) out.noisy[m] = noisy[i - at];
}

void FrontEnd::demod(const IqBlock &x, Demodulated &out, const StreamCut &cut) {
  if (!x.half) return demod(x.iq.data(), x.iq.size(), out, cut);
#if defined(__aarch64__)
  const float centre = begin(x.size(), out, cut), k = to_mhz();
  size_t done = 0;  // outputs so far
  for (size_t at = 0, n = x.size(); at < n; at += kTab) {
    const int m = static_cast<int>(std::min<size_t>(n - at, kTab));
    const HalfSamples in = {x.r.data() + at, x.i.data() + at};
    const cf rot = next_chunk(m, HalfDemod::mean(in, m));
    const int ny = _half_demod->run(in, m, _phase, _dc, rot, _tr.data(), _ti.data(), k, centre, _follow,
                                    out.d.data() + done);
    mark(done, ny, out);
    done += static_cast<size_t>(ny);
  }
#endif
}

void FrontEnd::demod(const cf *xs, size_t n, Demodulated &out, const StreamCut &cut) {
  const float centre = begin(n, out, cut), k = to_mhz();
  size_t done = 0;  // outputs so far
  // The channel filter wants room for its history in front of each chunk it is given: in front of the mixed samples,
  // or at 40 MS/s of the decimated ones.
  constexpr int P = ChannelFilter::kHistory;
  constexpr int E = kHb / 2;  // the halfband's history: so many even places before a chunk, and as many odd ones
  // (the arrays' room in front is made from the halfband's length, in the constructor: enough for the channel
  // filter's history while that filter has no more taps than the halfband)
  static_assert(P <= kHb - 1);
  // (a chunk: m samples in, ny outputs at d)
  for (int m, ny; n > 0; mark(done, ny, out), done += static_cast<size_t>(ny), xs += m, n -= m) {
    m = static_cast<int>(std::min<size_t>(n, kTab));
    float *d = out.d.data() + done;
    float sr = 0, si = 0;
    for (int i = 0; i < m; i++) {
      sr += xs[i].real();
      si += xs[i].imag();
    }
    const cf rot = next_chunk(m, cf(sr / m, si / m));
    const float dr = _dc.real(), di = _dc.imag();
    const float pr = rot.real(), pi = rot.imag();
    const float *tr = _tr.data(), *ti = _ti.data();
#if defined(__aarch64__)
    if (_half_demod) {  // (at 40 MS/s in 16-bit floats, from here to the output)
      ny = _half_demod->run(FloatSamples{xs}, m, _phase, _dc, rot, tr, ti, k, centre, _follow, d);
      continue;
    }
#endif
    // mix (and at 40 MS/s halfband /2), then the discriminator
    const float *yr, *yi;  // what the discriminator reads: the mixed samples, or every other one filtered
    float *fr, *fq;        // ... with the channel filter's room in front
    if (!_decimate) {
      fr = _wr.data(), fq = _wi.data();
      float *wr = fr + P, *wi = fq + P;
      for (int i = 0; i < m; i++) {
        const float xr = xs[i].real() - dr, xi = xs[i].imag() - di;
        const float cr = pr * tr[i] - pi * ti[i], ci = pr * ti[i] + pi * tr[i];  // rot * step^i
        wr[i] = xr * cr - xi * ci;
        wi[i] = xr * ci + xi * cr;
      }
      yr = wr, yi = wi;
      ny = m;
    } else {
      // Output j's window starts at the stream's sample j0 + 2 j, counted from kHb - 1 before this chunk. The filter
      // is zero at its odd places but the centre (0.5): the even and the odd places are straight arrays of their
      // own, so that four outputs go at a time (vec.h), each through the same arithmetic as one alone. The mixer
      // writes each sample to its place in them (one array taken apart afterwards would put every sample through
      // the cache once more: a tenth of this function on the LG G7). In front of each array are its E places before
      // the chunk. The odd places are kept at half their size, which is all the filter does with them (its centre
      // tap): they are mixed with a rotation half as long, and half of a float is exact, so each is half of the
      // mixed sample to the last bit.
      // (From kepyur, gilankpam/kepyur 3c9f51d, which also adds the taps that are the same from either end before
      // multiplying: half the multiplies, but other sums.)
      const int j0 = _phase;
      float *er = _er.data(), *ei = _ei.data(), *cr = _cr.data(), *ci = _ci.data();
      const float hr = 0.5f * pr, hi = 0.5f * pi;
      const auto mix = [=](int i, float rr, float ri, float &r, float &q) {  // sample i by (rr, ri) * step^i
        const float xr = xs[i].real() - dr, xi = xs[i].imag() - di;
        const float c = rr * tr[i] - ri * ti[i], s = rr * ti[i] + ri * tr[i];
        r = xr * c - xi * s;
        q = xr * s + xi * c;
      };
      // (a chunk that starts at an odd place: that sample is the last of the odd places in front)
      if (j0) mix(0, hr, hi, cr[E - 1], ci[E - 1]);
      const int pairs = (m - j0) / 2;  // an even place and the odd one after it
      {
        const cf *x = xs + j0;
        const float *ur = tr + j0, *ui = ti + j0;
        float *ar = er + E, *ai = ei + E, *br = cr + E, *bi = ci + E;
        // (g++ first wants a test for overlap of each pair of this loop's seven arrays, eighteen tests where it
        // allows itself ten, and then takes the loop a sample at a time, which cost the desktop tools a tenth of
        // this function: told that none overlap. clang, which builds the phone's and the web's libraries, makes
        // its own tests and is told nothing.)
        // (The mixer is written out here, as in the 20 MS/s loop, not called. As one inline function for all of
        // them, this loop compiled differently with every compiler, and with the sample taken by value clang for
        // x86 no longer made it four wide.)
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC ivdep
#endif
        for (int p = 0; p < pairs; p++) {  // (mix, for two samples)
          const float xr = x[2 * p].real() - dr, xi = x[2 * p].imag() - di;
          const float c = pr * ur[2 * p] - pi * ui[2 * p], s = pr * ui[2 * p] + pi * ur[2 * p];
          ar[p] = xr * c - xi * s;
          ai[p] = xr * s + xi * c;
          const float zr = x[2 * p + 1].real() - dr, zi = x[2 * p + 1].imag() - di;
          const float c1 = hr * ur[2 * p + 1] - hi * ui[2 * p + 1], s1 = hr * ui[2 * p + 1] + hi * ur[2 * p + 1];
          br[p] = zr * c1 - zi * s1;
          bi[p] = zr * s1 + zi * c1;
        }
      }
      if ((m - j0) & 1) mix(m - 1, pr, pi, er[E + pairs], ei[E + pairs]);  // (a last even place without its odd one)
      ny = (m - j0 + 1) / 2;  // even places in this chunk: windows that end inside it
      fr = _yr.data(), fq = _yi.data();
      // (the taps as locals: read from _h in the loop they are loaded again after every store, which for all the
      // compiler knows may have changed them: twelve loads more for every four outputs on arm64)
      v4f hv[kHb / 2 + 1];
      for (int t = 0; t <= kHb / 2; t++) hv[t] = all4(_h[2 * t]);
      // kHbGroups groups of four outputs a pass, I and then Q. A group's windows are those of the group before it
      // four places on, so most of what it reads another group of the pass reads too, and is loaded once: 28
      // loads for 16 outputs where group by group it is 52. A phone's core does about one 128-bit load or
      // multiply-add a cycle (LG G7), so group by group the loads are half of this loop: 50 cycles for four outputs
      // of I and Q, 36 this way. (Past ny the last pass works on what the arrays held, and its outputs there are
      // not used.)
      const auto half = [&hv](const float *e, const float *c, float *f) {  // (c: the odd places, the centres)
        KP_SUMS_AS_WRITTEN
        v4f a[kHbGroups];
        for (int g = 0; g < kHbGroups; g++) a[g] = load4(c + 4 * g);
        for (int t = 0; t <= kHb / 2; t++)
          for (int g = 0; g < kHbGroups; g++) a[g] += hv[t] * load4(e + 4 * g + t);
        for (int g = 0; g < kHbGroups; g++) store4(f + 4 * g, a[g]);
      };
      for (int j = 0; j < ny; j += 4 * kHbGroups) {
        half(er + j, cr + j + kHb / 4, fr + P + j);
        half(ei + j, ci + j + kHb / 4, fq + P + j);
      }
      yr = fr + P, yi = fq + P;
      _phase = j0 + 2 * ny - m;  // where the next window starts, relative to the next chunk
      // each array's last E places go in front for the next chunk (of the odd ones the last is then one past those
      // written when that chunk starts at an odd place: its first sample goes there)
      for (float *v : {er, ei, cr, ci}) std::memmove(v, v + ny, E * sizeof(float));
    }
    if (ny == 0) continue;
    // ... or with the channel filter what that makes of them
    if (_chan) {
      _chan->look(fr + P, fq + P, ny);  // (now and then, the spectrum: where the carrier goes)
      const ChannelFilter::Stream f = _chan->run(fr, fq, ny);
      const float *r = _past_r.take(f.r, ny), *q = _past_q.take(f.q, ny);
      if (_follow > 0) {  // (the carrier followed: from here to the output. The filter is half its length late.)
        constexpr int kThen = P - ChannelFilter::kHistory / 2;
        _track->demod(r, q, fr + kThen, fq + kThen, ny, _follow, _chan->taps(), centre, d);
        continue;
      }
      // (not followed, the stream is only as late as if it were)
      yr = r - CarrierTrack::kDelay, yi = q - CarrierTrack::kDelay;
      _prev = cf(yr[-1], yi[-1]);
    }
    discriminate(yr, yi, ny, _prev.real(), _prev.imag(), k, d);
    _prev = cf(yr[ny - 1], yi[ny - 1]);
    if (centre != 0)
      for (int j = 0; j < ny; j++) d[j] += centre;
  }
}

}  // namespace kp
