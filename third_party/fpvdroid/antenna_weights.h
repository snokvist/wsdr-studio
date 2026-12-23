// fpvDROID radio: what each antenna's samples are multiplied by before the two are added (combine.h, combining), where
// part of the two antennas' noise is one and the same noise.
//
// It is on an RTL8812BU: the USB 3 link radiates into both receive paths (its clock's sweep is in the noise of both, with
// no antenna fitted too). MEASURED on an LG G7 on the bench and in flight, and on a Pixel 8 Pro: the paths' noise is 0.15
// to 0.97 coherent by how the phone and the adapter lie, at a phase that stays put (0.06 rad from one bank to the next
// through a flight), and the one path's noise is up to 5 dB over the other's. Weights that take the two for unrelated add
// the shared part up as they do the signal; and on a weak signal the phase between the paths, read off their whole
// correlation, is that noise's and not the signal's. The sum was then up to 3 dB worse than antenna B alone.
//
// So the weights here are the ones with the most signal for the noise that comes out with it, by what is measured:
//  - The noise, where there is nothing else: groups of a spectrum's bins well clear of the carrier, on both sides of it,
//    over ~25 ms. In the carrier's own band it is what a straight line through the groups gives.
//  - The signal, from how the two paths lie in the carrier's band: of all pairs of weights the one through which that
//    band has the most power over the noise (the principal eigenvector of the band's covariance against the noise's).
//    That takes no estimate of the signal's own power, so there is no signal too weak to go by. An antenna that has
//    faded away is not left out: its noise is still the other's in part, and that part is taken off the other.
//  - On a strong signal the shared part counts for less and less. The noise no longer shows there, and what does is a
//    reflection, which the pair with the least noise may favour over the direct ray.
//
// MEASURED (2026-12-22) by a tone the transmitter itself sends (the sync tip) against the noise beside it, on two weak
// flights: 3.1 and 2.0 dB over the weights before (each path by its amplitude over its noise); on nine older weak
// recordings of two antennas 0.1 to 12.8 dB. Within 0.4 dB of the best weights there are, in every recording but one.
// Decoded, 34 recordings of two antennas, strong and weak: 81.6 of 100 lines find their hsync for 62.1 before, and none of
// them has fewer.
#pragma once
#include <array>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "spectrum.h"
#include "vec.h"

namespace kp {

class AntennaWeights {
public:
  using cd = std::complex<double>;
  struct Pair {
    cf a{0.5f, 0}, b{0.5f, 0};
  };

  // Of a block of n samples (kLeast or more) kStretches stretches of kPoints are looked at, spread over it.
  static constexpr size_t kPoints = 64, kStretches = 2, kLeast = kPoints * kStretches;
  static constexpr size_t stretch_at(size_t s, size_t n) { return (2 * s + 1) * n / (2 * kStretches) - kPoints / 2; }
  // Those samples of both paths: A's real and imaginary part, then B's. (With their DC: the bins it reaches are not used.)
  using Look = std::array<std::array<v4f, kPoints>, kStretches>;

  // fs: the stream's sample rate; carrier_hz: where in it the carrier is, from its middle
  AntennaWeights(double fs, double carrier_hz);

  // The weights at the end of the next block. Together they are of one size, and turned to be as near the last ones as
  // they can be: the stream's size and phase do not step from block to block.
  void next(const Look &x);
  // Those of the last one.
  const Pair &now() const { return _w; }

  // The combiner now delays path B by so many samples more against A than before (Combiner::Stats::lag), from the next block
  // on: what is known of the paths turns with it.
  void delayed_by(int samples);
  // The delay that is left between the paths, B behind A, as the noise they share has it, which reaches both at once, in
  // samples: nothing where too little of it is shared, or is to be seen beside the signal.
  std::optional<double> delay_left() const;

  // As of the last block: each path's signal to noise and the stream's, as powers over the whole of the stream's band;
  // B's part of the stream's signal; how coherent the paths are in the carrier's band.
  struct Reading {
    double snr_a = 0, snr_b = 0, snr = 0, b_share = 0.5, coherence = 0;
  };
  Reading reading() const;

private:
  static constexpr size_t kMostGroups = 16;

  // a * b. (std::complex's looks for a NaN in every product, by a call.)
  static cd mul(cd a, cd b) { return {a.real() * b.real() - a.imag() * b.imag(), a.real() * b.imag() + a.imag() * b.real()}; }
  // How two paths lie together: the power of each, and A times the conjugate of B.
  struct Cov {
    double aa = 0, bb = 0;
    cd ab{};
    void add(const Cov &o, double k) { aa += k * o.aa, bb += k * o.bb, ab += k * o.ab; }
    void toward(const Cov &o, double k) { aa += k * (o.aa - aa), bb += k * (o.bb - bb), ab += k * (o.ab - ab); }
    double det() const { return aa * bb - std::norm(ab); }
    // Its power through weights a and b.
    double through(cd wa, cd wb) const {
      return std::norm(wa) * aa + std::norm(wb) * bb + 2 * mul(mul(wa, ab), std::conj(wb)).real();
    }
  };
  // The pair of weights (of no size in particular; none, 0 and 0, where t is n's like) through which t has the most power
  // for n's, and how many times as much that is as through the pair with the least.
  struct Best {
    cd a, b;
    double over;
  };
  static Best best(const Cov &t, const Cov &n);
  // ... summed up over bins, each as Look has a sample. cov(): so many bins', with the least noise a path can have in each.
  struct Sum {
    v4f p{}, c{}, d{};
    void add(v4f x);
    Cov cov(double bins) const;
  };
  // A stretch of the spectrum with nothing in it but noise (it does not reach over 0 Hz).
  struct Group {
    int first, end;  // its bins
    double mhz;      // its middle, from the carrier
    Sum now;         // since the noise was last learned
    Cov noise;       // the average, as its share of all groups' power
  };

  void learn_noise();
  void noise_at_carrier();
  Cov noise_that_counts() const;
  void solve();

  double _fs, _carrier;  // MHz
  Fft _fft{static_cast<int>(kPoints)};
  std::vector<float> _window = hann(static_cast<int>(kPoints));
  std::vector<uint8_t> _band;     // the carrier's bins
  std::vector<Group> _groups;

  size_t _blocks = 0;
  size_t _looks = 0;      // blocks since the noise was last learned
  Cov _signal;            // the carrier's band, signal and noise
  double _learned = 0;    // how much has gone into the groups' averages
  double _level = 0;      // the noise in the carrier's band: the geometric mean of the paths' powers, a block's
  Cov _noise{1, 1, {}};   // ... all of it (1 and 1: none learned yet)
  std::optional<double> _delay;  // the shared noise's delay between the paths (radians a MHz), where it can be read
  double _over = 1;       // the band's power over the noise through the best weights, over that through the worst
  Pair _w;
};

}  // namespace kp
