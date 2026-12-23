// The two antennas' weights where part of their noise is shared: see antenna_weights.h.
#include "antenna_weights.h"

#include <algorithm>
#include <cmath>

namespace kp {

namespace {
using cd = AntennaWeights::cd;
constexpr int kN = static_cast<int>(AntennaWeights::kPoints);

// (Where no figure is given, a number was chosen on two weak flights, by eye or by the bench, and nothing there hangs on it:
// at half or twice as much the weights are the same to 25 dB and more.)
//
// The carrier's band: so far either side of it (a sync tip lies 2.7 MHz under it, white as far over), without the
// bins about the stream's 0 Hz, where the adapter's DC is (the window spreads it over three, whatever their width).
constexpr double kBandMhz = 5, kDcMhz = kDcNotchHz / 1e6;
// The noise's groups: this wide (half of it at 20 MS/s, where there is little room), so far from the carrier or more (at
// 20 MS/s less, or a stream tuned beside its carrier has them all on one side of it) and no further, and clear of the
// DC and of the stream's edges (a share of its rate).
constexpr double kGroupMhz = 1.25, kClearMhz = 7, kClear20Mhz = 6, kReachMhz = 17, kDcNoiseMhz = 1.75, kEdge = 0.46;
constexpr double kWideFs = 30;  // (MS/s: the rates over this are the 40)

// The band's average: ~5 blocks (130 us at 40 MS/s).
constexpr double kFollow = 0.2;
// The noise's: every kLearnEvery blocks (a bank; at first every block), over kLong of those (25 ms at 40 MS/s). A look
// with the signal kLoud times over the noise counts half, a stronger one less: its skirts are in the groups. What is
// learned is forgotten over kForget times that long all the same: read against a wrong noise, anything looks strong.
// (Without that a flight's first half second was combined a sample out of step.) How much noise there is in all follows
// a look by kLevelLeast at least.
constexpr size_t kLearnEvery = 8, kSettle = 4 * kLearnEvery;
constexpr double kLong = 125, kLoud = 100, kForget = 4, kLevelLeast = 0.05;
// The noise has changed (a burst, another gain) when through some weights it is this many times what was learned, against
// through others: from there it is learned anew, by kAnew a look.
constexpr double kChanged = 2.5, kAnew = 0.5;
// A group this many times over the quietest is a neighbour's carrier more than noise, and counts for little.
constexpr double kStandsOut = 2;
// The least noise a path can have, its ADC's steps (1/6 of a count squared a sample), in a bin of a stretch: what a path
// that is silent counts for.
constexpr double kLeastNoise = kN * 0.375 / 6;
// The coherence taken for a little less than it reads (an error in it costs more on the high side), and at most.
constexpr double kSafe = 0.98, kMostShared = 0.95;
// A signal this many times over the noise by weights that do not know of the shared part: that part counts half (20 dB).
constexpr double kPlainDoes = 100;
// The straight line through the groups is held level by this much of their weight: from one side of the carrier alone its
// slope is a guess.
constexpr double kLevelled = 0.05;
// The noise's delay between the paths can be read where kQuiet of the groups do not stand out (where the signal reaches some
// of them their phases slope as if by any delay) and they are kDelayKnown coherent with it undone. MEASURED: on two weak flights all
// through 0.53 to 0.63, all of them, and 1.3 to 2.4 ns; where a strong signal's skirts are in the groups 0.1 to 0.3, a fifth of
// them, and any delay.
constexpr double kQuiet = 0.9;
constexpr double kDelayKnown = 0.4;

inline double square(double x) { return x * x; }
}  // namespace

void AntennaWeights::Sum::add(v4f x) {
  p += x * x;
  c += x * __builtin_shufflevector(x, x, 2, 3, 0, 1);
  d += x * __builtin_shufflevector(x, x, 3, 2, 1, 0);
}

AntennaWeights::Cov AntennaWeights::Sum::cov(double bins) const {
  return {p[0] + p[1] + kLeastNoise * bins, p[2] + p[3] + kLeastNoise * bins, cd(c[0] + c[1], d[1] - d[0])};
}

AntennaWeights::AntennaWeights(double fs, double carrier_hz) : _fs(fs / 1e6), _carrier(carrier_hz / 1e6) {
  const double step = _fs / kN;  // MHz a bin
  for (int i = -kN / 2; i < kN / 2; i++)
    if (std::fabs(i * step - _carrier) <= kBandMhz && std::fabs(i * step) >= kDcMhz && std::abs(i) > 1)
      _band.push_back(static_cast<uint8_t>((i + kN) % kN));
  // the groups, from the lowest frequency up, one beside the other wherever there is room
  const bool wide = _fs > kWideFs;
  const double clear = wide ? kClearMhz : kClear20Mhz;
  const int size = std::max(1, static_cast<int>(std::lround(kGroupMhz / step * (wide ? 1 : 0.5))));
  for (int i = -kN / 2; i + size <= kN / 2 && _groups.size() < kMostGroups; i++) {
    const double lo = i * step, hi = (i + size - 1) * step;
    const bool noise_alone = (hi <= _carrier - clear || lo >= _carrier + clear) && (hi <= -kDcNoiseMhz || lo >= kDcNoiseMhz);
    if (!noise_alone || std::max(-lo, hi) > kEdge * _fs || lo < _carrier - kReachMhz || hi > _carrier + kReachMhz) continue;
    const int first = (i + kN) % kN;
    _groups.push_back({first, first + size, (lo + hi) / 2 - _carrier, {}, {}});
    i += size - 1;
  }
}

void AntennaWeights::next(const Look &x) {
  Sum band;
  for (const auto &stretch : x) {
    std::array<v4f, kPoints> bins;
    _fft.run(stretch.data(), _window.data(), bins.data());
    for (const uint8_t k : _band) band.add(bins[k]);
    for (Group &g : _groups)
      for (int k = g.first; k < g.end; k++) g.now.add(bins[k]);
  }
  _signal.toward(band.cov(static_cast<double>(_band.size() * kStretches)), _blocks > 0 ? kFollow : 1);
  _blocks++;
  if (++_looks == kLearnEvery || _blocks <= kSettle) {
    learn_noise();
    noise_at_carrier();
    _looks = 0;
  }
  solve();
}

AntennaWeights::Best AntennaWeights::best(const Cov &t, const Cov &n) {
  // (t - most * n) v = 0, the larger of its two roots; the weights are v's conjugates
  const double dn = n.det(), dt = std::max(t.det(), 0.);
  const double middle = 0.5 * (t.aa * n.bb + t.bb * n.aa) - mul(t.ab, std::conj(n.ab)).real();
  const double most = middle + std::sqrt(std::max(middle * middle - dt * dn, 0.));
  const double least_a = most / dn * n.aa - t.aa, least_b = most / dn * n.bb - t.bb;
  const cd off = t.ab - most / dn * n.ab;
  const double over = most * most < 1e9 * dt * dn ? most * most / (dt * dn) : 1e9;
  // (of the two rows that say the same the one that is not a small difference of two large numbers)
  if (least_a * n.bb > least_b * n.aa) return {std::conj(off), least_a, over};
  return {least_b, off, over};
}

// What the groups have gathered, into their averages. A look counts by its shape and not by its size: a change of the
// gain alone is nothing new.
void AntennaWeights::learn_noise() {
  if (_groups.empty()) return;
  const double looks = static_cast<double>(_looks), bins = _groups[0].end - _groups[0].first;  // (all are as wide)
  std::array<Cov, kMostGroups> now;
  Cov all, known;
  double total = 0;
  for (size_t i = 0; i < _groups.size(); i++) {
    now[i] = _groups[i].now.cov(bins * looks * kStretches);
    _groups[i].now = {};
    total += now[i].aa + now[i].bb;
    all.add(now[i], 1), known.add(_groups[i].noise, 1);
  }
  const double counts = 1 / (1 + square(_over / kLoud));
  _learned = std::min(_learned * (1 - 1 / (kForget * kLong)) + counts, kLong);
  double rate = counts / _learned;
  if (_blocks >= kSettle && best(all, known).over > kChanged) {
    rate = kAnew;
    _learned = std::min(_learned, 2 / kAnew);
  }
  double mean = 0;
  for (size_t i = 0; i < _groups.size(); i++) {
    Cov &g = _groups[i].noise;
    now[i].aa /= total, now[i].bb /= total, now[i].ab /= total;
    g.toward(now[i], rate);
    mean += std::sqrt(g.aa * g.bb);
  }
  const double level = total * mean / (static_cast<double>(_groups.size()) * bins * looks) * static_cast<double>(_band.size());
  _level += (level - _level) * std::max(counts / _learned, kLevelLeast);
}

// The noise in the carrier's band, by the groups either side of it: a straight line through the (logarithm of the)
// paths' ratio, and one through their coherence, its delay undone.
void AntennaWeights::noise_at_carrier() {
  if (_groups.empty()) return;
  double least_a = 1e30, least_b = 1e30;
  for (const Group &g : _groups) least_a = std::min(least_a, g.noise.aa), least_b = std::min(least_b, g.noise.bb);
  std::array<cd, kMostGroups> c;
  std::array<double, kMostGroups> w;
  double sum = 0;
  for (size_t i = 0; i < _groups.size(); i++) {
    const Cov &n = _groups[i].noise;
    w[i] = 1 / (1 + square(square(std::max(n.aa / least_a, n.bb / least_b) / kStandsOut)));  // (over a half: it does not)
    c[i] = n.ab / std::sqrt(n.aa * n.bb);
    sum += w[i];
  }
  const auto level = std::count_if(w.data(), w.data() + _groups.size(), [](double x) { return x > 0.5; });
  const bool quiet = static_cast<double>(level) >= kQuiet * static_cast<double>(_groups.size());
  // The delay is how far the coherence turns from each group to the one beside it. (Not across the carrier: over that gap
  // it may have gone round once more.)
  const double width = _fs / kN * (_groups[0].end - _groups[0].first);
  cd step{}, lined_up{};
  for (size_t i = 0; i + 1 < _groups.size(); i++)
    if (_groups[i + 1].mhz - _groups[i].mhz < 1.5 * width) step += w[i] * w[i + 1] * mul(c[i + 1], std::conj(c[i]));
  const double delay = std::arg(step) / width;
  for (size_t i = 0; i < _groups.size(); i++) lined_up += w[i] * mul(c[i], std::polar(1., -delay * _groups[i].mhz));
  _delay = quiet && std::abs(lined_up) > kDelayKnown * sum ? std::optional(delay) : std::nullopt;
  double s1 = 0, s2 = 0, r0 = 0, r1 = 0;
  cd c0{}, c1{};
  for (size_t i = 0; i < _groups.size(); i++) {
    const Cov &n = _groups[i].noise;
    const double x = _groups[i].mhz / 10, r = std::log(n.aa / n.bb);
    const cd u = mul(c[i], std::polar(1., -_delay.value_or(0) * _groups[i].mhz));
    s1 += w[i] * x, s2 += w[i] * x * x, r0 += w[i] * r, r1 += w[i] * x * r, c0 += w[i] * u, c1 += w[i] * x * u;
  }
  s2 += kLevelled * sum;
  const double det = sum * s2 - s1 * s1;
  const double ratio = std::exp(0.5 * (s2 * r0 - s1 * r1) / det);  // (of amplitudes)
  cd shared = kSafe / det * (s2 * c0 - s1 * c1);
  if (const double size = std::abs(shared); size > kMostShared) shared *= kMostShared / size;
  _noise = {_level * ratio, _level / ratio, _level * shared};
}

// The noise with as much of its shared part as the weights are to go by: less, the further the signal is over the noise
// already by plain weights, which do not know of it.
AntennaWeights::Cov AntennaWeights::noise_that_counts() const {
  Cov n = _noise;
  n.ab = 0;
  const Best plain = best(_signal, n);
  const double noise = _noise.through(plain.a, plain.b);  // (0: no pair is better than another)
  n.ab = noise > 0 ? _noise.ab / (1 + square(_signal.through(plain.a, plain.b) / noise / kPlainDoes)) : _noise.ab;
  return n;
}

void AntennaWeights::solve() {
  const Best w = best(_signal, noise_that_counts());
  _over = w.over;
  const double size = std::abs(w.a) + std::abs(w.b);
  if (!(size > 0)) return;  // (none is better than another: they stay)
  const cd o = mul(std::conj(w.a), cd(_w.a)) + mul(std::conj(w.b), cd(_w.b));
  const double along = std::abs(o);
  const cd turn = along > 1e-9 * size ? o / (along * size) : cd(1 / size);
  _w.a = cf(mul(w.a, turn)), _w.b = cf(mul(w.b, turn));
}

void AntennaWeights::delayed_by(int samples) {
  const double turn = 2 * M_PI * samples / _fs;  // (radians a MHz)
  for (Group &g : _groups) g.noise.ab = mul(g.noise.ab, std::polar(1., turn * (g.mhz + _carrier)));
  const cd at_carrier = std::polar(1., turn * _carrier);
  _signal.ab = mul(_signal.ab, at_carrier);
  _w.b = cf(mul(cd(_w.b), at_carrier));
  if (_learned > 0) noise_at_carrier();
}

std::optional<double> AntennaWeights::delay_left() const {
  if (!_delay) return std::nullopt;
  return *_delay / (2 * M_PI) * _fs;
}

AntennaWeights::Reading AntennaWeights::reading() const {
  Reading s;
  if (_groups.empty()) return s;
  const cd wa(_w.a), wb(_w.b);
  const double sa = std::max(_signal.aa - _noise.aa, 0.), sb = std::max(_signal.bb - _noise.bb, 0.);
  // (over the whole of the stream there is as much more noise as it is wider than the band)
  const double wide = static_cast<double>(_band.size()) / kN;
  s.snr_a = wide * sa / _noise.aa, s.snr_b = wide * sb / _noise.bb;
  s.snr = wide * std::max(_signal.through(wa, wb) / _noise.through(wa, wb) - 1, 0.);
  const double a = std::abs(wa) * std::sqrt(sa), b = std::abs(wb) * std::sqrt(sb);
  if (a + b > 0) s.b_share = b / (a + b);
  if (_signal.aa * _signal.bb > 0) s.coherence = std::abs(_signal.ab) / std::sqrt(_signal.aa * _signal.bb);
  return s;
}

}  // namespace kp
