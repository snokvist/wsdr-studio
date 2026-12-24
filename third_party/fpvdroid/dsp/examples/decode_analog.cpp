// Analog FPV video out of a 40 MS/s recording: decode_analog CARRIER_HZ < REC.cs16 > PICTURES.rgbx (720 x 484 NTSC,
// 720 x 576 PAL). CARRIER_HZ: where the carrier is from the recording's centre.
#include <fpvdroid/analog.h>

#include <cstdio>
#include <cstdlib>
#include <vector>

int main(int argc, char **argv) {
  const double carrier_hz = argc > 1 ? std::atof(argv[1]) : 0;
  const auto on_frame = [](const kp::Frame &f) { std::fwrite(f.data, 4, size_t(f.width) * f.height, stdout); };
  kp::FrontEnd decoder(40e6, carrier_hz, on_frame, {.full_scale = 32768},
                       {.comb = true, .smooth_lines = true, .hold_torn = true, .auto_levels = true, .noise_filter = true,
                        .follow_carrier = true});
  std::vector<int16_t> iq(2 * 8192);
  std::vector<kp::cf> x(8192);
  while (const size_t n = std::fread(iq.data(), 4, x.size(), stdin)) {
    for (size_t i = 0; i < n; i++) x[i] = kp::cf(iq[2 * i], iq[2 * i + 1]);
    decoder.feed(x.data(), n);
  }
  const kp::DecoderStats s = decoder.stats();
  std::fprintf(stderr, "%s, %llu pictures, %.0f %% of the lines in sync\n", s.std_name, (unsigned long long)s.frames,
               100 * s.lock_recent);
  return s.frames ? 0 : 1;
}
