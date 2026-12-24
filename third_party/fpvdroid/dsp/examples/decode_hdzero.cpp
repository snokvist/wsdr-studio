// HDZero out of a 40 MS/s recording: decode_hdzero CARRIER_HZ < REC.cs16 > PICTURES.rgbx (960 x 720 in 720p60).
// CARRIER_HZ: where the channel is from the recording's centre.
#include <fpvdroid/hdzero.h>

#include <cstdio>
#include <cstdlib>
#include <optional>
#include <vector>

int main(int argc, char **argv) {
  const double carrier_hz = argc > 1 ? std::atof(argv[1]) : 0;
  const auto on_frame = [](const uint8_t *rgbx, const hdz::Mode &m) { std::fwrite(rgbx, 4, size_t(m.w) * m.h, stdout); };
  std::optional<hdz::Decoder> decoder;  // made once the first samples have shown the band
  std::vector<int16_t> iq(2 * hdz::BandProbe::kPairs);
  while (const size_t n = std::fread(iq.data(), 4, iq.size() / 2, stdin)) {
    const auto sample = [&](size_t i) { return std::complex<float>(iq[2 * i], iq[2 * i + 1]); };
    if (!decoder)
      decoder.emplace(hdz::DecoderOptions{.offset_hz = carrier_hz,
                                          .band = hdz::band_shown(n, sample).value_or(hdz::Band::Wide),
                                          .hide = true,
                                          .dc_corner_hz = hdz::kDcCornerHz});  // (an RTL8812BU's recording)
    decoder->push(iq.data(), n, on_frame);
  }
  if (!decoder) return 1;
  const hdz::Status s = decoder->status();
  std::fprintf(stderr, "%s, %llu pictures\n", s.mode->name, (unsigned long long)s.frames);
  return s.frames ? 0 : 1;
}
