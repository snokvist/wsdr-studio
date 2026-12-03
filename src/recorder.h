// SPDX-License-Identifier: GPL-2.0-only
// Recordings: the core library's wsdr::Recorder (external/wifi-sdr src/recording.h: pk48, SigMF, its own
// ring and writer thread), with the studio's file names. Files go only into the directory the server chose.
#pragma once

#include <string>

#include "recording.h"

namespace studio {

// Starts `rec` at dir/wsdr-YYYYmmdd-HHMMSS-<MHz>MHz-<Msps>Msps[-B] (o.prefix is set here; -2, -3, ... when
// two recordings start in the same second). Returns the data file's path. Throws as Recorder::start.
std::string start_recording(wsdr::Recorder &rec, const std::string &dir, wsdr::RecOpts o);

// Data bytes per sample at most (the disk check's bound until a rate is measured): SigMF 4 (int16 I,Q);
// pk48 8 (a bank that does not pack is stored as its words)
inline double rec_bytes_per_sample(wsdr::RecFormat f) { return f == wsdr::RecFormat::pk48 ? 8 : 4; }

} // namespace studio
