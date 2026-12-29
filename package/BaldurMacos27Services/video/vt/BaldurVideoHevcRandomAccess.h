// SPDX-License-Identifier: BSD-2-Clause-Patent
// HEVC random-access (IDR/CRA/BLA + RADL/RASL) picture classification for bounded VT sessions.
#pragma once
#include <stdint.h>

namespace baldurvideo { namespace hevcra {
enum class Phase { WaitingFirstIrap, InitialIrapLeading, SteadyState };
enum class Decision { Reject, DecodeNormal, DropNoOutput };

struct Picture {
  uint32_t nalType;
  int32_t poc; // Fully derived PicOrderCntVal, including any LSB wrap.
  uint64_t decodeOrder;
};

// Single-writer, base-layer picture classification for a bounded VT session.
// Feed parsed AUs once, in decode order, when their admission is committed.
// DropNoOutput owns the ordinary VT completion: emit a successful null image
// (including FrameDropped), wait for its acknowledgement and retire the credit.
// It must bypass both HFI input and the output-surface request.
class State {
  const bool allowOpenGopStart_;
  Phase phase_ = Phase::WaitingFirstIrap;
  Picture irap_{};
  uint64_t lastDecodeOrder_ = 0;
  bool leadingOpen_ = false;
  bool noRaslOutputFlag_ = false;

public:
  explicit State(bool allowOpenGopStart = false) : allowOpenGopStart_(allowOpenGopStart) {}
  Phase phase() const { return phase_; }
  bool noRaslOutputFlag() const { return noRaslOutputFlag_; }
  const Picture *associatedIrap() const { return phase_ == Phase::WaitingFirstIrap ? nullptr : &irap_; }

  // Finish only joins the accepted work. Reset/reopen after discarding decoder
  // history starts a new sequence, once the old session's credits are settled.
  void reset() {
    phase_ = Phase::WaitingFirstIrap;
    irap_ = {};
    lastDecodeOrder_ = 0;
    leadingOpen_ = noRaslOutputFlag_ = false;
  }

  Decision admit(Picture pic) {
    const bool first = phase_ == Phase::WaitingFirstIrap;
    const auto type = pic.nalType;
    const bool irap = type >= 16 && type <= 21;
    const bool idr = type == 19 || type == 20;
    const bool leading = type >= 6 && type <= 9;
    const bool rasl = type == 8 || type == 9;
    if ((!irap && type > 9) || (first && !(idr || (allowOpenGopStart_ && irap))) ||
        (!first && pic.decodeOrder <= lastDecodeOrder_))
      return Decision::Reject;

    if (irap) {
      irap_ = pic;
      phase_ = first ? Phase::InitialIrapLeading : Phase::SteadyState;
      leadingOpen_ = true;
      // H.265 8.1.3. A new IRAP replaces the previous flag. Continuous CRA
      // has reference history; IDR and BLA start a new coded video sequence.
      noRaslOutputFlag_ = first || type != 21;
    } else if (leading) {
      // BLA_W_LP and CRA allow RASL. BLA_W_RADL and IDR_W_RADL allow only
      // RADL. BLA_N_LP and IDR_N_LP have no associated leading pictures.
      const auto irapType = irap_.nalType;
      if (!leadingOpen_ || pic.poc >= irap_.poc || irapType == 18 || irapType == 20 ||
          (rasl && irapType != 16 && irapType != 21))
        return Decision::Reject;
    } else {
      leadingOpen_ = noRaslOutputFlag_ = false;
      phase_ = Phase::SteadyState;
    }
    lastDecodeOrder_ = pic.decodeOrder;
    return rasl && noRaslOutputFlag_ ? Decision::DropNoOutput : Decision::DecodeNormal;
  }
};
} }
