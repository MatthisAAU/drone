#pragma once
#include "ADRC.h"
#include "Config.h"
#include <math.h>

namespace itc {
class BenchHeightAdrc {
 public:
  static constexpr double period = config::RANGE_PERIOD_MS * 0.001;
  bool begin() {
    return td_.valid() && controller_.configure(makeADRC_D(config::HEIGHT_ADRC_WC,
        config::HEIGHT_ADRC_KESO, config::HEIGHT_ADRC_B0, period));
  }

  bool update(uint32_t stamp, double measured, double request, bool usable,
              bool armed, bool switchOff, double maxWeight) {
    if (switchOff) fault_ = false;
    if (!armed || switchOff) {
      initialized_ = tracking_ = landed_ = settling_ = spooling_ = false;
      collectiveWeight = targetM = 0;
      lastStep = StepLog{};
      return !fault_;
    }
    if (fault_ || !usable || !isfinite(measured) || !isfinite(request)) return fail();
    maxWeight_ = maxWeight;
    if (!initialized_) {
      if (measured < config::MIN_SLANT_M || measured > config::HEIGHT_MAX_ARM_READING_M
          || !td_.reset(measured) || !controller_.reset(measured, 0)) return fail();
      ground_ = targetM = previousHeight_ = measured;
      previousStamp_ = stamp;
      velocity_ = 0;
      initialized_ = true;
      return true;
    }
    // After a landing, raising the stick above the take-off margin starts again.
    if (landed_ && request > ground_ + config::HEIGHT_TAKEOFF_MARGIN_M) {
      landed_ = false;
      previousStamp_ = stamp;
      previousHeight_ = measured;
      velocity_ = 0;
      return true;
    }
    if (landed_ || stamp == previousStamp_) return true;
    const uint32_t interval = stamp - previousStamp_;
    if (interval > config::RANGE_STALE_US) return fail();
    const double seconds = interval * 1e-6;
    velocity_ += seconds / (config::HEIGHT_VELOCITY_TAU_S + seconds)
        * ((measured - previousHeight_) / seconds - velocity_);
    previousHeight_ = measured;
    previousStamp_ = stamp;
    if (!tracking_ && request <= ground_ + config::HEIGHT_TAKEOFF_MARGIN_M) return true;
    if (!tracking_) tracking_ = spooling_ = true;
    const double hoverWeight = fmin(maxWeight, config::HEIGHT_HOVER_WEIGHT);
    if (spooling_) {
      // Take-off: raise the collective open loop to the hover feedforward first. The
      // controller and the reference stay reset at the present height meanwhile.
      if (request <= ground_ + config::HEIGHT_TAKEOFF_MARGIN_M) {   // stick back down: cancel
        tracking_ = spooling_ = false;
        collectiveWeight = 0;
        return true;
      }
      if (!td_.reset(measured) || !controller_.reset(measured, 0)) return fail();
      targetM = measured;
      collectiveWeight = fmin(hoverWeight,
          collectiveWeight + maxWeight * config::HEIGHT_THROTTLE_SLEW_PER_S * period);
      lastStep = {stamp, float(request), 0.0f, float(collectiveWeight * config::WEIGHT_N), NAN};
      if (collectiveWeight >= hoverWeight - 1e-6
          || measured > ground_ + config::HEIGHT_TAKEOFF_MARGIN_M) spooling_ = false;
      return true;
    }
    const TDOutput ref = td_.update(fmax(request, ground_));
    double adrcForceN;  // correction on top of the hover feedforward
    if (!ref.valid || !controller_.calculate(ref.ref, ref.dref, measured, adrcForceN)) return fail();
    const double requestedForceN = hoverWeight * config::WEIGHT_N + adrcForceN;
    targetM = ref.ref;
    lastStep = {stamp, float(request), float(ref.dref), float(requestedForceN), NAN};
    const bool nearGround = request <= config::HEIGHT_ZERO_REQUEST_M
        && targetM <= ground_ + config::HEIGHT_LANDING_MARGIN_M
        && measured <= ground_ + config::HEIGHT_LANDING_MARGIN_M
        && fabs(velocity_) <= config::HEIGHT_LANDING_SPEED_MPS;
    if (!nearGround) settling_ = false;
    else if (!settling_) { settling_ = true; settleStart_ = stamp; }
    else if (stamp - settleStart_ >= config::HEIGHT_SETTLE_US) {
      landed_ = true;
      tracking_ = false;
      collectiveWeight = 0;
      return controller_.reset(measured, 0) || fail();
    }
    // The allocator accepts total thrust as a fraction of vehicle weight.
    const double desired = fmin(maxWeight, fmax(0.0, requestedForceN / config::WEIGHT_N));
    const double step = maxWeight * config::HEIGHT_THROTTLE_SLEW_PER_S * period;
    collectiveWeight += fmin(step, fmax(-step, desired - collectiveWeight));
    return true;
  }

  bool commit(double allocatedWeight) {
    if (!controller_.awaitingAppliedInput()) return true;
    const double feedbackN = allocatedWeight * config::WEIGHT_N;
    // The observer gets only the part above the feedforward (what it asked for itself).
    const double hoverN = fmin(maxWeight_, config::HEIGHT_HOVER_WEIGHT) * config::WEIGHT_N;
    if (!controller_.commit(feedbackN - hoverN)) return fail();
    lastStep.feedbackN = feedbackN;
    return true;
  }
  struct StepLog {
    uint32_t sampleUs;
    float requestM, referenceRateMps, requestedN, feedbackN;
  };
  StepLog lastStep{};
  bool tracking() const { return tracking_; }
  bool faulted() const { return fault_; }
  double targetM = 0, collectiveWeight = 0;

 private:
  bool fail() { fault_ = true; collectiveWeight = 0; return false; }
  TrackingDifferentiator td_{period, config::HEIGHT_TD_R0, config::HEIGHT_TD_H0_S};
  AdrcController controller_;
  double ground_ = 0, previousHeight_ = 0, velocity_ = 0;
  uint32_t previousStamp_ = 0, settleStart_ = 0;
  bool initialized_ = false, tracking_ = false, landed_ = false, settling_ = false, fault_ = false;
  bool spooling_ = false;     // take-off: collective rising open loop to the hover feedforward
  double maxWeight_ = 1.0;    // last maxWeight passed to update() (for commit)
};
}
