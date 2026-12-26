// Time-based trapezoidal ramp for a streamed servo goal (in servo ticks, as a float).
//
// The stepper MotionProfile moves one step per call, too slow for a 4096-tick servo moving
// thousands of ticks per second from a loop that also waits on the bus. This ramp advances by the
// elapsed time instead:
//   - the speed it wants is the cruise speed, or less near the target: v_brake = sqrt(2 a d),
//     the fastest speed from which it can still stop in the remaining distance d;
//   - its speed changes by at most a * dt per update (smooth starts, stops and reversals);
//   - arriving ends the move exactly on the target, at near-zero speed (the braking curve brought
//     it down). A target set closer than the braking distance is overshot smoothly and approached
//     again, never reached by an instant stop.
// A new target can arrive any time, even in the opposite direction mid-move.
//
// Pure C++ with no Arduino dependencies, unit-tested on the PC (test/host/test_hls.cpp).
#pragma once

#include <math.h>

class ServoRamp {
 public:
  // max_speed [ticks/s] > 0, accel [ticks/s^2] > 0. Non-finite or non-positive values are ignored.
  void configure(float max_speed, float accel) {
    if (max_speed > 0.0f && isfinite(max_speed)) max_speed_ = max_speed;
    if (accel > 0.0f && isfinite(accel)) accel_ = accel;
  }
  // Jump to `p` and stand still (used when the servo is limp, or when torque comes on).
  void reset(float p) {
    pos_ = target_ = p;
    vel_ = 0.0f;
  }
  void setTarget(float t) {
    if (isfinite(t)) target_ = t;
  }
  // Brake to a halt as fast as the acceleration allows.
  void stop() {
    const float d = vel_ * vel_ / (2.0f * accel_);
    target_ = pos_ + (vel_ > 0.0f ? d : -d);
  }

  float position() const { return pos_; }
  float target() const { return target_; }
  float velocity() const { return vel_; }
  bool isMoving() const { return vel_ != 0.0f || pos_ != target_; }

  void update(float dt) {
    if (!(dt > 0.0f)) return;
    if (dt > 0.05f) dt = 0.05f;  // a stalled loop must not turn into one big jump
    const float err = target_ - pos_;
    if (err == 0.0f && vel_ == 0.0f) return;
    const float dir = err > 0.0f ? 1.0f : (err < 0.0f ? -1.0f : 0.0f);
    float want = dir * sqrtf(2.0f * accel_ * fabsf(err));
    if (fabsf(want) > max_speed_) want = dir * max_speed_;
    const float dv = accel_ * dt;
    // On the braking curve, a discrete step lags the curve by about one dv; following the curve
    // exactly there (up to 2 dv per step) lands on the target instead of overshooting it. A bigger
    // gap (a target set inside the braking distance) still brakes at only dv per step.
    const bool braking = want * vel_ >= 0.0f && fabsf(want) < fabsf(vel_);
    const float max_dv = braking && fabsf(vel_) - fabsf(want) <= 2.0f * dv ? 2.0f * dv : dv;
    if (want > vel_ + max_dv) {
      vel_ += max_dv;
    } else if (want < vel_ - max_dv) {
      vel_ -= max_dv;
    } else {
      vel_ = want;
    }
    const float next = pos_ + vel_ * dt;
    // Arrived: end the move exactly on the target, but only when slow enough that stopping there is
    // within the acceleration limit. A target set closer than the braking distance is passed
    // smoothly instead, and the ramp comes back to it (the caller clamps the goal to the joint range).
    const bool toward = (vel_ > 0.0f && err > 0.0f) || (vel_ < 0.0f && err < 0.0f);
    const bool passes = toward && (err > 0.0f ? next >= target_ : next <= target_);
    const bool slow = fabsf(vel_) <= 2.0f * dv;
    if ((passes || err == 0.0f) && slow) {
      pos_ = target_;
      vel_ = 0.0f;
      return;
    }
    pos_ = next;
  }

 private:
  float pos_ = 0.0f;
  float target_ = 0.0f;
  float vel_ = 0.0f;  // signed, ticks/s
  float max_speed_ = 1000.0f;
  float accel_ = 2000.0f;
};
