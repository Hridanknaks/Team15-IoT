#pragma once

#include <math.h>
#include <stddef.h>
#include <stdint.h>

struct FloorLevel { int label; double elevationCm; };

struct FloorSettings {
  double smoothingSeconds = 0.7;
  double floorToleranceCm = 120.0;
  double hysteresisCm = 30.0;
  uint32_t confirmMs = 2000;
  uint32_t calibrationMs = 3000;
  unsigned calibrationSamples = 20;
  double calibrationMaxStdPa = 5.0;
  uint32_t staleMs = 1500;
  uint32_t referenceMaxAgeMs = 1800000; // Operational timeout, not an accuracy guarantee.
};

struct FloorReading {
  const char *status;
  bool floorKnown = false;
  int floor = 0;
  bool hasHeight = false;
  double relativeHeightCm = 0;
  double buildingHeightCm = 0;
  bool referenceKnown = false;
  int referenceFloor = 0;
  double referenceElevationCm = 0;
  double pressurePa = 0;
};

// Lengths are centimeters. Pressure inputs are Pa and time inputs are millis().
// Calibrate at a KNOWN floor. Weather/HVAC drift can still resemble a floor change.
class BarometricFloor {
 public:
  BarometricFloor(const FloorLevel *levels, size_t count, FloorSettings settings = {})
      : levels_(levels), count_(count), cfg_(settings) {
    valid_ = levels && count > 0 && isfinite(cfg_.smoothingSeconds) &&
        cfg_.smoothingSeconds > 0 && isfinite(cfg_.floorToleranceCm) &&
        cfg_.floorToleranceCm > 0 && isfinite(cfg_.hysteresisCm) && cfg_.hysteresisCm >= 0 &&
        cfg_.confirmMs > 0 && cfg_.calibrationMs > 0 && cfg_.calibrationSamples >= 2 &&
        isfinite(cfg_.calibrationMaxStdPa) && cfg_.calibrationMaxStdPa > 0 && cfg_.staleMs > 0;
    for (size_t i = 0; valid_ && i < count_; ++i) {
      if (!isfinite(levels_[i].elevationCm)) valid_ = false;
      if (i && levels_[i].elevationCm - levels_[i-1].elevationCm <=
          2*(cfg_.floorToleranceCm + cfg_.hysteresisCm)) valid_ = false;
      for (size_t j = 0; j < i; ++j) if (levels_[j].label == levels_[i].label) valid_ = false;
    }
  }

  bool startCalibration(int knownFloor) {
    int index = -1;
    for (size_t i = 0; i < count_; ++i) if (levels_[i].label == knownFloor) index = int(i);
    if (!valid_ || index < 0) return false;
    referenceIndex_ = index;
    calibrated_ = false;
    calibrating_ = true;
    unstable_ = false;
    samples_ = 0;
    mean_ = m2_ = 0;
    confirmed_ = candidate_ = -1;
    return true;
  }

  bool update(double pressurePa, uint32_t now) {
    if (!valid_ || !isfinite(pressurePa) || pressurePa < 26000 || pressurePa > 126000) {
      candidate_ = -1;
      return false;
    }
    const bool gap = haveSample_ && uint32_t(now - lastSampleMs_) > cfg_.staleMs;
    const uint32_t elapsed = haveSample_ ? uint32_t(now - lastSampleMs_) : 0;
    lastSampleMs_ = now;
    haveSample_ = true;
    latestPa_ = pressurePa;
    if (gap) {
      candidate_ = -1;
      confirmed_ = -1;
      if (calibrating_) { samples_ = 0; mean_ = m2_ = 0; }
    }
    if (calibrating_) {
      if (samples_ == 0) calibrationStartMs_ = now;
      ++samples_;
      const double delta = pressurePa - mean_;
      mean_ += delta / samples_;
      m2_ += delta * (pressurePa - mean_);
      if (samples_ >= cfg_.calibrationSamples &&
          uint32_t(now - calibrationStartMs_) >= cfg_.calibrationMs) {
        if (sqrt(m2_ / (samples_ - 1)) > cfg_.calibrationMaxStdPa) {
          samples_ = 0; mean_ = m2_ = 0;
          unstable_ = true;
        } else {
          referencePa_ = filteredPa_ = mean_;
          referenceMs_ = now;
          relativeHeightCm_ = 0;
          calibrated_ = true; calibrating_ = unstable_ = false;
          confirmed_ = referenceIndex_;
        }
      }
      return true;
    }
    if (!calibrated_) return true;
    const double alpha = gap ? 1.0 : 1.0 - exp(-double(elapsed) / (1000.0 * cfg_.smoothingSeconds));
    filteredPa_ += alpha * (pressurePa - filteredPa_);
    relativeHeightCm_ = 4433000.0 * (1.0 - pow(filteredPa_ / referencePa_, 0.1903));
    const double height = levels_[referenceIndex_].elevationCm + relativeHeightCm_;
    if (confirmed_ >= 0 && fabs(height - levels_[confirmed_].elevationCm) <=
        cfg_.floorToleranceCm + cfg_.hysteresisCm) {
      candidate_ = -1;
      return true;
    }
    int nearest = -1;
    double distance = cfg_.floorToleranceCm;
    for (size_t i = 0; i < count_; ++i) {
      const double error = fabs(height - levels_[i].elevationCm);
      if (error <= distance) { distance = error; nearest = int(i); }
    }
    if (nearest < 0) candidate_ = -1;
    else if (nearest != candidate_) { candidate_ = nearest; candidateSinceMs_ = now; }
    else if (uint32_t(now - candidateSinceMs_) >= cfg_.confirmMs) {
      confirmed_ = nearest;
      candidate_ = -1;
    }
    return true;
  }

  FloorReading reading(uint32_t now) const {
    FloorReading out;
    out.pressurePa = latestPa_;
    if (!valid_) { out.status = "invalid_floor_config"; return out; }
    if (!haveSample_ || uint32_t(now - lastSampleMs_) > cfg_.staleMs) {
      out.status = "barometer_stale"; return out;
    }
    if (calibrating_) { out.status = unstable_ ? "calibration_unstable" : "calibrating"; return out; }
    if (!calibrated_) { out.status = "uncalibrated"; return out; }
    out.referenceKnown = true;
    out.referenceFloor = levels_[referenceIndex_].label;
    out.referenceElevationCm = levels_[referenceIndex_].elevationCm;
    if (cfg_.referenceMaxAgeMs && uint32_t(now - referenceMs_) > cfg_.referenceMaxAgeMs) {
      out.status = "reference_expired"; return out;
    }
    out.hasHeight = true;
    out.relativeHeightCm = relativeHeightCm_;
    const double height = out.referenceElevationCm + relativeHeightCm_;
    out.buildingHeightCm = height;
    if (confirmed_ >= 0 && fabs(height - levels_[confirmed_].elevationCm) <=
        cfg_.floorToleranceCm + cfg_.hysteresisCm) {
      out.status = "ok";
      out.floorKnown = true;
      out.floor = levels_[confirmed_].label;
    } else if (height < levels_[0].elevationCm - cfg_.floorToleranceCm - cfg_.hysteresisCm ||
               height > levels_[count_-1].elevationCm + cfg_.floorToleranceCm + cfg_.hysteresisCm) {
      out.status = "outside_floor_map";
    } else out.status = "transition";
    return out;
  }

 private:
  const FloorLevel *levels_;
  size_t count_;
  FloorSettings cfg_;
  bool valid_ = false, calibrated_ = false, calibrating_ = false;
  bool haveSample_ = false, unstable_ = false;
  int referenceIndex_ = -1, confirmed_ = -1, candidate_ = -1;
  unsigned samples_ = 0;
  uint32_t lastSampleMs_ = 0, calibrationStartMs_ = 0, referenceMs_ = 0, candidateSinceMs_ = 0;
  double latestPa_ = 0, mean_ = 0, m2_ = 0;
  double referencePa_ = 0, filteredPa_ = 0, relativeHeightCm_ = 0;
};
