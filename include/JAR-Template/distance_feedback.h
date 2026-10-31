#pragma once
#include <cmath>

// Relative signed forward travel. Track drive encoders even while using the
// independent wheel, so losing it can switch sources without a position jump.
class DriveDistanceFeedback {
  float last_encoder;
  float last_tracker;
  float last_heading;
  float tracker_offset;
  bool tracking;
  float distance = 0;

public:
  DriveDistanceFeedback(float encoder, float tracker, float heading,
                        float offset, bool use_tracker)
      : last_encoder(encoder), last_tracker(tracker), last_heading(heading),
        tracker_offset(offset), tracking(use_tracker) {}

  bool using_tracker() const { return tracking; }

  float update(float encoder, float tracker, float heading, bool tracker_ready) {
    const float encoder_delta = encoder - last_encoder;
    last_encoder = encoder;
    // Once lost, keep encoder feedback for the rest of this motion. Reconnecting
    // cannot recover the tracker's unobserved travel or its original baseline.
    if (!tracker_ready || !std::isfinite(tracker) || !std::isfinite(heading)) tracking = false;
    if (tracking) {
      const float delta = tracker - last_tracker;
      const float radians = std::remainder(heading - last_heading, 360.0f) *
                            (3.14159265358979323846f / 180.0f);
      // Same arc convention as Odom: a right-offset wheel rolls backward during
      // a clockwise in-place turn. Remove that motion from chassis-center travel.
      const float sinc = std::fabs(radians) < 0.000001f ? 1.0f :
                         2.0f * std::sin(radians / 2.0f) / radians;
      distance += (delta + tracker_offset * radians) * sinc;
      last_tracker = tracker;
      last_heading = heading;
    } else {
      distance += encoder_delta;
    }
    return distance;
  }
};
