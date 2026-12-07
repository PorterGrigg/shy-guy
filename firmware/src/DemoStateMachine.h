#pragma once

#include <cstdint>

#include "DemoScenarios.h"

namespace shy_guy {

// Confirmed button pin. Wire the momentary switch between D6 and GND;
// INPUT_PULLUP makes a pressed button read LOW.
constexpr std::uint8_t kDemoButtonPin = 6;
constexpr std::uint32_t kButtonDebounceMs = 35;

class DemoStateMachine {
 public:
  void begin();
  bool poll(DemoState& selectedState);

 private:
  std::uint8_t currentIndex_ = kDemoScenarioCount - 1;
  bool lastRawPressed_ = false;
  bool stablePressed_ = false;
  bool initialized_ = false;
  std::uint32_t lastDebounceTime_ = 0;
};

}  // namespace shy_guy
