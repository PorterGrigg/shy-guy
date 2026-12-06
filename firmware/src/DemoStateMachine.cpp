#include "DemoStateMachine.h"

#include <Arduino.h>

namespace shy_guy {

void DemoStateMachine::begin() {
  pinMode(kDemoButtonPin, INPUT_PULLUP);
  lastRawPressed_ = digitalRead(kDemoButtonPin) == LOW;
  stablePressed_ = lastRawPressed_;
  lastDebounceTime_ = millis();
  initialized_ = true;
}

bool DemoStateMachine::poll(DemoState& selectedState) {
  if (!initialized_) {
    begin();
  }

  const std::uint32_t now = millis();
  const bool rawPressed = digitalRead(kDemoButtonPin) == LOW;
  if (rawPressed != lastRawPressed_) {
    lastRawPressed_ = rawPressed;
    lastDebounceTime_ = now;
  }

  if ((now - lastDebounceTime_) < kButtonDebounceMs ||
      rawPressed == stablePressed_) {
    return false;
  }

  stablePressed_ = rawPressed;
  if (!stablePressed_) {
    return false;
  }

  currentIndex_ = (currentIndex_ + 1) % kDemoScenarioCount;
  selectedState = static_cast<DemoState>(currentIndex_);
  return true;
}

}  // namespace shy_guy
