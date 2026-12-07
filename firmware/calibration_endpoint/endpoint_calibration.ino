#include <Arduino.h>
#include <Servo.h>
#include <ctype.h>
#include <stdlib.h>
#include <string.h>

// Standalone endpoint calibration tool. It does not run the demo or planner.
// No servo output is enabled until a joint is explicitly selected over USB.
constexpr uint8_t kServoPins[] = {2, 3, 4, 5};
constexpr uint8_t kJointCount = sizeof(kServoPins) / sizeof(kServoPins[0]);

// Start in a conservative range. Expand it explicitly, 100 us at a time,
// only while the servo moves freely. Absolute bounds are a final software cap.
constexpr int kInitialLowUs = 1200;
constexpr int kInitialHighUs = 1800;
constexpr int kAbsoluteLowUs = 500;
constexpr int kAbsoluteHighUs = 2500;
constexpr int kRangeExpansionUs = 100;
constexpr int kDefaultStepUs = 5;
constexpr int kMinimumStepUs = 1;
constexpr int kMaximumStepUs = 25;
constexpr size_t kLineCapacity = 48;

Servo activeServo;
char inputLine[kLineCapacity];
size_t inputLength = 0;
bool droppingLongLine = false;
int activeJoint = -1;
int pulseUs = 1500;
int lowLimitUs = kInitialLowUs;
int highLimitUs = kInitialHighUs;
int stepUs = kDefaultStepUs;

void printHelp() {
  Serial.println(F("Commands (send newline):"));
  Serial.println(F("  select 1..4  Attach only that joint, starting at 1500 us"));
  Serial.println(F("  +            Increase selected joint by the current step"));
  Serial.println(F("  -            Decrease selected joint by the current step"));
  Serial.println(F("  step 1..25   Set step size in microseconds"));
  Serial.println(F("  widen low    Lower the pulse bound by 100 us"));
  Serial.println(F("  widen high   Raise the pulse bound by 100 us"));
  Serial.println(F("  status       Show selected joint, pulse, and bounds"));
  Serial.println(F("  detach       Detach the active servo output"));
  Serial.println(F("  help         Show this list"));
  Serial.println(F("Search starts at 1200..1800 us; servo endpoints are 500..2500 us."));
  Serial.println(F("Expand only in small increments while movement remains free."));
}

void printStatus() {
  if (activeJoint < 0) {
    Serial.println(F("No joint selected; all servo outputs are detached."));
    return;
  }

  Serial.print(F("Joint "));
  Serial.print(activeJoint + 1);
  Serial.print(F(" on D"));
  Serial.print(kServoPins[activeJoint]);
  Serial.print(F(": pulse="));
  Serial.print(pulseUs);
  Serial.print(F(" us, allowed="));
  Serial.print(lowLimitUs);
  Serial.print(F(".."));
  Serial.print(highLimitUs);
  Serial.print(F(" us, step="));
  Serial.print(stepUs);
  Serial.println(F(" us"));
}

bool requireSelectedJoint() {
  if (activeJoint >= 0) return true;
  Serial.println(F("Select a joint first: select 1, select 2, select 3, or select 4."));
  return false;
}

void selectJoint(int oneBasedJoint) {
  if (oneBasedJoint < 1 || oneBasedJoint > kJointCount) {
    Serial.println(F("Invalid joint. Use select 1 through select 4."));
    return;
  }

  if (activeServo.attached()) activeServo.detach();
  activeJoint = oneBasedJoint - 1;
  pulseUs = 1500;
  lowLimitUs = kInitialLowUs;
  highLimitUs = kInitialHighUs;
  stepUs = kDefaultStepUs;

  // Servo.attach() starts at the Servo library's neutral pulse; immediately
  // command the explicitly tracked neutral value after attaching.
  activeServo.attach(kServoPins[activeJoint], kAbsoluteLowUs, kAbsoluteHighUs);
  activeServo.writeMicroseconds(pulseUs);
  Serial.println(F("Selected joint; the other three outputs are detached."));
  printStatus();
}

void moveBy(int direction) {
  if (!requireSelectedJoint()) return;
  const int requestedPulse = pulseUs + direction * stepUs;
  if (requestedPulse < lowLimitUs || requestedPulse > highLimitUs) {
    Serial.println(F("At the current pulse bound. Inspect the servo before using widen low/high."));
    printStatus();
    return;
  }

  pulseUs = requestedPulse;
  activeServo.writeMicroseconds(pulseUs);
  printStatus();
}

void widenLimit(bool lower) {
  if (!requireSelectedJoint()) return;
  if (lower) {
    lowLimitUs = max(kAbsoluteLowUs, lowLimitUs - kRangeExpansionUs);
  } else {
    highLimitUs = min(kAbsoluteHighUs, highLimitUs + kRangeExpansionUs);
  }
  printStatus();
}

void processCommand(char *line) {
  while (isspace(static_cast<unsigned char>(*line))) ++line;
  size_t length = strlen(line);
  while (length > 0 && isspace(static_cast<unsigned char>(line[length - 1]))) {
    line[--length] = '\0';
  }
  for (size_t i = 0; i < length; ++i) {
    line[i] = static_cast<char>(tolower(static_cast<unsigned char>(line[i])));
  }
  if (length == 0) return;

  char *command = strtok(line, " \t");
  char *argument = strtok(nullptr, " \t");
  char *extra = strtok(nullptr, " \t");

  if (strcmp(command, "help") == 0) {
    printHelp();
  } else if (strcmp(command, "status") == 0) {
    printStatus();
  } else if (strcmp(command, "select") == 0 && argument != nullptr && extra == nullptr) {
    char *end = nullptr;
    const long joint = strtol(argument, &end, 10);
    if (*end != '\0') {
      Serial.println(F("Use select 1 through select 4."));
      return;
    }
    selectJoint(static_cast<int>(joint));
  } else if (strcmp(command, "+") == 0 && argument == nullptr) {
    moveBy(1);
  } else if (strcmp(command, "-") == 0 && argument == nullptr) {
    moveBy(-1);
  } else if (strcmp(command, "step") == 0 && argument != nullptr && extra == nullptr) {
    char *end = nullptr;
    const long requestedStep = strtol(argument, &end, 10);
    if (*end != '\0' || requestedStep < kMinimumStepUs || requestedStep > kMaximumStepUs) {
      Serial.println(F("Step must be an integer from 1 to 25 microseconds."));
      return;
    }
    stepUs = static_cast<int>(requestedStep);
    printStatus();
  } else if (strcmp(command, "widen") == 0 && argument != nullptr && extra == nullptr) {
    if (strcmp(argument, "low") == 0) widenLimit(true);
    else if (strcmp(argument, "high") == 0) widenLimit(false);
    else Serial.println(F("Use widen low or widen high."));
  } else if (strcmp(command, "detach") == 0 && argument == nullptr) {
    if (activeServo.attached()) activeServo.detach();
    activeJoint = -1;
    Serial.println(F("Servo detached; all servo outputs are disabled."));
  } else {
    Serial.println(F("Unknown command. Type help."));
  }
}

void setup() {
  Serial.begin(115200);
  const unsigned long waitStarted = millis();
  while (!Serial && millis() - waitStarted < 3000) {}
  Serial.println(F("Four-joint servo endpoint calibration"));
  Serial.println(F("All servo outputs are detached at startup."));
  printHelp();
}

void loop() {
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\r') continue;
    if (c == '\n') {
      if (droppingLongLine) {
        Serial.println(F("Input line too long; command ignored."));
      } else {
        inputLine[inputLength] = '\0';
        processCommand(inputLine);
      }
      inputLength = 0;
      droppingLongLine = false;
    } else if (!droppingLongLine) {
      if (inputLength + 1 < kLineCapacity) inputLine[inputLength++] = c;
      else droppingLongLine = true;
    }
  }
}
