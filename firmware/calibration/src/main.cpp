#include <Arduino.h>
#include <Servo.h>

#include <cstdint>
#include <cstddef>
#include <cstdlib>
#include <cstring>

namespace {

constexpr std::uint8_t kJointPins[] = {2, 3, 4, 5};
constexpr std::size_t kJointCount = sizeof(kJointPins) / sizeof(kJointPins[0]);

// Deliberately narrow window around the nominal center pulse for checking
// mounted-joint direction only. The project endpoints (500 us = 0 degrees,
// 2500 us = 180 degrees) were confirmed separately by the user's test sketch.
constexpr int kPulseMinUs = 1450;
constexpr int kPulseCenterUs = 1500;
constexpr int kPulseMaxUs = 1550;
constexpr int kMaxStepUs = 10;

Servo joints[kJointCount];
int selectedJoint = -1;
int currentPulseUs = kPulseCenterUs;
char inputLine[48];
std::size_t inputLength = 0;

bool parseInteger(const char* text, long& value) {
  if (text == nullptr || *text == '\0') {
    return false;
  }
  char* end = nullptr;
  value = std::strtol(text, &end, 10);
  return end != text && *end == '\0';
}

void detachAll() {
  for (std::size_t i = 0; i < kJointCount; ++i) {
    if (joints[i].attached()) {
      joints[i].detach();
    }
  }
  selectedJoint = -1;
}

void printHelp() {
  Serial.println("Servo signal calibration commands:");
  Serial.println("  select 1..4  attach only that joint at 1500 us");
  Serial.println("  step +/-N    nudge selected joint by at most 10 us");
  Serial.println("  center       command selected joint to 1500 us");
  Serial.println("  status       show selected joint and current pulse");
  Serial.println("  detach       stop sending servo pulses");
  Serial.println("Initial pulse window: 1450..1550 us; step limit: 10 us.");
  Serial.println("Project endpoints: 500 us = 0 deg; 2500 us = 180 deg.");
  Serial.println("Use this narrow-window sketch for direction checks only.");
}

void selectJoint(long jointNumber) {
  if (jointNumber < 1 || jointNumber > static_cast<long>(kJointCount)) {
    Serial.println("Select joint 1, 2, 3, or 4.");
    return;
  }

  detachAll();
  selectedJoint = static_cast<int>(jointNumber - 1);
  joints[selectedJoint].attach(kJointPins[selectedJoint], kPulseMinUs,
                               kPulseMaxUs);
  currentPulseUs = kPulseCenterUs;
  joints[selectedJoint].writeMicroseconds(currentPulseUs);

  Serial.print("Joint ");
  Serial.print(jointNumber);
  Serial.print(" selected on pin D");
  Serial.print(kJointPins[selectedJoint]);
  Serial.println(" at 1500 us. Only this joint is receiving signal pulses.");
}

void stepSelectedJoint(long deltaUs) {
  if (selectedJoint < 0) {
    Serial.println("Select a joint first.");
    return;
  }
  if (deltaUs < -kMaxStepUs || deltaUs > kMaxStepUs) {
    Serial.println("A step must be between -10 and +10 us.");
    return;
  }

  const long nextPulse = currentPulseUs + deltaUs;
  if (nextPulse < kPulseMinUs || nextPulse > kPulseMaxUs) {
    Serial.println("That step exceeds the 1450..1550 us test window.");
    return;
  }

  currentPulseUs = static_cast<int>(nextPulse);
  joints[selectedJoint].writeMicroseconds(currentPulseUs);
  Serial.print("Joint ");
  Serial.print(selectedJoint + 1);
  Serial.print(" pulse: ");
  Serial.print(currentPulseUs);
  Serial.println(" us");
}

void handleCommand(char* line) {
  char* command = std::strtok(line, " \t");
  if (command == nullptr) {
    return;
  }

  if (std::strcmp(command, "help") == 0) {
    printHelp();
  } else if (std::strcmp(command, "select") == 0) {
    char* argument = std::strtok(nullptr, " \t");
    long jointNumber = 0;
    if (!parseInteger(argument, jointNumber)) {
      Serial.println("Usage: select 1..4");
      return;
    }
    selectJoint(jointNumber);
  } else if (std::strcmp(command, "step") == 0) {
    char* argument = std::strtok(nullptr, " \t");
    long deltaUs = 0;
    if (!parseInteger(argument, deltaUs)) {
      Serial.println("Usage: step +10 or step -10");
      return;
    }
    stepSelectedJoint(deltaUs);
  } else if (std::strcmp(command, "center") == 0) {
    if (selectedJoint < 0) {
      Serial.println("Select a joint first.");
      return;
    }
    currentPulseUs = kPulseCenterUs;
    joints[selectedJoint].writeMicroseconds(currentPulseUs);
    Serial.println("Selected joint commanded to 1500 us.");
  } else if (std::strcmp(command, "status") == 0) {
    if (selectedJoint < 0) {
      Serial.println("No joint selected; all servo signals are detached.");
    } else {
      Serial.print("Joint ");
      Serial.print(selectedJoint + 1);
      Serial.print(" on D");
      Serial.print(kJointPins[selectedJoint]);
      Serial.print(" at ");
      Serial.print(currentPulseUs);
      Serial.println(" us");
    }
  } else if (std::strcmp(command, "detach") == 0) {
    detachAll();
    Serial.println("All servo signals detached.");
  } else {
    Serial.println("Unknown command. Type help.");
  }
}

void readSerialCommands() {
  while (Serial.available() > 0) {
    const char character = static_cast<char>(Serial.read());
    if (character == '\r') {
      continue;
    }
    if (character == '\n') {
      inputLine[inputLength] = '\0';
      handleCommand(inputLine);
      inputLength = 0;
      continue;
    }
    if (inputLength < sizeof(inputLine) - 1) {
      inputLine[inputLength++] = character;
    } else {
      inputLength = 0;
      Serial.println("Command too long; line cleared.");
    }
  }
}

}  // namespace

void setup() {
  Serial.begin(115200);
  Serial.println("Standalone Teensy 4.1 servo calibration tool");
  Serial.println("No servo signals are sent until you select a joint.");
  Serial.println("Button pin D6 is unused. Joint signals: D2-D5.");
  printHelp();
}

void loop() {
  readSerialCommands();
}
