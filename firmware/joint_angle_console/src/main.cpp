#include <Arduino.h>
#include <Servo.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {

constexpr std::uint8_t kServoPins[] = {2, 3, 4, 5};
constexpr std::size_t kJointCount = sizeof(kServoPins) / sizeof(kServoPins[0]);
constexpr int kPulseAtZeroDegreesUs = 500;
constexpr int kPulseAt180DegreesUs = 2500;
constexpr float kMinimumAngleDegrees = 0.0f;
constexpr float kMaximumAngleDegrees = 180.0f;
constexpr std::size_t kInputCapacity = 96;

Servo servos[kJointCount];
float lastCommandedAngles[kJointCount]{};
bool hasCommandedAngles = false;
bool outputsAttached = false;
char inputLine[kInputCapacity];
std::size_t inputLength = 0;
bool droppingLongLine = false;

int pulseForDegrees(float degrees) {
  const float fraction = degrees / kMaximumAngleDegrees;
  return static_cast<int>(std::lround(
      kPulseAtZeroDegreesUs +
      fraction * (kPulseAt180DegreesUs - kPulseAtZeroDegreesUs)));
}

void printHelp() {
  Serial.println(F("Enter four servo shaft angles in degrees, comma-separated:"));
  Serial.println(F("  10, 30, 90, 180"));
  Serial.println(F("Order: joint 1 (D2), joint 2 (D3), joint 3 (D4), joint 4 (D5)."));
  Serial.println(F("Commands: status | detach | help"));
  Serial.println(F("Range: 0..180 degrees; 500..2500 us maps to 0..180 degrees."));
  Serial.println(F("Angles are servo shaft commands, not DH joint q angles."));
  Serial.println(F("No angle feedback is available; status reports commanded targets."));
}

void printStatus() {
  if (!hasCommandedAngles) {
    Serial.println(F("No angle tuple has been commanded yet."));
    Serial.println(outputsAttached ? F("Servo outputs: attached.")
                                   : F("Servo outputs: detached."));
    return;
  }

  Serial.print(F("Last commanded (not measured): "));
  for (std::size_t joint = 0; joint < kJointCount; ++joint) {
    if (joint != 0) Serial.print(F(", "));
    Serial.print(lastCommandedAngles[joint], 1);
    Serial.print(F(" deg / "));
    Serial.print(pulseForDegrees(lastCommandedAngles[joint]));
    Serial.print(F(" us"));
  }
  Serial.println();
  Serial.println(outputsAttached ? F("Servo outputs: attached.")
                                 : F("Servo outputs: detached."));
}

bool parseAngleTuple(char* line, float angles[kJointCount]) {
  char* cursor = line;
  for (std::size_t joint = 0; joint < kJointCount; ++joint) {
    while (*cursor == ' ' || *cursor == '\t') ++cursor;
    if (*cursor == '\0' || *cursor == ',') return false;

    char* end = nullptr;
    const float angle = std::strtof(cursor, &end);
    if (end == cursor || !std::isfinite(angle) ||
        angle < kMinimumAngleDegrees || angle > kMaximumAngleDegrees) {
      return false;
    }
    angles[joint] = angle;
    cursor = end;
    while (*cursor == ' ' || *cursor == '\t') ++cursor;

    if (joint + 1 < kJointCount) {
      if (*cursor != ',') return false;
      ++cursor;
    } else if (*cursor != '\0') {
      return false;
    }
  }
  return true;
}

void commandAngles(const float angles[kJointCount]) {
  int pulses[kJointCount]{};
  for (std::size_t joint = 0; joint < kJointCount; ++joint) {
    pulses[joint] = pulseForDegrees(angles[joint]);
  }

  // Validate all four values before attaching or commanding any servo.
  if (!outputsAttached) {
    for (std::size_t joint = 0; joint < kJointCount; ++joint) {
      servos[joint].attach(kServoPins[joint], kPulseAtZeroDegreesUs,
                           kPulseAt180DegreesUs);
    }
    outputsAttached = true;
  }

  for (std::size_t joint = 0; joint < kJointCount; ++joint) {
    servos[joint].writeMicroseconds(pulses[joint]);
    lastCommandedAngles[joint] = angles[joint];
  }
  hasCommandedAngles = true;

  Serial.print(F("Commanded: "));
  for (std::size_t joint = 0; joint < kJointCount; ++joint) {
    if (joint != 0) Serial.print(F(", "));
    Serial.print(lastCommandedAngles[joint], 1);
    Serial.print(F(" deg ("));
    Serial.print(pulses[joint]);
    Serial.print(F(" us)"));
  }
  Serial.println();
}

void detachServos() {
  if (outputsAttached) {
    for (std::size_t joint = 0; joint < kJointCount; ++joint) {
      servos[joint].detach();
    }
  }
  outputsAttached = false;
  Serial.println(F("All servo signal outputs detached. Servo power is still on."));
}

void processLine(char* line) {
  while (*line == ' ' || *line == '\t') ++line;
  std::size_t length = std::strlen(line);
  while (length > 0 && (line[length - 1] == ' ' || line[length - 1] == '\t')) {
    line[--length] = '\0';
  }
  if (length == 0) return;

  if (std::strcmp(line, "help") == 0 || std::strcmp(line, "HELP") == 0) {
    printHelp();
    return;
  }
  if (std::strcmp(line, "status") == 0 || std::strcmp(line, "STATUS") == 0) {
    printStatus();
    return;
  }
  if (std::strcmp(line, "detach") == 0 || std::strcmp(line, "DETACH") == 0) {
    detachServos();
    return;
  }

  float requestedAngles[kJointCount]{};
  if (!parseAngleTuple(line, requestedAngles)) {
    Serial.println(F("Invalid input. Enter exactly four comma-separated angles from 0 to 180, e.g. 10, 30, 90, 180."));
    Serial.println(F("No servo command was sent."));
    return;
  }
  commandAngles(requestedAngles);
}

}  // namespace

void setup() {
  Serial.begin(115200);
  const unsigned long waitStarted = millis();
  while (!Serial && millis() - waitStarted < 3000) {}

  Serial.println(F("Teensy 4.1 direct servo-angle console ready."));
  Serial.println(F("All servo outputs are detached until a valid angle tuple is entered."));
  printHelp();
}

void loop() {
  while (Serial.available() > 0) {
    const char character = static_cast<char>(Serial.read());
    if (character == '\r') continue;
    if (character == '\n') {
      if (droppingLongLine) {
        Serial.println(F("Input too long; command discarded."));
      } else {
        inputLine[inputLength] = '\0';
        processLine(inputLine);
      }
      inputLength = 0;
      droppingLongLine = false;
      continue;
    }

    if (!droppingLongLine) {
      if (inputLength + 1 < kInputCapacity) {
        inputLine[inputLength++] = character;
      } else {
        droppingLongLine = true;
      }
    }
  }
}
