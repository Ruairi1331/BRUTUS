// Arduino GIGA Code written by Kevin & Ruairi

#pragma once // Avoid processing header file multiple times
#include <stdint.h>

enum class MotionCommand : uint8_t { Hold, Home, Forward, Side, Elbow, Grip, RightToLeft, LeftToRight };

// Translate commands into the text identifier used by JSON.
inline const char* motionCommandName(MotionCommand command) {
  switch (command) {
    case MotionCommand::Home: return "home";
    case MotionCommand::Forward: return "shoulder_rotation";
    case MotionCommand::Side: return "shoulder_lift";
    case MotionCommand::Elbow: return "elbow";
    case MotionCommand::Grip: return "hand_grip";
    case MotionCommand::RightToLeft: return "raised_right_to_left";
    case MotionCommand::LeftToRight: return "raised_left_to_right";
    default: return "hold";
  }
}

// Movement Classification
class MotionControl {
public:
  constexpr void reset() { // Resetting Motion controller
    armed = false;
    candidate = confirmed = MotionCommand::Hold;
    resetSweep();
  }

// Movement selection
  constexpr MotionCommand update(uint32_t now, const uint16_t (&level)[4], uint8_t valid, bool relaxed) {
    const bool elbow = (valid & 8) && level[3] >= 320;
    const bool neutral = relaxed && !elbow;
    const int dominant = neutral || elbow ? -1 : dominantChannel(level, valid);
    MotionCommand next = MotionCommand::Hold; // Default to holding the current position
    if (neutral) next = MotionCommand::Home; // Return home if the muscles are relaxed
    else if (armed && elbow) next = MotionCommand::Elbow; // Elbow movement has priority
    else if (armed && dominant == 1) next = MotionCommand::Grip; // A1 controls hand grip
    else if (armed && dominant == 0) next = MotionCommand::Forward; // A0 controls forward shoulder movement
    else if (armed && dominant == 2) next = MotionCommand::Side; // A2 controls sideways shoulder movement

    //Detecting Changes in movement
    if (candidate != next) {
      candidate = next; // Store the newly detected movement
      candidateSince = now; // Record when this movement was first detected
      confirmed = MotionCommand::Hold;
    }
    // Three frames in the original 20 Hz browser stream spanned about 100 ms.
    if (candidate != MotionCommand::Hold && now - candidateSince >= 100) {
      confirmed = candidate;
      if (confirmed == MotionCommand::Home) armed = true;
    }

    if (armed && !neutral && !elbow && dominant != 1 && (valid & 5) == 5) { // Enabling Sweep recognition
      updateSweep(now, level);
    } else {
      resetSweep();
    }
    return sweepCommand == MotionCommand::Hold ? confirmed : sweepCommand;
  }

private:
  enum class Side : uint8_t { None, Left, Right };
  bool armed = false;
  bool hasSweepActivity = false;
  uint32_t candidateSince = 0;
  uint32_t sideSince = 0;
  uint32_t lastSweepActivity = 0;
  MotionCommand candidate = MotionCommand::Hold;
  MotionCommand confirmed = MotionCommand::Hold;
  MotionCommand sweepCommand = MotionCommand::Hold;
  Side startSide = Side::None;
  Side candidateSide = Side::None;

  // Identifying the intended muscle
  static constexpr int dominantChannel(const uint16_t (&level)[4], uint8_t valid) {
    int channel = -1;
    int strongest = 0, runnerUp = 0; // Store the two highest activation values
    for (int i = 0; i < 4; ++i) { // Examine each EMG channel
      if (!(valid & (1 << i))) continue;
      if (level[i] > strongest) { // Check whether this is the strongest muscle
        runnerUp = strongest;
        strongest = level[i];
        channel = i;
      } else if (level[i] > runnerUp) {
        runnerUp = level[i];
      }
    }
    return strongest >= 320 && strongest - runnerUp >= 100 ? channel : -1; // Require sufficient strength and separation
  }

  // Clearing Gesture Recognition
  constexpr void resetSweep() { 
    startSide = candidateSide = Side::None;
    hasSweepActivity = false;
    sweepCommand = MotionCommand::Hold;
  }
  //Recognising sequential muscle contractions
  constexpr void updateSweep(uint32_t now, const uint16_t (&level)[4]) { 
    if (hasSweepActivity && now - lastSweepActivity > 500) resetSweep();
    const int a0 = level[0], a2 = level[2];
    if (a0 >= 235 || a2 >= 235) {
      hasSweepActivity = true;
      lastSweepActivity = now;
    }
    const int delta = a0 - a2;
    const bool leftLead = a0 >= 420 && a2 >= 120 && delta >= 100;
    const bool rightLead = a2 >= 420 && a0 >= (startSide == Side::Left ? 80 : 150) && delta <= -100;
    const Side side = level[1] > 500 ? Side::None :
                      leftLead ? Side::Left : rightLead ? Side::Right : Side::None;
    // Recording a change in direction
    if (side != candidateSide) {
      candidateSide = side;
      sideSince = now;
    }
    // Establishing the initial direction
    if (side == Side::None) return;
    if (startSide == Side::None && now - sideSince >= 450) {
      startSide = side;
    //Detecting the opposite direction
    } else if (startSide != Side::None && side != startSide && now - sideSince >= 180) {
      sweepCommand = side == Side::Left ? MotionCommand::RightToLeft : MotionCommand::LeftToRight;
      startSide = side;
    }
  }
};

//Robotic arm position control
// Joint order on the wire: lift, rotation, elbow, grip, horizontal sweep.
constexpr uint8_t JOINTS = 5;
struct ArmPose {
  int16_t angles[JOINTS] = {}; // Current joint positions
  int16_t targets[JOINTS] = {}; // Desired joint positions
  MotionCommand command = MotionCommand::Hold; // Current movement command
  const char* reason = "calibration_in_progress"; 

  // Maintaining the current position
  constexpr void hold(const char* explanation) {
    command = MotionCommand::Hold;
    reason = explanation;
    for (uint8_t i = 0; i < JOINTS; ++i) targets[i] = angles[i];
  }

  // Updating the robotic arm position
  constexpr void advance(MotionCommand requested, uint32_t elapsed) {
    // Handling an unclear movement command
    if (requested == MotionCommand::Hold) {
      hold("no_clear_command");
      return;
    }
    if ((requested == MotionCommand::Forward || requested == MotionCommand::Side) && angles[4] != 0) {
      hold("shoulder_needs_reset");
      return;
    }

    // Initialising movement targets
    command = requested;
    for (uint8_t i = 0; i < JOINTS; ++i) targets[i] = angles[i];
    const bool sweep = command == MotionCommand::RightToLeft || command == MotionCommand::LeftToRight;
    switch (command) { // Joint targets for each movement
      case MotionCommand::Forward: targets[1] = 9000; break;
      case MotionCommand::Side: targets[0] = 9000; break;
      case MotionCommand::Elbow: targets[2] = 13500; break;
      case MotionCommand::Grip: targets[3] = 9000; break;
      // Horizontal sweep targets
      case MotionCommand::RightToLeft: 
      case MotionCommand::LeftToRight:
        targets[0] = 0; // Return lift co-ordinate to 0
        targets[1] = command == MotionCommand::RightToLeft ? 8200 : 9000; // Maintain raised shoulder
        targets[4] = command == MotionCommand::RightToLeft ? 4500 : -9000; // Horizontal sweep
        break;
      case MotionCommand::Home:
        for (uint8_t i = 0; i < 4; ++i) targets[i] = 0; // Set first 4 joints to 0
        // Lower in the current plane before recentering the sweep joint.
        if (!angles[0] && !angles[1]) targets[4] = 0; // Recentre horizontal sweep once both shoulder co-ordinates reach 0
        break;
      default: break;
    }

    // Angular velocity and movement calculations
    const uint8_t speeds[JOINTS] = {60, 60, 60, 120, 90};
    const uint32_t dt = elapsed > 50 ? 50 : elapsed; // Limiting the elapsed time to 50ms to avoid large jumps in position
    bool moving = false;
    for (uint8_t i = 0; i < JOINTS; ++i) {
      const int delta = targets[i] - angles[i]; // Calculating the position error
      const int step = speeds[i] * dt / 10;  // Degrees per second to centidegrees per sample.
      angles[i] += delta > step ? step : delta < -step ? -step : delta; // Preventing target overshoot
      moving = moving || angles[i] != targets[i]; // Detecting whether movement remains
    }

    // Reporting movement status
    if (moving) reason = "";
    else if (command == MotionCommand::Home) {
      reason = angles[4] ? "" : "at_rest";
    } else reason = sweep ? "target_reached" : "joint_limit";
  }
};
