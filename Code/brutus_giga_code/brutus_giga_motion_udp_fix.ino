// Arduino GIGA Code written by Kevin & Ruairi

//Libraries

#include <WiFi.h> // Allows WiFi Functionality 
#include <WiFiUdp.h> // Enables UDP communication through WiFi
#include <math.h> // Adds necessary math operations
#include <stdio.h> // Required for formatting
#include "motion_control.h" // Required Motion Control functions

//WiFi & Comminication Setup
const char WIFI_SSID[] = "Kev1n";
const char WIFI_PASSWORD[] = "Avengers!";
const IPAddress LAPTOP_IP(10,97,155,139);  // Specifies the IP address of the laptop the EMG signals are sent to
constexpr bool WIFI_TELEMETRY = true; // Allows the arduino to transmit data wirelessly
constexpr uint16_t PORT = 5025; // Defines which port to listen to for sensor data
constexpr uint8_t CHANNELS = 4;
const int INPUTS[CHANNELS] = {A0, A1, A2, A3}; // Defining which pins sensors are utilising
constexpr uint32_t SAMPLE_MS = 10;
constexpr uint32_t SEND_MS = 20;
constexpr int ADC_MAX = 4095; // Defines the max bits a 12 bit ADC can read (2^12 = 4096)
constexpr int HIGH_RAIL = 4010; // Mac limit before potential saturation error
constexpr uint8_t RUN = 10; // When RUN is set to 10, calibration finishes and normal operation begins

/* Sensor Data Variables/Structure
struct used to avoid redundant lines setting up the same variables for each of the 4 sensors. Instead we can use one section to set up all the variables, then split them into a channel for each sensor */

struct Channel {
  int raw = 0;
  float env = 0, total = 0, restMax = 0, peak = 0; // Float variables for filtered sensor reading, total readings during calibration, Max reading during rest calibration & Peak reading during movements
  float base = 0, span = 0, on = 0, off = 0, level = 0; // Average sensor value, range of peak to baseline, activation/deactivation thresholds, nomalised sensor level
  bool valid = false; // Indicates successful calibration
};

//Setup of Important Variables
Channel ch[CHANNELS]; // Creating a channel for each sensor where the previous variables can be used by each sensor independantly.
// Send the entire JSON datagram in one call. WiFiUDP buffers only 508 bytes.
UDPSocket udp; // Activate UDP for communication
SocketAddress laptop;
uint32_t boot = 0, seq = 0, calibrationRequest = 0, stopRequest = 0; // Counts number of packets sent across WiFi and reads what step of calibration is being requested.
uint32_t sampledAt = 0, networkAt = 0, attemptedAt = 0, stageAt = 0; // Previous sample, network update, connection attempt time and time current calibration stage started
unsigned restSamples = 0; // Number of samples during rest calibration
uint8_t stage = 0, valid = 0, fault = 0, neutralSamples = 0;
bool relaxed = false;
bool ready = false, started = false, socketOpen = false, attempted = false;
bool stopped = false;
MotionControl motionControl;
ArmPose arm;

// Clear Motion and resetting all movement states
void clearMotion(const char* reason) {
  ready = false; //Disable movement
  relaxed = false;
  neutralSamples = 0;
  motionControl.reset(); // Reset movement selection
  arm.hold(reason); // Request a hold, giving a reason for the restriction
}

// Sensor Calibration Start 
void startCalibration(uint32_t now) {
  started = true;
  stage = 0;
  stageAt = now;
  restSamples = 0;
  valid = 0;
  clearMotion(stopped ? "stop_latched" : "calibration_in_progress");
  for (Channel &c : ch) {
    c.total = c.restMax = c.peak = c.level = 0;
    c.valid = false;
  }
}

// Finishing Calibration and Validating Sensors, ensuring values from calibration are acceptable 
void finishCalibration() {
  // Reset calibration measurements for every sensor
  for (uint8_t n = 0; n < CHANNELS; ++n) {
    Channel &c = ch[n];
    c.base = restSamples ? c.total / restSamples : ADC_MAX; // The average sensor reading when relaxed
    c.span = c.peak - c.base;
    if (restSamples < 250 || c.span < 100 || c.peak >= HIGH_RAIL) continue;
    /* The system rejects sensors if:
    - There were insufficient resting measurements taken
    - The span of measurements is too small. 
    - The signal reaches the upper ADC 12-bit limit, indicating possible saturation.*/
    const float noise = (c.restMax - c.base + 20) / c.span;
    if (noise > 0.55f) continue;
    // Activation/Deactivation Thresholds:
    c.off = fmaxf(0.18f, noise);
    c.on = fmaxf(0.32f, c.off + 0.12f);
    // Marks Channel as Calibrated
    c.valid = true;
    valid |= (1u << n);
  }
  clearMotion(stopped ? "stop_latched" : "release_to_arm"); // Calls previous void for resetting movement states after calibration
}

// Collecting Readings for Calibration
void calibrate(uint32_t now) {
    // Stage 0 and odd stages last 4 seconds.
    // Remaining even stages last 3 seconds.
  const uint32_t duration = stage == 0 ? 4000 :
                            (stage == 1 || stage % 2 == 1) ? 4000 : 3000;
  // Determine whether the current stage has finished
  if (now - stageAt >= duration) {
    ++stage;
    stageAt = now;
    if (stage == RUN) { // Finished Calibration
      finishCalibration();
      return;
    }
  }

  if (stage == 1) { // Resting
    ++restSamples;
    for (Channel &c : ch) {
      c.total += c.env;
      c.restMax = fmaxf(c.restMax, c.env);
    }
  } else if (stage >= 3 && stage % 2 == 1) { //Movement
    const uint8_t n = (stage - 3) / 2;
    Channel &c = ch[n];
    c.peak = c.raw >= HIGH_RAIL ? ADC_MAX : fmaxf(c.peak, c.env);
  }
}

// Processing Movement from Sensor
void processMotion(uint32_t now, uint32_t elapsed) {
  bool neutral = true; // Initially all muscles are relaxed
  uint16_t levels[CHANNELS];
  for (uint8_t n = 0; n < CHANNELS; ++n) {
    Channel &c = ch[n];
    c.level = c.valid ? fminf(1, fmaxf(0, (c.env - c.base) / c.span)) : 0; // Sensor values are normalised to a range of 0 - 1
    levels[n] = uint16_t(c.level * 1000);
    if (c.valid && c.level > c.off) neutral = false; // Determine whether every valid muscle is relaxed
  }

  if (stopped || (fault & valid) || !valid) { // Prevent movement if a stop or relevant fault exists
    clearMotion(stopped ? "stop_latched" : fault & valid ? "input_rail_fault" : "no_calibrated_channels");
    return;
  }
  if (!ready) { // Requires 25 consecutive relaxed samples before arming
    neutralSamples = neutral ? neutralSamples + 1 : 0;
    ready = neutralSamples >= 25;
  }
  relaxed = neutral;
  if (ready) arm.advance(motionControl.update(now, levels, valid, relaxed), elapsed); // Update state if movement is enabled
  else arm.hold("release_to_arm");
}

// Reading Sensor Data
void sample(uint32_t now) {
  const uint32_t elapsed = now - sampledAt; // Calculate time since the previous measurement
  if (elapsed < SAMPLE_MS) return;
  sampledAt = now;
  if (elapsed > 100) { // Detect unexpected interruptions to sampling
    clearMotion(stopped ? "stop_latched" : "release_to_arm");
    if (started && stage != RUN) startCalibration(now);
  }
  fault = 0; // Clear the previous input fault bitmask
  for (uint8_t n = 0; n < CHANNELS; ++n) { // Reading analogue sensor inputs and coverting to digital signal
    Channel &c = ch[n];
    c.raw = analogRead(INPUTS[n]);
    c.env = elapsed > 100 ? c.raw : c.env + 0.5f * (c.raw - c.env);
    if (c.raw >= HIGH_RAIL) fault |= (1u << n); // Detect potential saturation
  }
  if (!started) return; // Do not process movements before calibration starts
  if (stage < RUN) calibrate(now); // Select calibration or normal operation
  else processMotion(now, elapsed);
}

int adcCount(float value) {
  return int(value + 0.5f);
}

// Formatting Sensor Data for Transmission
void sendState() {
  int env[CHANNELS], base[CHANNELS], restMax[CHANNELS], peak[CHANNELS];
  int activate[CHANNELS], release[CHANNELS];
  for (uint8_t n = 0; n < CHANNELS; ++n) {
    const Channel &c = ch[n];
    env[n] = adcCount(c.env);
    base[n] = restSamples ? adcCount(c.total / restSamples) : -1;
    restMax[n] = restSamples ? adcCount(c.restMax) : -1;
    peak[n] = stage >= 3 + 2 * n ? adcCount(c.peak) : -1;
    activate[n] = c.valid ? adcCount(c.base + c.span * c.on) : -1;
    release[n] = c.valid ? adcCount(c.base + c.span * c.off) : -1;
  }
  char packet[850]; // Creating JSON packet for sending signal between different coding languages
  const int bytes = snprintf(packet, sizeof(packet),
    "{\"v\":1,\"boot\":%lu,\"seq\":%lu,\"stage\":%u,\"valid\":%u,"
    "\"fault\":%u,\"ready\":%u,\"relaxed\":%u,\"elbow\":%d,\"grip\":%d,\"calRequest\":%lu,"
    "\"motion\":{\"command\":\"%s\",\"pause\":\"%s\",\"stopped\":%u,\"stopRequest\":%lu,"
    "\"angles\":[%d,%d,%d,%d,%d],\"targets\":[%d,%d,%d,%d,%d]},"
    "\"raw\":[%d,%d,%d,%d],\"level\":[%u,%u,%u,%u],"
    "\"cal\":{\"samples\":%u,\"filtered\":[%d,%d,%d,%d],\"baseline\":[%d,%d,%d,%d],"
    "\"restMax\":[%d,%d,%d,%d],\"peak\":[%d,%d,%d,%d],"
    "\"activate\":[%d,%d,%d,%d],\"release\":[%d,%d,%d,%d]}}",
    (unsigned long)boot, (unsigned long)seq++, unsigned(stage),
    unsigned(valid), unsigned(fault), unsigned(ready), unsigned(relaxed),
    int(arm.command == MotionCommand::Elbow), int(arm.command == MotionCommand::Grip),
    (unsigned long)calibrationRequest,
    motionCommandName(arm.command), arm.reason, unsigned(stopped), (unsigned long)stopRequest,
    arm.angles[0], arm.angles[1], arm.angles[2], arm.angles[3], arm.angles[4],
    arm.targets[0], arm.targets[1], arm.targets[2], arm.targets[3], arm.targets[4],
    ch[0].raw, ch[1].raw, ch[2].raw, ch[3].raw,
    unsigned(ch[0].level * 1000), unsigned(ch[1].level * 1000),
    unsigned(ch[2].level * 1000), unsigned(ch[3].level * 1000), restSamples,
    env[0], env[1], env[2], env[3], base[0], base[1], base[2], base[3],
    restMax[0], restMax[1], restMax[2], restMax[3], peak[0], peak[1], peak[2], peak[3],
    activate[0], activate[1], activate[2], activate[3], release[0], release[1], release[2], release[3]);
  if (bytes <= 0 || bytes >= int(sizeof(packet))) return; // Reject incorrectly formatted or oversized packets
  // If the socket is temporarily busy, send the next fresh state on schedule.
  udp.sendto(laptop, packet, size_t(bytes)); // Sends JSON packet using UDP, a simpler more suitable alternative to TCP communication. 
}

// Receiving Calibration & Stop requests from the simulation
void acceptControlRequest(uint32_t now) {
  SocketAddress sender; //Stores the IP address and port number of the device that transmitted the incoming UDP packet
  char command[32];
  const auto bytes = udp.recvfrom(&sender, command, sizeof(command)); /* - Check for an incoming UDP packet. 
  - Store the sender's address in 'sender' and the received message in the 'command' buffer.
  - Returns the number of bytes received or an error code.
  Reject the packet if:
  1. No data was received or a socket error occurred.
  2. The received data fills or exceeds the buffer.
  3. The sender is using an unexpected UDP port.
  4. The sender does not match the configured laptop address.*/ 
  if (bytes <= 0 || size_t(bytes) >= sizeof(command) || sender.get_port() != PORT || sender != laptop) return;
  command[bytes] = '\0';
  unsigned long targetBoot = 0, request = 0;
  char trailing;
  if (sscanf(command, "CAL %lu %lu %c", &targetBoot, &request, &trailing) == 2) { // Attempt to interpret the message as a calibration request. Expected format: CAL <boot ID> <request ID>
    if (targetBoot != boot || !request || request == calibrationRequest || stage != RUN || stopped) return;
    calibrationRequest = request;
    startCalibration(now); // Restart the EMG calibration procedure
  } else {
    unsigned flag = 0; // Store the requested software stop state. 0 = release stop, 1 = activate stop.
    if (sscanf(command, "STOP %lu %lu %u %c", &targetBoot, &request, &flag, &trailing) != 3 || // Attempt to interpret the message as a stop request. Expected format: STOP <boot ID> <request ID> <flag>
        targetBoot != boot || !request || request == stopRequest || flag > 1) return;
    stopRequest = request; // Record the accepted software stop request.
    stopped = flag != 0;
    clearMotion(stopped ? "stop_latched" : stage < RUN ? "calibration_in_progress" : "release_to_arm"); // Reset the motion controller and hold the virtual arm.
  }
}

// UDP communication and WiFi Management between devices
void serviceNetwork(uint32_t now) {
  if (now - networkAt < SEND_MS) return;
  networkAt = now;
  if (WiFi.status() != WL_CONNECTED) { // Checks connection and attempts to reconnect to WiFi if disconnected
    if (socketOpen) { // If disconnected from WiFi, closes UDP communication, resets movement states and resets calibration
      udp.close();
      socketOpen = false;
      clearMotion(stopped ? "stop_latched" : stage < RUN ? "calibration_in_progress" : "release_to_arm");
      if (stage != RUN) started = false;
    }
    if (!attempted || now - attemptedAt >= 5000) { // Retry Wi-Fi connection every five seconds
      attempted = true;
      WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
      attemptedAt = millis();  // WiFi.begin can block during reconnect.
    }
    return;
  }
  if (!socketOpen) { // If Wi-Fi is connected but the UDP socket has not yet been established, initialise the socket.
    if (udp.open(WiFi.getNetwork()) != NSAPI_ERROR_OK) return; // Open the UDP socket using the network interface provided by the Arduino GIGA's Wi-Fi library.
    if (udp.bind(PORT + 1) != NSAPI_ERROR_OK) { // Bind the UDP socket to port 5026.
      udp.close();
      return;
    }
    udp.set_blocking(false); // Configure the UDP socket for non-blocking operation. Packet reception will not wait indefinitely for data, allowing EMG signal processing to continue.
    const uint8_t laptopBytes[] = {LAPTOP_IP[0], LAPTOP_IP[1], LAPTOP_IP[2], LAPTOP_IP[3]};
    laptop = SocketAddress(laptopBytes, NSAPI_IPv4, PORT);
    socketOpen = true; // Record that the UDP socket is successfully established.
    Serial.print("GIGA IPv4: ");
    Serial.println(WiFi.localIP());  // Optional USB diagnostics with electrodes detached.
    if (!boot) { // Generate a startup session identifier
      boot = micros();
      for (Channel &c : ch) boot = boot * 33u ^ uint32_t(c.raw);
      if (!boot) boot = 1;
    }
    if (!started) startCalibration(millis()); // Start calibration if it has not already been initiated
  }
  acceptControlRequest(millis()); // Check for incoming recalibration or software stop requests.
  sendState();
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  if (!WIFI_TELEMETRY) startCalibration(millis());
}

// Independent system testing
void reportStandalone() {
  static uint8_t previousStage = UINT8_MAX;
  static MotionCommand previousCommand = MotionCommand::Hold;
  if (stage != previousStage) { // Only print when calibration stage changes
    previousStage = stage;
    if (stage <= 1) Serial.println("Calibration: relax all channels.");
    else if (stage == RUN) Serial.println("Calibration finished. Relax to arm.");
    else {
      Serial.print(stage % 2 ? "Contract A" : "Get ready for A");
      Serial.println((stage - 2) / 2);
    }
  }
  if (arm.command != previousCommand) { // Only print when the selected movement changes
    previousCommand = arm.command;
    Serial.println(motionCommandName(arm.command));
  }
}

void loop() {
  sample(millis());
  if (WIFI_TELEMETRY) serviceNetwork(millis());
  else reportStandalone();
}
