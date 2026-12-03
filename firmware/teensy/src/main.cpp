#include <Arduino.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>

#include "firmware_config.h"
#include "hardware_math.h"
#include "pid_controllers.h"
#include "safety_controller.h"
#include "truck_hardware.h"
//set up unamed name space, can't be accessed from outside the file, named namespaces can be accessed from outside
namespace {
char command_buffer[firmware_config::kCommandBufferSize] = {};
size_t command_length = 0;
bool discard_line = false;
bool heartbeat_enabled = true;
bool software_estop = false; //main.cpp estop latch (set once until explicitly cleared), set to true when "ESTOP" command is received, cleared when "CLEAR" command is received.
uint32_t boot_ms = 0; //boot_ms stores a time since startup so the firmware can measure how long the ESC has been waiting at neutral before allowing ARM.
uint32_t last_heartbeat_ms = 0;
uint32_t last_led_ms = 0;
uint32_t last_report_ms = 0;
int32_t last_report_count = 0;
//create instance of controllers 
PidControllers controllers;
SafetyController safety(controllers);
//creates instance of hardware code that reades encoder feeback and writes to ESC and servo
TruckHardware hardware;

//returns the name (address of first char in string "SPEED_PID" or "OPEN_LOOP") of the current mode based on the encoder configuration speed_pid if encoder is configured, otherwise "OPEN_LOOP"
const char* modeName() {
  return firmware_config::kEncoderMetresPerCount > 0.0 ? "SPEED_PID" : "OPEN_LOOP";
}

/*
Sends response back to Xavier over serial. 
The reponse is only send if there is enough space in the serial buffer to send the entire response.
The message ends with a newline character. If the serial buffer is full, the message is dropped.
skip the sending the message to prevent delay from checking watchdog or setting throttle to neutral. 
status reports and heard hearts are priotized over sending messages.
if xavier receives no reponse it will treat result as unkown.
*/

void reply(const char* text) {
  const size_t length = std::strlen(text); //measure the length of the text to be sent
  if (Serial && Serial.availableForWrite() >= static_cast<int>(length + 1)) { // checks if serial is connected and if the serial buffer has room for the message and the newline character.
    Serial.write(reinterpret_cast<const uint8_t*>(text), length); //send the messsage 
    Serial.write('\n');//send the newline character making the end of the message
  }
}
//reads trucks feedback and check if driving is allowed then sends commands to the actuators
void applySafety() {
  const uint32_t now = millis(); //read current time in ms
  hardware.sample(now); //sample the hardware to get the current speed and encoder count
  safety.setEmergencyStop(software_estop); //update the safety controller with the current E-stop state (true or false from serial commands)
  if (!Serial && (safety.mayDrive() || safety.state() == SafetyState::kArmed))
    safety.disarm(); //disarm the safety controller if serial is not connected and the truck is armed or allowed to drive
  safety.update(hardware.speed(), now); //update the safety controller with the current speed and time
  hardware.writeOutputs(safety.throttleCommand(), safety.steeringCommand()); //write the outputs to the actuators (truck_hardware.cpp)
}
//builds and sends current status of the truck to xavier.
void printStatus() {
  char line[320];
  std::snprintf(line, sizeof(line),
    "STATUS uptime_ms=%lu safety_state=%s throttle_cmd=%.4f steering_cmd=%.4f heartbeat=%s "
    "actuators=ENABLED mode=%s encoder_count=%ld speed_mps=%.5f esc_us=%d servo_us=%d",
    static_cast<unsigned long>(millis()), safety.stateName(), safety.throttleCommand(),
    safety.steeringCommand(), heartbeat_enabled ? "ON" : "OFF", modeName(),
    static_cast<long>(hardware.count()), hardware.speed(), hardware.escPulse(), hardware.servoPulse());
  reply(line); //send the status message
}
/*handleCommand takes a command string and executes the appropriate action based on the command. 
It handles commands like PING, INFO, STATUS, HEARTBEAT ON/OFF, ARM, CLEAR, DISARM, ESTOP, CMD, and FEEDBACK. 
It also handles unknown commands and malformed or too long commands.
std::strcmp uses the string compare function from the C++ standard library.
*/
void handleCommand(const char* command) {
  if (std::strcmp(command, "PING") == 0) { //compares if command is exactly equal to "PING" (returns 0 if equal),
    reply("PONG");
  } else if (std::strcmp(command, "INFO") == 0) { //prints the firmware name, version, and mode to xavier.
    char line[160];
    std::snprintf(line, sizeof(line), "INFO name=%s version=%s actuators=ENABLED mode=%s",
      firmware_config::kFirmwareName, firmware_config::kFirmwareVersion, modeName());
    reply(line);
  } else if (std::strcmp(command, "STATUS") == 0) { //prints the current status of the truck to xavier, including uptime, safety state, throttle and steering commands, heartbeat status, actuators status, mode, encoder count, speed, and ESC and servo pulse widths.
      printStatus();
  } else if (std::strcmp(command, "HEARTBEAT ON") == 0) { //enable heartbeat messages to be sent to xavier
      heartbeat_enabled = true;
      reply("OK HEARTBEAT ON");
  } else if (std::strcmp(command, "HEARTBEAT OFF") == 0) { //disable heartbeat messages to be sent to xavier
      heartbeat_enabled = false;
      reply("OK HEARTBEAT OFF");
  } else if (std::strcmp(command, "ARM") == 0) {  //arms the safety controller if the truck has been running for longer than the ESC's startup time. If not, reject the command and send a message.
      if (millis() - boot_ms < firmware_config::kEscStartupNeutralMs) { // check if time after neutral was commanded is less than the ESC's startup time (kEscStartupNeutralMs).
        reply("ERR ARM_REJECTED STARTUP_NEUTRAL"); //If so, reject the ARM command and send an error message back to xavier.
    } else {
      reply(safety.arm(millis()) ? "OK ARMED" : "ERR ARM_REJECTED"); // checks if safety controller successfully arms (returns as true), then send "OK ARMED" otherwise send "ERR ARM_REJECTED".
    }
  } else if (std::strcmp(command, "CLEAR") == 0) { //clear faults and reset main.cpp's estop latch.
      // Explicit operator release of the software latch; no physical E-stop exists.
      software_estop = false;
      safety.setEmergencyStop(false); //clear internal E-stop state in the safety controller
      safety.clearFaults(); //set state to disarmed and reset the safety controller.
      applySafety();
      reply("OK FAULTS_CLEARED");
  } else if (std::strcmp(command, "DISARM") == 0) { //disarm the safety controller and send a message back to xavier
      safety.disarm();
      applySafety();
      reply("OK DISARMED");
  } else if (std::strcmp(command, "ESTOP") == 0) { //set ESTOP equal to true. and use applySafety to update the safety controller and actuators. then send a message back to xavier.
      software_estop = true;
      applySafety();
      reply("OK ESTOP_LATCHED");
  } else if (std::strncmp(command, "CMD", 3) == 0) {  //check if first 3 characters are CMD
      double speed = 0.0, angle = 0.0;
      char trailing = '\0';
      const bool parsed = std::sscanf(command, "CMD %lf %lf %c", &speed, &angle, &trailing) == 2; //assigns parsed to true if the number of assigned variables is 2. otherwise false. sscanf assign values from cmd to variables and returns the number of assignments made.
      const bool accepted = parsed && safety.acceptCommand(speed, angle, millis()); //pass the parsed speed and angle values to the safety controller's acceptCommand function, which returns true if the command is valid and accepted, or false if it is invalid or rejected.
      applySafety(); //update the safety controller and actuators based on the new command values
      reply(accepted ? "OK COMMAND_ACCEPTED" : "ERR COMMAND_REJECTED"); // If the command is accepted, send "OK COMMAND_ACCEPTED" back to xavier; otherwise, send "ERR COMMAND_REJECTED".
  } else if (std::strncmp(command, "FEEDBACK", 8) == 0) { // provding simulated feedback is not implemented in this firmware, send an error message back to xavier.
      reply("ERR SIMULATED_FEEDBACK_DISABLED");
  } else if (command[0]) { // If the first character of the command string is not empty and the commannd does not match previosuly defined commands, send an error message back to xavier.
      reply("ERR UNKNOWN_COMMAND");
  }
}

// gets serial commands from the xavier and assembles this text (stored in command_buffer). 
// Also passes commands to handleCommand function to read and process.
void pollSerial() {
  // Bound work per loop so a continuous sender cannot starve the watchdog.
  for (size_t i = 0; i < firmware_config::kCommandBufferSize && Serial.available(); ++i) {
    const char incoming = static_cast<char>(Serial.read());
    if (incoming == '\r') continue;
    //send command if there new line
    if (incoming == '\n') {
      if (!discard_line) {
        command_buffer[command_length] = '\0';
        handleCommand(command_buffer);
      }
      command_length = 0;
      discard_line = false;
      //storing the character if theres no new line
    } else if (!discard_line) {
      
      //check for invalid input or full buffer and handle rejected line
      if (incoming == '\0' || command_length >= sizeof(command_buffer) - 1) {
        discard_line = true;
        command_length = 0;
        safety.disarm();
        applySafety();
        reply("ERR MALFORMED_OR_TOO_LONG");
      } else {
        //store the vald character
        command_buffer[command_length++] = incoming;
      }
    }
  }
}
}  // namespace

void setup() {
  hardware.begin();  // Establish neutral outputs before serial initialization.
  controllers.begin();
  safety.begin();
  boot_ms = millis();
  pinMode(firmware_config::kStatusLedPin, OUTPUT);
  Serial.begin(firmware_config::kSerialBaud);
}

void loop() {
  applySafety(); // apply safety checks and update actuators based on current state and commands
  pollSerial(); // Read and process any incoming commands from Jetson Xavier.
  applySafety();
  const uint32_t now = millis();

  //blink status LED after toggle period
  if (now - last_led_ms >= firmware_config::kLedTogglePeriodMs) {
    last_led_ms = now;
    digitalWrite(firmware_config::kStatusLedPin, !digitalRead(firmware_config::kStatusLedPin));
  }
  
  //encoder status report
  if (now - last_report_ms >= firmware_config::kEncoderReportMs) {
    last_report_ms = now;
    const int32_t count = hardware.count();
    const int32_t delta = countDelta(count, last_report_count);
    last_report_count = count;
    char line[128];
    std::snprintf(line, sizeof(line), "ENCODER count=%ld delta=%ld direction=%s",
      static_cast<long>(count), static_cast<long>(delta),
      delta > 0 ? "FORWARD" : delta < 0 ? "REVERSE" : "STOP");
    reply(line);
  }
  //sends heartbeat messages

  if (heartbeat_enabled && now - last_heartbeat_ms >= firmware_config::kHeartbeatPeriodMs) {
    last_heartbeat_ms = now;
    char line[64];
    std::snprintf(line, sizeof(line), "HEARTBEAT %lu", static_cast<unsigned long>(now));
    reply(line);
  }
}
