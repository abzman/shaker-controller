// Shaker controller for ATmega168 Arduinos
//
// Runs the shaker that knocks dust off the filter bags of a dust collector.
//
//   fan running -> fan off -> wait -> motor forward -> pause -> motor reverse -> idle
//
// Everything is driven by the filtered on/off state of the fan. No interrupts
// or edge detection are used, so a noise spike cannot start or stop anything.
//
//   - Fan on, at any time: both relays off and the timers reset.
//   - Fan off after it has been running: one shake cycle.
//   - Then idle until the fan has run again. Also idle at power-up.
//
// Input circuit (PC817 optoisolator). Do not join the two grounds.
//
//   24 V SIDE                             PC817                ARDUINO SIDE
//                                       .-------.
//   Signal ---[R1 4.7k]---+-------+---1-| o     |-4---+-----+------- pin 2
//                         |       |     |       |     |     |
//               D1 1N4148 ^      R3     | LED > |    C1     '-[R2 10k]- 5V
//             (stripe up) |      1k     |       |  100nF
//                         |       |     |       |     |
//   24 V side ground -----+-------+---2-|       |-3---+------------- GND
//                                       '-------'
//
// The optoisolator inverts the signal: 24 V on reads LOW, 24 V off reads HIGH.
// R3 and C1 reject electrical noise. Mount C1 close to the Arduino.
//
// Relay circuit (SunFounder 4-channel 5 V relay board, inputs active LOW).
// Leave the JD-VCC jumper on. Never put 12 V on the board's VCC or JD-VCC.
//
//   Arduino 5V    -> VCC         Arduino GND   -> GND
//   Arduino pin 3 -> IN1         Arduino pin 4 -> IN2
//
//   12 V + ---- COM1   NO1 ------------- forward relay coil --- 12 V -
//                      NC1 --- COM2
//                              NO2 ----- reverse relay coil --- 12 V -
//
// Feeding COM2 from NC1 means the reverse coil cannot get power while the
// forward channel is on. Fit a 1N4007 across each 12 V DC coil, stripe to +.

// ---------- settings ----------

const uint8_t FAN_SIGNAL_PIN = 2;
const uint8_t FAN_ON_LEVEL   = LOW;         // level at the pin while the 24 V signal is on
const uint8_t FORWARD_RELAY  = 3;
const uint8_t REVERSE_RELAY  = 4;
const uint8_t RELAY_ON       = LOW;         // LOW for the SunFounder board; HIGH for active-high boards

const uint32_t START_DELAY_MS = 75000;      // fan off to motor forward
const uint32_t FORWARD_MS     = 5000;       // forward run time
const uint32_t PAUSE_MS       = 1000;       // both relays off; the motor must stop within this time
const uint32_t REVERSE_MS     = 5000;       // reverse run time

const uint16_t DEBOUNCE_MS = 250;           // how long the signal must hold before a change counts

const uint8_t RUNNING_LED = LED_BUILTIN;    // on from fan off until the shake cycle ends (pin 13)

// ------------------------------

enum State { IDLE, FAN_RUNNING, START_DELAY, MOTOR_FORWARD, PAUSE, MOTOR_REVERSE };
State state;
uint32_t stateStart;

void enter(State next)
{
    state = next;
    stateStart = millis();

    bool forward = (state == MOTOR_FORWARD);
    bool reverse = (state == MOTOR_REVERSE);
    digitalWrite(FORWARD_RELAY, forward ? RELAY_ON : !RELAY_ON);
    digitalWrite(REVERSE_RELAY, reverse ? RELAY_ON : !RELAY_ON);
    digitalWrite(RUNNING_LED, state >= START_DELAY);
}

// Filtered fan state. Samples the pin once per millisecond and counts up while
// it reads on, down while it reads off. The state changes only when the count
// gets all the way to the other end, so spikes and chatter cancel out.
bool fanIsOn()
{
    static uint16_t count = 0;
    static bool on = false;
    static uint32_t lastSample = 0;

    uint32_t now = millis();
    if (now != lastSample) {
        lastSample = now;
        if (digitalRead(FAN_SIGNAL_PIN) == FAN_ON_LEVEL) {
            if (count < DEBOUNCE_MS) count++;
        } else {
            if (count > 0) count--;
        }
        if (count == DEBOUNCE_MS) on = true;
        else if (count == 0) on = false;
    }
    return on;
}

void setup()
{
    enter(IDLE);                            // sets both relays off before their pins are enabled
    pinMode(FORWARD_RELAY, OUTPUT);
    pinMode(REVERSE_RELAY, OUTPUT);
    pinMode(RUNNING_LED, OUTPUT);

    // The optoisolator can only pull the pin low, so it always needs a pull-up.
    pinMode(FAN_SIGNAL_PIN, INPUT_PULLUP);
}

void loop()
{
    if (fanIsOn()) {                        // fan on always wins: relays off, timers reset
        if (state != FAN_RUNNING) enter(FAN_RUNNING);
        return;
    }

    uint32_t elapsed = millis() - stateStart;
    switch (state) {
    case IDLE:          break;              // nothing to do until the fan has run
    case FAN_RUNNING:   enter(START_DELAY); break;
    case START_DELAY:   if (elapsed >= START_DELAY_MS) enter(MOTOR_FORWARD); break;
    case MOTOR_FORWARD: if (elapsed >= FORWARD_MS)     enter(PAUSE);         break;
    case PAUSE:         if (elapsed >= PAUSE_MS)       enter(MOTOR_REVERSE); break;
    case MOTOR_REVERSE: if (elapsed >= REVERSE_MS)     enter(IDLE);          break;
    }
}
