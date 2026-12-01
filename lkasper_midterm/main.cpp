/*
 * Name: Lauren M Kasper
 * Assignment: BIEN 4280 Midterm - BMM150 Magnetometer
 * Date: 11/16/2026
 * Overview:
 * 1. Initialize the BMM150 and verify its Chip ID over I2C (inside the
 *    'magnometer' thread).
 * 2. Read X, Y, and Z magnetic-field measurements every 100 ms.
 * 3. Calculate an eight-point compass direction and control blue/green LEDs.
 * 4. Monitor the Z-axis relative to a horizontal startup calibration and
 *    blink the red LED when the reading changes beyond a threshold.
 *
 * SIMPLIFIED CALIBRATION (one guided step):
 *   a) Hold the board flat and still for ~2 s  -> Z baseline for tilt.
 *   b) Rotate the board slowly, flat, one full circle -> X/Y offsets.
 *      It finishes by itself once no new min/max appears for 3 s.
 * LED feedback during calibration:
 *   green blinking = hold still, blue blinking = rotate,
 *   3 green blinks = success, long red = a step failed.
 */

#include "mbed.h"
#include "USBSerial.h"
#include <cmath>
#include <cstdint>

// BMM150's 7-bit I2C address is 0x10.
// Mbed expects the address shifted left by one bit.
#define BMM150_ADDR (0x10 << 1)

// I2C pins.
#define SDA_PIN P0_14
#define SCL_PIN P0_15

// BMM150 register addresses.
#define CHIP_ID_REG 0x40
#define POWER_REG   0x4B
#define MODE_REG    0x4C
#define DATA_REG    0x42
#define XY_REG      0x51
#define Z_REG       0x52

// The BMM150 should return this chip ID.
#define EXPECTED_CHIP_ID 0x32

// The LEDs on this board are active-low: LOW turns an LED on.
#define LED_GREEN (1u << 16)  // P0.16
#define LED_BLUE  (1u << 6)   // P0.06
#define LED_RED   (1u << 24)  // P0.24

// nRF52840 GPIO register addresses for port 0.
#define OUTSET (*(volatile uint32_t*)0x50000508)
#define OUTCLR (*(volatile uint32_t*)0x5000050C)
#define DIRSET (*(volatile uint32_t*)0x50000518)

// Event flags shared between main and the magnometer thread.
#define MEASURE_EVENT (1u << 0)   // set by the 100 ms ticker
#define INIT_SUCCESS  (1u << 1)   // set by the thread when handshake passes
#define INIT_FAILURE  (1u << 2)   // set by the thread when handshake fails

// Overflow axis bits (set by read_BMM150 for diagnostics).
#define OVF_X (1u << 0)
#define OVF_Y (1u << 1)
#define OVF_Z (1u << 2)

// ---------------------------------------------------------------------
// Settings
// ---------------------------------------------------------------------
const uint32_t PWM_PERIOD = 20;              // software PWM steps
const float HEADING_OFFSET_DEG = 0.0f;       // align board axes with North
const uint8_t MODE_10HZ = 0x00;              // normal mode, 10 Hz

const float FILTER_ALPHA = 0.3f;
const float DIRECTION_HYSTERESIS_DEG = 8.0f;

// Tilt detection
const int TILT_THRESHOLD = 60;
const int TILT_CLEAR_THRESHOLD = 40;

// Z baseline (hold still) step
const int Z_CAL_SAMPLES = 20;
const int Z_CAL_MAX_ATTEMPTS = 100;
const int Z_CAL_MIN_VALID = (Z_CAL_SAMPLES * 3) / 4;   // 75% of readings

// Spin calibration step
const int SPIN_MAX_TIME_MS = 20000;     // give up after this long
const int SPIN_MIN_TIME_MS = 6000;      // never finish earlier than this
const int SPIN_SETTLE_MS = 3000;        // finish after no new min/max for this long
const int SPIN_EXPAND_TOL = 3;          // counts a min/max must grow to count as "new"
const int SPIN_MIN_SPAN = 60;           // min (max-min) on BOTH axes to accept
const int SPIN_MIN_SAMPLES = 20;

// Stale reads (100 ms each) before the sensor is re-armed (~2 s).
const int STALE_LIMIT = 20;

// How often the LED thread prints a brightness line.
const int BRIGHTNESS_LOG_INTERVAL_MS = 500;

// Print an overflow warning only every Nth overflow so serial isn't flooded.
const int OVERFLOW_PRINT_EVERY = 50;

const float PI_VALUE = 3.14159265f;

// Magnetometer hard-iron offsets (set by calibration).
float MAG_X_OFFSET = 0.0f;
float MAG_Y_OFFSET = 0.0f;

// Holds the most recent valid magnetometer readings.
struct MagnetometerData {
    int x;
    int y;
    int z;
    bool valid;
};

// ---------------------------------------------------------------------
// Hardware and RTOS objects
// ---------------------------------------------------------------------
I2C i2c(SDA_PIN, SCL_PIN);
DigitalOut hs_power(P0_22);
DigitalOut i2c_pullup(P1_0);
USBSerial serial;

EventFlags measurement_flags;
Mutex data_mutex;
Mutex serial_mutex;

Ticker measurement_ticker;
Ticker pwm_ticker;

Thread magnometer(osPriorityNormal, OS_STACK_SIZE, nullptr, "magnometer");
Thread ledThread;
Thread tiltThread;

// Shared data. Access only while holding data_mutex.
MagnetometerData latest_data = {0, 0, 0, false};

// Z-axis value measured while the board is horizontal.
int horizontal_z_baseline = 0;
// Tilt detection only runs if the Z baseline was captured.
volatile bool tilt_enabled = false;

// Which axes overflowed on the most recent rejected read (diagnostics).
volatile uint8_t last_overflow_axes = 0;

// PWM values shared with the PWM ticker interrupt.
volatile uint32_t pwm_count = 0;
volatile uint32_t blue_on_counts = 0;
volatile uint32_t green_on_counts = 0;

// ---------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------
void print_message(const char* message){
    serial_mutex.lock();
    serial.printf("%s", message);
    serial_mutex.unlock();
}

bool write_register(uint8_t register_address, uint8_t value){
    char write_data[2];
    write_data[0] = static_cast<char>(register_address);
    write_data[1] = static_cast<char>(value);
    return i2c.write(BMM150_ADDR, write_data, 2) == 0;
}

bool read_register(uint8_t register_address, uint8_t &value){
    char reg = static_cast<char>(register_address);
    char received_data = 0;

    if (i2c.write(BMM150_ADDR, &reg, 1, true) != 0) {
        return false;
    }
    if (i2c.read(BMM150_ADDR, &received_data, 1) != 0) {
        return false;
    }
    value = static_cast<uint8_t>(received_data);
    return true;
}

// Convert a two's-complement value with a specified bit width.
int sign_extend(int value, int bit_count){
    int sign_bit = 1 << (bit_count - 1);
    int full_range = 1 << bit_count;
    if ((value & sign_bit) != 0) {
        value -= full_range;
    }
    return value;
}

// Keep an angle between 0 and 360 degrees.
float normalize_heading(float heading){
    while (heading < 0.0f)    heading += 360.0f;
    while (heading >= 360.0f) heading -= 360.0f;
    return heading;
}

// Simple LED helpers (active-low). Only used before the PWM ticker starts
// and by the tilt thread for red.
void led_on(uint32_t mask)  { OUTCLR = mask; }
void led_off(uint32_t mask) { OUTSET = mask; }

// Blink an LED 'count' times (blocking; used only by main during setup).
void blink_led(uint32_t mask, int count, int on_ms, int off_ms){
    for (int i = 0; i < count; i++) {
        led_on(mask);
        thread_sleep_for(on_ms);
        led_off(mask);
        thread_sleep_for(off_ms);
    }
}

// ---------------------------------------------------------------------
// Ticker callbacks
// ---------------------------------------------------------------------
// Runs every 100 ms. Only sets an event flag.
void measurement_ticker_function(){
    measurement_flags.set(MEASURE_EVENT);
}

// Software PWM for the blue and green LEDs (no printing or I2C in here).
void pwm_ticker_function(){
    pwm_count++;
    if (pwm_count >= PWM_PERIOD) {
        pwm_count = 0;
    }

    if (pwm_count < blue_on_counts) {
        OUTCLR = LED_BLUE;
    } else {
        OUTSET = LED_BLUE;
    }

    if (pwm_count < green_on_counts) {
        OUTCLR = LED_GREEN;
    } else {
        OUTSET = LED_GREEN;
    }
}

// ---------------------------------------------------------------------
// BMM150 driver
// ---------------------------------------------------------------------
// Initialize the BMM150 and verify the chip ID. Called ONLY from the
// magnometer thread.
bool initialize_BMM150(){
    uint8_t chip_id = 0;
    print_message("Starting BMM150 initialization...\r\n");

    hs_power = 1;
    thread_sleep_for(5);
    i2c_pullup = 1;
    thread_sleep_for(5);

    // Suspend -> sleep.
    if (!write_register(POWER_REG, 0x01)) {
        print_message("ERROR: Could not enable BMM150 power.\r\n");
        return false;
    }
    thread_sleep_for(5);

    // Chip ID handshake.
    if (!read_register(CHIP_ID_REG, chip_id)) {
        print_message("ERROR: Could not read BMM150 Chip ID.\r\n");
        return false;
    }

    serial_mutex.lock();
    serial.printf("BMM150 Chip ID: 0x%02X\r\n", chip_id);
    serial_mutex.unlock();

    if (chip_id != EXPECTED_CHIP_ID) {
        print_message("ERROR: Incorrect BMM150 Chip ID. Expected 0x32.\r\n");
        return false;
    }
    print_message("SUCCESS: BMM150 Chip ID verified.\r\n");

    if (!write_register(XY_REG, 0x04)) {
        print_message("ERROR: Failed to configure X/Y measurements.\r\n");
        return false;
    }
    if (!write_register(Z_REG, 0x07)) {
        print_message("ERROR: Failed to configure Z measurements.\r\n");
        return false;
    }

    // Normal mode, 10 Hz.
    if (!write_register(MODE_REG, MODE_10HZ)) {
        print_message("ERROR: Failed to set normal operating mode.\r\n");
        return false;
    }
    thread_sleep_for(10);

    print_message("BMM150 initialization complete.\r\n");
    return true;
}

// Re-arm the sensor without repeating the handshake.
void recover_BMM150(){
    print_message("WARNING: Sensor stalled, re-arming.\r\n");
    write_register(POWER_REG, 0x01);
    thread_sleep_for(5);
    write_register(MODE_REG, MODE_10HZ);
    thread_sleep_for(10);
}

// Read the eight data bytes starting at register 0x42.
// Returns false on an I2C error, stale data, or an overflow reading.
// On overflow, last_overflow_axes tells which axes were flagged.
bool read_BMM150(int &x, int &y, int &z){
    static int overflow_total = 0;
    char register_address = static_cast<char>(DATA_REG);
    uint8_t raw[8] = {0};

    if (i2c.write(BMM150_ADDR, &register_address, 1, true) != 0) {
        print_message("ERROR: Could not select BMM150 data register.\r\n");
        return false;
    }
    if (i2c.read(BMM150_ADDR, reinterpret_cast<char*>(raw), 8) != 0) {
        print_message("ERROR: BMM150 data read failed.\r\n");
        return false;
    }

    // Data-ready bit: 0 means no new sample (expected, not an error).
    if ((raw[6] & 0x01) == 0) {
        return false;
    }

    // X and Y: 13 bits. Z: 15 bits.
    int raw_x = (static_cast<int>(raw[1]) << 5) | (static_cast<int>(raw[0]) >> 3);
    int raw_y = (static_cast<int>(raw[3]) << 5) | (static_cast<int>(raw[2]) >> 3);
    int raw_z = (static_cast<int>(raw[5]) << 7) | (static_cast<int>(raw[4]) >> 1);

    x = sign_extend(raw_x, 13);
    y = sign_extend(raw_y, 13);
    z = sign_extend(raw_z, 15);

    uint8_t axes = 0;
    if (x == -4096)  axes |= OVF_X;
    if (y == -4096)  axes |= OVF_Y;
    if (z == -16384) axes |= OVF_Z;

    if (axes != 0) {
        last_overflow_axes = axes;
        overflow_total++;

        // Print the first overflow and then every Nth one.
        if (overflow_total == 1 || (overflow_total % OVERFLOW_PRINT_EVERY) == 0) {
            serial_mutex.lock();
            serial.printf("WARNING: overflow on axis %s%s%s (count=%d). Reading rejected.\r\n",
                          (axes & OVF_X) ? "X " : "",
                          (axes & OVF_Y) ? "Y " : "",
                          (axes & OVF_Z) ? "Z " : "",
                          overflow_total);
            serial_mutex.unlock();
        }
        return false;
    }

    return true;
}

// ---------------------------------------------------------------------
// Calibration (called from main() before the ticker/other threads start,
// so main() is the only code using I2C while these run)
// ---------------------------------------------------------------------

// STEP A: board flat and still -> Z baseline for the tilt test.
bool calibrate_horizontal_position(){
    long z_sum = 0;
    int successful_samples = 0;
    int attempts = 0;

    print_message("\r\nSTEP 1/2: Put the board FLAT and keep it STILL (about 2 s).\r\n");
    thread_sleep_for(500);

    while (successful_samples < Z_CAL_SAMPLES && attempts < Z_CAL_MAX_ATTEMPTS) {
        int x = 0, y = 0, z = 0;

        if (read_BMM150(x, y, z)) {
            z_sum += z;
            successful_samples++;
        }

        attempts++;
        // Green blink = hold still.
        if ((attempts % 2) == 0) led_on(LED_GREEN); else led_off(LED_GREEN);
        thread_sleep_for(100);
    }
    led_off(LED_GREEN);

    if (successful_samples < Z_CAL_MIN_VALID) {
        serial_mutex.lock();
        serial.printf("WARNING: Z baseline failed (%d valid readings). "
                      "Tilt detection disabled.\r\n", successful_samples);
        serial_mutex.unlock();
        return false;
    }

    horizontal_z_baseline = static_cast<int>(z_sum / successful_samples);

    serial_mutex.lock();
    serial.printf("Horizontal Z baseline: %d  (samples=%d)\r\n",
                  horizontal_z_baseline, successful_samples);
    serial_mutex.unlock();
    return true;
}

// STEP B: slowly rotate the board flat through one circle.
// Finishes automatically when no new min/max appears for SPIN_SETTLE_MS.
bool calibrate_compass_offsets(){
    int x_min = 0, x_max = 0, y_min = 0, y_max = 0;
    int samples = 0;
    int rejected = 0;
    float filtered_x = 0.0f;
    float filtered_y = 0.0f;
    bool filter_ready = false;
    int last_change_ms = 0;

    print_message("\r\nSTEP 2/2: Slowly ROTATE the board FLAT through one full circle.\r\n");
    print_message("(It stops by itself once you finish the circle.)\r\n");
    thread_sleep_for(500);

    int elapsed = 0;
    while (elapsed < SPIN_MAX_TIME_MS) {
        int x = 0, y = 0, z = 0;

        if (read_BMM150(x, y, z)) {
            if (!filter_ready) {
                filtered_x = static_cast<float>(x);
                filtered_y = static_cast<float>(y);
                filter_ready = true;
                x_min = x_max = static_cast<int>(filtered_x);
                y_min = y_max = static_cast<int>(filtered_y);
                last_change_ms = elapsed;
            } else {
                filtered_x += FILTER_ALPHA * (static_cast<float>(x) - filtered_x);
                filtered_y += FILTER_ALPHA * (static_cast<float>(y) - filtered_y);
            }

            int fx = static_cast<int>(filtered_x);
            int fy = static_cast<int>(filtered_y);
            bool changed = false;

            if (fx < x_min - SPIN_EXPAND_TOL) { x_min = fx; changed = true; }
            if (fx > x_max + SPIN_EXPAND_TOL) { x_max = fx; changed = true; }
            if (fy < y_min - SPIN_EXPAND_TOL) { y_min = fy; changed = true; }
            if (fy > y_max + SPIN_EXPAND_TOL) { y_max = fy; changed = true; }

            if (changed) {
                last_change_ms = elapsed;
            }
            samples++;
        } else {
            rejected++;
        }

        // Blue blink = rotate.
        if (((elapsed / 200) % 2) == 0) led_on(LED_BLUE); else led_off(LED_BLUE);

        // Progress once per second.
        if ((elapsed % 1000) == 0 && filter_ready) {
            serial_mutex.lock();
            serial.printf("  t=%2ds  X span=%d  Y span=%d  samples=%d\r\n",
                          elapsed / 1000, x_max - x_min, y_max - y_min, samples);
            serial_mutex.unlock();
        }

        thread_sleep_for(100);
        elapsed += 100;

        // Done: spun long enough, enough data, both axes swept, and nothing new lately.
        if (filter_ready &&
            elapsed >= SPIN_MIN_TIME_MS &&
            samples >= SPIN_MIN_SAMPLES &&
            (x_max - x_min) >= SPIN_MIN_SPAN &&
            (y_max - y_min) >= SPIN_MIN_SPAN &&
            (elapsed - last_change_ms) >= SPIN_SETTLE_MS) {
            break;
        }
    }
    led_off(LED_BLUE);

    int x_span = x_max - x_min;
    int y_span = y_max - y_min;

    if (samples < SPIN_MIN_SAMPLES || x_span < SPIN_MIN_SPAN || y_span < SPIN_MIN_SPAN) {
        serial_mutex.lock();
        serial.printf("WARNING: Spin calibration failed. X span=%d  Y span=%d  "
                      "(need %d on both, samples=%d, rejected=%d)\r\n",
                      x_span, y_span, SPIN_MIN_SPAN, samples, rejected);
        if (last_overflow_axes != 0) {
            serial.printf("Hint: sensor reported overflow on %s%s%s. "
                          "Move the board away from magnets/speakers/laptop edges.\r\n",
                          (last_overflow_axes & OVF_X) ? "X " : "",
                          (last_overflow_axes & OVF_Y) ? "Y " : "",
                          (last_overflow_axes & OVF_Z) ? "Z " : "");
        }
        serial.printf("Using zero offsets; the compass may be inaccurate.\r\n");
        serial_mutex.unlock();
        return false;
    }

    MAG_X_OFFSET = (x_max + x_min) / 2.0f;
    MAG_Y_OFFSET = (y_max + y_min) / 2.0f;

    serial_mutex.lock();
    serial.printf("Compass offsets: X=%d  Y=%d  (X span=%d, Y span=%d, samples=%d)\r\n",
                  static_cast<int>(MAG_X_OFFSET), static_cast<int>(MAG_Y_OFFSET),
                  x_span, y_span, samples);
    serial_mutex.unlock();
    return true;
}

// ---------------------------------------------------------------------
// Threads
// ---------------------------------------------------------------------
// Performs the Chip ID handshake, then reads X, Y, Z every 100 ms.
void magnometer_thread_function(){
    print_message("Magnometer thread started.\r\n");

    if (!initialize_BMM150()) {
        measurement_flags.set(INIT_FAILURE);
        return;
    }

    measurement_flags.set(INIT_SUCCESS);
    int stale_count = 0;

    while (true) {
        uint32_t flags = measurement_flags.wait_any(MEASURE_EVENT);

        if ((flags & osFlagsError) || (flags & MEASURE_EVENT) == 0) {
            print_message("ERROR: Measurement event wait failed.\r\n");
            continue;
        }

        int x = 0, y = 0, z = 0;

        if (read_BMM150(x, y, z)) {
            stale_count = 0;

            data_mutex.lock();
            latest_data.x = x;
            latest_data.y = y;
            latest_data.z = z;
            latest_data.valid = true;
            data_mutex.unlock();

            serial_mutex.lock();
            serial.printf("Magnetic field - X: %d  Y: %d  Z: %d\r\n", x, y, z);
            serial_mutex.unlock();
        } else {
            stale_count++;
            if (stale_count >= STALE_LIMIT) {
                recover_BMM150();
                stale_count = 0;
            }
        }
    }
}

// Convert X/Y into a heading and one of eight compass directions.
void calculate_compass_direction(int x, int y, float &heading, const char* &direction){
    float corrected_x = static_cast<float>(x) - MAG_X_OFFSET;
    float corrected_y = static_cast<float>(y) - MAG_Y_OFFSET;

    heading = atan2f(corrected_y, corrected_x) * 180.0f / PI_VALUE;
    heading += HEADING_OFFSET_DEG;
    heading = normalize_heading(heading);

    int direction_index = static_cast<int>((heading + 22.5f) / 45.0f) % 8;

    static const char* directions[8] = {
        "North", "North-East", "East", "South-East",
        "South", "South-West", "West", "North-West"
    };
    direction = directions[direction_index];
}

// Blue is brightest facing North; green is brightest facing South.
void led_thread_function(){
    print_message("LED/compass thread started.\r\n");
    const char* previous_direction = "";
    int previous_index = -1;
    int log_timer_ms = 0;
    float filtered_x = 0.0f;
    float filtered_y = 0.0f;
    bool filter_ready = false;

    while (true) {
        int x = 0;
        int y = 0;
        bool valid = false;

        data_mutex.lock();
        x = latest_data.x;
        y = latest_data.y;
        valid = latest_data.valid;
        data_mutex.unlock();

        if (valid) {
            if (!filter_ready) {
                filtered_x = static_cast<float>(x);
                filtered_y = static_cast<float>(y);
                filter_ready = true;
            } else {
                filtered_x += FILTER_ALPHA * (x - filtered_x);
                filtered_y += FILTER_ALPHA * (y - filtered_y);
            }

            float heading = 0.0f;
            const char* direction = "Unknown";
            calculate_compass_direction(static_cast<int>(filtered_x),
                                        static_cast<int>(filtered_y),
                                        heading, direction);

            // Angular distance from North / South (0 to 180 degrees).
            float from_north = (heading <= 180.0f) ? heading : (360.0f - heading);
            float from_south = 180.0f - from_north;

            // Both LEDs fade to off at 90 degrees from their direction.
            float north_strength = 1.0f - (from_north / 90.0f);
            float south_strength = 1.0f - (from_south / 90.0f);
            if (north_strength < 0.0f) north_strength = 0.0f;
            if (south_strength < 0.0f) south_strength = 0.0f;

            blue_on_counts  = static_cast<uint32_t>(north_strength * PWM_PERIOD);
            green_on_counts = static_cast<uint32_t>(south_strength * PWM_PERIOD);

            if (BRIGHTNESS_LOG_INTERVAL_MS > 0) {
                log_timer_ms += 50;

                if (log_timer_ms >= BRIGHTNESS_LOG_INTERVAL_MS) {
                    log_timer_ms = 0;

                    serial_mutex.lock();
                    serial.printf("BRIGHTNESS: X=%d Y=%d Heading=%d | "
                                  "Blue=%d%% (%d/%d)  Green=%d%% (%d/%d)\r\n",
                                  static_cast<int>(filtered_x - MAG_X_OFFSET),
                                  static_cast<int>(filtered_y - MAG_Y_OFFSET),
                                  static_cast<int>(heading),
                                  static_cast<int>(north_strength * 100.0f),
                                  static_cast<int>(blue_on_counts),
                                  static_cast<int>(PWM_PERIOD),
                                  static_cast<int>(south_strength * 100.0f),
                                  static_cast<int>(green_on_counts),
                                  static_cast<int>(PWM_PERIOD));
                    serial_mutex.unlock();
                }
            }

            // Hysteresis on the printed direction.
            int new_index = static_cast<int>((heading + 22.5f) / 45.0f) % 8;

            if (previous_index >= 0 && new_index != previous_index) {
                float center = previous_index * 45.0f;
                float diff = heading - center;
                if (diff > 180.0f)  diff -= 360.0f;
                if (diff < -180.0f) diff += 360.0f;
                if (diff < 0.0f)    diff = -diff;
                if (diff < 22.5f + DIRECTION_HYSTERESIS_DEG) {
                    new_index = previous_index;
                }
            }

            static const char* names[8] = {
                "North", "North-East", "East", "South-East",
                "South", "South-West", "West", "North-West"
            };
            direction = names[new_index];
            previous_index = new_index;

            if (direction != previous_direction) {
                serial_mutex.lock();
                serial.printf("Direction: %s  Heading: %d degrees\r\n",
                              direction, static_cast<int>(heading));
                serial_mutex.unlock();
                previous_direction = direction;
            }
        }
        thread_sleep_for(50);
    }
}

// Tilt detection: current Z vs. the horizontal baseline.
void tilt_thread_function(){
    print_message("Tilt thread started.\r\n");
    bool was_tilted = false;

    while (true) {
        int current_z = 0;
        bool valid = false;

        data_mutex.lock();
        current_z = latest_data.z;
        valid = latest_data.valid;
        data_mutex.unlock();

        if (valid && tilt_enabled) {
            int z_difference = current_z - horizontal_z_baseline;
            if (z_difference < 0) {
                z_difference = -z_difference;
            }

            // Hysteresis: enter at TILT_THRESHOLD, leave below TILT_CLEAR_THRESHOLD.
            bool tilted_up;
            if (was_tilted) {
                tilted_up = (z_difference > TILT_CLEAR_THRESHOLD);
            } else {
                tilted_up = (z_difference > TILT_THRESHOLD);
            }

            if (tilted_up) {
                if (!was_tilted) {
                    print_message("ALERT: Board tilt detected! Return board to horizontal.\r\n");
                }
                // Blink red: on, wait, off, wait.
                led_on(LED_RED);
                thread_sleep_for(250);
                led_off(LED_RED);
                thread_sleep_for(250);
            } else {
                led_off(LED_RED);
                if (was_tilted) {
                    print_message("Board returned to horizontal position.\r\n");
                }
                thread_sleep_for(100);
            }
            was_tilted = tilted_up;
        } else {
            led_off(LED_RED);
            thread_sleep_for(100);
        }
    }
}

// ---------------------------------------------------------------------
// MAIN
// ---------------------------------------------------------------------
int main(){
    hs_power = 1;
    i2c_pullup = 1;
    i2c.frequency(100000);
    thread_sleep_for(1000);

    DIRSET = LED_BLUE | LED_GREEN | LED_RED;
    OUTSET = LED_BLUE | LED_GREEN | LED_RED;   // all LEDs off (active-low)

    print_message("\r\n====================================\r\n");
    print_message(" BMM150 MAGNETOMETER MIDTERM PROGRAM\r\n");
    print_message("====================================\r\n");

    // Start the magnometer thread first: it does the handshake.
    if (magnometer.start(magnometer_thread_function) != osOK) {
        print_message("FATAL ERROR: Could not start magnometer thread.\r\n");
        while (true) {
            thread_sleep_for(1000);
        }
    }

    // Wait (up to 3 s) for the handshake result.
    uint32_t init_result = measurement_flags.wait_any_for(
        INIT_SUCCESS | INIT_FAILURE, 3000ms);

    if ((init_result & osFlagsError) || (init_result & INIT_FAILURE)) {
        print_message("FATAL ERROR: Sensor initialization failed.\r\n");
        print_message("Check I2C pins, power, pull-ups, and sensor connection.\r\n");
        while (true) {
            thread_sleep_for(1000);
        }
    }

    // ---- Guided calibration (ticker not attached yet; main owns I2C) ----
    print_message("\r\n*** CALIBRATION: keep the board away from magnets, speakers, "
                  "and laptop edges. ***\r\n");

    bool z_ok = calibrate_horizontal_position();
    if (z_ok) {
        horizontal_z_baseline = horizontal_z_baseline;   // already set
        tilt_enabled = true;
    }

    bool spin_ok = calibrate_compass_offsets();

    // Final status: 3 green blinks = everything OK, long red = something failed.
    if (z_ok && spin_ok) {
        print_message("CALIBRATION COMPLETE.\r\n");
        blink_led(LED_GREEN, 3, 200, 200);
    } else {
        print_message("CALIBRATION INCOMPLETE (see warnings above). Continuing anyway.\r\n");
        led_on(LED_RED);
        thread_sleep_for(1500);
        led_off(LED_RED);
    }

    // Start the compass/LED thread and the tilt thread.
    if (ledThread.start(led_thread_function) != osOK) {
        print_message("FATAL ERROR: Could not start LED thread.\r\n");
        while (true) {
            thread_sleep_for(1000);
        }
    }

    if (tiltThread.start(tilt_thread_function) != osOK) {
        print_message("FATAL ERROR: Could not start tilt thread.\r\n");
        while (true) {
            thread_sleep_for(1000);
        }
    }

    measurement_ticker.attach(&measurement_ticker_function, 100ms);
    pwm_ticker.attach(&pwm_ticker_function, 1ms);

    print_message("All threads started successfully.\r\n");
    print_message("Program is running. Keep the board horizontal for compass testing.\r\n");

    while (true) {
        thread_sleep_for(1000);
    }
}