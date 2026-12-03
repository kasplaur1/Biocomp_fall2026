/*
Name: Lauren M Kasper
Assignment: Midterm - BMM150 Magnometer
Date: 12/02/26
Overview:
- Thread "magnometer": handshake with the BMM150 over I2C (verify Chip ID 0x32),
  then read X, Y, Z magnetic field data every 100ms
- Thread "compass": turn X/Y into a heading, drive blue LED (North) and green LED
  (South) with PWM brightness, print the direction incl. half directions (NE, SW...)
- Thread "tilt": compare Z to a "normal" (flat) baseline; if the board is tilted
  up, blink the red LED and warn the user in the terminal until it is flat again
*/

#include "mbed.h"
#include "USBSerial.h"
#include <math.h>
#include <string.h>

// ---------------------------------------------------------------------------
// Pin definitions (from BLE Sense Rev2 full pinout)
// ---------------------------------------------------------------------------
#define SDA_PIN      P0_14   // SDA1 - shared internal sensor bus
#define SCL_PIN      P0_15   // SCL1 - shared internal sensor bus
#define SENSOR_PWR   P0_22   // powers BMI270, BMM150, LPS22HB, HS3003
#define I2C_PULLUP   P1_0    // enables the I2C pull-up resistors
#define LED_RED_PIN  P0_24
#define LED_GRN_PIN  P0_16
#define LED_BLU_PIN  P0_6    // Mbed pin names have no leading zero (P0_6, not P0_06)

// ---------------------------------------------------------------------------
// BMM150 registers (from Bosch BMM150 datasheet, section 5)
// ---------------------------------------------------------------------------
#define BMM150_ADDR        (0x10 << 1) // 7-bit address 0x10 (CSB = SDO = GND), shifted for Mbed
#define BMM150_CHIP_ID_REG 0x40        // Chip ID register
#define BMM150_CHIP_ID     0x32        // expected Chip ID value
#define BMM150_DATA_X_LSB  0x42        // first data register (0x42 - 0x49 = X, Y, Z, RHALL)
#define BMM150_POWER_REG   0x4B        // bit0 = power control bit (suspend -> sleep)
#define BMM150_OPMODE_REG  0x4C        // data rate [5:3], opmode [2:1]
#define BMM150_REP_XY_REG  0x51        // number of XY repetitions
#define BMM150_REP_Z_REG   0x52        // number of Z repetitions

#define BMM150_SLEEP_MODE  0x06        // opmode 11b = sleep (bits [2:1])
#define BMM150_FORCED_MODE 0x02        // opmode 01b = forced: take ONE measurement now
#define BMM150_SOFT_RESET  0x83        // bits 7 + 1 = soft reset, bit 0 = stay powered
#define BMM150_MEASURE_MS  15          // regular preset measurement takes ~10ms, give margin
#define BMM150_REP_XY_REGULAR 0x04     // "regular" preset: 9 XY repetitions
#define BMM150_REP_Z_REGULAR  0x0E     // "regular" preset: 15 Z repetitions

// ---------------------------------------------------------------------------
// Event flags -> magnometer thread tells the other threads new data is ready
// ---------------------------------------------------------------------------
#define COMPASS_DATA (1 << 0)
#define TILT_DATA    (1 << 1)

// ---------------------------------------------------------------------------
// Tuning values - adjust these after watching your own board's output
// ---------------------------------------------------------------------------
#define SAMPLE_PERIOD_MS     100   // read the sensor every 100ms (rubric)
#define BASELINE_SAMPLES     20    // 20 samples x 100ms = 2 seconds to learn "flat"
#define TILT_THRESHOLD       40    // raw Z counts away from flat that means "tilted"
#define HEADING_OFFSET_DEG   0.0f  // add/subtract to line up 0 deg with real North
#define CAL_SAMPLES          100   // 100 x 100ms = 10 second calibration spin
#define MIN_CAL_RADIUS       20    // an axis must swing at least +/-20 counts
#define MAX_I2C_FAILURES     10    // consecutive failures before we try to re-init
#define PI_F                 3.14159265f

// ---------------------------------------------------------------------------
// Hardware objects
// ---------------------------------------------------------------------------
USBSerial serial;
I2C i2c(SDA_PIN, SCL_PIN);
DigitalOut sensor_power(SENSOR_PWR);
DigitalOut i2c_pullup(I2C_PULLUP);

PwmOut blue_led(LED_BLU_PIN);   // North
PwmOut green_led(LED_GRN_PIN);  // South
DigitalOut red_led(LED_RED_PIN);// tilt warning

// ---------------------------------------------------------------------------
// Threads (magnometer thread is named "magnometer" per the rubric)
// ---------------------------------------------------------------------------
Thread magnometer_thread(osPriorityNormal, OS_STACK_SIZE, nullptr, "magnometer");
Thread compass_thread(osPriorityNormal, OS_STACK_SIZE, nullptr, "compass");
Thread tilt_thread(osPriorityNormal, OS_STACK_SIZE, nullptr, "tilt");

// ---------------------------------------------------------------------------
// Shared data + protection
// ---------------------------------------------------------------------------
EventFlags data_flags;
Mutex print_mutex;   // protects serial printing (same idea as Lab 3)
Mutex data_mutex;    // protects the shared measurement below

struct MagData {
    int16_t x;
    int16_t y;
    int16_t z;
};
MagData latest;                 // newest reading, only touch while holding data_mutex
volatile bool sensor_ok = false;// true after a successful handshake

// ---------------------------------------------------------------------------
// LED helpers: the RGB LED is ACTIVE LOW (OUTCLR turned them ON in Lab 2),
// so 100% brightness = PWM duty 0.0 and OFF = duty 1.0
// ---------------------------------------------------------------------------
void set_brightness(PwmOut &led, float brightness){
    if(brightness < 0.0f) brightness = 0.0f;   // clamp to valid range
    if(brightness > 1.0f) brightness = 1.0f;
    led.write(1.0f - brightness);
}

void red_on()  { red_led = 0; }
void red_off() { red_led = 1; }

// thread-safe print helper (keeps every thread from talking over each other)
#define SAFE_PRINT(...) do { print_mutex.lock(); serial.printf(__VA_ARGS__); print_mutex.unlock(); } while(0)

// ---------------------------------------------------------------------------
// I2C helpers
// ---------------------------------------------------------------------------
// write one byte to a BMM150 register. returns true on success
bool bmm150_write_reg(char reg, char value){
    char buf[2] = {reg, value};
    int result = i2c.write(BMM150_ADDR, buf, 2);
    if(result != 0){
        SAFE_PRINT("ERROR: I2C write to reg 0x%02X failed: %d\r\n", reg, result);
        return false;
    }
    return true;
}

// read 'len' bytes starting at 'reg'. returns true on success
bool bmm150_read_regs(char reg, char *data, int len){
    // send register address, keep the bus (repeated start = true)
    int result = i2c.write(BMM150_ADDR, &reg, 1, true);
    if(result != 0){
        SAFE_PRINT("ERROR: I2C address write (reg 0x%02X) failed: %d\r\n", reg, result);
        i2c.stop(); // release the bus since we asked to keep it
        return false;
    }
    result = i2c.read(BMM150_ADDR, data, len);
    if(result != 0){
        SAFE_PRINT("ERROR: I2C read (reg 0x%02X) failed: %d\r\n", reg, result);
        return false;
    }
    return true;
}

// ---------------------------------------------------------------------------
// Handshake: wake the sensor, verify the Chip ID, configure for forced-mode reads
// ---------------------------------------------------------------------------
bool bmm150_init(){
    // 1. leave suspend mode -> sleep mode (power control bit = 1)
    //    Chip ID reads 0x00 while suspended, so this must happen first
    if(!bmm150_write_reg(BMM150_POWER_REG, 0x01)){
        return false;
    }
    thread_sleep_for(5); // datasheet start-up time from suspend is 3ms

    // 2. read and verify the Chip ID
    char chip_id = 0;
    if(!bmm150_read_regs(BMM150_CHIP_ID_REG, &chip_id, 1)){
        return false;
    }
    SAFE_PRINT("BMM150 Chip ID read: 0x%02X (expected 0x%02X)\r\n", chip_id, BMM150_CHIP_ID);

    if(chip_id != BMM150_CHIP_ID){
        SAFE_PRINT("ERROR: Chip ID mismatch - handshake failed\r\n");
        return false;
    }
    SAFE_PRINT("Handshake OK - BMM150 found\r\n");

    // 3. soft reset so every register starts from a known state, then wait
    //    (soft reset keeps the power control bit and lands in sleep mode)
    if(!bmm150_write_reg(BMM150_POWER_REG, BMM150_SOFT_RESET)) return false;
    thread_sleep_for(5);

    // 4. set repetitions (regular preset) for less noisy readings
    if(!bmm150_write_reg(BMM150_REP_XY_REG, BMM150_REP_XY_REGULAR)) return false;
    if(!bmm150_write_reg(BMM150_REP_Z_REG,  BMM150_REP_Z_REGULAR))  return false;

    // 5. make sure we are in sleep mode (ready for forced measurements)
    if(!bmm150_write_reg(BMM150_OPMODE_REG, BMM150_SLEEP_MODE)) return false;
    thread_sleep_for(2);

    // 6. error check: read the control registers back to prove the writes stuck
    char power = 0, opmode = 0, rep_xy = 0, rep_z = 0;
    if(!bmm150_read_regs(BMM150_POWER_REG, &power, 1))   return false;
    if(!bmm150_read_regs(BMM150_OPMODE_REG, &opmode, 1)) return false;
    if(!bmm150_read_regs(BMM150_REP_XY_REG, &rep_xy, 1)) return false;
    if(!bmm150_read_regs(BMM150_REP_Z_REG, &rep_z, 1))   return false;
    SAFE_PRINT("Readback: 0x4B=0x%02X 0x4C=0x%02X 0x51=0x%02X 0x52=0x%02X\r\n",
               power, opmode, rep_xy, rep_z);

    if((power & 0x01) == 0){
        SAFE_PRINT("ERROR: power control bit did not stay set\r\n");
        return false;
    }
    return true;
}

// result of one read attempt - overflow is NOT a communication error,
// so it gets its own result and does not trigger a sensor re-init
enum ReadResult {
    READ_OK,        // good data
    READ_OVERFLOW,  // I2C worked, but an axis is saturated by a strong field
    READ_FAILED     // I2C error or data not ready
};

// which axes overflowed on the last READ_OVERFLOW (e.g. "Y" or "XY")
char overflow_axes[4] = "";
char last_overflow_axes[4] = ""; // copy kept for the 5-second summary message

// trigger ONE measurement (forced mode), wait for it, then read X, Y, Z
// in one burst (datasheet recommends reading 0x42-0x49 at once)
ReadResult bmm150_read_xyz(MagData &out){
    static int debug_prints = 0;

    // forced mode: sensor measures once, then goes back to sleep by itself
    if(!bmm150_write_reg(BMM150_OPMODE_REG, BMM150_FORCED_MODE)){
        return READ_FAILED;
    }
    thread_sleep_for(BMM150_MEASURE_MS); // wait for the measurement to finish

    char raw[8] = {0};
    if(!bmm150_read_regs(BMM150_DATA_X_LSB, raw, 8)){
        return READ_FAILED;
    }

    // debug: show the first few raw bursts so we can see what the chip sends
    if(debug_prints < 5){
        SAFE_PRINT("Raw: %02X %02X %02X %02X %02X %02X %02X %02X\r\n",
                   raw[0], raw[1], raw[2], raw[3], raw[4], raw[5], raw[6], raw[7]);
        debug_prints++;
    }

    // error check: data ready bit (0x48 bit 0) should be 1 after a measurement
    if((raw[6] & 0x01) == 0){
        SAFE_PRINT("WARNING: data not ready yet\r\n");
        return READ_FAILED;
    }

    // X and Y are 13-bit two's complement: LSB holds bits [4:0] in its top 5 bits
    // build a 16-bit value then shift right 3 (arithmetic shift keeps the sign)
    out.x = (int16_t)(((int16_t)raw[1] << 8) | (uint8_t)raw[0]) >> 3;
    out.y = (int16_t)(((int16_t)raw[3] << 8) | (uint8_t)raw[2]) >> 3;
    // Z is 15-bit two's complement: LSB holds bits [6:0] in its top 7 bits -> shift 1
    out.z = (int16_t)(((int16_t)raw[5] << 8) | (uint8_t)raw[4]) >> 1;

    // overflow check: the sensor writes -4096 (X/Y) or -16384 (Z) on purpose
    // when an axis is saturated by a field much stronger than Earth's.
    // record WHICH axis so the user can see it (printing is done by the caller)
    int n = 0;
    if(out.x == -4096)  overflow_axes[n++] = 'X';
    if(out.y == -4096)  overflow_axes[n++] = 'Y';
    if(out.z == -16384) overflow_axes[n++] = 'Z';
    overflow_axes[n] = '\0';

    if(n > 0){
        return READ_OVERFLOW;
    }
    return READ_OK;
}

// ---------------------------------------------------------------------------
// THREAD 1: magnometer - handshake, then read X/Y/Z every 100ms
// ---------------------------------------------------------------------------

// median of 5 values: sort a copy, take the middle one.
// one or two wild spikes land at the ends of the sorted list and get ignored
#define MEDIAN_SIZE 5
int16_t median5(const int16_t *values){
    int16_t s[MEDIAN_SIZE];
    for(int i = 0; i < MEDIAN_SIZE; i++) s[i] = values[i];
    // simple insertion sort (only 5 items)
    for(int i = 1; i < MEDIAN_SIZE; i++){
        int16_t key = s[i];
        int j = i - 1;
        while(j >= 0 && s[j] > key){
            s[j + 1] = s[j];
            j--;
        }
        s[j + 1] = key;
    }
    return s[MEDIAN_SIZE / 2];
}

void magnometer_task(){
    // keep trying the handshake until it works (error checking)
    while(!bmm150_init()){
        SAFE_PRINT("Retrying BMM150 handshake in 1s...\r\n");
        thread_sleep_for(1000);
    }
    sensor_ok = true;

    int failures = 0;
    MagData reading;

    // the first readings after a soft reset can be garbage (we saw Y:866 and
    // overflow flags), so throw a few away before anyone else sees them
    for(int i = 0; i < 5; i++){
        bmm150_read_xyz(reading);
        thread_sleep_for(SAMPLE_PERIOD_MS - BMM150_MEASURE_MS);
    }
    SAFE_PRINT("Sensor warmed up, starting measurements\r\n");

    // ---- filtering state ----
    MagData last_good = {0, 0, 0};   // last value that was NOT an overflow, per axis
    bool have_good = false;          // false until the first clean reading arrives

    int16_t hist_x[MEDIAN_SIZE], hist_y[MEDIAN_SIZE], hist_z[MEDIAN_SIZE];
    int hist_index = 0;              // where the next sample goes (circular buffer)
    bool hist_full = false;          // need 5 samples before the median is valid

    int filtered_count = 0;          // overflow samples patched since last report
    int report_timer = 0;            // counts loops; report every 50 (= 5 seconds)

    while(1){
        ReadResult result = bmm150_read_xyz(reading);

        if(result == READ_OK || result == READ_OVERFLOW){
            failures = 0; // I2C worked either way

            // FILTER 1: overflow patch. if an axis came back as its overflow
            // code (-4096 / -16384), replace JUST that axis with its last good
            // value. the other axes are real, so we keep them.
            if(result == READ_OVERFLOW){
                if(!have_good){
                    // nothing good to substitute yet -> skip this sample
                    thread_sleep_for(SAMPLE_PERIOD_MS - BMM150_MEASURE_MS);
                    continue;
                }
                if(reading.x == -4096)  reading.x = last_good.x;
                if(reading.y == -4096)  reading.y = last_good.y;
                if(reading.z == -16384) reading.z = last_good.z;
                filtered_count++;
                // remember which axis overflowed (overflow_axes gets cleared
                // on the next good read, so copy it for the 5s summary)
                strncpy(last_overflow_axes, overflow_axes, sizeof(last_overflow_axes));
            }
            last_good = reading;
            have_good = true;

            // FILTER 2: median of the last 5 samples on each axis.
            // removes single-sample spikes (like Y jumping while the board
            // sits still) but still follows real, steady changes
            hist_x[hist_index] = reading.x;
            hist_y[hist_index] = reading.y;
            hist_z[hist_index] = reading.z;
            hist_index = (hist_index + 1) % MEDIAN_SIZE;
            if(hist_index == 0) hist_full = true;

            if(hist_full){
                MagData filtered;
                filtered.x = median5(hist_x);
                filtered.y = median5(hist_y);
                filtered.z = median5(hist_z);

                data_mutex.lock();
                latest = filtered;         // publish filtered reading
                data_mutex.unlock();

                // tell compass + tilt threads new data is ready
                data_flags.set(COMPASS_DATA | TILT_DATA);
            }

            // short summary every 5s instead of a warning every 100ms
            report_timer++;
            if(report_timer >= 50){
                if(filtered_count > 0){
                    SAFE_PRINT("Note: filtered %d overflow samples (last: %s-axis) in the past 5s\r\n",
                               filtered_count, last_overflow_axes);
                }
                filtered_count = 0;
                report_timer = 0;
            }
        }
        else{ // READ_FAILED
            failures++;
            if(failures >= MAX_I2C_FAILURES){
                SAFE_PRINT("ERROR: %d failed reads in a row, re-initializing sensor\r\n", failures);
                sensor_ok = false;
                while(!bmm150_init()){
                    thread_sleep_for(1000);
                }
                // discard post-reset garbage again
                for(int i = 0; i < 5; i++){
                    bmm150_read_xyz(reading);
                    thread_sleep_for(SAMPLE_PERIOD_MS - BMM150_MEASURE_MS);
                }
                sensor_ok = true;
                failures = 0;
            }
        }

        // every 100ms total (the measurement itself already took ~15ms)
        thread_sleep_for(SAMPLE_PERIOD_MS - BMM150_MEASURE_MS);
    }
}

// ---------------------------------------------------------------------------
// turn a heading (0-360, 0 = North) into one of 8 compass directions
// each direction owns a 45 degree slice centered on it
// ---------------------------------------------------------------------------
const char* heading_to_direction(float heading){
    const char* names[8] = {"North", "North-East", "East", "South-East",
                            "South", "South-West", "West", "North-West"};
    int index = (int)((heading + 22.5f) / 45.0f) % 8;
    return names[index];
}

// ---------------------------------------------------------------------------
// THREAD 2: compass - heading -> LED brightness + printed direction
// ---------------------------------------------------------------------------
void compass_task(){
    blue_led.period_ms(2);
    green_led.period_ms(2);
    set_brightness(blue_led, 0.0f);
    set_brightness(green_led, 0.0f);

    // ---- CALIBRATION PHASE (runs once at startup) ----
    // While the board spins a full circle, Earth's field sweeps through every
    // direction, so X and Y each swing between a min and a max.
    //  - the CENTER of that range = offset caused by metal/parts on the board
    //  - the SIZE of that range   = how sensitive that axis is
    // After this phase the numbers are LOCKED, so noise later can't drag them.
    int16_t x_min = 32767, x_max = -32768;
    int16_t y_min = 32767, y_max = -32768;

    SAFE_PRINT("\r\n=== COMPASS CALIBRATION ===\r\n");
    SAFE_PRINT("Keep the board FLAT and spin it slowly in full circles for %d seconds\r\n",
               CAL_SAMPLES / 10);

    for(int i = 0; i < CAL_SAMPLES; i++){
        data_flags.wait_any(COMPASS_DATA);
        data_mutex.lock();
        MagData m = latest;
        data_mutex.unlock();

        if(m.x < x_min) x_min = m.x;
        if(m.x > x_max) x_max = m.x;
        if(m.y < y_min) y_min = m.y;
        if(m.y > y_max) y_max = m.y;

        if(i % 10 == 0){ // countdown once per second
            SAFE_PRINT("  calibrating... %d s left\r\n", (CAL_SAMPLES - i) / 10);
        }
    }

    float x_offset = (x_max + x_min) / 2.0f;
    float y_offset = (y_max + y_min) / 2.0f;
    float x_radius = (x_max - x_min) / 2.0f;
    float y_radius = (y_max - y_min) / 2.0f;

    SAFE_PRINT("Calibration done: X range %d..%d, Y range %d..%d\r\n",
               x_min, x_max, y_min, y_max);

    // error check: if an axis barely moved, the board wasn't spun (or the axis
    // is broken) -> heading can't be trusted. warn and avoid dividing by ~0
    if(x_radius < MIN_CAL_RADIUS || y_radius < MIN_CAL_RADIUS){
        SAFE_PRINT("WARNING: calibration range too small (X:%d Y:%d, need %d) - "
                   "heading will be inaccurate. Reset and spin the board.\r\n",
                   (int)x_radius, (int)y_radius, MIN_CAL_RADIUS);
        if(x_radius < MIN_CAL_RADIUS) x_radius = MIN_CAL_RADIUS;
        if(y_radius < MIN_CAL_RADIUS) y_radius = MIN_CAL_RADIUS;
    }
    SAFE_PRINT("=== CALIBRATION LOCKED ===\r\n\r\n");

    const char* last_direction = "";
    int print_counter = 0;

    // smoothed X/Y: each new reading only moves the value 30% of the way,
    // which filters out noise so the direction doesn't flicker at a boundary
    float smooth_x = 0.0f, smooth_y = 0.0f;
    bool first_sample = true;
    const float SMOOTHING = 0.3f;

    while(1){
        data_flags.wait_any(COMPASS_DATA); // wait for new data (clears the flag)

        data_mutex.lock();
        MagData m = latest;
        data_mutex.unlock();

        // remove the offset, then scale each axis to the same size (-1..+1)
        // so a weaker axis doesn't bend the heading
        float x = (m.x - x_offset) / x_radius;
        float y = (m.y - y_offset) / y_radius;

        // low-pass filter (first sample just starts the filter)
        if(first_sample){
            smooth_x = x;
            smooth_y = y;
            first_sample = false;
        }
        else{
            smooth_x = smooth_x + SMOOTHING * (x - smooth_x);
            smooth_y = smooth_y + SMOOTHING * (y - smooth_y);
        }
        x = smooth_x;
        y = smooth_y;

        // heading in degrees, 0 = North, going clockwise
        float heading = atan2f(y, x) * 180.0f / PI_F + HEADING_OFFSET_DEG;
        while(heading < 0.0f)    heading += 360.0f;
        while(heading >= 360.0f) heading -= 360.0f;

        // brightness: cos(heading) = +1 at North, -1 at South
        float north_ness = cosf(heading * PI_F / 180.0f);
        float blue_brightness  = (1.0f + north_ness) / 2.0f; // 1.0 facing North
        float green_brightness = (1.0f - north_ness) / 2.0f; // 1.0 facing South
        set_brightness(blue_led,  blue_brightness);
        set_brightness(green_led, green_brightness);

        // convert to whole-number percentages for printing (+0.5 rounds)
        int blue_pct  = (int)(blue_brightness  * 100.0f + 0.5f);
        int green_pct = (int)(green_brightness * 100.0f + 0.5f);

        // print when the direction changes, or once a second anyway
        const char* direction = heading_to_direction(heading);
        print_counter++;
        if(direction != last_direction || print_counter >= 10){
            // Mbed's minimal printf has no %f, so print whole numbers
            SAFE_PRINT("Facing: %-10s  heading: %3d deg  | Blue: %3d%%  Green: %3d%%  (X:%d Y:%d Z:%d)\r\n",
                       direction, (int)heading, blue_pct, green_pct, m.x, m.y, m.z);
            last_direction = direction;
            print_counter = 0;
        }
    }
}

// ---------------------------------------------------------------------------
// THREAD 3: tilt - learn "flat" Z, then blink red while tilted up
// ---------------------------------------------------------------------------
void tilt_task(){
    red_off();

    // Learn the normal (flat) orientation. Spinning a flat board does not change
    // Z, but tilting it does, because Earth's field points steeply into the ground.
    SAFE_PRINT("Tilt: keep the board FLAT for 2 seconds...\r\n");
    long z_sum = 0;
    for(int i = 0; i < BASELINE_SAMPLES; i++){
        data_flags.wait_any(TILT_DATA);
        data_mutex.lock();
        z_sum += latest.z;
        data_mutex.unlock();
    }
    int z_flat = (int)(z_sum / BASELINE_SAMPLES);
    SAFE_PRINT("Tilt: flat baseline Z = %d\r\n", z_flat);

    bool tilted = false;
    bool led_state = false;

    while(1){
        // wait for new data, but time out after 100ms so blinking keeps going
        data_flags.wait_any_for(TILT_DATA, 100ms);

        if(!sensor_ok){
            red_off();
            continue;
        }

        data_mutex.lock();
        int z = latest.z;
        data_mutex.unlock();

        int difference = abs(z - z_flat);

        // hysteresis: must go past the threshold to trip, and come back under
        // 60% of it to clear, so the LED doesn't flicker right at the edge
        if(!tilted && difference > TILT_THRESHOLD){
            tilted = true;
            SAFE_PRINT("!!! WARNING: board is TILTED UP - return it to flat !!! (Z:%d flat:%d)\r\n", z, z_flat);
        }
        else if(tilted && difference < (TILT_THRESHOLD * 6) / 10){
            tilted = false;
            red_off();
            SAFE_PRINT("Board is back to horizontal\r\n");
        }

        if(tilted){
            led_state = !led_state;           // blink: toggle every ~100ms
            if(led_state) red_on(); else red_off();
        }
    }
}

// ---------------------------------------------------------------------------
// main() runs in its own thread in the OS
// ---------------------------------------------------------------------------
int main()
{
    red_off();
    i2c_pullup = 1;          // turn on the I2C pull-up resistors (hint #1)
    sensor_power = 1;        // turn on the sensors via P0.22 (hint #1)
    i2c.frequency(100000);   // 100kHz standard I2C
    thread_sleep_for(1000);  // let the sensors + USB serial come up

    SAFE_PRINT("Midterm Magnometer started\r\n");

    magnometer_thread.start(magnometer_task);
    compass_thread.start(compass_task);
    tilt_thread.start(tilt_task);

    while(1){
        thread_sleep_for(1000); // keep main alive forever
    }
}