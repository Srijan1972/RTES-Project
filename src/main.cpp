#include<mbed.h>
#include<rtos.h>
#include<cmath>
#include "arm_math.h"
#include<ble/BLE.h>
#include<ble/gatt/GattService.h>
#include<ble/gatt/GattCharacteristic.h>
#include<ble/Gap.h>
#include<ble/gap/AdvertisingDataBuilder.h>

using namespace ble;

// Accelerometer Configuration
I2C i2c(PB_11, PB_10); // I2C pins for communication
#define ADDR                0xD4  // Address (8-bit)
#define WHO_AM_I            0x0F  // Device identification register
#define CTRL1_XL            0x10  // Accelerometer control register
#define CTRL2_G             0x11  // Gyroscope control register
#define CTRL3_C             0x12  // Common control register
#define DRDY_PULSE_CFG      0x0B  // Data-ready pulse configuration
#define INT1_CTRL           0x0D  // INT1 pin routing control
#define STATUS_REG          0x1E  // Status register (data ready flags)
#define OUTX_L_G            0x22  // Gyroscope X-axis low byte start address
#define OUTX_L_XL           0x28  // Accelerometer X-axis low byte start address
InterruptIn int1(PD_11, PullDown); // Interrupt input with pull-down resistor

DigitalOut error_led(LED1);

// Thread Declarations
Thread acq_thread(osPriorityHigh);
Thread proc_thread(osPriorityAboveNormal);
Thread ble_thread;
EventQueue event_queue(64 * EVENTS_EVENT_SIZE);

// Constants
#define WINDOW_SIZE        156 // Number of samples to process
#define SAMPLING_RATE      52.0f // Sampling frequency
#define TREMOR_LOW         3.0f
#define TREMOR_HIGH        5.0f
#define DYSKINESIA_LOW     5.0f
#define DYSKINESIA_HIGH    7.0f
#define ACC_THRESHOLD      0.5f
#define GYR_THRESHOLD      10.0f
#define STEP_THRESHOLD     0.25f

// Global variables
volatile bool data_ready = false;
float buffer1_acc[WINDOW_SIZE];
float buffer1_gyr[WINDOW_SIZE];
float buffer2_acc[WINDOW_SIZE];
float buffer2_gyr[WINDOW_SIZE];
volatile bool window_ready = false;
float* curr_acc = buffer1_acc;
float* curr_gyr = buffer1_gyr;
float* proc_acc = NULL;
float* proc_gyr = NULL;

bool write_reg(uint8_t reg, uint8_t val) {
    char buf[2];
    buf[0] = reg;
    buf[1] = val;
    return i2c.write(ADDR, buf, 2) == 0;
}

bool read_reg(uint8_t reg, uint8_t &val) {
    char r = reg;
    if (i2c.write(ADDR, &r, 1, true)) return false;
    if (i2c.read(ADDR, &r, 1)) return false;
    val = r;
    return true;
}

bool read_regs(uint8_t start, char* buffer, uint8_t len) {
    char r = start;
    if (i2c.write(ADDR, &r, 1, true)) return false;
    if (i2c.read(ADDR, buffer, len)) return false;
    return true;
}

void read_data_isr() {
    data_ready = true;
}

bool init_sensor() {
    bool success = true;
    uint8_t who;
    // Read WHO_AM_I register and verify it's 0x6A
    success &= read_reg(WHO_AM_I, who);
    success &= (who == 0x6A);
    success &= write_reg(CTRL3_C, 0x44); // Block data update + auto-increment address
    success &= write_reg(CTRL1_XL, 0x30); // Configure accelerometer: 52 Hz, ±2g range
    success &= write_reg(CTRL2_G, 0x30);  // Configure gyroscope: 52 Hz, ±250 dps range
    success &= write_reg(INT1_CTRL, 0x03); // Route data-ready signal to INT1 pin
    success &= write_reg(DRDY_PULSE_CFG, 0x80); // Enable pulsed data-ready mode (50μs pulses)

    ThisThread::sleep_for(100ms); // Stabilizing configuration

    uint8_t dummy;
    success &= read_reg(STATUS_REG, dummy);
    // Clear old data by reading all output registers
    char buffer[12];
    success &= read_regs(OUTX_L_G, buffer, 12);
    int1.rise(&read_data_isr); // Attach interrupt handler for rising edge on INT1
    return success;
}

void acquisition_task() {
    char buffer[12];
    int idx = 0;
    while (true) {
        if (data_ready) {
            data_ready = false;
            read_regs(OUTX_L_G, buffer, 12);
            int16_t gx_raw = (buffer[1] << 8) | buffer[0];
            int16_t gy_raw = (buffer[3] << 8) | buffer[2];
            int16_t gz_raw = (buffer[5] << 8) | buffer[4];
            int16_t ax_raw = (buffer[7] << 8) | buffer[6];
            int16_t ay_raw = (buffer[9] << 8) | buffer[8];
            int16_t az_raw = (buffer[11] << 8) | buffer[10];
            float gx = gx_raw * 0.00875f;
            float gy = gy_raw * 0.00875f;
            float gz = gz_raw * 0.00875f;
            float ax = ax_raw * 0.000061f;
            float ay = ay_raw * 0.000061f;
            float az = az_raw * 0.000061f;
            float a = sqrt(ax*ax + ay*ay + az*az);
            float g = sqrt(gx*gx + gy*gy + gz*gz);
            curr_acc[idx] = a;
            curr_gyr[idx] = g;
            idx++;
            if (idx >= WINDOW_SIZE) {
                window_ready = true;
                idx = 0;
                proc_acc = curr_acc;
                proc_gyr = curr_gyr;
                if (curr_acc == buffer1_acc) {
                    curr_acc = buffer2_acc;
                    curr_gyr = buffer2_gyr;
                }
                else {
                    curr_acc = buffer1_acc;
                    curr_gyr = buffer1_gyr;
                }
            }
        }
        ThisThread::sleep_for(1ms);
    }
}

// FFT
arm_rfft_fast_instance_f32 S;
#define FFT_SIZE 256

void run_fft(float* proc, float* max_freq, float* max_energy) {
    // Using static prevents reallocation overhead on each function call
    static float fft_input[FFT_SIZE];
    static float fft_output[FFT_SIZE];
    static float fft_mag[FFT_SIZE / 2];
    // Removing DC offset
    float mean = 0.0f;
    for (int i = 0; i < WINDOW_SIZE; i++) mean += proc[i];
    mean /= WINDOW_SIZE;
    for (int i = 0; i < WINDOW_SIZE; i++) fft_input[i] = proc[i] - mean;
    // Padding
    for (int i = WINDOW_SIZE; i < FFT_SIZE; i++) fft_input[i] = 0.0f;
    // FFT
    arm_rfft_fast_f32(&S, fft_input, fft_output, 0);
    arm_cmplx_mag_f32(fft_output, fft_mag, FFT_SIZE / 2);
    // Peak Finding
    int max_idx = max_element(fft_mag + 5, fft_mag + FFT_SIZE / 2) - fft_mag;
    *max_freq = SAMPLING_RATE * max_idx / FFT_SIZE;
    *max_energy = fft_mag[max_idx];
}

// BLE
const UUID PARKINSON_UUID("A0E1B2C3-D4E5-F6A7-B8C9-D0E1F2A3B4C5");
const UUID MSG_UUID("A0E1B2C3-D4E5-F6A7-B8C9-D0E1F2A3B4C6");
uint8_t msg_buffer[50];

ReadOnlyArrayGattCharacteristic<uint8_t, sizeof(msg_buffer)> MsgCharacteristic(MSG_UUID, msg_buffer, GattCharacteristic::BLE_GATT_CHAR_PROPERTIES_NOTIFY);

GattCharacteristic *charTable[] = { &MsgCharacteristic };
GattService parkinsonsService(PARKINSON_UUID, charTable, 1);

bool device_connected = false;
BLE &ble_interface = BLE::Instance();

class ConnectionHandler : public Gap::EventHandler {
public:
    virtual void onConnectionComplete(const ConnectionCompleteEvent &event) {
        if (event.getStatus() == BLE_ERROR_NONE) {
            device_connected = true;
        }
    }

    virtual void onDisconnectionComplete(const DisconnectionCompleteEvent &event){
        device_connected = false;
        ble_interface.gap().startAdvertising(ble::LEGACY_ADVERTISING_HANDLE);
    }
};

ConnectionHandler connection_handler;

void report_diagnosis(const char* msg, float freq, float energy) {
    if (device_connected) {
        int len = snprintf((char*)msg_buffer, sizeof(msg_buffer), "%s, %.2f Hz: %.2f", msg, freq, energy);
        for (int i = len; i < sizeof(msg_buffer); i++) msg_buffer[i] = ' ';
        ble_interface.gattServer().write(MsgCharacteristic.getValueHandle(), (uint8_t*)msg_buffer, sizeof(msg_buffer));
    }
}

void on_ble_init_complete(BLE::InitializationCompleteCallbackContext *params) {
    if (params->error != BLE_ERROR_NONE) {
        error_led = 1;
        while (1) ThisThread::sleep_for(1s);
    }
    ble_interface.gattServer().addService(parkinsonsService);
    uint8_t adv_buffer[LEGACY_ADVERTISING_MAX_SIZE];
    AdvertisingDataBuilder adv_data(adv_buffer);
    adv_data.setFlags();
    adv_data.setName("Parkinsons-Monitor");
    adv_data.setLocalServiceList(mbed::make_Span(&PARKINSON_UUID, 1));
    ble_interface.gap().setAdvertisingParameters(LEGACY_ADVERTISING_HANDLE, AdvertisingParameters(advertising_type_t::CONNECTABLE_UNDIRECTED, adv_interval_t(100)));
    ble_interface.gap().setAdvertisingPayload(LEGACY_ADVERTISING_HANDLE, adv_data.getAdvertisingData());
    ble_interface.gap().setEventHandler(&connection_handler);
    ble_interface.gap().startAdvertising(LEGACY_ADVERTISING_HANDLE);
}

void schedule_ble_events(BLE::OnEventsToProcessCallbackContext *context) {
    event_queue.call(Callback<void()>(&context->ble, &BLE::processEvents));
}

void processing_task() {
    float max_freq_acc, max_energy_acc, max_freq_gyr, max_energy_gyr;
    bool fog = false;
    bool was_moving = false;
    while (true) {
        if (window_ready) {
            window_ready = false;
            bool step_detected = false;
            float acc_mean = 0.0f;
            for (int i = 0; i < WINDOW_SIZE; i++) acc_mean += proc_acc[i];
            acc_mean /= WINDOW_SIZE;
            for (int i = 0; i < WINDOW_SIZE; i++) {
                if (std::abs(proc_acc[i] - acc_mean) > STEP_THRESHOLD) step_detected = true;
            }
            run_fft(proc_acc, &max_freq_acc, &max_energy_acc);
            run_fft(proc_gyr, &max_freq_gyr, &max_energy_gyr);
            bool in_motion = (max_energy_acc > ACC_THRESHOLD) || (max_energy_gyr > GYR_THRESHOLD);
            float freq = (max_energy_acc > ACC_THRESHOLD) ? max_freq_acc : max_freq_gyr;
            float energy = (max_energy_acc > ACC_THRESHOLD) ? max_energy_acc : max_energy_gyr;
            bool fog_energy = max_energy_acc > ACC_THRESHOLD;
            string msg;
            if (!fog && was_moving && !step_detected && in_motion && fog_energy) fog = true;
            if (fog) {
                was_moving = false;
                fog = false;
                msg = "FOG detected";
            }
            else if (in_motion) {
                if (step_detected) was_moving = true;
                if (freq > TREMOR_LOW && freq < TREMOR_HIGH) {
                    msg = "Tremor detected";
                }
                else if (freq > DYSKINESIA_LOW && freq < DYSKINESIA_HIGH) {
                    msg = "Dyskinesia detected";
                }
                else {
                    msg = "Looks fine";
                }
            }
            else {
                msg = "Looks fine";
                was_moving = false;
            }
            event_queue.call(report_diagnosis, msg.c_str(), freq, energy);
        }
        ThisThread::sleep_for(1ms);
    }
}

int main() {
    error_led = 0;
    i2c.frequency(400000);
    if (!init_sensor()) {
        error_led = 1;
        while (1) ThisThread::sleep_for(1s);
    }
    if (arm_rfft_fast_init_f32(&S, FFT_SIZE)) {
        error_led = 1;
        while (1) ThisThread::sleep_for(1s);
    }

    ble_interface.onEventsToProcess(schedule_ble_events);
    if (ble_interface.init(on_ble_init_complete) != BLE_ERROR_NONE) {
        error_led = 1;
        while (1) ThisThread::sleep_for(1s);
    }
    ble_thread.start(callback(&event_queue, &EventQueue::dispatch_forever));
    acq_thread.start(acquisition_task);
    proc_thread.start(processing_task);
    while (1) {
        ThisThread::sleep_for(1s);
    }
}