#include <WiFi.h>
#include <PubSubClient.h>
#include "driver/ledc.h"
#include <Wire.h>

// ----- WiFi & MQTT -----
const int NUM_NETWORKS = 5;

const char* SSIDs[NUM_NETWORKS]        = {"AndroidAP", "Masterio", "Masterio", "Masterio", "Yiannis"};
const char* PASSWORDS[NUM_NETWORKS]    = {"password1","masterakhs95", "masterakhs95", "masterakhs95", "14052003"};
const char* MQTT_SERVERS[NUM_NETWORKS] = {"10.101.124.135", "10.58.47.57","10.58.47.104", "10.58.47.123", "10.171.118.124"};

const char* current_mqtt_server = MQTT_SERVERS[0];

const uint16_t MQTT_PORT   = 1883;
const char* MQTT_CLIENTID  = "ESP32Controller";
const char* MQTT_TOPIC_SUB = "thrust-toesp";
const char* MQTT_TOPIC_PUB = "thrust-fromesp";

// ----- 3 LOAD CELLS ΜΕ ΚΟΙΝΟ CLOCK -----
#define PIN_SCK 19  
#define PIN_DOUT_F1 18   // Thrust
#define PIN_DOUT_T1 20   // Torque 1
#define PIN_DOUT_T2 21   // Torque 2

#define ESC_PIN 23
#define RPM_PIN 4
#define I2C_SDA 6
#define I2C_SCL 7

// ----- INA228 / I2C -----
#define I2C_ADDR       0x45
#define I2C_FREQ       400000 
#define REG_VBUS       0x05
#define REG_CURRENT    0x07

// ----- ESC PWM -----
#define ESC_CHANNEL   LEDC_CHANNEL_0
#define ESC_TIMER     LEDC_TIMER_0
#define ESC_SPEEDMODE LEDC_LOW_SPEED_MODE

const float INA228_VBUS_LSB   = 0.0001953125f;
const float PM02D_VBUS_SCALE  = (1.0f / 16.0f);
const float CURRENT_LSB_USER  = 0.00003688f; 

bool use_lowpass_filter = false;
float percentage_old_measurement = 0.8f;

const float MIN_THROTTLE = 1130.0f;
const float MAX_THROTTLE = 2000.0f;
const int PUBLISH_INTERVAL_MS = 50; 
const int POLE_PAIRS = 7;
const int wait_for_network_ms = 5000;

// ----- RPM Median-of-5 Buffer -----
const int RPM_BUF_SIZE = 5;
volatile unsigned long rpm_periods[RPM_BUF_SIZE] = {0};
volatile uint8_t rpm_buf_idx = 0;
volatile unsigned long last_pulse_us = 0;

// ----- Load Cells Median-of-3 Buffer -----
long lc_buf[3][3] = {{0}};
uint8_t lc_idx = 0;
bool lc_initialized = false;

unsigned long lastPublishTime = 0;
bool escArmed = false;

struct Telemetry {
    float newton = 0.0f;  
    float rpm = 0.0f;
    float current = 0.0f;
    float voltage = 0.0f;
    float torque1 = 0.0f;  
    float torque2 = 0.0f;  
    float throttle = MIN_THROTTLE;
};

WiFiClient espClient;
PubSubClient client(espClient);
Telemetry telem; 

// ------------------ RPM ISR ------------------
void IRAM_ATTR onRpmPulse() {
    unsigned long now_us = micros();
    unsigned long diff = now_us - last_pulse_us;
    if (diff > 500) {
        rpm_periods[rpm_buf_idx] = diff;
        rpm_buf_idx = (rpm_buf_idx + 1) % RPM_BUF_SIZE;
        last_pulse_us = now_us;
    }
}

// ------------------ HX711 Safe Multi-Read & Median ------------------
long median3(long a, long b, long c) {
    if ((a <= b && b <= c) || (c <= b && b <= a)) return b;
    if ((b <= a && a <= c) || (c <= a && a <= b)) return a;
    return c;
}

bool areScalesReady() {
    return (digitalRead(PIN_DOUT_F1) == LOW &&
            digitalRead(PIN_DOUT_T1) == LOW &&
            digitalRead(PIN_DOUT_T2) == LOW);
}

bool readScalesRawSafe(long out[3]) {
    uint32_t data[3] = {0, 0, 0};

    // 24 bits δεδομένων με 1us χρονισμό (short critical section μόνο όσο το SCK είναι HIGH)
    for (int bit = 0; bit < 24; bit++) {
        noInterrupts();
        digitalWrite(PIN_SCK, HIGH);
        delayMicroseconds(1);
        data[0] = (data[0] << 1) | (digitalRead(PIN_DOUT_F1) & 1);
        data[1] = (data[1] << 1) | (digitalRead(PIN_DOUT_T1) & 1);
        data[2] = (data[2] << 1) | (digitalRead(PIN_DOUT_T2) & 1);
        digitalWrite(PIN_SCK, LOW);
        interrupts();
        delayMicroseconds(1);
    }

    // 25ος παλμός: Channel A, Gain 128
    noInterrupts();
    digitalWrite(PIN_SCK, HIGH);
    delayMicroseconds(1);
    digitalWrite(PIN_SCK, LOW);
    interrupts();
    delayMicroseconds(1);

    // 24-bit sign extension & απόρριψη ολόκληρης της τριάδας αν υπάρχει σφάλμα συγχρονισμού
    for (int ch = 0; ch < 3; ch++) {
        if (data[ch] & 0x800000UL) {
            data[ch] |= 0xFF000000UL;
        }
        long val = static_cast<long>(static_cast<int32_t>(data[ch]));
        if (val == -1L || val == 0L || val == 8388607L || val == -8388608L) {
            return false;
        }
        out[ch] = val;
    }
    return true;
}

void connectToWiFiandMQTT() {
    for (size_t i = 0; i < NUM_NETWORKS; i++) {
        // Αν είμαστε ήδη στο ίδιο Wi-Fi (π.χ. Masterio), μην ξανακάνεις disconnect
        if (WiFi.status() != WL_CONNECTED || WiFi.SSID() != String(SSIDs[i])) {
            Serial.print("\nTrying to connect to: ");
            Serial.println(SSIDs[i]);
            WiFi.disconnect(true);
            delay(100);
            WiFi.mode(WIFI_STA);
            WiFi.begin(SSIDs[i], PASSWORDS[i]);

            unsigned long startAttemptTime = millis();
            while (WiFi.status() != WL_CONNECTED && millis() - startAttemptTime < wait_for_network_ms) {
                delay(500);
                Serial.print(".");
            }
        }

        if (WiFi.status() == WL_CONNECTED) {
            current_mqtt_server = MQTT_SERVERS[i];
            client.setServer(current_mqtt_server, MQTT_PORT);

            Serial.print("\nWiFi OK (");
            Serial.print(SSIDs[i]);
            Serial.print(") -> Trying MQTT: ");
            Serial.print(current_mqtt_server);
            Serial.print("...");

            if (client.connect(MQTT_CLIENTID)) {
                Serial.println(" CONNECTED!");
                client.subscribe(MQTT_TOPIC_SUB);
                return; // Πέτυχε και Wi-Fi και MQTT
            } else {
                Serial.print(" MQTT failed, rc=");
                Serial.println(client.state());
                // Συνεχίζει στο επόμενο i (π.χ. στην IP του laptop)
            }
        } else {
            Serial.println("\nWiFi timeout or failed.");
        }
    }
}

void reconnect() {
    while (!client.connected()) {
        // Αν έχει ήδη Wi-Fi, δοκιμάζει πρώτα 1 φορά τον τελευταίο broker
        if (WiFi.status() == WL_CONNECTED && current_mqtt_server != nullptr) {
            Serial.print("Attempting MQTT connection to ");
            Serial.print(current_mqtt_server);
            Serial.print("...");
            if (client.connect(MQTT_CLIENTID)) {
                Serial.println(" connected!");
                client.subscribe(MQTT_TOPIC_SUB);
                return;
            }
            Serial.print(" failed, rc=");
            Serial.println(client.state());
        }

        // Αν απέτυχε (ή έπεσε το Wi-Fi), σαρώνει όλη τη λίστα από την αρχή
        connectToWiFiandMQTT();

        if (!client.connected()) {
            Serial.println("No broker found. Retrying in 3 seconds...");
            delay(3000);
        }
    }
}

// ------------------ I2C Helpers ------------------
uint32_t readRegister20bit(uint8_t reg) { 
    Wire.beginTransmission(I2C_ADDR); 
    Wire.write(reg); 
    if (Wire.endTransmission(false) != 0) return 0; 
    
    Wire.requestFrom(static_cast<uint8_t>(I2C_ADDR), static_cast<uint8_t>(3)); 
    uint32_t raw = (Wire.read() << 16) | (Wire.read() << 8) | Wire.read(); 
    return raw & 0xFFFFF; 
}

int32_t readRegister24bitSigned(uint8_t reg) { 
    Wire.beginTransmission(I2C_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return 0; 

    Wire.requestFrom(static_cast<uint8_t>(I2C_ADDR), static_cast<uint8_t>(3));
    int32_t raw = (Wire.read() << 16) | (Wire.read() << 8) | Wire.read();
    if (raw & 0x800000) raw |= 0xFF000000;
    return raw;
}

void updateVoltageAndCurrent() {
    uint32_t rawV = readRegister20bit(REG_VBUS); 
    telem.voltage = rawV * INA228_VBUS_LSB * PM02D_VBUS_SCALE; 

    long sumC = readRegister24bitSigned(REG_CURRENT); 
    sumC += readRegister24bitSigned(REG_CURRENT);
    
    float rawC_avg = static_cast<float>(sumC) / 2.0f;
    telem.current = (rawC_avg * CURRENT_LSB_USER); 
}

// ------------------ ESC Control ------------------
void setMotorPWM(float microseconds) {
    uint32_t maxDuty = (1 << 16) - 1;
    uint32_t duty = static_cast<uint32_t>((microseconds / 20000.0f) * maxDuty);
    if (duty > maxDuty) duty = maxDuty;
    ledc_set_duty(ESC_SPEEDMODE, ESC_CHANNEL, duty);    
    ledc_update_duty(ESC_SPEEDMODE, ESC_CHANNEL);
}

void esc_initialize() {
    setMotorPWM(MIN_THROTTLE);
    delay(3000);
    escArmed = true;
}

// ------------------ PAYLOAD BUILDER & MQTT CALLBACK ------------------
const char* buildPayload() {
    static char packet[140];
    snprintf(packet, sizeof(packet), "Thrust:%.2f,Current:%.4f,Voltage:%.2f,Throttle:%.0f,RPM:%.0f,Torque1:%.2f,Torque2:%.2f", 
            telem.newton, telem.current, telem.voltage, telem.throttle, telem.rpm, telem.torque1, telem.torque2);
    return packet;
}

void callback(char* topic, byte* payload, unsigned int length) {
    char message_str[64];
    if (length >= sizeof(message_str)) length = sizeof(message_str) - 1;
    memcpy(message_str, payload, length);
    message_str[length] = '\0';
    float new_throttle;

    if (sscanf(message_str, "Throttle:%f", &new_throttle) == 1) {
        new_throttle = constrain(new_throttle, MIN_THROTTLE, MAX_THROTTLE);
        telem.throttle = new_throttle;
        if (escArmed) setMotorPWM(telem.throttle);
    }
}

// ------------------ SETUP ------------------
void setup() {
    Serial.begin(115200);
    delay(200);

    // Αρχικοποίηση pins των 3 HX711
    pinMode(PIN_SCK, OUTPUT);
    digitalWrite(PIN_SCK, LOW);
    pinMode(PIN_DOUT_F1, INPUT);
    pinMode(PIN_DOUT_T1, INPUT);
    pinMode(PIN_DOUT_T2, INPUT);
    
    // RPM με FALLING edge για πιο καθαρό trigger
    pinMode(RPM_PIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(RPM_PIN), onRpmPulse, FALLING); 
    
    Wire.begin(I2C_SDA, I2C_SCL);
    Wire.setClock(I2C_FREQ);

    ledc_timer_config_t timerConfig = { 
        .speed_mode       = ESC_SPEEDMODE,
        .duty_resolution  = LEDC_TIMER_16_BIT,
        .timer_num        = ESC_TIMER,
        .freq_hz          = 50,
        .clk_cfg          = LEDC_AUTO_CLK
    };
    ledc_timer_config(&timerConfig);
    
    ledc_channel_config_t channelConfig = {
        .gpio_num       = ESC_PIN,
        .speed_mode     = ESC_SPEEDMODE,
        .channel        = ESC_CHANNEL,
        .intr_type      = LEDC_INTR_DISABLE,
        .timer_sel      = ESC_TIMER,
        .duty           = 0,
        .hpoint         = 0
    };
    ledc_channel_config(&channelConfig);

    esc_initialize();
    connectToWiFiandMQTT();
    client.setCallback(callback);

    Serial.println("System Ready (Safe Multi-HX711 + RPM Median-5)");
}

// ------------------ LOOP ------------------
void loop() {
    if (!client.connected()) reconnect();
    client.loop();

    // 1. Ασφαλής ταυτόχρονη ανάγνωση των 3 Load Cells + Median-of-3
    if (areScalesReady()) {
        long raw_values[3];
        if (readScalesRawSafe(raw_values)) {
            if (!lc_initialized) {
                for (int ch = 0; ch < 3; ch++) {
                    lc_buf[ch][0] = lc_buf[ch][1] = lc_buf[ch][2] = raw_values[ch];
                }
                lc_initialized = true;
            } else {
                for (int ch = 0; ch < 3; ch++) {
                    lc_buf[ch][lc_idx] = raw_values[ch];
                }
                lc_idx = (lc_idx + 1) % 3;
            }

            telem.newton  = static_cast<float>(median3(lc_buf[0][0], lc_buf[0][1], lc_buf[0][2]));
            telem.torque1 = static_cast<float>(median3(lc_buf[1][0], lc_buf[1][1], lc_buf[1][2]));
            telem.torque2 = static_cast<float>(median3(lc_buf[2][0], lc_buf[2][1], lc_buf[2][2]));
        }
    }

    unsigned long now = millis(); 
    if (now - lastPublishTime >= PUBLISH_INTERVAL_MS) {
        
        // Αντιγραφή των 5 τελευταίων περιόδων RPM
        unsigned long local_periods[RPM_BUF_SIZE];
        unsigned long last_pulse;

        noInterrupts();
        for (int i = 0; i < RPM_BUF_SIZE; i++) {
            local_periods[i] = rpm_periods[i];
        }
        last_pulse = last_pulse_us;
        interrupts();

        updateVoltageAndCurrent();

        float current_rpm = 0.0f;
        if (micros() - last_pulse < 250000UL) {
            // Ταξινόμηση (insertion sort) για εύρεση διαμέσου
            for (int i = 1; i < RPM_BUF_SIZE; i++) {
                unsigned long key = local_periods[i];
                int j = i - 1;
                while (j >= 0 && local_periods[j] > key) {
                    local_periods[j + 1] = local_periods[j];
                    j--;
                }
                local_periods[j + 1] = key;
            }

            unsigned long median_period = local_periods[RPM_BUF_SIZE / 2];
            if (median_period > 0) {
                current_rpm = 60000000.0f / (static_cast<float>(median_period) * POLE_PAIRS);
            }
        } else {
            noInterrupts();
            for (int i = 0; i < RPM_BUF_SIZE; i++) rpm_periods[i] = 0;
            interrupts();
        }

        if (use_lowpass_filter) {
            if (current_rpm == 0.0f) telem.rpm = 0.0f; 
            else telem.rpm = (telem.rpm * percentage_old_measurement) + (current_rpm * (1.0f - percentage_old_measurement)); 
        } else {
            telem.rpm = current_rpm;
        }

        // 2. Αποστολή μέσω MQTT με την ακριβή μορφή που περιμένει το GUI
        const char* payload = buildPayload();
        client.publish(MQTT_TOPIC_PUB, payload);
        
        lastPublishTime = now; 
    }
}