// ================================================================
// TeleControl (UNO R4 WiFi) — Organized Sketch
//  - High-resolution NTP-based timekeeping
//  - Robust Alt/Az <-> RA/Dec conversions (atan2 hour angle)
//  - HTTP endpoints + motion control
//  - Cleaned unused helpers; added section tags
// ================================================================
#include "FspTimer.h"
#include <WiFiS3.h>
#include <Arduino_JSON.h>
#include <Arduino.h>
#include <digitalWriteFast.h>

const char ssid[] = "jakes_diner";              // change your network SSID (name)
const char pass[] = "dapper soli wears a tie";  // change your network password (use for WPA, or use as key for WEP)

WiFiServer server(80);
WiFiClient client;

WiFiUDP udp;
const char* ntpServer = "pool.ntp.org";
const int ntpPort = 123;
const unsigned long seventyYears = 2208988800UL;  // 1970 - 1900

// Motion profile parameters
#define START_INTERVAL 650
#define MIN_INTERVAL 10
#define ACCEL_RATE 1

//General state
float lat = 44.250389, lon = -85.399429;

double   epoch_base_sec   = 0.0;   // UTC seconds at last sync (fractional OK)
static uint32_t epoch_base_ms  = 0;     // millis() captured at last sync
unsigned long last_ntp_sync_ms = 0;

bool trackingEnabled = false;
unsigned long lastTrackingUpdate = 0;
unsigned long trackingInterval = 1;  // ms
float tracked_ra = 0.0, tracked_dec = 0.0;
float MAX_TOLERABLE_ROTATION_ARCSEC = 0.5;  // Limit for 6D + 1200mm FL
// Motion state AZ
FspTimer motion_timer;
#define AZ_STEP_PIN 2
#define AZ_DIR_PIN 5
volatile int32_t az_current_step = 0;
volatile int32_t az_home_deg = 0;
volatile uint16_t az_step_interval = START_INTERVAL;
volatile uint16_t az_step_timer = 0;
volatile bool az_step_pin_state = false;
volatile uint32_t az_start_time_us = 0;
volatile uint32_t az_end_time_us = 0;
volatile int32_t az_target_steps = 0;
volatile unsigned long az_move_start = 0;
volatile float last_az_move_time_sec = 0;
float az_steps_per_degree = 13972.2222222                   ;
float az_deg_per_step = 1.0 / az_steps_per_degree;
int az_backlash_steps = 100;
bool az_nudge = false; 
// Motion state ALT
FspTimer alt_motion_timer;
#define ALT_STEP_PIN 4
#define ALT_DIR_PIN 7
volatile int32_t alt_current_step = 0;
volatile int32_t alt_home_deg = 0;
volatile uint16_t alt_step_interval = START_INTERVAL;
volatile uint16_t alt_step_timer = 0;
volatile bool alt_step_pin_state = false;
volatile uint32_t alt_start_time_us = 0;
volatile uint32_t alt_end_time_us = 0;
volatile int32_t alt_target_steps = 0;
volatile unsigned long alt_move_start = 0;
volatile float last_alt_move_time_sec = 0;
float alt_steps_per_degree = 6354.322754;
float alt_deg_per_step = 1.0 / alt_steps_per_degree;
int alt_backlash_steps = 100;
bool alt_nudge = false; 
// Stellarium
String stellariumHost = "192.168.1.2";  // IP or hostname
int stellariumPort = 8091;
String trackingTargetName = "NA";
unsigned long lastCorrectionFetch = 0;
unsigned long correctionIntervalMs = 30000; // default = 30s

void setup() {
  pinMode(AZ_STEP_PIN, OUTPUT);
  pinMode(AZ_DIR_PIN, OUTPUT);
  pinMode(ALT_STEP_PIN, OUTPUT);
  pinMode(ALT_DIR_PIN, OUTPUT);

  Serial.begin(115200);
  delay(5000);

  connectWiFi();
  server.begin();

  // === Try NTP Sync ===
  unsigned long ntpEpoch = fetchNtpEpoch();
  if (ntpEpoch > 1000000000UL) {
    setEpochFromNTP(ntpEpoch);
    Serial.println("[NTP] Epoch time set.");
  } else {
    Serial.println("[NTP] Using default or previously stored epoch.");
  }

  beginTimer(100000);  // 10us tick 100kHz
}

void loop() {
  WiFiClient client = server.available();
  if (client) {
    static String request = "";  // Make request persistent between loop calls

    while (client.available()) {
      char c = client.read();
      request += c;
      // Look for end of headers
      if (request.endsWith("\r\n\r\n")) {
        handleRequest(client, request);
        client.stop();
        request = "";
        break;
      }
    }
    // If client disconnected before full request
    if (!client.connected()) {
      client.stop();
      request = "";
    }
  }

  if(trackingEnabled && !az_nudge && !alt_nudge) updateTracking();  
}

void connectWiFi() {
  Serial.print("Connecting to WiFi");
  //WiFi.setHostname("altaz-scope");  // Hostname will be "altaz-scope"
  WiFi.begin(ssid, pass);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nConnected.");
  Serial.println(WiFi.localIP());
}

bool beginTimer(float rate) {
  uint8_t timer_type = GPT_TIMER;
  int8_t tindex_az = FspTimer::get_available_timer(timer_type);
  if (tindex_az < 0) tindex_az = FspTimer::get_available_timer(timer_type, true);
  if (tindex_az < 0) return false;

  FspTimer::force_use_of_pwm_reserved_timer();
  if (!motion_timer.begin(TIMER_MODE_PERIODIC, timer_type, tindex_az, rate, 0.0f, timer_callback)) return false;
  if (!motion_timer.setup_overflow_irq()) return false;
  if (!motion_timer.open()) return false;
  if (!motion_timer.start()) return false;
  return true;
}

__attribute__((always_inline)) void timer_callback(timer_callback_args_t*) {
  int32_t remaining;
  uint32_t decel_steps;

  if (az_current_step != az_target_steps) {
    if (++az_step_timer >= az_step_interval) {
      az_step_timer = 0;

      digitalWriteFast(AZ_STEP_PIN, az_step_pin_state);
      az_step_pin_state = !az_step_pin_state;

      if (az_step_pin_state) {
        if (az_current_step == 0)
          az_start_time_us = micros();
        remaining = az_target_steps - az_current_step;
        az_current_step += (remaining > 0) - (remaining < 0);

        // Optimized deceleration estimate
        decel_steps = (START_INTERVAL - az_step_interval + ACCEL_RATE - 1) / ACCEL_RATE;


        // Decide motion phase
        if (remaining <= decel_steps) {
          if (az_step_interval + ACCEL_RATE <= START_INTERVAL)
            az_step_interval += ACCEL_RATE;
        } else if (az_step_interval > MIN_INTERVAL + ACCEL_RATE) {
          az_step_interval -= ACCEL_RATE;
        } else {
          az_step_interval = MIN_INTERVAL;
        }

        if (az_current_step == az_target_steps) {
          last_alt_move_time_sec = (millis() - alt_move_start) / 1000.0;
          az_step_interval = 0xFFFF;
          az_end_time_us = micros();
          az_step_interval = START_INTERVAL;
          az_nudge = false; 
        }
      }
    }
  }

  if (alt_current_step != alt_target_steps) {
    if (++alt_step_timer >= alt_step_interval) {
      alt_step_timer = 0;

      digitalWriteFast(ALT_STEP_PIN, alt_step_pin_state);
      alt_step_pin_state = !alt_step_pin_state;

      if (alt_step_pin_state) {
        if (alt_current_step == 0)
          alt_start_time_us = micros();

        remaining = alt_target_steps - alt_current_step;
        alt_current_step += (remaining > 0) - (remaining < 0);

        // Optimized deceleration estimate
        decel_steps = (START_INTERVAL - alt_step_interval + ACCEL_RATE - 1) / ACCEL_RATE;

        // Decide motion phase
        if (remaining <= decel_steps) {
          if (alt_step_interval + ACCEL_RATE <= START_INTERVAL)
            alt_step_interval += ACCEL_RATE;
        } else if (alt_step_interval > MIN_INTERVAL + ACCEL_RATE) {
          alt_step_interval -= ACCEL_RATE;
        } else {
          alt_step_interval = MIN_INTERVAL;
        }

        if (alt_current_step == alt_target_steps) {
          last_az_move_time_sec = (millis() - az_move_start) / 1000.0;
          alt_step_interval = 0xFFFF;
          alt_end_time_us = micros();
          alt_step_interval = START_INTERVAL;
          alt_nudge = false; 
        }
      }
    }
  }
}

// === Tracking Logic ===
void updateTracking() {
  float alt_deg = alt_current_step / alt_steps_per_degree;
  float az_deg  = az_current_step / az_steps_per_degree;
  float alt_target_deg = alt_target_steps / alt_steps_per_degree;
  float az_target_deg  = az_target_steps  / az_steps_per_degree;

  // Normalize AZ values to match Stellarium-style 0–360°
  az_deg = normalize360(az_deg);
  az_target_deg = normalize360(az_target_deg);

  // High-resolution UTC now
  double nowUTC = currentEpochUTCd();

  Serial.print("RA: ");  printRA(tracked_ra);
  Serial.print("DEC: "); printDEC(tracked_dec);

  // For verification, convert back to Alt/Az from tracked RA/Dec (should match input)
  float alt, az;
  convertRaDecToAltAz(lat, lon, tracked_ra, tracked_dec, nowUTC, alt, az);
  printALT(alt);
  printAZ(az);
  setTarget(alt, az);
}

// ===== Astronomy: Alt/Az -> RA/Dec (quadrant-safe) =====


void convertAltAzToRaDec(float lat_deg, float lon_deg, float alt_deg, float az_deg, double epoch_utc_sec, float &ra_hours, float &dec_deg){
  // LST (hours)
  double LST_h = getLocalSiderealTimeHours(epoch_utc_sec, (double)lon_deg);

  // Radians (double precision)
  const double D2R = M_PI / 180.0;
  double phi = lat_deg * D2R;
  double a   = alt_deg * D2R;
  double A   = wrap360d(az_deg) * D2R;   // 0=N, 90=E

  // Declination
  double sdec = sin(a)*sin(phi) + cos(a)*cos(phi)*cos(A);
  if (sdec >  1.0) sdec =  1.0;
  if (sdec < -1.0) sdec = -1.0;
  double dec = asin(sdec);
  dec_deg = (float)(dec * 180.0 / M_PI);

  // Hour angle via atan2 (full quadrant)
  double cosdec = cos(dec);
  if (fabs(cosdec) < 1e-12) cosdec = (cosdec < 0 ? -1.0 : 1.0) * 1e-12; // pole guard

  double sinH = -sin(A) * cos(a) / cosdec;
  double cosH = (sin(a) - sin(phi)*sin(dec)) / (cos(phi)*cosdec);
  double H = atan2(sinH, cosH);                   // radians
  double H_h = (H * 180.0 / M_PI) / 15.0;         // hours

  // RA = LST - H  (wrap to 0..24)
  double ra_h = wrap24d(LST_h - H_h);
  ra_hours = (float)ra_h;
}
// ===== Astronomy: RA/Dec -> Alt/Az (quadrant-safe) =====

void convertRaDecToAltAz(float lat_deg, float lon_deg, float ra_hours, float dec_deg,double epoch_utc_sec, float &alt_out_deg, float &az_out_deg){
  // LST (hours)
  double LST_h = getLocalSiderealTimeHours(epoch_utc_sec, (double)lon_deg);

  // Hour angle H = LST - RA (wrap to (-12..+12] hours for stable trig)
  double H_h = LST_h - (double)ra_hours;
  H_h = fmod(H_h + 12.0, 24.0); if (H_h < 0) H_h += 24.0; H_h -= 12.0;

  // Radians
  const double D2R = M_PI / 180.0;
  double phi = (double)lat_deg * D2R;
  double dec = (double)dec_deg * D2R;
  double H   = (H_h * 15.0) * D2R;

  // Altitude
  double sAlt = sin(phi)*sin(dec) + cos(phi)*cos(dec)*cos(H);
  if (sAlt >  1.0) sAlt =  1.0;
  if (sAlt < -1.0) sAlt = -1.0;
  double alt = asin(sAlt);
  alt_out_deg = (float)(alt * 180.0 / M_PI);

  // Azimuth (0°=N, 90°=E)
  double cosAlt = cos(alt);
  if (fabs(cosAlt) < 1e-12) cosAlt = (cosAlt < 0 ? -1.0 : 1.0) * 1e-12;

  double sinA = -sin(H) * cos(dec) / cosAlt;
  double cosA = (sin(dec) - sin(phi)*sin(alt)) / (cos(phi)*cosAlt);
  double A = atan2(sinA, cosA);
  double A_deg = A * 180.0 / M_PI;

  // wrap 0..360
  A_deg = fmod(A_deg, 360.0); if (A_deg < 0) A_deg += 360.0;
  az_out_deg = (float)A_deg;
}

// LST from UTC epoch (double seconds); returns HOURS in [0,24)
// ===== Sidereal Time: GMST -> LST (hours) =====
double getLocalSiderealTimeHours(double epoch_utc_sec, double longitude_deg) {
  // Unix -> Julian Date with fraction
  double JD = epoch_utc_sec / 86400.0 + 2440587.5;
  double d  = JD - 2451545.0; // days since J2000.0

  // GMST in hours (IAU linear approx; good for this use)
  double GMST_h = fmod(18.697374558 + 24.06570982441908 * d, 24.0);
  if (GMST_h < 0) GMST_h += 24.0;

  // Local Sidereal Time in hours
  double LST_h = GMST_h + longitude_deg / 15.0;
  LST_h = fmod(LST_h, 24.0);
  if (LST_h < 0) LST_h += 24.0;
  return LST_h;
}
static inline double wrap24d(double h) {
  double r = fmod(h, 24.0);
  return (r < 0) ? r + 24.0 : r;
}
static inline double wrap360d(double x) {
  double r = fmod(x, 360.0);
  return (r < 0) ? r + 360.0 : r;
}
// ---- Pretty printers ----
// ===== Formatting: Pretty-print RA (h m s) =====
void printRA(float ra) {
  int h = (int)ra;
  float rem = (ra - h) * 60.0f;
  int m = (int)rem;
  float s = (rem - m) * 60.0f;

  // tidy rounding to avoid 59.99 -> 60.00 edge
  if (s >= 59.995f) { s = 0.0f; m += 1; }
  if (m >= 60) { m = 0; h = (h + 1) % 24; }

  Serial.print(h); Serial.print("h ");
  Serial.print(m); Serial.print("m ");
  Serial.print(s, 2); Serial.println("s");
}
// ===== Formatting: Pretty-print Dec (° ′ ″) =====

void printDEC(float dec) {
  char sign = (dec < 0) ? '-' : '+';
  float adec = fabs(dec);
  int d = (int)adec;
  float rem = (adec - d) * 60.0f;
  int am = (int)rem;
  float as = (rem - am) * 60.0f;

  if (as >= 59.995f) { as = 0.0f; am += 1; }
  if (am >= 60) { am = 0; d += 1; }

  Serial.print(sign);
  Serial.print(d);  Serial.print("° ");
  Serial.print(am); Serial.print("' ");
  Serial.print(as, 2); Serial.println("\"");
}

// Pretty print ALT (+/-DD° MM' SS.SS")
// ===== Formatting: Pretty-print Alt (±° ′ ″) =====
void printALT(float alt_deg) {
  char sign = (alt_deg < 0) ? '-' : '+';
  float a = fabsf(alt_deg);

  int d = (int)a;
  float rem = (a - d) * 60.0f;
  int m = (int)rem;
  float s = (rem - m) * 60.0f;

  // rounding carry
  if (s >= 59.995f) { s = 0.0f; m += 1; }
  if (m >= 60) { m = 0; d += 1; }
  if (d > 90) { d = 90; m = 0; s = 0.0f; } // guard near poles

  Serial.print("ALT: ");
  Serial.print(sign);
  Serial.print(d);  Serial.print("° ");
  Serial.print(m);  Serial.print("' ");
  Serial.print(s, 2); Serial.println("\"");
}

// Pretty print AZ (DDD° MM' SS.SS"), az wrapped to [0,360)
// ===== Formatting: Pretty-print Az (° ′ ″, 0..360) =====
void printAZ(float az_deg) {
  float az = fmodf(az_deg, 360.0f);
  if (az < 0) az += 360.0f;

  int d = (int)az;
  float rem = (az - d) * 60.0f;
  int m = (int)rem;
  float s = (rem - m) * 60.0f;

  // rounding carry; wrap 360° -> 0°
  if (s >= 59.995f) { s = 0.0f; m += 1; }
  if (m >= 60) { m = 0; d += 1; }
  if (d >= 360) { d = 0; }

  Serial.print("AZ: ");
  Serial.print(d);  Serial.print("° ");
  Serial.print(m);  Serial.print("' ");
  Serial.print(s, 2); Serial.println("\"");
}


void setEpochFromNTP(uint32_t ntp_epoch_seconds) {
  epoch_base_sec   = (double)ntp_epoch_seconds;
  epoch_base_ms    = millis();
  last_ntp_sync_ms = epoch_base_ms;
}

// Get current UTC epoch in **double seconds** (millisecond resolution)
double currentEpochUTCd() {
  if (epoch_base_sec == 0.0) return 0.0;
  uint32_t dm = millis() - epoch_base_ms;       // wrap-safe with uint32_t
  return epoch_base_sec + (double)dm * 1e-3;    // seconds with fraction
}

String getParamValue(String request, String param) {
  int start = request.indexOf(param + "=");
  if (start == -1) return "";
  int begin = start + param.length() + 1;
  int end = request.indexOf("&", begin);
  if (end == -1) end = request.indexOf(" ", begin);  // end of line
  if (end == -1) end = request.length();
  return request.substring(begin, end);
}

float shortestAngularDistance(float fromDeg, float toDeg) {
  float delta = fmod((toDeg - fromDeg + 540.0), 360.0) - 180.0;
  return delta;
}

void setTarget(float alt, float az) {
  // === AZIMUTH WRAPAROUND CORRECTION ===
  float current_az_deg = az_current_step / az_steps_per_degree;
  float delta_az_deg = shortestAngularDistance(current_az_deg, az);
  long new_az_target_steps = az_current_step + delta_az_deg * az_steps_per_degree;

  // === ALT WRAPAROUND PROTECTION (optional) ===
  float current_alt_deg = alt_current_step / alt_steps_per_degree;
  float delta_alt_deg = alt - current_alt_deg;
  long new_alt_target_steps = alt_current_step + delta_alt_deg * alt_steps_per_degree;

  
  // === ALTITUDE BACKLASH HANDLING ===
  int current_alt_dir = digitalRead(ALT_DIR_PIN);
  long delat_alt_steps = alt_current_step - new_alt_target_steps;
  int requested_alt_dir =  delat_alt_steps > 0 ? HIGH : LOW;

  /*
  if (current_alt_dir != requested_alt_dir && delat_alt_steps != 0) {
    if (requested_alt_dir == HIGH) {
      new_alt_target_steps -= alt_backlash_steps;
    } else {
      new_alt_target_steps += alt_backlash_steps;
  }

  Serial.print("[ALT Backlash] Direction change → applied ");
  Serial.print(alt_backlash_steps);
  Serial.println(" steps.");

  }
  */
  // === AZIMUTH BACKLASH HANDLING ===
  int current_az_dir = digitalRead(AZ_DIR_PIN);
  long delta_az_steps = az_current_step - new_az_target_steps; 
  int requested_az_dir = delta_az_steps > 0 ? HIGH : LOW;

  /*
  if (current_az_dir != requested_az_dir && delta_az_steps != 0) {
    if (requested_az_dir == HIGH) {
      new_az_target_steps -= az_backlash_steps;
    } else {
      new_az_target_steps += az_backlash_steps;
    }

    Serial.print("[AZ Backlash] Direction change → applied ");
    Serial.print(az_backlash_steps);
    Serial.println(" steps.");
  }
  */

  // === Apply Target and Step State ===
  alt_target_steps = new_alt_target_steps;
  az_target_steps = new_az_target_steps;


  digitalWrite(ALT_DIR_PIN, requested_alt_dir);
  digitalWrite(AZ_DIR_PIN, requested_az_dir);
}

unsigned long fetchNtpEpoch() {
  byte packetBuffer[48] = { 0 };

  // NTP packet setup
  packetBuffer[0] = 0b11100011;  // LI, Version, Mode
  // rest is already 0

  udp.begin(2390);  // any local port
  udp.beginPacket(ntpServer, ntpPort);
  udp.write(packetBuffer, 48);
  udp.endPacket();

  delay(500);

  if (udp.parsePacket()) {
    udp.read(packetBuffer, 48);
    unsigned long high = word(packetBuffer[40], packetBuffer[41]);
    unsigned long low = word(packetBuffer[42], packetBuffer[43]);
    unsigned long secsSince1900 = high << 16 | low;
    return secsSince1900 - seventyYears;
  }

  return 0;  // failed
}
float normalize360(float angle) {
  while (angle < 0) angle += 360;
  while (angle >= 360) angle -= 360;
  return angle;
}

float estimateStepTime(unsigned long steps) {
  float interval_us = 500.0;           // Actual interval in microseconds
  return (steps * interval_us) / 1e6;  // Convert µs to seconds
}

float estimateTotalMoveTime() {
  unsigned long alt_steps = abs(alt_target_steps - alt_current_step);
  unsigned long az_steps = abs(az_target_steps - az_current_step);

  float alt_time = estimateStepTime(alt_steps);
  float az_time = estimateStepTime(az_steps);

  return max(alt_time, az_time);  // seconds
}

unsigned long getCurrentEpoch() {
  unsigned long epoch = (unsigned long)floor(currentEpochUTCd());
  Serial.print("Current Epoch (Unix time): ");
  Serial.println(epoch);
  return epoch;
}

// === Utility Functions ===
String fetchStellariumTarget(String targetName) {
  WiFiClient targetClient;
  if (!targetClient.connect(stellariumHost.c_str(), stellariumPort)) {
    Serial.println("Failed to connect to Stellarium.");
    return "";
  }

  targetClient.print("GET /api/objects/info?name=" + targetName + "&format=json HTTP/1.1\r\n");
  targetClient.print("Host: " + stellariumHost + "\r\n");
  targetClient.print("Connection: close\r\n\r\n");

  String response = "";
  bool headersEnded = false;
  while (targetClient.connected() || targetClient.available()) {
    if (targetClient.available()) {
      String line = targetClient.readStringUntil('\n');
      if (line == "\r") {
        headersEnded = true;
        continue;
      }
      if (headersEnded) {
        response += line;
      }
    }
  }
  targetClient.stop();
  return response;
}

bool parseStellariumAltAz(String json, float& alt, float& az) {
  JSONVar data = JSON.parse(json);

  if (JSON.typeof(data) != "object") {
    Serial.println("[parseStellariumAltAz] Invalid JSON.");
    return false;
  }

  if (!data.hasOwnProperty("altitude") || !data.hasOwnProperty("azimuth")) {
    Serial.println("[parseStellariumAltAz] Missing altitude or azimuth");
    return false;
  }

  alt = (float)(double)data["altitude"];
  az = (float)(double)data["azimuth"];

  Serial.print("[parseStellariumAltAz] Parsed Alt: ");
  Serial.print(alt);
  Serial.print("°, Az: ");
  Serial.println(az);

  return true;
}

// Estimate field rotation rate in arcseconds per second
float estimateFieldRotationRate(float alt, float az, float lat_deg) {
  float lat = radians(lat_deg);
  float a = radians(alt);
  float A = radians(az);

  // Approximate rotation rate of Earth in radians per second
  float omega = 7.2921150e-5;

  // Field rotation rate formula (rad/sec)
  float dtheta_dt = omega * cos(lat) * cos(A) / cos(a);

  // Convert rad/sec → arcsec/sec
  float arcsec_per_sec = degrees(dtheta_dt) * 3600.0;

  return arcsec_per_sec;
}

void sendJSON(WiFiClient& client, String json, int code = 200) {
  client.println("HTTP/1.1 " + String(code) + " OK");
  client.println("Content-Type: application/json");
  client.println("Connection: close");
  client.println();
  client.println(json);
}


void handleClient(WiFiClient& client) {
  Serial.println("Handling client request...");

  String requestLine = client.readStringUntil('\n');
  requestLine.trim();  // Remove trailing \r or whitespace

  Serial.print("Request line: ");
  Serial.println(requestLine);

  // Basic response to any request
  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: text/plain");
  client.println("Connection: close");
  client.println();
  client.println("Hello from Arduino!");

  // You can parse the path if needed
  if (requestLine.startsWith("GET /somepath")) {
    // Handle specific path logic
  }
}

// === API Server ===
void handleRequest(WiFiClient& client, String request) {
  if (request.startsWith("GET /system_status")) {
    JSONVar status;

    // Raw values
    float alt_deg = alt_current_step / alt_steps_per_degree;
    float az_deg = az_current_step / az_steps_per_degree;
    float alt_target_deg = alt_target_steps / alt_steps_per_degree;
    float az_target_deg = az_target_steps / az_steps_per_degree;

    // Normalize AZ values to match Stellarium-style 0–360°
    az_deg = normalize360(az_deg);
    az_target_deg = normalize360(az_target_deg);
float rotationRate = estimateFieldRotationRate(alt_deg, az_deg, lat);  // arcsec/sec

    status["alt"] = alt_deg;
    status["az"] = az_deg;
    status["alt_target"] = alt_target_deg;
    status["az_target"] = az_target_deg;
    status["alt_step_count"] = alt_current_step;
    status["az_step_count"] = az_current_step;
    status["alt_steps_per_degree"] = alt_steps_per_degree;
    status["az_steps_per_degree"] = az_steps_per_degree;
    status["alt_home_degree"] = alt_home_deg;
    status["az_home_degree"] = az_home_deg;
    //status["last_alt_move_sec"] = last_alt_move_time_sec;
   //status["last_az_move_sec"] = last_az_move_time_sec;
    status["tracking_target"] = trackingTargetName;
    //status["correction_interval_sec"] = correctionIntervalMs / 1000UL;
    //status["field_rotation_rate"] = rotationRate;
    // Max exposure before trailing (sec)
    if (rotationRate > 0.0001) {
      //status["max_exposure"] = MAX_TOLERABLE_ROTATION_ARCSEC / rotationRate;
    } else {
      //status["max_exposure"] = 9999.0;  // basically unlimited at poles/horizon
    }
    status["lat"] = lat;
    status["lon"] = lon;
    status["epoch"] = getCurrentEpoch();
    status["tracking"] = trackingEnabled;

    String response = JSON.stringify(status);
    sendJSON(client, response);
  }

  else if (request.startsWith("GET /move_relative_steps?")) {
    float alt_delta = getParamValue(request, "alt_delta").toFloat();
    float az_delta = getParamValue(request, "az_delta").toFloat();

    long prev_alt = alt_target_steps;
    long prev_az = az_target_steps;

    long new_alt = alt_target_steps + alt_delta;
    long new_az = az_target_steps + az_delta;

    if(alt_delta != 0) alt_nudge = true; 
    if(az_delta != 0) az_nudge = true; 

    Serial.println("[move_relative_steps] Request received.");
    Serial.print("  ALT steps delta: ");
    Serial.println(alt_delta);
    Serial.print("  AZ  steps delta: ");
    Serial.println(az_delta);

    Serial.print("  ALT target (old → new): ");
    Serial.print(prev_alt);
    Serial.print(" → ");
    Serial.println(new_alt);
    Serial.print("  AZ  target (old → new): ");
    Serial.print(prev_az);
    Serial.print(" → ");
    Serial.println(new_az);

    setTarget(new_alt / alt_steps_per_degree, new_az / az_steps_per_degree);  // Converts back to degrees

    float time_est = estimateTotalMoveTime();
    sendJSON(client, "{\"status\":\"ok\",\"alt_start_steps\":" + String(prev_alt) + ",\"az_start_steps\":" + String(prev_az) + ",\"alt_target_steps\":" + String(new_alt) + ",\"az_target_steps\":" + String(new_az) + ",\"estimated_time_sec\":" + String(time_est, 3) + "}");
  }

  else if (request.startsWith("GET /move_relative_degrees?")) {
    float alt_deg_delta = getParamValue(request, "alt_delta").toFloat();
    float az_deg_delta = getParamValue(request, "az_delta").toFloat();

    long prev_alt = alt_target_steps;
    long prev_az = az_target_steps;

    float alt_delta_steps = alt_deg_delta * alt_steps_per_degree;
    float az_delta_steps = az_deg_delta * az_steps_per_degree;

    long new_alt = alt_target_steps + alt_delta_steps;
    long new_az = az_target_steps + az_delta_steps;

    Serial.println("[move_relative_degrees] Request received.");
    Serial.print("  ALT degrees delta: ");
    Serial.println(alt_deg_delta);
    Serial.print("  AZ  degrees delta: ");
    Serial.println(az_deg_delta);
    Serial.print("  ALT target (steps): ");
    Serial.print(prev_alt);
    Serial.print(" → ");
    Serial.println(new_alt);
    Serial.print("  AZ  target (steps): ");
    Serial.print(prev_az);
    Serial.print(" → ");
    Serial.println(new_az);

    setTarget(new_alt / alt_steps_per_degree, new_az / az_steps_per_degree);  // Converts back to degrees

    float time_est = estimateTotalMoveTime();
    sendJSON(client, "{\"status\":\"ok\",\"alt_start_deg\":" + String(prev_alt / alt_steps_per_degree, 3) + ",\"az_start_deg\":" + String(prev_az / az_steps_per_degree, 3) + ",\"alt_target_deg\":" + String(new_alt / alt_steps_per_degree, 3) + ",\"az_target_deg\":" + String(new_az / az_steps_per_degree, 3) + ",\"estimated_time_sec\":" + String(time_est, 3) + "}");
  }

  else if (request.startsWith("GET /move_absolute?")) {
    float alt = getParamValue(request, "alt").toFloat();
    float az = getParamValue(request, "az").toFloat();

    long prev_alt_steps = alt_target_steps;
    long prev_az_steps = az_target_steps;

    float prev_alt_deg = prev_alt_steps / alt_steps_per_degree;
    float prev_az_deg = prev_az_steps / az_steps_per_degree;

    long new_alt_steps = alt * alt_steps_per_degree;
    long new_az_steps = az * az_steps_per_degree;

    Serial.println("[move_absolute] Request received.");
    Serial.print("  ALT degrees: ");
    Serial.println(alt);
    Serial.print("  AZ  degrees: ");
    Serial.println(az);
    Serial.print("  ALT steps (old → new): ");
    Serial.print(prev_alt_steps);
    Serial.print(" → ");
    Serial.println(new_alt_steps);
    Serial.print("  AZ  steps (old → new): ");
    Serial.print(prev_az_steps);
    Serial.print(" → ");
    Serial.println(new_az_steps);

    setTarget(alt, az);

    float time_est = estimateTotalMoveTime();

    sendJSON(client,"{\"status\":\"ok\",""\"alt_start_deg\":"+ String(prev_alt_deg, 3) + ",\"az_start_deg\":" + String(prev_az_deg, 3) + ",\"alt_target_deg\":" + String(alt, 3) + ",\"az_target_deg\":" + String(az, 3) + ",\"alt_target_steps\":" + String(new_alt_steps) + ",\"az_target_steps\":" + String(new_az_steps) + ",\"estimated_time_sec\":" + String(time_est, 3) + "}");
  }

  else if (request.startsWith("GET /track_on")) {
    float alt = alt_current_step / alt_steps_per_degree;
    float az = az_current_step / az_steps_per_degree;
    // Normalize AZ values to match Stellarium-style 0–360°
    az = normalize360(az);
    alt = normalize360(alt);
    double nowUTC = currentEpochUTCd();
    convertAltAzToRaDec(lat, lon, alt, az, nowUTC, tracked_ra, tracked_dec);
    trackingEnabled = true;
    sendJSON(client,
      "{\"status\":\"ok\",\"tracking\":true,\"ra\":" + String(tracked_ra, 6) + ",\"dec\":" + String(tracked_dec, 6) + "}"
    );
  }

  else if (request.startsWith("GET /track_off")) {
    trackingEnabled = false;
    sendJSON(client, "{\"status\":\"ok\",\"tracking\":false}");
  }

  else if (request.startsWith("POST /set_location?")) {
    lat = getParamValue(request, "lat").toFloat();
    lon = getParamValue(request, "lon").toFloat();
    sendJSON(client, "{\"status\":\"ok\"}");
  }

  else if (request.startsWith("GET /set_time?")) {
    if (request.indexOf("epoch=") != -1) {
      setEpochFromNTP(getParamValue(request, "epoch").toInt());
      sendJSON(client, "{\"status\":\"ok\",\"source\":\"manual\"}");
    } else if (request.indexOf("ntp=true") != -1) {
      unsigned long newEpoch = fetchNtpEpoch();
      if (newEpoch > 1000000000UL) { setEpochFromNTP(newEpoch); 
        sendJSON(client, "{\"status\":\"ok\",\"source\":\"ntp\",\"epoch\":" + String(getCurrentEpoch()) + "}");
      } else {
        sendJSON(client, "{\"status\":\"error\",\"reason\":\"ntp_timeout\"}", 504);
      }
    } else {
      sendJSON(client, "{\"error\":\"invalid parameters\"}", 400);
    }
  }



  else if (request.startsWith("GET /goto_target?")) {
    String targetName = getParamValue(request, "target");
    Serial.print("[goto_target] Requested target: ");
    Serial.println(targetName);

    String json = fetchStellariumTarget(targetName);

    Serial.print("[goto_target] Stellarium raw response: ");
    Serial.println(json);

    float alt = 0, az = 0;
    if (json.length() > 0 && parseStellariumAltAz(json, alt, az)) {
      Serial.print("[goto_target] Parsed Alt: ");
      Serial.print(alt);
      Serial.print("°, Az: ");
      Serial.print(az);
      Serial.println("°");

      alt_target_steps = alt * alt_steps_per_degree;
      az_target_steps = az * az_steps_per_degree;

      Serial.print("[goto_target] alt_target_steps: ");
      Serial.print(alt_target_steps);
      Serial.print(", az_target_steps: ");
      Serial.println(az_target_steps);

      setTarget(alt, az);

      float eta = estimateTotalMoveTime();
      Serial.print("[goto_target] Estimated time to move: ");
      Serial.print(eta, 3);
      Serial.println(" seconds");

      sendJSON(client, "{\"status\":\"ok\",\"alt\":" + String(alt) + ",\"az\":" + String(az) + ",\"estimated_time\":" + String(eta, 3) + "}");
    } else {
      Serial.println("[goto_target] Failed to resolve or parse Stellarium response.");
      sendJSON(client, "{\"error\":\"failed to resolve target\"}", 500);
    }
  }

  else if (request.startsWith("GET /set_from_target?")) {
    String targetName = getParamValue(request, "target");
    Serial.print("[set_from_target] Requested target: ");
    Serial.println(targetName);

    String json = fetchStellariumTarget(targetName);
    Serial.print("[set_from_target] Stellarium raw response: ");
    Serial.println(json);

    float alt = 0, az = 0;
    if (json.length() > 0 && parseStellariumAltAz(json, alt, az)) {
      Serial.print("[set_from_target] Parsed Alt: ");
      Serial.print(alt);
      Serial.print("°, Az: ");
      Serial.println(az);

      alt_current_step = alt * alt_steps_per_degree;
      az_current_step = az * az_steps_per_degree;
      alt_home_deg = alt; 
      az_home_deg = az; 
      alt_target_steps = alt_current_step;
      az_target_steps = az_current_step;

      

      Serial.print("[set_from_target] Zeroed alt_current_step: ");
      Serial.print(alt_current_step);
      Serial.print(", az_current_step: ");
      Serial.println(az_current_step);

      sendJSON(client, "{\"status\":\"ok\",\"zeroedToTarget\":true,\"alt\":" + String(alt) + ",\"az\":" + String(az) + "}");
    } else {
      Serial.println("[set_from_target] Failed to resolve or parse Stellarium response.");
      sendJSON(client, "{\"error\":\"failed to resolve target\"}", 500);
    }
  }




  else if (request.startsWith("POST /calibrate_steps_per_degree?")) {
  String targetName = getParamValue(request, "target");
  Serial.print("[calibrate] Target: "); Serial.println(targetName);

  // 1. Get Stellarium position
  String json = fetchStellariumTarget(targetName);
  float expectedAlt, expectedAz;
  if (json.length() == 0 || !parseStellariumAltAz(json, expectedAlt, expectedAz)) {
    sendJSON(client, "{\"error\":\"failed to fetch or parse target\"}", 500);
    return;
  }

  // 2. Convert Stellarium deg → current step count
  float deltaAltDeg = shortestAngularDistance(expectedAlt,alt_home_deg);
  long deltaAltSteps = alt_current_step - (alt_home_deg * alt_steps_per_degree);

  float deltaAzDeg = shortestAngularDistance(expectedAz, az_home_deg);
  long deltaAzSteps = az_current_step - (az_home_deg * az_steps_per_degree); 

  // 7. Apply new calibration
  alt_steps_per_degree = fabs(deltaAltSteps / deltaAltDeg);
  az_steps_per_degree = fabs(deltaAzSteps / deltaAzDeg);
  alt_deg_per_step = 1.0 / alt_steps_per_degree;
  az_deg_per_step = 1.0 / az_steps_per_degree;

  // 8. set the current step, target and home to the calibration target. 
  alt_current_step = expectedAlt * alt_steps_per_degree;
  az_current_step = expectedAz * az_steps_per_degree;
  alt_home_deg = expectedAlt; 
  az_home_deg = expectedAz; 
  alt_target_steps = alt_current_step;
  az_target_steps = az_current_step;
  // 9. Return detailed results
  sendJSON(client,
    "{\"status\":\"ok\","
      "\"new_alt_steps_per_degree\":" + String(alt_steps_per_degree, 6) +
      ",\"new_az_srteps_per_degree\":" + String(az_steps_per_degree, 6) +
      ",\"alt_error_deg\":" + String(deltaAltDeg, 3) +
      ",\"az_error_deg\":" + String(deltaAzDeg, 3) +
      ",\"delta_alt_steps\":" + String(deltaAltSteps) +
      ",\"delta_az_steps\":" + String(deltaAzSteps) +
    "}"
  );
}






  else if (request.startsWith("POST /stop")) {
    // You can zero velocity or disable motors here if needed
    alt_target_steps = alt_current_step;
    az_target_steps = az_current_step;
    trackingEnabled = false;
    sendJSON(client, "{\"status\":\"ok\",\"stopped\":true}");
  }

  else if (request.startsWith("POST /set_tracking_target?")) {
    String target = getParamValue(request, "target");
    int interval = getParamValue(request, "interval").toInt();

    if (target.length() > 0) {
      trackingTargetName = target;
    } else {
      trackingTargetName = "NA";
    }

    if (interval > 0) {
      correctionIntervalMs = interval * 1000UL;
    }

    lastCorrectionFetch = 0;  // force immediate correction fetch

    sendJSON(client,
      "{\"status\":\"ok\",\"target\":\"" + trackingTargetName +
      "\",\"correction_interval\":" + String(correctionIntervalMs / 1000UL) + "}"
    );
  }

  else if (request.startsWith("GET /set_config?")) {
    if (request.indexOf("stepsPerDegreeAlt=") != -1) {
      alt_steps_per_degree = getParamValue(request, "stepsPerDegreeAlt").toFloat();
      alt_deg_per_step = 1.0 / alt_steps_per_degree;
    }
    if (request.indexOf("stepsPerDegreeAz=") != -1) {
      az_steps_per_degree = getParamValue(request, "stepsPerDegreeAz").toFloat();
      az_deg_per_step = 1.0 / az_steps_per_degree;
    }
    if (request.indexOf("trackingInterval=") != -1)
      trackingInterval = getParamValue(request, "trackingInterval").toInt();
    if (request.indexOf("stellariumHost=") != -1)
      stellariumHost = getParamValue(request, "stellariumHost");
    if (request.indexOf("stellariumPort=") != -1)
      stellariumPort = getParamValue(request, "stellariumPort").toInt();
    if (request.indexOf("altBacklashSteps=") != -1)
      alt_backlash_steps = getParamValue(request, "altBacklashSteps").toInt();
    if (request.indexOf("azBacklashSteps=") != -1)
      az_backlash_steps = getParamValue(request, "azBacklashSteps").toInt();
    if (request.indexOf("maxRotationArcsec=") != -1)
      MAX_TOLERABLE_ROTATION_ARCSEC = getParamValue(request, "maxRotationArcsec").toFloat();
    sendJSON(client, "{\"status\":\"ok\",\"updated\":true}");
  }

 else if (request.startsWith("GET /api-docs")) {
  String doc = R"rawliteral(
    {
      "endpoints": [
        {
          "method": "GET",
          "path": "/system_status",
          "description": "Returns current state, including position, tracking status, and last move stats."
        },
        {
          "method": "POST",
          "path": "/move_relative_steps?alt_delta=INT&az_delta=INT",
          "description": "Moves the telescope a relative number of steps from its current position."
        },
        {
          "method": "POST",
          "path": "/move_relative_degrees?alt_delta=FLOAT&az_delta=FLOAT",
          "description": "Moves the telescope a relative number of degrees."
        },
        {
          "method": "GET",
          "path": "/move_absolute?alt=FLOAT&az=FLOAT",
          "description": "Moves to an absolute alt/az target."
        },
        {
          "method": "POST",
          "path": "/set_zero",
          "description": "Resets current alt/az steps to 0."
        },
        {
          "method": "POST",
          "path": "/track_on",
          "description": "Begins RA/DEC tracking from current position."
        },
        {
          "method": "POST",
          "path": "/track_off",
          "description": "Disables tracking."
        },
        {
          "method": "POST",
          "path": "/goto_target?target=NAME",
          "description": "Fetches coordinates from Stellarium and slews to the object."
        },
        {
          "method": "POST",
          "path": "/set_from_target?target=NAME",
          "description": "Fetches coordinates from Stellarium and zeroes current position to match."
        },
        {
          "method": "POST",
          "path": "/set_tracking_target?target=NAME&interval=SECONDS",
          "description": "Sets a tracking target from Stellarium and updates every N seconds."
        },
        {
          "method": "POST",
          "path": "/set_config?stepsPerDegreeAlt=FLOAT&stepsPerDegreeAz=FLOAT&trackingInterval=INT&stellariumHost=STRING&stellariumPort=INT&MAX_TOLERABLE_ROTATION_ARCSEC=FLOAT",
          "description": "Sets configuration values."
        },
        {
          "method": "GET",
          "path": "/config",
          "description": "Returns current configuration values."
        },
        {
          "method": "POST",
          "path": "/stop",
          "description": "Stops all motor movement."
        },
        {
          "method": "GET",
          "path": "/estimate_field_rotation",
          "description": "Returns field rotation speed and maximum safe exposure time."
        }
      ]
    }
    )rawliteral";

    sendJSON(client, doc);
  } else {
    sendJSON(client, "{\"error\":\"unknown endpoint\"}", 404);
  }
}