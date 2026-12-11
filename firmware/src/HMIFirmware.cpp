// =================================================================
// --- LIBRARIES ---
// =================================================================
#include <WiFi.h>
#include "NextionTftUpdate.h"
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <ESP32RotaryEncoder.h>
#include "NextionX2.h"
#include <ArduinoOTA.h>
#include <ArduinoJson.h>
#include <esp_now.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <WiFiManager.h>
#include <ESPmDNS.h>
#include <esp_pm.h>
#include <esp_wifi.h>
#include <esp_wifi_types.h>

// =================================================================
// --- CONFIGURATION & DEFINES ---
// =================================================================
bool SIMULATION_MODE = false;
const bool OFFLINE_MODE = false;
const float TEMP_SETPOINT_SCALE = 10.0f;
const int SHOT_RETENTION_TIME_MS = 10000;
const int CHART_RETENTION_TIME_MS = 3000;

// =================================================================
// --- HARDWARE PIN DEFINITIONS ---
// =================================================================
const uint8_t BUTTON_PIN = D5;
const uint8_t ENCODER_PIN_A = D4;
const uint8_t ENCODER_PIN_B = D3;
const uint8_t SERIAL_RX = D9;
const uint8_t SERIAL_TX = D8;

// =================================================================
// --- NETWORK CONFIGURATION ---
// =================================================================
// --- Wi-Fi Credentials ---
const char *WIFI_SSID = "";
const char *WIFI_PASSWORD = "";

// --- OTA (Over-the-Air Updates) ---
const char *OTA_HOSTNAME = "esp32-arduino-screen";
const char *OTA_PASSWORD = "1234";

// Nextion TFT updates: Python connects here even when the normal portal is off.
const char *TFT_UPDATE_TOKEN = OTA_PASSWORD;
const uint16_t TFT_UPDATE_PORT = 8080;
NextionTftUpdate tftUpdater(Serial1, TFT_UPDATE_TOKEN, TFT_UPDATE_PORT);

// Received bools for settings
bool brewModeReceived = false;
bool steamBoostReceived = false; // Flag to know if false is real or default
bool flatValueReceived = false;
bool profilingSourceReceived = false;
bool profilingTargetReceived = false;
bool profilingModeReceived = false;
bool currentProfileReceived = false;
bool tempsetReceived = false;
bool setupFinished = false;

// --- Temporary Buffers for Web Forms ---
char form_mqtt_server[40] = ""; // Default values for the form
char form_mqtt_port_str[6] = "1883";
char form_mqtt_user[33] = "";
char form_mqtt_password[33] = "";

// --- WebServer for Connected Config ---
WebServer server(80);
bool portalRunning = false;
bool mqttSettingsPending = false;

// --- MQTT Topics ---
const char *mqtt_topic_state = "state";
const char *mqtt_topic_boiler_temp = "boiler_temp";
const char *mqtt_topic_hx_temp = "hx_temp";
const char *mqtt_topic_pressure = "pressure";
const char *mqtt_topic_heater = "heater";
const char *mqtt_topic_pump = "pump";
const char *mqtt_topic_brew_mode = "brew_mode";
const char *mqtt_topic_lever = "lever";
const char *mqtt_topic_setpoint = "tempsetbrew";
const char *mqtt_topic_weight = "weight";
const char *mqtt_topic_flow_rate = "flow_rate";
const char *mqtt_topic_steam_boost_status = "steam_boost";
const char *mqtt_topic_set_profiling_mode = "profiling_mode";
const char *mqtt_topic_set_profiling_source = "profiling_source";
const char *mqtt_topic_set_profiling_target = "profiling_target";
const char *mqtt_topic_set_profiling_flat = "profiling_flat_value";
const char *mqtt_topic_mqtt_server = "mqtt_server";
const char *mqtt_topic_mqtt_port = "mqtt_port";
const char *mqtt_topic_mqtt_user = "mqtt_user";
const char *mqtt_topic_mqtt_pass = "mqtt_pass";
const char *mqtt_topic_import_profile = "profile_data";
const char *mqtt_topic_active_profile_id = "active_profile_id";
// =================================================================
// --- SYSTEM & LIBRARY OBJECTS ---
// =================================================================
// --- Hardware ---
RotaryEncoder rotaryEncoder(ENCODER_PIN_A, ENCODER_PIN_B, BUTTON_PIN);
const long ROTARY_MIN_BOUND = 0;
const long ROTARY_MAX_BOUND = 12;
bool recoveryModeActive = false;
bool hasSavedWiFi = false;
bool mdnsStarted = false;
bool otaStarted = false;
// --- Nextion Display Communication Port ---
// This gate lets the rest of the HMI resume after a failed flash without
// accidentally feeding ordinary UI commands into an unfinished TFT transfer.
// NextionX2 accepts a Stream-compatible object; the uploader uses raw Serial1.
class HmiDisplaySerial : public Stream
{
public:
  bool enabled = true;
  void begin(uint32_t baud) { Serial1.begin(baud, SERIAL_8N1, SERIAL_RX, SERIAL_TX); }
  int available() override { return enabled ? Serial1.available() : 0; }
  int read() override { return enabled ? Serial1.read() : -1; }
  int peek() override { return enabled ? Serial1.peek() : -1; }
  void flush() override
  {
    if (enabled)
      Serial1.flush(true);
  }
  size_t write(uint8_t value) override { return enabled ? Serial1.write(value) : 1; }
  size_t write(const uint8_t *data, size_t size) override
  {
    return enabled ? Serial1.write(data, size) : size;
  }
  using Print::write;
};
HmiDisplaySerial hmiDisplaySerial;
NextionComPort nextion;

// --- ESP-NOW Auto-Pairing ---
#define PAIR_REQUEST 1
#define PAIR_RESPONSE 2
char espNowMessageBuffer[250] = "";
uint8_t broadcastAddress[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
uint8_t mainControllerMac[6] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
int myChannel = 0;
esp_now_peer_info_t peerInfo;
volatile bool espNowBusy = false;

// Define a structure for ESP-NOW messages
typedef struct struct_message
{
  char payload[250];
} struct_message;
typedef struct struct_pairing
{
  uint8_t id;
  uint8_t macAddr[6];
  uint8_t channel;
  char identifier[10];
} struct_pairing;
const char *espIdentifier = "espresso";

// The Wi-Fi callback must never use NextionX2 or touch Serial1. Queue packets
// for loop(), which owns all display traffic, including TFT upload traffic.
struct HmiRxPacket
{
  uint8_t mac[6];
  uint16_t len;
  uint8_t data[sizeof(struct_message)];
};
QueueHandle_t hmiRxQueue = nullptr;

struct_message myData;
struct_pairing pairingData;
// =================================================================
// --- GLOBAL STATE & CONTROL VARIABLES ---
// =================================================================
// --- Machine State (from MQTT) ---
float boilerTemp = 0.0f;
float brewTempSetPoint = 0.0f;
float hxTemp = 0.0f;
float pressure = 0.0f;
float weight = 0.0f;
bool isHeaterOn = false;
bool brewLeverLifted = false;
volatile bool pumpIsOn = false;
char machineState[64] = "";
char profilingMode[20] = "";
char profilingSource[20] = "pressure";
char profilingTarget[20] = "time";
unsigned long calibrationRequestTime = 0;
const long CALIBRATION_REQUEST_TIMEOUT_MS = 10000; // 10-second timeout
int calibrationStep = 0;                           // 0=Off, 1=Waiting for Tare, 2=Waiting for Weigh
unsigned long systemMessageClearTime = 0;
bool cleaningCycleActive = false;
unsigned long cleaningRequestTime = 0;
const long CLEANING_REQUEST_TIMEOUT_MS = 10000;
int cleaningCycleCount = 0;
float referenceWeight;
unsigned long chartStopTime = 0;

// --- ESP Now paring variables ---
unsigned long lastPairingRequestTime = 0;
const long PAIRING_REQUEST_INTERVAL_MS = 10000;
bool isPaired = false;
unsigned long lastControllerMessageTime = 0;
const long CONTROLLER_TIMEOUT_MS = 10000;

// --- Display & UI State ---
volatile int currentPage = 0;
int lastPageForSelection = 0;
volatile int currentSelectionIndex = 0;
volatile bool isItemSelected = false;

// --- Input Handling (Encoder & Button) ---
volatile long lastEncoderValue = 0;
volatile long encoderTicks = 0;
volatile bool buttonPressed = false;
portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;
unsigned long lastEncoderActivityTime = 0;
int pendingSettingIndex = -1;
const int SETTING_ID_FLAT_VALUE = 100;
const int SETTING_ID_PROFILING_VALUE = 101;
const long PUBLISH_TIMEOUT = 1000;

// Presentation completion is independent of publishing settings.
bool encoderUiPending = false;
int encoderUiPage = -1;
unsigned long encoderUiActivityTime = 0;
const unsigned long ENCODER_UI_IDLE_MS = 1000;

// --- Shot & Flow Tracking ---
int shotTime = 0;
unsigned long shotStartTimeMillis = 0;
const int SHOT_START_THRESHOLD_S = 1;
bool shotIsActive = false;
const int MAX_SHOT_TIME_S = 50;

// --- Flow Rate Calculation ---
float flowRate = 0.0f;

// --- Raw Debug Data (for plotdebug mode) ---
float rawWeight = 0.0f;
float filteredWeight = 0.0f;
float filteredFlow = 0.0f;
unsigned long lastDebugDataTime = 0;
const long DEBUG_PLOT_TIMEOUT_MS = 2000;

// --- New scales for the debug plot mode ---
const float DEBUG_WEIGHT_MAX = 200.0;
const float DEBUG_WEIGHT_MIN = 0.0;
const float DEBUG_FLOW_MAX = 10.0;
const float DEBUG_FLOW_MIN = 0.0;

// --- Value Caching for Display Optimization ---
int lastShotTime_sent = -1;
float lastHxTemp_sent = -1.0f;
float lastBoilerTemp_sent = -1.0f;
float lastPressure_sent = -1.0f;
float lastTempSetpoint_sent = 0.0f;
float lastWeight_sent = -1.0f;
char lastMachineState_sent[64] = "";

// --- Settings Request Timer ---
unsigned long lastSettingsRequestTime = 0;
const long SETTINGS_REQUEST_INTERVAL_MS = 10000;

struct ProfileStep
{
  float target;
  float control;
};

struct EspressoProfile
{
  char name[65];
  bool isStepped;
  bool isTargetWeight;  // false = time, true = weight
  bool isSourceFlow;    // false = pressure, true = flow
  int8_t nextProfileId; // Profile ID to run next (-1 for none)
  int numSteps;
  ProfileStep steps[128];
};

EspressoProfile *currentProfile = nullptr;
#define MAX_PROFILES 16
EspressoProfile profiles[MAX_PROFILES];
int currentProfileIndex = 0;

EspressoProfile *executingProfile = nullptr;
unsigned long profileStartTime = 0;
float profileStartWeight = 0.0f;
int currentProfileStepIndex = 0;
float currentStepStartX = 0.0f;
float prevStepTargetY = 0.0f;

bool currentProfileDirty = false;
unsigned long profileIndexSettleTime = 0;
bool profileIndexPendingSave = false;
const unsigned long PROFILE_SAVE_DELAY_MS = 3000;

// Webserver
bool profileWebserverRunning = false;
extern const uint8_t profile_editor_start[] asm("_binary_src_www_profile_html_start");
extern const uint8_t profile_editor_end[] asm("_binary_src_www_profile_html_end");

// =================================================================
// --- NEXTION COMPONENT DEFINITIONS ---
// =================================================================
struct SliderBounds
{
  int min = 0;
  int max = 0;
};
// --- Page 0 (Main Brewing Screen) ---
NextionComponent t_shotTime(nextion, 0, 13);
NextionComponent t_weight(nextion, 0, 15);
NextionComponent t_machineState(nextion, 0, 14);
int waveformID = 12;
NextionComponent wf_pressure(nextion, 0, waveformID);
NextionComponent btn_tare(nextion, 0, 16);
NextionComponent va_highlight(nextion, 0, 45);
NextionComponent va_brewTemp(nextion, 0, 46);
NextionComponent va_boilerTemp(nextion, 0, 47);
NextionComponent va_setTemp(nextion, 0, 48);

// --- Page 1 (Main Settings) ---
NextionComponent slider_brewTemp(nextion, 1, 23);
NextionComponent l_brewTemp(nextion, 1, 20);
NextionComponent l_brewMode(nextion, 1, 21);
NextionComponent l_steamBoost(nextion, 1, 22);
NextionComponent btn_brewModeCoffee(nextion, 1, 26);
NextionComponent btn_brewModeSteam(nextion, 1, 27);
NextionComponent btn_steamBoost(nextion, 1, 28);
NextionComponent x_brewTemp(nextion, 1, 24);
NextionComponent va_encoderValuePage1(nextion, 1, 31);

// --- Page 2 (Profiling Settings) ---
NextionComponent btn_ModeManual(nextion, 2, 35);
NextionComponent btn_ModeFlat(nextion, 2, 36);
NextionComponent btn_ModeProfile(nextion, 2, 37);
NextionComponent btn_SourcePressure(nextion, 2, 38);
NextionComponent btn_SourceFlow(nextion, 2, 39);
NextionComponent btn_TargetTime(nextion, 2, 40);
NextionComponent btn_TargetWeight(nextion, 2, 41);
NextionComponent slt_Values(nextion, 2, 34);
NextionComponent t_profile(nextion, 2, 47);
NextionComponent sel_mode(nextion, 2, 33);
NextionComponent var_row(nextion, 2, 23);
NextionComponent var_col(nextion, 2, 24);
NextionComponent var_sel(nextion, 2, 43);
NextionComponent slt_flat(nextion, 2, 42);
NextionComponent va_stepCountPage2(nextion, 2, 51);
NextionComponent va_encoderValuePage2(nextion, 2, 52);
NextionComponent va_encoderSelectionPage2(nextion, 2, 53);

// --- Page 3 (System settings) ---
NextionComponent t_systemMessage(nextion, 3, 20);
NextionComponent btn_systemSettings(nextion, 3, 21);
NextionComponent btn_cleaningCycle(nextion, 3, 22);
NextionComponent btn_calibrateScale(nextion, 3, 23);
int referenceWeightID = 24;
NextionComponent x_referenceWeight(nextion, 3, referenceWeightID);

NextionComponent va_encoderValuePage3(nextion, 3, 28);

// =================================================================
// --- NEXTION UI LAYOUT & MAPPINGS ---
// =================================================================
const int HIGHLIGHT_COLOR = 65519;
const int NUM_PAGE1_COMPONENTS = 3;
NextionComponent *page1_components[NUM_PAGE1_COMPONENTS][4] = {
    {&l_brewTemp, &slider_brewTemp, nullptr, &x_brewTemp},
    {&l_brewMode, &btn_brewModeCoffee, &btn_brewModeSteam, nullptr},
    {&l_steamBoost, &slider_brewTemp, nullptr, nullptr}};
SliderBounds page1_bounds[NUM_PAGE1_COMPONENTS];
int page1_cachedValues[NUM_PAGE1_COMPONENTS];

char valueString[1024];
char profilingName[128];
float flatValue;
bool isProfilingStepped;
uint16_t selectedItemPage2 = 1025;
uint8_t rowPage2 = 0;
uint8_t columnPage2 = 2;
int sltHeight = 0;

// =================================================================
// --- CHART & PLOTTING CONFIGURATION ---
// =================================================================
float const PRESSURE_MAX = 15;
float const PRESSURE_MIN = 0;
float const FLOW_RATE_MAX = 5.0;
float const FLOW_RATE_MIN = 0.0;

int chartWidth = 0;
int chartHeight = 0;
int plotPointsAdded = 0;

// =================================================================
// --- FORWARD DECLARATIONS ---
// =================================================================
// --- Setup & Core Loop ---
void setup();
void loop();

// --- Network & MQTT Functions ---
void setup_wifi();
void OnDataRecv(const uint8_t *mac_addr, const uint8_t *incomingData, int len);
void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status);
void processReceivedPacket(const uint8_t *mac_addr, const uint8_t *incomingData, int len);
void processReceivedPackets(bool discard);
const char *canStartTftUpdate();
void resumeAfterTftUpdate(bool displayReady);
void publishData(const char *key, const char *value, bool esNowSendNow = true);
bool parseBool(const char *value);
void handleIncomingMessage(char *message);
void publishSetting();
void checkEncoderPublish();
void checkEncoderUiIdle();
void sendPage2EncoderValue(int selection, int valueTenths);
void sendEspNowBuffer();
void sendPendingMqttSettings();
void resetPairing();
void manageSettingsRequests();
void handleWifiConnection();

// --- Display & UI Functions ---
void updateDisplay();
void cacheSliderData();
void cacheEntriesData();
void cleanCurrentPage();
void updateChart();
void parseProfilingData();
void updateProfilingDisplay();
void updateFullProfileUI();
void saveCurrentProfileIndex();
void saveProfile(int index);
void importProfileJson(const char *json);
void deleteProfile(int index);
bool isSlotFree(int index);
float getTargetAt(float currentX);

// --- Input Handling (Encoder & Button) ---
void knobCallback(long value);
void handleEncoder();
void buttonCallback(unsigned long duration);
void handleButton();

// --- Nextion Event Callbacks ---
void brewTempSliderRelease();
void brewModeButtonRelease();
void steamBoostButtonRelease();
void profilingModeManualButtonRelease();
void profilingModeFlatButtonRelease();
void profilingModeProfilingButtonRelease();
void profilingSourceButtonRelease();
void profilingTargetButtonRelease();
void profilingEntryFieldReleased(uint8_t id);
void systemSettingsButtonRelease();
void calibrateScaleButtonRelease();
void cleaningCycleButtonRelease();
void profilingTextRelease();
void profilingFlatRelease();
void profileNameRelease();
void profileSteppedRelease();
void buttonTareRelease();

// --- Webserver ---
void startProfilePortal();
void stopProfilePortal();
void handleProfileWebIndex();
void handleApiGetProfiles();
void handleApiSaveProfile();
void handleApiDeleteProfile();
void handleApiSetActiveProfile();
void handleRoot();
void setupWebRoutes();
void handleGlobalRoot();
void stopConfigurationPortal();

// --- Machine Logic & Simulation ---
void simulateShot();
int getShotTime(bool pumpStatus);

// --- Utility Functions ---
float mapf(float x, float in_min, float in_max, float out_min, float out_max);

// =================================================================
// --- FUNCTION DEFINITIONS ---
// =================================================================

// --- TFT Update Integration ---
const char *canStartTftUpdate()
{
  if (!setupFinished)
    return "HMI setup has not finished";

  if (pumpIsOn && !SIMULATION_MODE)
    return "Stop the pump before updating the display";

  if (cleaningCycleActive || cleaningRequestTime ||
      calibrationStep || calibrationRequestTime)
    return "Finish cleaning/calibration before updating the display";

  if (pendingSettingIndex != -1 || profileIndexPendingSave)
    return "Wait for pending encoder settings to settle";

  return nullptr;
}

void resumeAfterTftUpdate(bool displayReady)
{
  hmiDisplaySerial.enabled = displayReady;
  // Do not replay old controller/encoder events gathered during the update.
  if (hmiRxQueue != nullptr)
    xQueueReset(hmiRxQueue);
  portENTER_CRITICAL(&encoderMux);
  encoderTicks = 0;
  buttonPressed = false;
  portEXIT_CRITICAL(&encoderMux);
  lastEncoderValue = rotaryEncoder.getEncoderValue();
  pendingSettingIndex = -1;
  encoderUiPending = false;
  isItemSelected = false;
  currentSelectionIndex = 0;
  profileIndexPendingSave = false;
  chartWidth = chartHeight = 0;
  plotPointsAdded = 0;
  chartStopTime = shotStartTimeMillis = 0;
  shotIsActive = false;
  lastHxTemp_sent = lastBoilerTemp_sent = lastPressure_sent = -1.0f;
  lastTempSetpoint_sent = lastWeight_sent = -1.0f;
  lastShotTime_sent = -1;
  lastMachineState_sent[0] = '\0';

  // The same NextionComPort and components retain all registered callbacks.
  // The updater restored Serial1 to 115200, preserving the original D9/D8 pins.
  if (displayReady)
  {
    nextion.command("bkcmd=0\xFF\xFF\xFF"
                    "sendme");
    delay(100);
    nextion.update();
    currentPage = nextion.getCurrentPageID();
    va_highlight.value(HIGHLIGHT_COLOR);
    nextion.command("vis splash,0");
    updateFullProfileUI();
    cacheSliderData();
    cacheEntriesData();
    cleanCurrentPage();
  }
  brewModeReceived = steamBoostReceived = flatValueReceived = false;
  profilingSourceReceived = profilingTargetReceived = profilingModeReceived = false;
  currentProfileReceived = tempsetReceived = false;
  lastControllerMessageTime = millis();
  if (isPaired && !OFFLINE_MODE)
    publishData("request", "settings", true);
  Serial.println(displayReady ? "Nextion update ended; normal HMI resumed."
                              : "Nextion update ended; ESP32 resumed, display recovery may be required.");
}

// --- Setup & Core Loop ---
void setup()
{
  Serial.begin(115200);
  setupWebRoutes();
  hmiRxQueue = xQueueCreate(32, sizeof(HmiRxPacket));
  if (hmiRxQueue == nullptr)
  {
    Serial.println("Could not allocate ESP-NOW receive queue.");
  }

  // Configure input pins early to inspect button state
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(ENCODER_PIN_A, INPUT_PULLUP);
  pinMode(ENCODER_PIN_B, INPUT_PULLUP);
  delay(50); // Allow line capacitance to settle with pullup

  // Check if knob is depressed at power-on
  if (digitalRead(BUTTON_PIN) == LOW)
  {
    recoveryModeActive = true;
  }

  currentProfile = &profiles[0];

  // Bring up Wi-Fi and TFT updater first
  if (!OFFLINE_MODE)
  {
    setup_wifi();
    tftUpdater.begin(canStartTftUpdate);
    Serial.printf("Nextion update API: http://%s:%u/api/nextion/status\n",
                  WiFi.localIP().toString().c_str(), TFT_UPDATE_PORT);
  }

  // --- HARDWARE RECOVERY BRANCH ---
  if (recoveryModeActive)
  {
    Serial.println("\n=======================================================");
    Serial.println("⚠️  HARDWARE RECOVERY TRIGGERED (Rotary button held at boot)");
    Serial.println("Nextion UART communication bypassed.");
    Serial.println("Ready to accept TFT firmware upload via Python updater.");
    Serial.println("=======================================================\n");

    // Isolate NextionX2 library so it sends no commands to Serial1
    hmiDisplaySerial.enabled = false;

    // Set Serial1 to standard Nextion upload baud rate (115200)
    Serial1.begin(115200, SERIAL_8N1, SERIAL_RX, SERIAL_TX);

    // Fulfill canStartTftUpdate() prerequisite
    setupFinished = true;

    // Exit directly into loop() to service tftUpdater
    return;
  }

  // --- NORMAL BOOT SEQUENCE ---
  rotaryEncoder.setEncoderType(EncoderType::FLOATING);
  rotaryEncoder.setBoundaries(ROTARY_MIN_BOUND, ROTARY_MAX_BOUND, true);
  rotaryEncoder.onTurned(&knobCallback);
  rotaryEncoder.onPressed(&buttonCallback);
  rotaryEncoder.begin();
  lastEncoderValue = rotaryEncoder.getEncoderValue();

  Serial1.begin(9600, SERIAL_8N1, SERIAL_RX, SERIAL_TX);
  nextion.begin(hmiDisplaySerial, 9600);
  nextion.command("baud=115200");
  delay(2500);

  Serial1.begin(115200, SERIAL_8N1, SERIAL_RX, SERIAL_TX);
  nextion.begin(hmiDisplaySerial, 115200);

  if (!OFFLINE_MODE)
  {
    WiFi.mode(WIFI_STA);
    esp_wifi_set_ps(WIFI_PS_NONE);
    myChannel = WiFi.channel();
    Serial.print("MAC Address: ");
    Serial.println(WiFi.macAddress());
    Serial.printf("Wi-Fi Channel: %d\n", myChannel);
    Serial.println("Initializing ESP-NOW...");
    if (esp_now_init() != ESP_OK)
    {
      Serial.println("Error initializing ESP-NOW");
      return;
    }
    esp_now_register_recv_cb(OnDataRecv);
    esp_now_register_send_cb(OnDataSent);
    memset(&peerInfo, 0, sizeof(peerInfo));
    memcpy(peerInfo.peer_addr, broadcastAddress, 6);
    peerInfo.channel = 0;
    peerInfo.encrypt = false;
    peerInfo.ifidx = WIFI_IF_STA;
    if (esp_now_add_peer(&peerInfo) != ESP_OK)
    {
      Serial.println("Failed to add broadcast peer");
    }
    else
    {
      Serial.println("Broadcast peer added for pairing.");
    }
    if (WiFi.status() == WL_CONNECTED)
    {
      pairingData.id = PAIR_REQUEST;
      pairingData.channel = myChannel;
      WiFi.macAddress(pairingData.macAddr);
      strcpy(pairingData.identifier, espIdentifier);
      esp_now_send(broadcastAddress, (uint8_t *)&pairingData, sizeof(pairingData));
      Serial.println("Sent auto-pairing request...");
      lastPairingRequestTime = millis();
    }
    else
    {
      lastPairingRequestTime = 0;
    }
  }

  va_highlight.value(HIGHLIGHT_COLOR);
  btn_steamBoost.release(steamBoostButtonRelease);
  slider_brewTemp.release(brewTempSliderRelease);
  btn_brewModeCoffee.release(brewModeButtonRelease);
  btn_brewModeSteam.release(brewModeButtonRelease);
  btn_ModeManual.release(profilingModeManualButtonRelease);
  btn_ModeFlat.release(profilingModeFlatButtonRelease);
  btn_ModeProfile.release(profilingModeProfilingButtonRelease);
  btn_SourcePressure.release(profilingSourceButtonRelease);
  btn_SourceFlow.release(profilingSourceButtonRelease);
  btn_TargetTime.release(profilingTargetButtonRelease);
  btn_TargetWeight.release(profilingTargetButtonRelease);
  btn_systemSettings.release(systemSettingsButtonRelease);
  btn_calibrateScale.release(calibrateScaleButtonRelease);
  btn_cleaningCycle.release(cleaningCycleButtonRelease);
  slt_Values.release(profilingTextRelease);
  slt_flat.release(profilingFlatRelease);
  t_profile.release(profileNameRelease);
  sel_mode.release(profileSteppedRelease);
  btn_tare.release(buttonTareRelease);

  nextion.command("sendme");
  delay(100);
  nextion.update();
  currentPage = nextion.getCurrentPageID();
  updateFullProfileUI();
  cacheSliderData();
  cacheEntriesData();
  cleanCurrentPage();
  if (OFFLINE_MODE)
  {
    nextion.command("vis splash,0");
  }
  setupFinished = true;
}

void loop()
{
  // Process received packets and updater handles
  processReceivedPackets(tftUpdater.busy() || recoveryModeActive);

  if (!OFFLINE_MODE)
  {
    handleWifiConnection();
    tftUpdater.handle();
  }

  bool displayReady;
  if (tftUpdater.takeFinished(displayReady))
  {
    recoveryModeActive = false; // Upload finished; leave recovery state
    resumeAfterTftUpdate(displayReady);
  }

  // In recovery mode or actively uploading, do not run screen/UI/encoder tasks
  if (recoveryModeActive || tftUpdater.busy())
  {
    encoderUiPending = false;
    hmiDisplaySerial.enabled = false;
    portENTER_CRITICAL(&encoderMux);
    encoderTicks = 0;
    buttonPressed = false;
    portEXIT_CRITICAL(&encoderMux);

    for (int i = 0; i < 256 && Serial.available(); ++i)
      Serial.read();

    delay(2);
    return;
  }
  if (Serial.available())
  {
    static char cmdBuffer[4096];
    size_t len = Serial.readBytesUntil('\n', cmdBuffer, sizeof(cmdBuffer) - 1);
    cmdBuffer[len] = '\0';

    if (len > 0 && cmdBuffer[len - 1] == '\r')
    {
      cmdBuffer[len - 1] = '\0';
      len--;
    }

    if (len > 0)
    {
      if (strcmp(cmdBuffer, "sim_on") == 0)
      {
        SIMULATION_MODE = true;
        pumpIsOn = true;                // "Turn on" the virtual pump
        brewLeverLifted = true;         // "Lift" the virtual lever
        shotStartTimeMillis = millis(); // Initialize the timer

        Serial.println(">>> Simulation Mode ENABLED & Shot STARTED");
      }
      else if (strcmp(cmdBuffer, "sim_off") == 0)
      {
        SIMULATION_MODE = false;
        pressure = 0;
        weight = 0;
        pumpIsOn = false;
        Serial.println(">>> Simulation Mode DISABLED");
      }
      else if (strncmp(cmdBuffer, "import_profile=", 15) == 0)
      {
        Serial.println("Serial command received: importing profile...");
        importProfileJson(cmdBuffer + 15);
      }
      else if (strncmp(cmdBuffer, "delete_profile=", 15) == 0)
      {
        int indexToDelete = atoi(cmdBuffer + 15);
        deleteProfile(indexToDelete);
      }
      else if (strncmp(cmdBuffer, "start_webserver", 15) == 0)
      {
        startProfilePortal();
      }
      else if (strncmp(cmdBuffer, "request", 7) == 0)
      {
        publishData("request", "settings", true);
      }
      else
      {
        Serial.print("Sending to Nextion: ");
        Serial.println(cmdBuffer);
        nextion.command(cmdBuffer);
      }
    }
  }

  if (profileIndexPendingSave && (millis() - profileIndexSettleTime > PROFILE_SAVE_DELAY_MS))
  {
    saveCurrentProfileIndex();
    profileIndexPendingSave = false;
    Serial.println("Settled: Saved new active profile index to NVS.");
  }

  if (hmiDisplaySerial.enabled && (chartWidth <= 0 || chartHeight <= 0))
  {
    Serial.println("Attempting to fetch chart dimensions...");
    chartWidth = wf_pressure.attributeValue("w");
    chartHeight = wf_pressure.attributeValue("h");
    if (chartWidth > 0)
    {
      Serial.printf("Chart dimensions fetched: W=%d, H=%d\n", chartWidth, chartHeight);
    }
    else
    {
      Serial.println("Failed to fetch chart dimensions yet...");
      chartWidth = 0;
      chartHeight = 0;
    }
  }
  if (!OFFLINE_MODE)
  {
    if (otaStarted)
    {
      ArduinoOTA.handle();
    }
    if (portalRunning || profileWebserverRunning)
    {
      server.handleClient();
    }
  }

  if (systemMessageClearTime > 0 && millis() > systemMessageClearTime)
  {
    if (currentPage == 3)
    {
      t_systemMessage.text("");
    }
    systemMessageClearTime = 0;
  }

  if (calibrationRequestTime > 0 && (millis() - calibrationRequestTime > CALIBRATION_REQUEST_TIMEOUT_MS))
  {
    Serial.println("Calibration request timed out.");
    calibrationStep = 0;
    calibrationRequestTime = 0;

    if (currentPage == 3)
    {
      t_systemMessage.text("Calibration Failed:\r\nTimeout");
    }
    systemMessageClearTime = millis() + 5000;

    nextion.command(
        "vis refWeight,0\xFF\xFF\xFF"
        "vis refWeightUnit,0");
  }

  if (cleaningRequestTime > 0 && (millis() - cleaningRequestTime > CLEANING_REQUEST_TIMEOUT_MS))
  {
    Serial.println("Cleaning request timed out.");
    cleaningRequestTime = 0;
    cleaningCycleActive = false;
    cleaningCycleCount = 0;

    if (currentPage == 3)
    {
      t_systemMessage.text("Cleaning Failed:\r\nTimeout");
    }
    systemMessageClearTime = millis() + 5000;
  }

  if (isPaired && (millis() - lastControllerMessageTime > CONTROLLER_TIMEOUT_MS))
  {
    resetPairing();
  }
  int newCurrentPage = nextion.getCurrentPageID();
  if (newCurrentPage != currentPage)
  {
    encoderUiPending = false;
    currentPage = newCurrentPage;
    cleanCurrentPage();
    lastHxTemp_sent = -1.0f;
    lastBoilerTemp_sent = -1.0f;
    lastPressure_sent = -1.0f;
    lastTempSetpoint_sent = -1.0f;
    lastWeight_sent = -1.0f;
    lastShotTime_sent = -1;
    strcpy(lastMachineState_sent, "");
  }
  if (newCurrentPage != 3 && portalRunning)
  {
    stopConfigurationPortal();
  }
  if (!OFFLINE_MODE && !isPaired && !SIMULATION_MODE && WiFi.status() == WL_CONNECTED)
  {
    if (lastPairingRequestTime == 0 || millis() - lastPairingRequestTime > PAIRING_REQUEST_INTERVAL_MS)
    {
      Serial.println("Not paired. Retrying auto-pairing request...");

      myChannel = WiFi.channel();
      pairingData.id = PAIR_REQUEST;
      pairingData.channel = myChannel;
      strcpy(pairingData.identifier, espIdentifier);
      WiFi.macAddress(pairingData.macAddr);

      esp_now_send(broadcastAddress, (uint8_t *)&pairingData, sizeof(pairingData));

      lastPairingRequestTime = millis();
    }
  }
  if (SIMULATION_MODE)
  {
    simulateShot();
  }
  if (!OFFLINE_MODE)
  {
    manageSettingsRequests();
  }

  nextion.update();
  if (hmiDisplaySerial.enabled)
  {
    handleEncoder();
    handleButton();
    checkEncoderPublish();
    checkEncoderUiIdle();
  }
  else
  {
    encoderUiPending = false;
    portENTER_CRITICAL(&encoderMux);
    encoderTicks = 0;
    buttonPressed = false;
    portEXIT_CRITICAL(&encoderMux);
  }
  shotTime = getShotTime(pumpIsOn);

  updateDisplay();
  updateChart();
  newCurrentPage = nextion.getCurrentPageID();
  if (newCurrentPage != currentPage)
  {
    encoderUiPending = false;
    currentPage = newCurrentPage;
  }
}

// --- Network & MQTT Functions ---
void setup_wifi()
{
  WiFi.mode(WIFI_STA);
  delay(100);

  WiFiManager wm;
  hasSavedWiFi = wm.getWiFiIsSaved();

  Serial.println("--- Wi-Fi Setup ---");
  if (hasSavedWiFi)
  {
    Serial.println("Attempting to connect to saved Wi-Fi...");
    WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);
    WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);
    WiFi.begin();
    unsigned long startAttempt = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - startAttempt < 10000)
    {
      delay(100);
    }
  }

  if (WiFi.status() != WL_CONNECTED && (!hasSavedWiFi || recoveryModeActive))
  {
    wm.setClass("invert");
    wm.setMinimumSignalQuality(30);
    wm.setConfigPortalTimeout(180);

    char apName[128];
    snprintf(apName, sizeof(apName), "%s-Setup", OTA_HOSTNAME);
    wm.startConfigPortal(apName);
    WiFi.mode(WIFI_STA);
  }

  if (WiFi.status() != WL_CONNECTED)
  {
    Serial.println("❌ FAILED to connect to Router (will retry in background).");
  }
  else
  {
    hasSavedWiFi = true;
    Serial.println("✅ connected to Router!");
    Serial.print("   IP Address: ");
    Serial.println(WiFi.localIP());
    Serial.print("   Channel: ");
    Serial.println(WiFi.channel());
  }
  WiFi.setSleep(false);
}

void handleWifiConnection()
{
  static bool wifiWasConnected = false;
  static unsigned long lastWifiRetry = 0;

  if (WiFi.status() == WL_CONNECTED)
  {
    if (!mdnsStarted)
    {
      if (!MDNS.begin(OTA_HOSTNAME))
      {
        Serial.println("Error setting up MDNS responder!");
      }
      else
      {
        Serial.println("MDNS responder started: http://");
        Serial.print(OTA_HOSTNAME);
        Serial.println(".local");
        MDNS.addService("http", "tcp", 80);
        mdnsStarted = true;
      }
    }
    if (!otaStarted && !recoveryModeActive)
    {
      ArduinoOTA.setHostname(OTA_HOSTNAME);
      ArduinoOTA.setPassword(OTA_PASSWORD);
      ArduinoOTA.begin();
      otaStarted = true;
    }
    if (!wifiWasConnected)
    {
      wifiWasConnected = true;
      lastPairingRequestTime = 0;
    }
  }
  else
  {
    wifiWasConnected = false;
    if (hasSavedWiFi && (millis() - lastWifiRetry >= 15000))
    {
      lastWifiRetry = millis();
      WiFi.reconnect();
    }
  }
}

void handleRoot()
{
  server.sendHeader(F("Cache-Control"), F("no-cache, no-store, must-revalidate"));
  server.sendHeader(F("Pragma"), F("no-cache"));
  server.sendHeader(F("Expires"), F("-1"));
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/html", "");
  static const char HTML_TOP[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><title>Espresso HMI Config</title>
<style>body{font-family:sans-serif; background-color:#eee;} 
form{background-color:#fff; padding:20px; border-radius:5px; box-shadow: 0 2px 4px rgba(0,0,0,0.1);} 
label{display:block; margin-bottom:5px; font-weight:bold;} 
input[type='text'],input[type='number'],input[type='password']{width:95%; padding:8px; margin-bottom:10px; border:1px solid #ccc; border-radius:3px;} 
input[type='submit']{background-color:#4CAF50; color:white; padding:10px 15px; border:none; border-radius:3px; cursor:pointer;} 
input[type='submit']:hover{background-color:#45a049;} .msg{margin-top:15px; padding:10px; border-radius: 3px;}</style>
</head><body>
<h1>Configure Espresso Controller MQTT Settings</h1>
<form method='post' action='/save'>
)rawliteral";
  server.sendContent_P(HTML_TOP);
  char buffer[512];
  int len = snprintf(buffer, sizeof(buffer),
                     "<label for='server'>MQTT Server:</label><input type='text' name='server' value='%s'><br>"
                     "<label for='port'>MQTT Port:</label><input type='number' name='port' value='%s'><br>"
                     "<label for='user'>MQTT User:</label><input type='text' name='user' value='%s'><br>"
                     "<label for='pass'>MQTT Password:</label><input type='password' name='pass' value='%s'><br>"
                     "<input type='submit' value='Send Settings to Controller'></form>",
                     form_mqtt_server,
                     form_mqtt_port_str,
                     form_mqtt_user,
                     form_mqtt_password);
  server.sendContent(buffer, len);

  IPAddress ip = WiFi.localIP();
  len = snprintf(buffer, sizeof(buffer),
                 "<p>Current IP: %d.%d.%d.%d</p>"
                 "<p>Access via: <a href='http://%s.local'>http://%s.local</a></p>"
                 "</body></html>",
                 ip[0], ip[1], ip[2], ip[3],
                 OTA_HOSTNAME, OTA_HOSTNAME);

  server.sendContent(buffer, len);

  server.sendContent("");
  server.client().stop();
}

void handleGlobalRoot()
{
  if (portalRunning)
  {
    handleRoot();
  }
  else if (profileWebserverRunning)
  {
    handleProfileWebIndex();
  }
  else
  {
    server.send(404, "text/plain", "No active portal.");
  }
}

void handleSave()
{
  Serial.println("Handling save request...");
  bool changed = false;

  String newServer = server.hasArg("server") ? server.arg("server") : "";
  String newPortStr = server.hasArg("port") ? server.arg("port") : "";
  bool isNumeric = true;
  if (newPortStr.length() > 0)
  {
    for (unsigned int i = 0; i < newPortStr.length(); i++)
    {
      if (!isDigit(newPortStr.charAt(i)))
      {
        isNumeric = false;
        break;
      }
    }
  }
  if (newPortStr.isEmpty() || !isNumeric)
  {
    newPortStr = "1883";
    Serial.println("Invalid port detected, defaulting to 1883");
  }
  String newUser = server.hasArg("user") ? server.arg("user") : "";
  String newPass = server.hasArg("pass") ? server.arg("pass") : "";
  if (newPortStr.isEmpty())
  {
    newPortStr = "0";
  }
  if (newServer.compareTo(form_mqtt_server) != 0)
  {
    strncpy(form_mqtt_server, newServer.c_str(), sizeof(form_mqtt_server) - 1);
    form_mqtt_server[sizeof(form_mqtt_server) - 1] = '\0';
    changed = true;
    Serial.println("MQTT Server form value updated.");
  }

  if (newPortStr.compareTo(form_mqtt_port_str) != 0)
  {
    strncpy(form_mqtt_port_str, newPortStr.c_str(), sizeof(form_mqtt_port_str) - 1);
    form_mqtt_port_str[sizeof(form_mqtt_port_str) - 1] = '\0';
    changed = true;
    Serial.println("MQTT Port form value updated.");
  }

  if (newUser.compareTo(form_mqtt_user) != 0)
  {
    strncpy(form_mqtt_user, newUser.c_str(), sizeof(form_mqtt_user) - 1);
    form_mqtt_user[sizeof(form_mqtt_user) - 1] = '\0';
    changed = true;
    Serial.println("MQTT User form value updated.");
  }

  if (newPass.length() > 0 && newPass.compareTo(form_mqtt_password) != 0)
  {
    strncpy(form_mqtt_password, newPass.c_str(), sizeof(form_mqtt_password) - 1);
    form_mqtt_password[sizeof(form_mqtt_password) - 1] = '\0';
    changed = true;
    Serial.println("MQTT Password form value updated.");
  }
  else if (newPass.length() == 0 && form_mqtt_password[0] != '\0')
  {
    form_mqtt_password[0] = '\0';
    changed = true;
    Serial.println("MQTT Password form value cleared.");
  }

  if (changed)
  {
    Serial.println("Settings changed, marking as pending and attempting to send.");
    mqttSettingsPending = true;
    sendPendingMqttSettings();
  }
  else
  {
    Serial.println("No settings changed.");
  }
  server.send(200, F("text/html"), F("<!DOCTYPE html><html><head><title>Settings Sent</title><style>body{font-family:sans-serif; background-color:#eee; padding:20px;} .msg{background-color:#dff0d8; color: #3c763d; border: 1px solid #d6e9c6; padding:15px; border-radius:4px;}</style></head><body><div class='msg'>Settings sent to main controller! You can close this page.</div><p><a href='/'>Go Back</a></p></body></html>"));
  stopConfigurationPortal();
  t_systemMessage.text("MQTT Settings Sent!");
  systemMessageClearTime = millis() + 5000;
}

void setupWebRoutes()
{
  server.on("/", HTTP_GET, handleGlobalRoot);

  server.on("/save", HTTP_POST, handleSave);

  server.on("/api/profiles", HTTP_GET, handleApiGetProfiles);
  server.on("/api/profile", HTTP_POST, handleApiSaveProfile);
  server.on("/api/delete", HTTP_POST, handleApiDeleteProfile);
  server.on("/api/setactive", HTTP_POST, handleApiSetActiveProfile);
}

void startConfigurationPortal()
{
  if (portalRunning)
    return;
  if (profileWebserverRunning)
  {
    profileWebserverRunning = false;
  }
  Serial.println("Starting configuration web server...");
  portalRunning = true;
  server.begin();
  MDNS.addService("http", "tcp", 80);
  Serial.println("HTTP server started (MQTT Config Mode).");
}

void stopConfigurationPortal()
{
  if (!portalRunning)
    return;
  t_systemMessage.text("");
  Serial.println("Stopping configuration web server...");
  server.stop();
  portalRunning = false;
  Serial.println("HTTP server stopped.");
  if (!OFFLINE_MODE && strcmp(profilingMode, "profile") == 0)
  {
    Serial.println("Restoring Profile Web Server...");
    startProfilePortal();
  }
  else
  {
    server.stop();
    Serial.println("HTTP server stopped.");
  }
}

void OnDataRecv(const uint8_t *mac_addr, const uint8_t *incomingData, int len)
{
  if (hmiRxQueue == nullptr || incomingData == nullptr || mac_addr == nullptr ||
      (len != sizeof(struct_message) && len != sizeof(struct_pairing)))
  {
    return;
  }
  HmiRxPacket packet;
  memcpy(packet.mac, mac_addr, sizeof(packet.mac));
  packet.len = static_cast<uint16_t>(len);
  memcpy(packet.data, incomingData, len);
  // Wi-Fi callback context (not an ISR). Never block this task on the display.
  xQueueSend(hmiRxQueue, &packet, 0);
}

void processReceivedPackets(bool discard)
{
  if (hmiRxQueue == nullptr)
    return;
  HmiRxPacket packet;
  // Fixed budget keeps a busy sender from starving the web/update service.
  for (int i = 0; i < 8 && xQueueReceive(hmiRxQueue, &packet, 0) == pdTRUE; ++i)
  {
    if (discard)
    {
      if (isPaired && packet.len == sizeof(struct_message) &&
          memcmp(packet.mac, mainControllerMac, 6) == 0)
        lastControllerMessageTime = millis();
      continue;
    }
    processReceivedPacket(packet.mac, packet.data, packet.len);
  }
}

void processReceivedPacket(const uint8_t *mac_addr, const uint8_t *incomingData, int len)
{
  if (len == sizeof(struct_pairing))
  {
    memcpy(&pairingData, incomingData, sizeof(pairingData));
    pairingData.identifier[sizeof(pairingData.identifier) - 1] = '\0';

    if (pairingData.id == PAIR_RESPONSE && !isPaired && strcmp(pairingData.identifier, espIdentifier) == 0)
    {
      Serial.print("Pairing response received from: ");
      char macStr[18];
      snprintf(macStr, sizeof(macStr), "%02x:%02x:%02x:%02x:%02x:%02x", mac_addr[0], mac_addr[1], mac_addr[2], mac_addr[3], mac_addr[4], mac_addr[5]);
      Serial.println(macStr);

      memcpy(mainControllerMac, pairingData.macAddr, 6);
      int controllerChannel = pairingData.channel;
      esp_now_del_peer(broadcastAddress);

      memset(&peerInfo, 0, sizeof(peerInfo));
      memcpy(peerInfo.peer_addr, mainControllerMac, 6);
      peerInfo.channel = 0;
      peerInfo.encrypt = false;

      if (esp_now_add_peer(&peerInfo) != ESP_OK)
      {
        Serial.println("Failed to add main controller peer");
        return;
      }

      Serial.println("Successfully paired with main controller!");
      isPaired = true;
      lastControllerMessageTime = millis();
      nextion.command("vis splash,0");
      sendPendingMqttSettings();
      Serial.println("Requesting current settings...");
      lastSettingsRequestTime = millis();
    }
  }
  else if (len == sizeof(struct_message))
  {
    if (!isPaired)
    {
      return;
    }

    if (memcmp(mac_addr, mainControllerMac, 6) != 0)
    {
      Serial.println("Data received from unknown MAC. Ignoring.");
      return;
    }
    lastControllerMessageTime = millis();
    if (SIMULATION_MODE)
    {
      return;
    }
    memcpy(&myData, incomingData, sizeof(myData));
    myData.payload[sizeof(myData.payload) - 1] = '\0';

    char *token = strtok(myData.payload, "|");
    while (token != NULL)
    {
      handleIncomingMessage(token);
      token = strtok(NULL, "|");
    }
  }
}

void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status)
{
  espNowBusy = false;
}

void resetPairing()
{
  if (!isPaired)
    return;

  Serial.println("Resetting ESP-NOW pairing due to timeout or request.");
  isPaired = false;
  lastControllerMessageTime = 0;

  brewModeReceived = steamBoostReceived = flatValueReceived = false;
  profilingSourceReceived = profilingTargetReceived = profilingModeReceived = false;
  currentProfileReceived = tempsetReceived = false;

  esp_now_del_peer(mainControllerMac);
  memset(mainControllerMac, 0, 6);

  memset(&peerInfo, 0, sizeof(peerInfo));
  memcpy(peerInfo.peer_addr, broadcastAddress, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;
  peerInfo.ifidx = WIFI_IF_STA;

  esp_err_t addStatus = esp_now_add_peer(&peerInfo);
  if (addStatus != ESP_OK && addStatus != ESP_ERR_ESPNOW_EXIST)
  {
    Serial.printf("Error re-adding broadcast peer after reset: %s\n", esp_err_to_name(addStatus));
  }
  else
  {
    Serial.println("Broadcast peer active for re-pairing.");
  }

  lastPairingRequestTime = 0;
}

void manageSettingsRequests()
{
  static unsigned long lastRequestTime = 0;
  if (millis() - lastRequestTime < 500)
    return;

  if (!isPaired)
    return;

  if (!currentProfileReceived)
  {
    Serial.println("Requesting Profile...");
    publishData("request", "profile", true);
    lastRequestTime = millis();
    return;
  }

  if (!tempsetReceived)
  {
    publishData("request", "tempsetbrew", true);
    lastRequestTime = millis();
    return;
  }
  if (!brewModeReceived)
  {
    publishData("request", "brewmode", true);
    lastRequestTime = millis();
    return;
  }
  if (!steamBoostReceived)
  {
    publishData("request", "steamboost", true);
    lastRequestTime = millis();
    return;
  }

  if (!profilingModeReceived)
  {
    publishData("request", "prof_mode", true);
    lastRequestTime = millis();
    return;
  }
  if (!profilingSourceReceived)
  {
    publishData("request", "prof_src", true);
    lastRequestTime = millis();
    return;
  }
  if (!profilingTargetReceived)
  {
    publishData("request", "prof_trg", true);
    lastRequestTime = millis();
    return;
  }
  if (!flatValueReceived)
  {
    publishData("request", "prof_flat", true);
    lastRequestTime = millis();
    return;
  }
}

void sendPendingMqttSettings()
{
  if (!mqttSettingsPending)
  {
    return;
  }

  if (!isPaired)
  {
    Serial.println("Have pending MQTT settings, but not paired. Will wait.");
    return;
  }

  Serial.println("Sending pending MQTT config via ESP-NOW...");

  publishData("mqtt_server", form_mqtt_server, false);
  publishData("mqtt_port", form_mqtt_port_str, false);
  publishData("mqtt_user", form_mqtt_user, false);
  publishData("mqtt_password", form_mqtt_password, true);

  mqttSettingsPending = false;
  Serial.println("Pending MQTT config sent.");
}

void sendEspNowBuffer()
{
  if (strlen(espNowMessageBuffer) == 0)
    return;
  if (!isPaired)
    return;

  if (espNowBusy)
  {
    delay(50);
    unsigned long waitStart = millis();
    while (espNowBusy)
    {
      if (millis() - waitStart > 50)
      {
        espNowBusy = false; // Safety timeout
        break;
      }
      yield();
    }
  }

  struct_message espnow_message;

  strncpy(espnow_message.payload, espNowMessageBuffer, sizeof(espnow_message.payload));
  espnow_message.payload[sizeof(espnow_message.payload) - 1] = '\0';
  espNowBusy = true;
  esp_err_t result = esp_now_send(mainControllerMac, (uint8_t *)&espnow_message, sizeof(espnow_message));

  if (result != ESP_OK)
  {
    espNowBusy = false;
    Serial.print("ERROR: ESP-NOW send failed: ");
    Serial.println(result);
  }
  espNowMessageBuffer[0] = '\0';
}

void publishData(const char *topic, const char *payload, bool espNowSendNow)
{
  if (OFFLINE_MODE || !isPaired)
  {
    return;
  }
  char newEntry[250];
  snprintf(newEntry, sizeof(newEntry), "%s=%s", topic, payload);
  size_t currentLen = strlen(espNowMessageBuffer);
  size_t newEntryLen = strlen(newEntry);

  if (currentLen + newEntryLen + 2 > sizeof(myData.payload))
  {
    Serial.println("ESP-NOW buffer full, flushing automatically.");
    sendEspNowBuffer();
    currentLen = 0;
  }
  if (currentLen > 0)
  {
    strcat(espNowMessageBuffer, "|");
  }
  strcat(espNowMessageBuffer, newEntry);

  if (espNowSendNow)
  {
    sendEspNowBuffer();
  }
}

bool parseBool(const char *value)
{
  return (strcmp(value, "ON") == 0 || strcmp(value, "true") == 0 || strcmp(value, "1") == 0);
}

void handleIncomingMessage(char *message)
{
  char *separator = strchr(message, '=');

  if (separator == NULL)
  {
    return;
  }
  *separator = '\0';
  char *key = message;
  char *value = separator + 1;

  if (strcmp(key, mqtt_topic_boiler_temp) == 0)
  {
    boilerTemp = atof(value);
  }
  else if (strcmp(key, mqtt_topic_hx_temp) == 0)
  {
    hxTemp = atof(value);
  }
  else if (strcmp(key, mqtt_topic_pressure) == 0)
  {
    pressure = atof(value);
  }
  else if (strcmp(key, mqtt_topic_heater) == 0)
  {
    isHeaterOn = parseBool(value);
  }
  else if (strcmp(key, mqtt_topic_pump) == 0)
  {
    pumpIsOn = parseBool(value);
  }
  else if (strcmp(key, mqtt_topic_active_profile_id) == 0)
  {
    int newIndex = atoi(value);
    if (newIndex >= 0 && newIndex < MAX_PROFILES)
    {
      currentProfileIndex = newIndex;
      currentProfile = &profiles[currentProfileIndex];
      updateFullProfileUI();
    }
  }
  else if (strcmp(key, mqtt_topic_import_profile) == 0)
  {
    currentProfileReceived = true;
    importProfileJson(value);
  }
  else if (strcmp(key, "profile_sync") == 0)
  {
    if (strcmp(value, "complete") == 0)
    {
      currentProfileReceived = true;
    }
  }
  else if (strcmp(key, mqtt_topic_brew_mode) == 0)
  {
    brewModeReceived = true;
    bool isCoffee = (strcmp(value, "COFFEE") == 0);
    btn_brewModeCoffee.value(isCoffee ? 1 : 0);
    btn_brewModeSteam.value(isCoffee ? 0 : 1);
  }
  else if (strcmp(key, mqtt_topic_steam_boost_status) == 0)
  {
    steamBoostReceived = true;
    bool boostOn = (strcmp(value, "true") == 0);
    btn_steamBoost.value(boostOn ? 1 : 0);
  }
  else if (strcmp(key, mqtt_topic_state) == 0)
  {
    strncpy(machineState, value, sizeof(machineState) - 1);
    machineState[sizeof(machineState) - 1] = '\0';

    static char previousState[64] = "";
    char msgBuffer[250];

    if (strcmp(value, "CLEANING_START") == 0)
    {
      t_systemMessage.text("Cleaning Cycle:\r\nAdd detergent\r\nPull lever to start");
      cleaningCycleActive = true;
      cleaningCycleCount = 1;
      systemMessageClearTime = 0;
      cleaningRequestTime = 0;
    }
    else if (strcmp(value, "CLEANING_PUMPING") == 0)
    {
      if (strcmp(previousState, "CLEANING_PAUSE") == 0)
      {
        cleaningCycleCount++;
      }
      snprintf(msgBuffer, sizeof(msgBuffer), "Pumping... (Cycle %d)\r\nLower lever when buzzing", cleaningCycleCount);
      t_systemMessage.text(msgBuffer);
      cleaningCycleActive = true;
      systemMessageClearTime = 0;
      cleaningRequestTime = 0;
    }
    else if (strcmp(value, "CLEANING_PAUSE") == 0)
    {
      if (cleaningCycleCount < 5)
      {
        snprintf(msgBuffer, sizeof(msgBuffer), "Cleaning... (Cycle %d)\r\nLift lever", cleaningCycleCount);
      }
      else if (cleaningCycleCount == 5)
      {
        snprintf(msgBuffer, sizeof(msgBuffer), "Flushing... (Cycle %d)\r\nRemove detergent, lift lever", cleaningCycleCount);
      }
      else
      {
        snprintf(msgBuffer, sizeof(msgBuffer), "Flushing... (Cycle %d)\r\nLift lever", cleaningCycleCount);
      }
      t_systemMessage.text(msgBuffer);
      cleaningCycleActive = true;
      systemMessageClearTime = 0;
      cleaningRequestTime = 0;
    }
    else if (cleaningCycleActive && strstr(value, "CLEANING") == NULL && cleaningRequestTime == 0)
    {
      t_systemMessage.text("Cleaning Complete");
      cleaningCycleActive = false;
      cleaningCycleCount = 0;
      systemMessageClearTime = millis() + 5000;
    }
    else if (strcmp(value, "CALIBRATION_EMPTY") == 0)
    {
      if (calibrationStep == 10)
        return;
      calibrationRequestTime = 0;
      calibrationStep = 1;
      t_systemMessage.text("Calibration Started:\r\nEnsure scale is empty.\r\nPress button to tare");
    }
    else if (strcmp(value, "CALIBRATION_TEST_WEIGHT") == 0)
    {
      if (calibrationStep == 20)
        return;
      calibrationStep = 2;
      calibrationRequestTime = 0;
      t_systemMessage.text("Tare Complete.\r\nPlace weight on scale.\r\nPress button to weigh");

      nextion.command(
          "vis refWeight,1\xFF\xFF\xFF"
          "vis refWeightUnit,1");
      delay(100);
      if (referenceWeight <= 0.1f)
      {
        referenceWeight = 100.0f;
      }
      x_referenceWeight.value((int)(referenceWeight * 10.0f));

      Serial.printf("Entered Calibration Step 2. Reference Weight: %.1fg\n", referenceWeight);
    }
    else if (calibrationStep != 0)
    {
      if (calibrationRequestTime > 0)
      {
        return;
      }
      else
      {
        if (strstr(previousState, "CALIBRATION") != NULL)
        {
          t_systemMessage.text("Calibration Complete");
        }
        else
        {
          t_systemMessage.text("Calibration Cancelled");
        }

        calibrationStep = 0;
        nextion.command(
            "vis refWeight,0\xFF\xFF\xFF"
            "vis refWeightUnit,0");
        systemMessageClearTime = millis() + 5000;
      }
    }
    else if (cleaningCycleActive == false && portalRunning == false && calibrationRequestTime == 0 && cleaningRequestTime == 0)
    {
      if (systemMessageClearTime == 0)
      {
        t_systemMessage.text("");
      }
    }
    strncpy(previousState, value, sizeof(previousState) - 1);
    previousState[sizeof(previousState) - 1] = '\0';
  }
  else if (strcmp(key, mqtt_topic_lever) == 0)
  {
    brewLeverLifted = (strcmp(value, "LIFTED") == 0);
  }
  else if (strcmp(key, mqtt_topic_setpoint) == 0)
  {
    brewTempSetPoint = atof(value) * TEMP_SETPOINT_SCALE;
    int tempSetPointInt = (int)brewTempSetPoint;
    tempsetReceived = true;
    slider_brewTemp.value(tempSetPointInt);
    x_brewTemp.value(tempSetPointInt);
    page1_cachedValues[0] = tempSetPointInt;
  }
  else if (strcmp(key, mqtt_topic_set_profiling_mode) == 0)
  {
    profilingModeReceived = true;
    btn_ModeManual.value((strcmp(value, "manual") == 0) ? 1 : 0);
    btn_ModeFlat.value((strcmp(value, "flat") == 0) ? 1 : 0);
    btn_ModeProfile.value((strcmp(value, "profile") == 0) ? 1 : 0);

    strncpy(profilingMode, value, sizeof(profilingMode) - 1);
    profilingMode[sizeof(profilingMode) - 1] = '\0';

    if (strcmp(value, "manual") == 0)
    {
      nextion.command("click bt0,0");
      stopProfilePortal();
    }
    else if (strcmp(value, "flat") == 0)
    {
      nextion.command("click bt1,0");
      stopProfilePortal();
    }
    else if (strcmp(value, "profile") == 0)
    {
      nextion.command("click bt2,0");
      startProfilePortal();
    }
  }
  else if (strcmp(key, mqtt_topic_set_profiling_source) == 0)
  {
    profilingSourceReceived = true;
    strncpy(profilingSource, value, sizeof(profilingSource) - 1);
    profilingSource[sizeof(profilingSource) - 1] = '\0';

    if (strcmp(profilingMode, "profile") != 0)
    {
      bool isPressure = (strcmp(value, "pressure") == 0);
      btn_SourcePressure.value(isPressure ? 1 : 0);
      btn_SourceFlow.value(isPressure ? 0 : 1);
    }
  }
  else if (strcmp(key, mqtt_topic_set_profiling_target) == 0)
  {
    profilingTargetReceived = true;
    strncpy(profilingTarget, value, sizeof(profilingTarget) - 1);
    profilingTarget[sizeof(profilingTarget) - 1] = '\0';

    if (strcmp(profilingMode, "profile") != 0)
    {
      bool isTime = (strcmp(value, "time") == 0);
      btn_TargetTime.value(isTime ? 1 : 0);
      btn_TargetWeight.value(isTime ? 0 : 1);
    }
  }
  else if (strcmp(key, mqtt_topic_set_profiling_flat) == 0)
  {
    flatValue = atof(value);
    flatValueReceived = true;
    char newValStr[16];
    dtostrf(flatValue, 4, 1, newValStr);
    slt_flat.text(newValStr);
  }
  else if (strcmp(key, mqtt_topic_weight) == 0)
  {
    weight = atof(value);
  }
  else if (strcmp(key, mqtt_topic_flow_rate) == 0)
  {
    flowRate = atof(value);
  }
  else if (strcmp(key, mqtt_topic_mqtt_server) == 0)
  {
    strncpy(form_mqtt_server, value, sizeof(form_mqtt_server) - 1);
    form_mqtt_server[sizeof(form_mqtt_server) - 1] = '\0';
  }
  else if (strcmp(key, mqtt_topic_mqtt_port) == 0)
  {
    strncpy(form_mqtt_port_str, value, sizeof(form_mqtt_port_str) - 1);
    form_mqtt_port_str[sizeof(form_mqtt_port_str) - 1] = '\0';
  }
  else if (strcmp(key, mqtt_topic_mqtt_user) == 0)
  {
    strncpy(form_mqtt_user, value, sizeof(form_mqtt_user) - 1);
    form_mqtt_user[sizeof(form_mqtt_user) - 1] = '\0';
  }
  else if (strcmp(key, mqtt_topic_mqtt_pass) == 0)
  {
    strncpy(form_mqtt_password, value, sizeof(form_mqtt_password) - 1);
    form_mqtt_password[sizeof(form_mqtt_password) - 1] = '\0';
  }
  else if (strcmp(key, "raw_weight") == 0)
  {
    rawWeight = atof(value);
    lastDebugDataTime = millis();
  }
  else if (strcmp(key, "filtered_weight") == 0)
  {
    filteredWeight = atof(value);
    weight = filteredWeight;
    lastDebugDataTime = millis();
  }
  else if (strcmp(key, "filtered_flow") == 0)
  {
    filteredFlow = atof(value);
    flowRate = filteredFlow;
    lastDebugDataTime = millis();
  }
}

void publishSetting()
{
  if (pendingSettingIndex < 0)
    return;

  char numBuffer[10];

  switch (pendingSettingIndex)
  {
  case 0:
  {
    int value = page1_cachedValues[pendingSettingIndex];
    float valueF = (float)value / 10.0;
    dtostrf(valueF, 4, 3, numBuffer);
    publishData("tempsetbrew", numBuffer, true);
    break;
  }
  case SETTING_ID_FLAT_VALUE:
  {
    dtostrf(flatValue, 4, 1, numBuffer);
    Serial.print("Publishing flat value: ");
    Serial.println(numBuffer);
    publishData("profiling_flat_value", numBuffer, true);
    break;
  }
  case SETTING_ID_PROFILING_VALUE:
  {
    saveProfile(currentProfileIndex);
    break;
  }
  }

  pendingSettingIndex = -1;
}

void checkEncoderPublish()
{
  if (pendingSettingIndex != -1 && (millis() - lastEncoderActivityTime > PUBLISH_TIMEOUT))
  {
    publishSetting();
  }
}

void sendPage2EncoderValue(int selection, int valueTenths)
{
  // -1 selects the flat value; 0..255 identify profile cells (row * 2 + column).
  va_encoderSelectionPage2.value(selection);
  va_encoderValuePage2.value(valueTenths);
  nextion.command("click encUI,1");
  encoderUiActivityTime = millis();
  lastEncoderActivityTime = encoderUiActivityTime;
  encoderUiPage = 2;
  encoderUiPending = true;
}

void checkEncoderUiIdle()
{
  if (!encoderUiPending)
    return;

  // Never deliver an old edit-completion event to another page or workflow.
  const bool pageSupportsEncoderUi =
      currentPage == 1 ||
      (currentPage == 2 && strcmp(profilingMode, "manual") != 0) ||
      (currentPage == 3 && calibrationStep == 2);
  if (!hmiDisplaySerial.enabled || currentPage != encoderUiPage ||
      !pageSupportsEncoderUi)
  {
    encoderUiPending = false;
    return;
  }

  if (millis() - encoderUiActivityTime >= ENCODER_UI_IDLE_MS)
  {
    encoderUiPending = false;
    nextion.command("click encUI,0");
  }
}

// --- Display & UI Functions ---
void updateDisplay()
{
  char buffer[10];
  static bool hasForcedUpdate = false;
  bool forceUpdate = false;

  if (setupFinished && !hasForcedUpdate)
  {
    forceUpdate = true;
    hasForcedUpdate = true;
  }

  if (shotTime != lastShotTime_sent)
  {
    if (shotTime == 0)
    {
      t_shotTime.text("");
      char cmdBuffer[32];
      sprintf(cmdBuffer, "cle %d,255", waveformID);
      nextion.command(cmdBuffer);
    }
    else
    {
      sprintf(buffer, "%d", shotTime);
      t_shotTime.text(buffer);
    }
    lastShotTime_sent = shotTime;
  }
  bool tempsChanged = false;

  if ((abs(hxTemp - lastHxTemp_sent) > 0.1f) || forceUpdate)
  {
    int hxTenths = (int)round(hxTemp * 10.0f);
    va_brewTemp.value(hxTenths);
    lastHxTemp_sent = hxTemp;
    tempsChanged = true;
  }
  if ((abs(boilerTemp - lastBoilerTemp_sent) > 0.1f) || forceUpdate)
  {
    int boilerTenths = (int)round(boilerTemp * 10.0f);
    va_boilerTemp.value(boilerTenths);
    lastBoilerTemp_sent = boilerTemp;
    tempsChanged = true;
  }
  if ((abs(brewTempSetPoint - lastTempSetpoint_sent) > 0.1f) || forceUpdate)
  {
    int setpointTenths = (int)round(brewTempSetPoint);
    va_setTemp.value(setpointTenths);
    lastTempSetpoint_sent = brewTempSetPoint;
    tempsChanged = true;
  }

  if (tempsChanged)
  {
    nextion.command("click trigger,1");
  }

  if ((abs(weight - lastWeight_sent) > 0.01) || forceUpdate)
  {
    sprintf(buffer, "%.1fg", weight);
    t_weight.text(buffer);
    lastWeight_sent = weight;
  }
  if (strcmp(machineState, lastMachineState_sent) != 0)
  {
    t_machineState.text(machineState);
    strlcpy(lastMachineState_sent, machineState, sizeof(lastMachineState_sent));
  }
}

void cacheSliderData()
{
  static bool rowCached[NUM_PAGE1_COMPONENTS] = {0};
  bool allCached = true;

  Serial.println("Caching slider data from Nextion...");

  for (int i = 0; i < NUM_PAGE1_COMPONENTS; i++)
  {
    if (rowCached[i])
    {
      continue;
    }

    NextionComponent *component1 = page1_components[i][1];
    NextionComponent *component2 = page1_components[i][2];
    NextionComponent *component3 = page1_components[i][3];

    if (component1 != nullptr && component2 == nullptr && component3 != nullptr)
    {

      int minVal = component1->attributeValue("minval");
      delay(10);
      int maxVal = component1->attributeValue("maxval");
      delay(10);
      int curVal = component1->value();

      if (minVal != -1 && maxVal != -1 && curVal != -1)
      {
        page1_bounds[i].min = minVal;
        page1_bounds[i].max = maxVal;
        page1_cachedValues[i] = curVal;
        rowCached[i] = true;
        Serial.printf("Row %d (Slider) cached: min=%d, max=%d, val=%d\n",
                      i, minVal, maxVal, curVal);
      }
      else
      {
        allCached = false;
        Serial.printf("Retrying row %d later (got -1)\n", i);
      }
    }
    else
    {
      rowCached[i] = true;
    }
  }

  if (!allCached)
  {
    delay(50);
    cacheSliderData();
  }
  else
  {
    Serial.println("All slider data successfully cached.");
  }
}

void cacheEntriesData()
{
  static bool valueStringLoaded = false;
  static bool flatValueLoaded = false;
  static bool profilingNameLoaded = false;
  static bool isProfilingSteppedLoaded = false;
  static bool selectedItemPage2Loaded = false;
  static bool rowPage2Loaded = false;
  static bool columnPage2Loaded = false;
  static bool sltHeightLoaded = false;

  Serial.println("Caching entries data from Nextion...");

  if (!valueStringLoaded)
  {
    const char *pValueString = slt_Values.text();
    delay(100);
    if (strcmp(pValueString, "Error") != 0)
    {
      strncpy(valueString, pValueString, sizeof(valueString) - 1);
      valueString[sizeof(valueString) - 1] = '\0';
      valueStringLoaded = true;
      parseProfilingData();
    }
    else
    {
      delay(50);
    }
  }

  if (!flatValueLoaded)
  {
    const char *pFlatString = slt_flat.text();
    delay(100);
    if (strcmp(pFlatString, "Error") != 0)
    {
      flatValue = atof(pFlatString);
      flatValueLoaded = true;
    }
    else
    {
      delay(50);
    }
  }

  if (!profilingNameLoaded)
  {
    const char *pProfilingName = t_profile.text();
    delay(100);
    if (strcmp(pProfilingName, "Error") != 0)
    {
      strncpy(profilingName, pProfilingName, sizeof(profilingName) - 1);
      profilingName[sizeof(profilingName) - 1] = '\0';
      profilingNameLoaded = true;
    }
    else
    {
      delay(50);
    }
  }

  if (!isProfilingSteppedLoaded)
  {
    int val = sel_mode.value();
    delay(100);
    if (val != -1)
    {
      isProfilingStepped = (val == 1);
      isProfilingSteppedLoaded = true;
    }
    else
    {
      delay(50);
    }
  }

  if (!selectedItemPage2Loaded)
  {
    int val = var_sel.value();
    delay(100);
    if (val != -1)
    {
      selectedItemPage2 = val;
      selectedItemPage2Loaded = true;
    }
    else
    {
      delay(50);
    }
  }

  if (!rowPage2Loaded)
  {
    int val = var_row.value();
    delay(100);
    if (val != -1)
    {
      rowPage2 = val;
      rowPage2Loaded = true;
    }
    else
    {
      delay(50);
    }
  }

  if (!columnPage2Loaded)
  {
    int val = var_col.value();
    delay(100);
    if (val != -1)
    {
      columnPage2 = val;
      columnPage2Loaded = true;
    }
    else
    {
      delay(50);
    }
  }

  if (!sltHeightLoaded)
  {
    int val = slt_Values.attributeValue("h");
    delay(100);
    if (val != -1)
    {
      sltHeight = val;
      sltHeightLoaded = true;
      Serial.print("slt height loaded: ");
      Serial.println(sltHeight);
    }
    else
    {
      delay(50);
    }
  }

  if (!valueStringLoaded || !flatValueLoaded || !profilingNameLoaded || !isProfilingSteppedLoaded || !selectedItemPage2Loaded || !rowPage2Loaded || !columnPage2Loaded || !sltHeightLoaded)
  {
    cacheEntriesData();
  }
  else
  {
    Serial.println("All entries data successfully cached.");
  }
}

void cleanCurrentPage()
{
  switch (currentPage)
  {
  case 1:
    for (int i = 0; i < NUM_PAGE1_COMPONENTS; i++)
    {
      page1_components[i][0]->attribute("font", 6);
    }
    break;
  case 3:
    if (calibrationStep == 0 && !cleaningCycleActive)
    {
      t_systemMessage.text("");
    }
    x_referenceWeight.value(1000);
    if (calibrationStep != 2)
    {
      nextion.command(
          "vis refWeight,0\xFF\xFF\xFF"
          "vis refWeightUnit,0");
    }
  default:
    break;
  }
  isItemSelected = false;
}

void updateChart()
{
  char cmdBuffer[32];
  if (chartHeight <= 0 || chartWidth <= 0)
  {
    return;
  }
  if (shotStartTimeMillis > 0 && (chartStopTime == 0 || millis() < chartStopTime))
  {
    if (!shotIsActive)
    {
      shotIsActive = true;
      plotPointsAdded = 0;
      sprintf(cmdBuffer, "cle %d,255", waveformID);
      nextion.command(cmdBuffer);

      executingProfile = currentProfile;
      currentProfileStepIndex = 0;
      currentStepStartX = 0.0f;
      prevStepTargetY = 0.0f;
      profileStartTime = millis();
      profileStartWeight = weight;
    }
    unsigned long elapsedShotMillis = millis() - shotStartTimeMillis;
    int targetPixelCount = mapf(elapsedShotMillis, 0, MAX_SHOT_TIME_S * 1000, 0, chartWidth);

    while (plotPointsAdded < targetPixelCount)
    {
      uint8_t scaledPressure = round(mapf(pressure, PRESSURE_MIN, PRESSURE_MAX, 0, (float)chartHeight));
      sprintf(cmdBuffer, "add %d,0,%d", waveformID, (int)scaledPressure);
      nextion.command(cmdBuffer);

      uint8_t scaledFlowRate = round(mapf(flowRate, FLOW_RATE_MIN, FLOW_RATE_MAX, 0, (float)chartHeight));
      sprintf(cmdBuffer, "add %d,1,%d", waveformID, (int)scaledFlowRate);
      nextion.command(cmdBuffer);

      bool drawChannel2 = false;
      int scaledTarget = 0;
      float targetY = 0.0f;
      if (strcmp(profilingMode, "flat") == 0)
      {
        if (strcmp(profilingSource, "pressure") == 0)
        {
          scaledTarget = round(mapf(flatValue, PRESSURE_MIN, PRESSURE_MAX, 0, (float)chartHeight));
        }
        else
        {
          scaledTarget = round(mapf(flatValue, FLOW_RATE_MIN, FLOW_RATE_MAX, 0, (float)chartHeight));
        }
        scaledTarget = constrain(scaledTarget, 0, 255);
        drawChannel2 = true;
      }
      else if (strcmp(profilingMode, "profile") == 0)
      {
        float currentX = 0.0f;

        if (executingProfile != nullptr)
        {
          if (!executingProfile->isTargetWeight)
          {
            float globalPixelTime = mapf(plotPointsAdded, 0, chartWidth, 0, MAX_SHOT_TIME_S);
            float globalSegmentStartTime = (profileStartTime - shotStartTimeMillis) / 1000.0f;
            currentX = max(0.0f, globalPixelTime - globalSegmentStartTime);
          }
          else
          {
            currentX = max(0.0f, weight - profileStartWeight);
          }

          targetY = getTargetAt(currentX);

          int nextId = executingProfile->nextProfileId;
          if (currentProfileStepIndex >= executingProfile->numSteps &&
              nextId >= 0 && nextId < MAX_PROFILES &&
              profiles[nextId].numSteps > 0)
          {
            executingProfile = &profiles[nextId];
            currentProfileStepIndex = 0;
            currentStepStartX = 0.0f;

            profileStartTime = shotStartTimeMillis + (unsigned long)(mapf(plotPointsAdded, 0, chartWidth, 0, MAX_SHOT_TIME_S) * 1000.0f);
            profileStartWeight = weight;
            targetY = getTargetAt(0.0f);
          }

          if (!executingProfile->isSourceFlow)
          {
            scaledTarget = round(mapf(targetY, PRESSURE_MIN, PRESSURE_MAX, 0, (float)chartHeight));
          }
          else
          {
            scaledTarget = round(mapf(targetY, FLOW_RATE_MIN, FLOW_RATE_MAX, 0, (float)chartHeight));
          }
          drawChannel2 = true;
        }
      }
      if (drawChannel2)
      {
        sprintf(cmdBuffer, "add %d,2,%d", waveformID, scaledTarget);
        nextion.command(cmdBuffer);
      }

      plotPointsAdded++;
    }
  }
  else
  {
    if (shotIsActive)
    {
      shotIsActive = false;
      shotStartTimeMillis = 0;
    }

    bool isDebugActive = (millis() - lastDebugDataTime < DEBUG_PLOT_TIMEOUT_MS);

    if (isDebugActive)
    {
      static unsigned long lastIdlePlotTime = 0;
      if (millis() - lastIdlePlotTime > 100)
      {
        lastIdlePlotTime = millis();

        uint8_t scaledRawWeight = round(mapf(rawWeight, DEBUG_WEIGHT_MIN, DEBUG_WEIGHT_MAX, 0, (float)chartHeight));
        sprintf(cmdBuffer, "add %d,0,%d", waveformID, (int)scaledRawWeight);
        nextion.command(cmdBuffer);

        uint8_t scaledFilteredWeight = round(mapf(filteredWeight, DEBUG_WEIGHT_MIN, DEBUG_WEIGHT_MAX, 0, (float)chartHeight));
        sprintf(cmdBuffer, "add %d,1,%d", waveformID, (int)scaledFilteredWeight);
        nextion.command(cmdBuffer);

        uint8_t scaledFilteredFlow = round(mapf(filteredFlow, DEBUG_FLOW_MIN, DEBUG_FLOW_MAX, 0, (float)chartHeight));
        sprintf(cmdBuffer, "add %d,2,%d", waveformID, (int)scaledFilteredFlow);
        nextion.command(cmdBuffer);
      }
    }
  }
}

float getTargetAt(float currentX)
{
  if (executingProfile == nullptr || executingProfile->numSteps == 0)
    return 0.0f;

  while (currentProfileStepIndex < executingProfile->numSteps)
  {
    ProfileStep &step = executingProfile->steps[currentProfileStepIndex];

    float stepDuration = step.control;
    float stepEndX = currentStepStartX + stepDuration;

    if (currentX >= stepEndX - 0.001f)
    {
      currentProfileStepIndex++;
      currentStepStartX = stepEndX;
      prevStepTargetY = step.target;
      continue;
    }

    if (executingProfile->isStepped)
    {
      return step.target;
    }
    else
    {
      if (stepDuration <= 0.001f)
        return step.target;

      float ratio = (currentX - currentStepStartX) / stepDuration;
      ratio = constrain(ratio, 0.0f, 1.0f);
      return prevStepTargetY + ratio * (step.target - prevStepTargetY);
    }
  }

  return prevStepTargetY;
}

// --- Input Handling (Encoder & Button) ---
void knobCallback(long value)
{
  const long range = (ROTARY_MAX_BOUND - ROTARY_MIN_BOUND + 1);
  const long halfRange = range / 2;

  long diff = value - lastEncoderValue;
  int direction = 0;

  if (diff > halfRange)
  {
    direction = -1;
  }
  else if (diff < -halfRange)
  {
    direction = 1;
  }
  else if (diff > 0)
  {
    direction = 1;
  }
  else if (diff < 0)
  {
    direction = -1;
  }

  if (direction != 0)
  {
    portENTER_CRITICAL(&encoderMux);
    encoderTicks += direction;
    portEXIT_CRITICAL(&encoderMux);
  }
  lastEncoderValue = value;
}

void handleEncoder()
{
  long ticksToProcess = 0;

  portENTER_CRITICAL(&encoderMux);
  ticksToProcess = encoderTicks;
  encoderTicks = 0;
  portEXIT_CRITICAL(&encoderMux);

  if (ticksToProcess == 0)
  {
    return;
  }

  if (currentPage == 2 && selectedItemPage2 > 1024)
  {
    return;
  }

  int selectedIndex = currentSelectionIndex - 1;

  switch (currentPage)
  {
  case 1:
  {
    const int currentValue = page1_cachedValues[0];

    const long requestedValue =
        static_cast<long>(currentValue) + ticksToProcess;

    const int newValue = static_cast<int>(
        constrain(
            requestedValue,
            static_cast<long>(page1_bounds[0].min),
            static_cast<long>(page1_bounds[0].max)));

    if (newValue != currentValue)
    {
      page1_cachedValues[0] = newValue;
      pendingSettingIndex = 0;
    }

    // Nextion updates both the slider and the numeric readout.
    va_encoderValuePage1.value(newValue);
    nextion.command("click encUI,1");

    // Keep waiting while the knob turns, including at a value limit.
    encoderUiActivityTime = millis();
    lastEncoderActivityTime = encoderUiActivityTime;
    encoderUiPage = 1;
    encoderUiPending = true;
    break;
  }
  case 2:
  {
    if ((strcmp(profilingMode, "flat") == 0) && selectedItemPage2 == 0)
    {
      // Work in tenths and stay within Nextion's signed 32-bit numeric range.
      double requested = round(static_cast<double>(flatValue) * 10.0) +
                         static_cast<double>(ticksToProcess);
      if (!isfinite(requested) || requested < 0.0)
        requested = 0.0;
      if (requested > 2147483647.0)
        requested = 2147483647.0;
      const int valueTenths = static_cast<int>(requested);
      const float newValue = static_cast<float>(valueTenths / 10.0);
      if (newValue != flatValue)
      {
        flatValue = newValue;
        pendingSettingIndex = SETTING_ID_FLAT_VALUE;
      }
      sendPage2EncoderValue(-1, valueTenths);
    }
    else if (strcmp(profilingMode, "profile") == 0)
    {
      if (selectedItemPage2 == 1024)
      {
        if (currentProfileDirty)
        {
          Serial.printf("Saving changes to profile %d before switching...\n", currentProfileIndex);
          saveProfile(currentProfileIndex);
          currentProfileDirty = false;
        }

        int direction = (ticksToProcess > 0) ? 1 : -1;
        int attempts = 0;
        int nextIndex = currentProfileIndex;
        do
        {
          nextIndex += direction;
          if (nextIndex >= MAX_PROFILES)
            nextIndex = 0;
          if (nextIndex < 0)
            nextIndex = MAX_PROFILES - 1;
          attempts++;
        } while (profiles[nextIndex].numSteps == 0 && attempts < MAX_PROFILES);

        if (profiles[nextIndex].numSteps > 0 && nextIndex != currentProfileIndex)
        {
          currentProfileIndex = nextIndex;

          profileIndexSettleTime = millis();
          profileIndexPendingSave = true;

          currentProfile = &profiles[currentProfileIndex];
          updateFullProfileUI();
          currentProfileDirty = false;
        }

        lastEncoderActivityTime = millis();
        pendingSettingIndex = SETTING_ID_PROFILING_VALUE;
      }
      else if (currentProfile != nullptr &&
               rowPage2 < currentProfile->numSteps && columnPage2 < 2 &&
               selectedItemPage2 < 1024)
      {
        float &cell = columnPage2 == 0
                          ? currentProfile->steps[rowPage2].target
                          : currentProfile->steps[rowPage2].control;
        const float newValue = constrain(
            cell + ticksToProcess * 0.1f, 0.0f, 999.9f);
        if (newValue != cell)
        {
          cell = newValue;
          currentProfileDirty = true;
          pendingSettingIndex = SETTING_ID_PROFILING_VALUE;
        }
        // Clamping stays in the data model; no profile text is built here.
        sendPage2EncoderValue(rowPage2 * 2 + columnPage2,
                              static_cast<int>(roundf(cell * 10.0f)));
      }
    }
    break;
  }
  case 3:
  {
    if (calibrationStep != 2)
      break;

    referenceWeight = constrain(
        referenceWeight + ticksToProcess * 0.5f,
        0.0f,
        500.0f);

    // Send data; the display owns rendering and editing appearance.
    va_encoderValuePage3.value(static_cast<int>(roundf(referenceWeight * 10.0f)));
    nextion.command("click encUI,1");

    // Rotation at a value limit still counts as encoder activity.
    encoderUiActivityTime = millis();
    lastEncoderActivityTime = encoderUiActivityTime;
    encoderUiPage = 3;
    encoderUiPending = true;
    break;
  }
  }
}

void parseProfilingData()
{
  currentProfile->numSteps = 0;
  char tempString[1024];
  strncpy(tempString, valueString, sizeof(tempString) - 1);
  tempString[sizeof(tempString) - 1] = '\0';

  const char *delimiters = " \n\r";
  char *token = strtok(tempString, delimiters);
  int floatCount = 0;

  while (token != NULL && currentProfile->numSteps < 128)
  {
    float val = atof(token);

    if (floatCount % 2 == 0)
    {
      currentProfile->steps[currentProfile->numSteps].target = val;
    }
    else
    {
      currentProfile->steps[currentProfile->numSteps].control = val;
      currentProfile->numSteps++;
    }

    floatCount++;
    token = strtok(NULL, delimiters);
  }

  strncpy(currentProfile->name, profilingName, sizeof(currentProfile->name) - 1);
  currentProfile->isStepped = isProfilingStepped;

  Serial.printf("Profile Parsed: '%s' (%s), %d steps loaded.\n",
                currentProfile->name,
                currentProfile->isStepped ? "Stepped" : "Ramped",
                currentProfile->numSteps);
}

void deleteProfile(int index)
{
  profiles[index].name[0] = '\0';
  profiles[index].numSteps = 0;

  char jsonBuffer[64];
  snprintf(jsonBuffer, sizeof(jsonBuffer), "{\"id\":%d,\"n\":\"\"}", index);

  publishData(mqtt_topic_import_profile, jsonBuffer, true);
}

void saveProfile(int index)
{
  if (index < 0 || index >= MAX_PROFILES)
    return;

  JsonDocument doc;
  doc["id"] = index;
  doc["n"] = profiles[index].name;
  doc["m"] = profiles[index].isStepped ? 1 : 0;
  doc["tw"] = profiles[index].isTargetWeight ? 1 : 0;
  doc["sf"] = profiles[index].isSourceFlow ? 1 : 0;
  doc["nxt"] = profiles[index].nextProfileId;

  JsonArray steps = doc["s"].to<JsonArray>();
  for (int i = 0; i < profiles[index].numSteps; i++)
  {
    JsonArray step = steps.add<JsonArray>();
    step.add(profiles[index].steps[i].target);
    step.add(profiles[index].steps[i].control);
  }

  char jsonBuffer[1024];
  serializeJson(doc, jsonBuffer, sizeof(jsonBuffer));

  publishData(mqtt_topic_import_profile, jsonBuffer, true);
}

void saveCurrentProfileIndex()
{
  char buf[10];
  itoa(currentProfileIndex, buf, 10);
  publishData(mqtt_topic_active_profile_id, buf, true);
}

void updateFullProfileUI()
{
  updateProfilingDisplay();
  t_profile.text(currentProfile->name);
  sel_mode.value(currentProfile->isStepped ? 1 : 0);
  strncpy(profilingName, currentProfile->name, sizeof(profilingName) - 1);
  isProfilingStepped = currentProfile->isStepped;

  if (strcmp(profilingMode, "profile") == 0)
  {
    btn_TargetTime.value(currentProfile->isTargetWeight ? 0 : 1);
    btn_TargetWeight.value(currentProfile->isTargetWeight ? 1 : 0);
    btn_SourcePressure.value(currentProfile->isSourceFlow ? 0 : 1);
    btn_SourceFlow.value(currentProfile->isSourceFlow ? 1 : 0);
  }
}

bool isSlotFree(int index)
{
  return (profiles[index].numSteps == 0);
}

void importProfileJson(const char *json)
{
  JsonDocument doc;
  DeserializationError error = deserializeJson(doc, json);

  if (error)
  {
    Serial.print("Profile JSON parsing failed: ");
    Serial.println(error.c_str());
    return;
  }

  int id = doc["id"] | -1;

  if (id < 0 || id >= MAX_PROFILES)
  {
    Serial.printf("Error: Received invalid profile ID: %d\n", id);
    return;
  }

  Serial.printf("Importing data into Profile Slot %d...\n", id);

  strlcpy(profiles[id].name, doc["n"] | "Unnamed", sizeof(profiles[id].name));
  profiles[id].isStepped = (doc["m"] == 1);
  profiles[id].isTargetWeight = (doc["tw"] == 1);
  profiles[id].isSourceFlow = (doc["sf"] == 1);
  profiles[id].nextProfileId = doc["nxt"] | -1;

  profiles[id].numSteps = 0;

  JsonArray steps = doc["s"];
  for (JsonVariant step : steps)
  {
    if (profiles[id].numSteps >= 128)
      break;

    if (step.is<JsonArray>())
    {
      profiles[id].steps[profiles[id].numSteps].target = step[0].as<float>();
      profiles[id].steps[profiles[id].numSteps].control = step[1].as<float>();
    }
    else if (step.is<JsonObject>())
    {
      profiles[id].steps[profiles[id].numSteps].target = step["t"] | 0.0f;
      profiles[id].steps[profiles[id].numSteps].control = step["c"] | 1.0f;
    }
    profiles[id].numSteps++;
  }

  if (id == currentProfileIndex)
  {
    Serial.println("Current active profile updated via network. Refreshing UI.");
    currentProfile = &profiles[id];
    updateFullProfileUI();
  }
}

void updateProfilingDisplay()
{
  char outputBuffer[1024] = "";
  char floatBuffer[20];

  for (int i = 0; i < currentProfile->numSteps; i++)
  {
    if (currentProfile->steps[i].target < 0)
      currentProfile->steps[i].target = 0;
    if (currentProfile->steps[i].target > 999.9)
      currentProfile->steps[i].target = 999.9;

    if (currentProfile->steps[i].target < 9.99)
    {
      dtostrf(currentProfile->steps[i].target, 7, 1, floatBuffer);
    }
    else if (currentProfile->steps[i].target < 99.99)
    {
      dtostrf(currentProfile->steps[i].target, 6, 1, floatBuffer);
    }
    else
    {
      dtostrf(currentProfile->steps[i].target, 5, 1, floatBuffer);
    }
    strcat(outputBuffer, floatBuffer);
    strcat(outputBuffer, "           ");

    if (currentProfile->steps[i].control < 0)
      currentProfile->steps[i].control = 0;
    if (currentProfile->steps[i].control > 999.9)
      currentProfile->steps[i].control = 999.9;

    if (currentProfile->steps[i].control < 9.99)
    {
      dtostrf(currentProfile->steps[i].control, 7, 1, floatBuffer);
    }
    else if (currentProfile->steps[i].control < 99.99)
    {
      dtostrf(currentProfile->steps[i].control, 6, 1, floatBuffer);
    }
    else
    {
      dtostrf(currentProfile->steps[i].control, 5, 1, floatBuffer);
    }
    strcat(outputBuffer, floatBuffer);

    if (i < currentProfile->numSteps - 1)
    {
      strcat(outputBuffer, "\r\n");
    }
  }

  strncpy(valueString, outputBuffer, sizeof(valueString) - 1);
  valueString[sizeof(valueString) - 1] = '\0';
  slt_Values.text(valueString);
}

void buttonCallback(unsigned long duration)
{
  buttonPressed = true;
}

void handleButton()
{
  if (!buttonPressed)
  {
    return;
  }
  buttonPressed = false;
  bool pageChanged = lastPageForSelection != currentPage;
  if (pageChanged)
  {
    currentSelectionIndex = 0;
  }
  switch (currentPage)
  {
    // case 1:
    //   currentSelectionIndex = 0;
    //   if (currentSelectionIndex >= NUM_PAGE1_COMPONENTS) {
    //     currentSelectionIndex = 0;
    //   }

    //   for (int i = 0; i < NUM_PAGE1_COMPONENTS; i++) {
    //     if (i == currentSelectionIndex) {
    //       page1_components[i][0]->attribute("font", 2);
    //     } else {
    //       page1_components[i][0]->attribute("font", 6);
    //     }
    //   }
    //   lastPageForSelection = currentPage;
    //   currentSelectionIndex++;
    //   isItemSelected = true;
    //   break;
  case 2:
  {
    if (strcmp(profilingMode, "manual") == 0)
    {
      break;
    }

    const int steps =
        currentProfile != nullptr ? currentProfile->numSteps : 0;

    va_stepCountPage2.value(steps);

    nextion.command("click trigger,0");

    int selection = -1;

    for (uint8_t attempt = 0; attempt < 3; ++attempt)
    {
      delay(50);
      selection = var_sel.value();

      const bool validCell =
          selection >= 0 && selection < steps * 2;

      const bool validFlat =
          strcmp(profilingMode, "flat") == 0 && selection == 0;

      if (selection == 1024 || validCell || validFlat)
      {
        break;
      }
    }

    if (selection < 0 ||
        (selection != 1024 &&
         !(strcmp(profilingMode, "flat") == 0 && selection == 0) &&
         selection >= steps * 2))
    {
      selectedItemPage2 = 1025;
      rowPage2 = 0;
      columnPage2 = 2;
      Serial.println("Could not read a valid Nextion selection.");
      break;
    }

    selectedItemPage2 = static_cast<uint16_t>(selection);

    if (selection == 1024)
    {
      rowPage2 = 0;
      columnPage2 = 2;
    }
    else
    {
      rowPage2 = static_cast<uint8_t>(selection / 2);
      columnPage2 = static_cast<uint8_t>(selection % 2);
    }

    break;
  }
  case 3:
  {
    if (calibrationStep == 2)
    {
      isItemSelected = true;
      nextion.command("click trigger,0");
      int screenVal = x_referenceWeight.value();
      if (screenVal != -1)
      {
        referenceWeight = (float)screenVal / 10.0f;
      }
    }
    else
    {
      isItemSelected = false;
    }
  }
  break;
  default:
    isItemSelected = false;
    break;
  }
}

// --- Nextion Event Callbacks ---
void brewTempSliderRelease()
{
  delay(100);
  int value = slider_brewTemp.value();
  float valueF = (float)value / 10.;
  page1_cachedValues[0] = value;
  char numBuffer[10];
  dtostrf(valueF, 4, 3, numBuffer);

  char payloadBuffer[32];
  sprintf(payloadBuffer, "tempsetbrew=%s", numBuffer);

  Serial.print("Publishing payload: ");
  Serial.println(payloadBuffer);
  publishData("tempsetbrew", numBuffer, true);
}

void brewModeButtonRelease()
{
  delay(100);
  int value = btn_brewModeCoffee.value();
  char payloadBuffer[32];

  if (value == 0)
  {
    sprintf(payloadBuffer, "steam");
  }
  else
  {
    sprintf(payloadBuffer, "coffee");
  }

  Serial.print("Publishing payload: ");
  Serial.println(payloadBuffer);
  publishData("brewmode", payloadBuffer, true);
}

void steamBoostButtonRelease()
{
  delay(100);
  int value = btn_steamBoost.value();
  char payloadBuffer[32];
  if (value == 1)
  {
    sprintf(payloadBuffer, "true");
  }
  else
  {
    sprintf(payloadBuffer, "false");
  }

  Serial.print("Publishing payload: ");
  Serial.println(payloadBuffer);
  publishData("enablesteamboost", payloadBuffer, true);
}

void profilingModeManualButtonRelease()
{
  char payloadBuffer[32];
  cleanCurrentPage();
  strlcpy(profilingMode, "manual", sizeof(profilingMode));
  sprintf(payloadBuffer, "manual");
  Serial.print("Publishing payload: ");
  Serial.println(payloadBuffer);
  publishData("profiling_mode", payloadBuffer, true);
  stopProfilePortal();
}

void profilingModeFlatButtonRelease()
{
  delay(100);
  const char *pFlatString = slt_flat.text();
  delay(100);
  if (strcmp(pFlatString, "Error") != 0)
  {
    flatValue = atof(pFlatString);
  }
  char payloadBuffer[32];
  cleanCurrentPage();
  strlcpy(profilingMode, "flat", sizeof(profilingMode));
  sprintf(payloadBuffer, "flat");

  btn_TargetTime.value((strcmp(profilingTarget, "time") == 0) ? 1 : 0);
  btn_TargetWeight.value((strcmp(profilingTarget, "time") == 0) ? 0 : 1);
  btn_SourcePressure.value((strcmp(profilingSource, "pressure") == 0) ? 1 : 0);
  btn_SourceFlow.value((strcmp(profilingSource, "pressure") == 0) ? 0 : 1);

  Serial.print("Publishing payload: ");
  Serial.println(payloadBuffer);
  publishData("profiling_mode", payloadBuffer, true);
  stopProfilePortal();
}

void profilingModeProfilingButtonRelease()
{
  delay(100);
  // The displayed list is a view of currentProfile, not profile storage.
  // In particular, do not replace the profile with a serial text readback.
  char payloadBuffer[32];
  cleanCurrentPage();
  strlcpy(profilingMode, "profile", sizeof(profilingMode));
  sprintf(payloadBuffer, "profile");
  Serial.print("Publishing payload: ");
  Serial.println(payloadBuffer);
  publishData("profiling_mode", payloadBuffer, true);
  pendingSettingIndex = SETTING_ID_PROFILING_VALUE;
  startProfilePortal();
}

void profilingSourceButtonRelease()
{
  delay(100);
  char payloadBuffer[32];
  bool isPressure = (btn_SourcePressure.value() == 1);

  if (strcmp(profilingMode, "profile") == 0)
  {
    currentProfile->isSourceFlow = !isPressure;
    currentProfileDirty = true;
    pendingSettingIndex = SETTING_ID_PROFILING_VALUE;
    publishSetting();
  }
  else
  {
    if (isPressure)
    {
      sprintf(payloadBuffer, "pressure");
      strlcpy(profilingSource, "pressure", sizeof(profilingSource));
    }
    else
    {
      sprintf(payloadBuffer, "flow");
      strlcpy(profilingSource, "flow", sizeof(profilingSource));
    }
    Serial.print("Publishing payload: ");
    Serial.println(payloadBuffer);
    publishData("profiling_source", payloadBuffer, true);
  }
}

void systemSettingsButtonRelease()
{
  Serial.println("System Settings Button Pressed.");
  if (calibrationStep != 0 || cleaningCycleActive)
  {
    return;
  }

  if (WiFi.status() == WL_CONNECTED)
  {
    Serial.println("WiFi Connected. Starting MQTT Config Portal for Main Controller.");

    char msgBuffer[150];
    IPAddress ip = WiFi.localIP();

    snprintf(msgBuffer, sizeof(msgBuffer),
             "Espresso Controller MQTT Config:\r\nhttp://%d.%d.%d.%d\nor\r\nhttp://%s.local",
             ip[0], ip[1], ip[2], ip[3],
             OTA_HOSTNAME);

    t_systemMessage.text(msgBuffer);
    startConfigurationPortal();
  }
  else
  {
    Serial.println("WiFi Not Connected. Cannot start MQTT portal.");
    t_systemMessage.text("Error:\r\nWiFi not connected");
    systemMessageClearTime = millis() + 5000;
  }
}

void cleaningCycleButtonRelease()
{
  Serial.println("Cleaning Cycle button pressed.");

  if (portalRunning || calibrationStep != 0)
  {
    return;
  }

  if (!isPaired)
  {
    t_systemMessage.text("Error:\r\nNot connected to\r\nmain controller");
    systemMessageClearTime = millis() + 5000;
    return;
  }

  if (cleaningCycleActive)
  {
    return;
  }

  t_systemMessage.text("Cleaning cycle requested...");
  cleaningCycleCount = 0;
  systemMessageClearTime = 0;
  cleaningRequestTime = millis();

  Serial.println("Sending cleaning=start command");
  publishData("start_cleaning", "true", true);
}

void profilingTextRelease()
{
  // Touch changes selection only. Profile values already live on the ESP32.
  if (currentProfile == nullptr)
    return;
  for (uint8_t attempt = 0; attempt < 3; ++attempt)
  {
    delay(50);
    const int selection = var_sel.value();
    if (selection >= 0 && selection < currentProfile->numSteps * 2)
    {
      selectedItemPage2 = static_cast<uint16_t>(selection);
      rowPage2 = static_cast<uint8_t>(selection / 2);
      columnPage2 = static_cast<uint8_t>(selection % 2);
      return;
    }
  }
  selectedItemPage2 = 1025;
  rowPage2 = 0;
  columnPage2 = 2;
}

void profilingFlatRelease()
{
  delay(50);
  const char *xValString = slt_flat.attributeText("txt");
  delay(100);
  var_row.value(0);
  var_col.value(0);
  var_sel.value(0);
  selectedItemPage2 = 0;
  rowPage2 = 0;
  columnPage2 = 0;
  flatValue = atof(xValString);
}

void profileNameRelease()
{
  delay(100);
  var_col.value(2);
  var_sel.value(1024);
  selectedItemPage2 = 1024;
  columnPage2 = 2;
  strncpy(currentProfile->name, profilingName, sizeof(currentProfile->name) - 1);
  const char *pProfilingName = t_profile.text();
  if (strcmp(pProfilingName, "Error") != 0)
  {
    strncpy(profilingName, pProfilingName, sizeof(profilingName) - 1);
    profilingName[sizeof(profilingName) - 1] = '\0';
    strncpy(currentProfile->name, profilingName, sizeof(currentProfile->name) - 1);
    currentProfileDirty = true;
  }
}

void profileSteppedRelease()
{
  delay(100);
  int val = sel_mode.value();
  bool oldProfilingIsStepped = isProfilingStepped;
  if (val != -1)
  {
    isProfilingStepped = (val == 1);
  }
  currentProfile->isStepped = isProfilingStepped;
  if (oldProfilingIsStepped != isProfilingStepped)
  {
    currentProfileDirty = true;
    pendingSettingIndex = SETTING_ID_PROFILING_VALUE;
    publishSetting();
  }
}

void buttonTareRelease()
{
  delay(100);
  publishData("tare_scale", "true", true);
}

void calibrateScaleButtonRelease()
{
  Serial.println("Calibrate Scale button pressed.");
  if (portalRunning || cleaningCycleActive)
  {
    return;
  }
  if (!isPaired)
  {
    t_systemMessage.text("Error:\r\nNot connected to\r\nmain controller");
    systemMessageClearTime = millis() + 5000;
    return;
  }

  systemMessageClearTime = 0;
  char cmdBuffer[10];

  if (calibrationStep == 0)
  {
    Serial.println("Sending calibratescale command");
    publishData("calibratescale", "", true);

    t_systemMessage.text("Calibration requested...");
    calibrationRequestTime = millis();

    nextion.command(
        "vis refWeight,0\xFF\xFF\xFF"
        "vis refWeightUnit,0");
  }
  else if (calibrationStep == 1)
  {
    Serial.println("Sending calibration_step=0.0 (for tare).");
    publishData("calibration_step", "0.0", true);
    t_systemMessage.text("Taring scale...\r\nPlease wait...");
    calibrationStep = 10;
  }
  else if (calibrationStep == 2)
  {
    float realWeight = referenceWeight;
    if (realWeight <= 0)
    {
      t_systemMessage.text("Error: Set reference weight\r\nusing encoder first (e.g., 100)");
      systemMessageClearTime = millis() + 5000;
      return;
    }

    char weightBuffer[10];
    snprintf(weightBuffer, sizeof(weightBuffer), "%.1f", realWeight);

    nextion.command(
        "vis refWeight,0\xFF\xFF\xFF"
        "vis refWeightUnit,0");

    Serial.printf("Sending calibration_step=%s (for weight)\n", weightBuffer);
    publishData("calibration_step", weightBuffer, true);

    t_systemMessage.text("Weighing... Finishing calibration");
    calibrationStep = 20;
  }
}

void profilingTargetButtonRelease()
{
  delay(100);
  char payloadBuffer[32];
  bool isTime = (btn_TargetTime.value() == 1);

  if (strcmp(profilingMode, "profile") == 0)
  {
    currentProfile->isTargetWeight = !isTime;
    currentProfileDirty = true;
    pendingSettingIndex = SETTING_ID_PROFILING_VALUE;
    publishSetting();
  }
  else
  {
    if (isTime)
    {
      sprintf(payloadBuffer, "time");
      strlcpy(profilingTarget, "time", sizeof(profilingTarget));
    }
    else
    {
      sprintf(payloadBuffer, "weight");
      strlcpy(profilingTarget, "weight", sizeof(profilingTarget));
    }
    Serial.print("Publishing payload: ");
    Serial.println(payloadBuffer);
    publishData("profiling_target", payloadBuffer, true);
  }
}

void profilingEntryFieldReleased(uint8_t id)
{
  isItemSelected = true;
  currentSelectionIndex = id + 1;
  lastPageForSelection = currentPage;
}

// --- Machine Logic & Simulation ---
void simulateShot()
{
  static bool simulationActive = false;
  static unsigned long simulationStartTime = 0;
  static bool pumpCutoffReached = false;

  // --- TIMING CONFIGURATION ---
  const float pumpDurationS = 34.5;
  const float flowStartS = 4.0;  // First drips
  const float rampStartS = 14.0; // Start of the high-flow "Mountain"

  // --- TARGETS ---
  const float targetYield = 40.0;
  const float finalDripYield = 44.5;

  // Pressure Profile Targets
  const float maxPressure = 9.0; // Peak pressure during the "Shelf"
  const float endPressure = 7.5; // Target pressure at 34.5s (User request: 7-8 bar)

  // Flow Configuration
  const float shelfFlowRate = 0.6;

  // --- DYNAMIC FLOW CALCULATION (Same as before) ---
  const float durationShelf = rampStartS - flowStartS;
  const float durationRamp = pumpDurationS - rampStartS;
  const float weightAccumulatedOnShelf = durationShelf * shelfFlowRate;
  const float weightNeededInRamp = targetYield - weightAccumulatedOnShelf;
  const float peakFlowRate = (2.0f * weightNeededInRamp / durationRamp) - shelfFlowRate;

  unsigned long currentTime = millis();

  // Start Logic
  if (!simulationActive && (pumpIsOn || shotTime > 0))
  {
    simulationActive = true;
    simulationStartTime = currentTime;
    pumpCutoffReached = false;
    weight = 0.0f;
    flowRate = 0.0f;
    pressure = 0.0f;

    strlcpy(machineState, "BREWING", sizeof(machineState));
    strlcpy(profilingMode, "profile", sizeof(profilingMode));
  }

  if (simulationActive)
  {
    float t = (currentTime - simulationStartTime) / 1000.0f;

    // ============================================================
    // 1. PRESSURE (Physics-Based Decay)
    // ============================================================
    if (t <= pumpDurationS)
    {
      pumpIsOn = true;
      float baseP = 0.0f;

      if (t < 2.0)
      {
        // Phase 0: Chaotic fill
        baseP = t + (random(-20, 20) / 100.0f);
      }
      else if (t < 5.0)
      {
        // Phase 1: Ramp to Max
        baseP = mapf(t, 2.0, 5.0, 2.0, maxPressure);
      }
      else if (t < rampStartS)
      {
        // Phase 2: The "Shelf" -> High resistance, maintain Max Pressure
        baseP = maxPressure;
      }
      else
      {
        // Phase 3: The "Mountain" -> Resistance drops, Pressure decays
        // Linearly interpolate from 9.0 down to 7.5 over the ramp duration
        baseP = mapf(t, rampStartS, pumpDurationS, maxPressure, endPressure);
      }

      // Add vibratory pump noise
      pressure = baseP + (random(-15, 15) / 100.0f);
      pressure = max(0.0f, pressure);
    }
    else
    {
      // Pump Cutoff
      if (!pumpCutoffReached)
      {
        pumpIsOn = false;
        pumpCutoffReached = true;
      }
      pressure = max(0.0f, pressure * 0.85f); // Solenoid release
    }

    // ============================================================
    // 2. FLOW PROFILE ("Mara X" Shape)
    // ============================================================
    float intendedFlow = 0.0f;

    if (t < flowStartS)
    {
      intendedFlow = 0.0f;
    }
    else if (t < rampStartS)
    {
      // The "Shelf"
      intendedFlow = shelfFlowRate + (random(-5, 6) / 100.0f);
    }
    else if (t <= pumpDurationS)
    {
      // The "Mountain"
      float progress = (t - rampStartS) / durationRamp;
      float currentRampFlow = shelfFlowRate + (progress * (peakFlowRate - shelfFlowRate));

      // Stair-step effect
      int steps = (int)(currentRampFlow * 10);
      intendedFlow = (float)steps / 10.0f;
      intendedFlow += (random(-5, 6) / 200.0f);
    }
    else
    {
      // Post-Pump Decay
      float dripTime = t - pumpDurationS;
      if (dripTime < 3.0)
      {
        intendedFlow = peakFlowRate * (1.0 - (dripTime / 3.0));
      }
      else
      {
        intendedFlow = 0.0f;
        simulationActive = false;
      }
    }

    flowRate = max(0.0f, intendedFlow);

    // ============================================================
    // 3. WEIGHT INTEGRATION
    // ============================================================
    static unsigned long lastLoopTime = 0;
    float dt = (currentTime - lastLoopTime) / 1000.0f;
    if (dt > 0.1 || dt < 0)
      dt = 0.05;
    lastLoopTime = currentTime;

    weight += flowRate * dt;

    if (t > pumpDurationS && weight > finalDripYield)
      weight = finalDripYield;
  }
}

int getShotTime(bool pumpStatus)
{
  static unsigned long pumpStartTime = 0;
  static int completedShotTime = 0;
  static unsigned long leverLoweredTime = 0;

  unsigned long currentTime = millis();
  if (pumpStatus && brewLeverLifted)
  {
    leverLoweredTime = 0;
    chartStopTime = 0;
    if (pumpStartTime == 0)
    {
      pumpStartTime = currentTime;
      shotStartTimeMillis = currentTime;
      completedShotTime = 0;
    }
    unsigned long duration = currentTime - pumpStartTime;
    return (duration > SHOT_START_THRESHOLD_S * 1000) ? duration / 1000 : 0;
  }
  else
  {
    if (pumpStartTime != 0)
    {
      unsigned long duration = currentTime - pumpStartTime;
      completedShotTime = (duration > SHOT_START_THRESHOLD_S * 1000) ? duration / 1000 : 0;
      pumpStartTime = 0;
      if (completedShotTime > 0)
      {
        leverLoweredTime = currentTime;
        chartStopTime = millis() + CHART_RETENTION_TIME_MS;
      }
    }
    if (leverLoweredTime != 0 && (currentTime - leverLoweredTime > SHOT_RETENTION_TIME_MS))
    {
      completedShotTime = 0;
      leverLoweredTime = 0;
    }
    return completedShotTime;
  }
}

// --- PROFILE WEB SERVER FUNCTIONS ---

void handleProfileWebIndex()
{
  Serial.println("DEBUG: Serving HTML Index...");
  size_t html_size = profile_editor_end - profile_editor_start;
  server.sendHeader("Cache-Control", "no-cache, no-store, must-revalidate");
  server.sendHeader("Pragma", "no-cache");
  server.sendHeader("Expires", "-1");
  server.setContentLength(html_size);
  server.send(200, "text/html", "");
  server.sendContent((const char *)profile_editor_start, html_size);
  server.client().stop();
}

void handleApiGetProfiles()
{
  server.sendHeader("Cache-Control", "no-cache, no-store, must-revalidate");
  server.sendHeader("Pragma", "no-cache");
  server.sendHeader("Expires", "-1");
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);

  server.send(200, "application/json", "{\"active\":");
  char numBuffer[16];
  snprintf(numBuffer, sizeof(numBuffer), "%d", currentProfileIndex);
  server.sendContent(numBuffer);
  server.sendContent(",\"profiles\":[");

  JsonDocument doc;
  char jsonOutputBuffer[512];

  for (int i = 0; i < MAX_PROFILES; i++)
  {
    doc.clear();

    doc["id"] = i;
    doc["n"] = profiles[i].name;
    doc["m"] = profiles[i].isStepped ? 1 : 0;
    doc["tw"] = profiles[i].isTargetWeight ? 1 : 0;
    doc["sf"] = profiles[i].isSourceFlow ? 1 : 0;
    doc["nxt"] = profiles[i].nextProfileId;

    JsonArray steps = doc["s"].to<JsonArray>();
    for (int j = 0; j < profiles[i].numSteps; j++)
    {
      JsonArray step = steps.add<JsonArray>();
      step.add(profiles[i].steps[j].target);
      step.add(profiles[i].steps[j].control);
    }

    serializeJson(doc, jsonOutputBuffer, sizeof(jsonOutputBuffer));

    server.sendContent(jsonOutputBuffer);

    if (i < MAX_PROFILES - 1)
    {
      server.sendContent(",");
    }
  }

  server.sendContent("]}");
  server.client().stop();
}

void handleApiSaveProfile()
{
  if (!server.hasArg("plain"))
  {
    server.send(400, F("text/plain"), F("Body missing"));
    return;
  }

  JsonDocument doc;
  DeserializationError error = deserializeJson(doc, server.arg(F("plain")));

  if (error)
  {
    server.send(400, "text/plain", "Invalid JSON");
    return;
  }

  int id = doc["id"] | -1;
  if (id < 0 || id >= MAX_PROFILES)
  {
    server.send(400, "text/plain", "Invalid Profile ID");
    return;
  }

  strlcpy(profiles[id].name, doc["n"] | "Unnamed", sizeof(profiles[id].name));
  profiles[id].isStepped = (doc["m"] == 1);
  profiles[id].isTargetWeight = (doc["tw"] == 1);
  profiles[id].isSourceFlow = (doc["sf"] == 1);
  profiles[id].nextProfileId = doc["nxt"] | -1;

  JsonArray steps = doc["s"];
  profiles[id].numSteps = 0;
  for (JsonVariant s : steps)
  {
    if (profiles[id].numSteps >= 128)
      break;
    if (s.is<JsonArray>())
    {
      profiles[id].steps[profiles[id].numSteps].target = s[0].as<float>();
      profiles[id].steps[profiles[id].numSteps].control = s[1].as<float>();
    }
    else if (s.is<JsonObject>())
    {
      profiles[id].steps[profiles[id].numSteps].target = s["t"] | 0.0f;
      profiles[id].steps[profiles[id].numSteps].control = s["c"] | 1.0f;
    }
    profiles[id].numSteps++;
  }

  saveProfile(id);

  if (id == currentProfileIndex)
  {
    currentProfile = &profiles[id];
    updateFullProfileUI();
  }

  server.send(200, "application/json", "{\"success\":true}");
}

void handleApiDeleteProfile()
{
  if (!server.hasArg("index"))
  {
    server.send(400, "text/plain", "Index missing");
    return;
  }
  int index = server.arg("index").toInt();
  deleteProfile(index);
  server.send(200, "application/json", "{\"success\":true}");
}

void handleApiSetActiveProfile()
{
  if (!server.hasArg("index"))
  {
    server.send(400, "text/plain", "Index missing");
    return;
  }
  int index = server.arg("index").toInt();
  if (index >= 0 && index < MAX_PROFILES && profiles[index].numSteps > 0)
  {
    currentProfileIndex = index;
    saveCurrentProfileIndex();
    currentProfile = &profiles[index];
    updateFullProfileUI();
    server.send(200, "application/json", "{\"success\":true}");
  }
  else
  {
    server.send(400, "text/plain", "Invalid profile index");
  }
}

void startProfilePortal()
{
  if (OFFLINE_MODE || profileWebserverRunning)
    return;
  if (portalRunning)
  {
    portalRunning = false;
  }

  Serial.println("Starting Profile Web Server...");
  profileWebserverRunning = true;

  server.begin();
  Serial.println("☕ Profile Editor Web Server Started!");
}

void stopProfilePortal()
{
  if (!profileWebserverRunning)
    return;
  Serial.println("Stopping Profile Web Server...");
  server.stop();
  profileWebserverRunning = false;
}

// --- Utility Functions ---

float mapf(float x, float in_min, float in_max, float out_min, float out_max)
{
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}