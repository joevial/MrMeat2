#include <TJpg_Decoder.h>
#include <LovyanGFX.hpp>
#include <ArduinoOTA.h>
#include <SPI.h>
#include <OneWire.h>
#include <DallasTemperature.h>
//#include <NonBlockingDallas.h>                  //Include the NonBlockingDallas library
#include <Adafruit_ADS1X15.h>
#include <SteinhartHart.h>
#include <Preferences.h>

#include <LittleFS.h>

//#include "JohnnyCash.h"  
#include <WiFiManager.h> 
#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <nvs_flash.h>

#include "MiriamMonoCLM-Bold-34.h"
#include "Calibri-96.h"

#include <ArduinoJson.h>
//#include "Adafruit_MAX1704X.h"
#include <FastLED.h>
#include <CircularBuffer.h>
#include "u8g2_font_6x13_tf.h"

#include "AudioFileSourceLittleFS.h"
#include "AudioFileSourceID3.h"
#include "AudioGeneratorMP3.h"
#include "AudioOutputI2S.h"
Preferences preferences;
AudioGeneratorMP3 *mp3;
AudioFileSourceLittleFS *file;
AudioOutputI2S *out;
AudioFileSourceID3 *id3;
static const lgfx::U8g2font tinyfont(u8g2_font_6x13_tf);
WiFiManager wm;
#define PWRLED_PIN 1
#define RGB_PIN 2    

#define ONE_WIRE_BUS 4   

#define BCLK 5
#define LRCLK 6
#define DOUT 7

#define TFT_SCLK 8
#define TFT_MOSI 9
#define TFT_DC 10
#define TFT_RST 11

#define button1 12      
#define button2 13  

#define MUTE_PIN 14 

#define SCL_PIN 15
#define SDA_PIN 16

#define TFTBKL_PIN 35

// Add this near the top of the file with other constants
#define BATTERY_BAR_WIDTH 50  // Width of battery bar in pixels
#define HISTORY_SIZE 240  // Store 240 readings (1 hour at 15s intervals)
#define NUM_LEDS 1
#define is2connectedthreshold 26000  //raw thresho    audio.setPinout(I2S_BCLK, I2S_LRC, I2S_DOUT);

#define ETA_INTERVAL 15 //update ETA every 15 seconds
void waitForButtonsReleased();
float estimateBatteryTime(float voltage);
int32_t ADSToOhms(int16_t ADSreading, float voltageBus); 
String getSensorReadings();
void initLittleFS();
uint8_t findDevices(int pin);
double mapf(float x, float in_min, float in_max, float out_min, float out_max);
void initializeCmap();
void drawWiFiSignalStrength(int32_t x, int32_t y, int32_t radius);
void drawTemps();
void drawCalib();
void drawSettings();
void drawInfo();
void doADC();
void forceADC();
void savePrefs();
void doSound();
void checkAudio();
bool isAudioPlaying = false;
TaskHandle_t audioTaskHandle = NULL;
bool connectedMode = false;
bool connected = false;
float vBus;
bool connectToWiFi();

bool connectToWiFi() {
  preferences.begin("my-app", true);
  String savedSSID = preferences.getString("ssid", "");
  String savedPassword = preferences.getString("password", "");
  preferences.end();
  WiFi.mode(WIFI_STA);
  if (savedSSID.isEmpty()) {
    Serial.println("No saved Wi-Fi credentials found.");
    return false;
  }

  Serial.printf("Connecting to saved Wi-Fi: %s\n", savedSSID.c_str());
  if (savedPassword.isEmpty()) {
    WiFi.begin(savedSSID.c_str());
  } else {
    WiFi.begin(savedSSID.c_str(), savedPassword.c_str());
  }
  WiFi.setTxPower(WIFI_POWER_8_5dBm); //low power for better connectivity
  return true;
}

// Audio task function
void audioTask(void* parameter) {
  while(true) {
    if (mp3->isRunning()) {
      if (!mp3->loop()) {
        mp3->stop();
      }
    } else {isAudioPlaying = false;} 
    vTaskDelay(1); // Yield briefly
  } 
}

void MDCallback(void *cbData, const char *type, bool isUnicode, const char *string);

void MDCallback(void *cbData, const char *type, bool isUnicode, const char *string) {
  (void)cbData;
  Serial.printf("ID3 callback for: %s = '", type);

  if (isUnicode) {
    string += 2;
  }

  while (*string) {
    char a = *(string++);
    if (isUnicode) {
      string++;
    }
    Serial.printf("%c", a);
  }
  Serial.printf("'\n");
  Serial.flush();
}

static inline uint32_t rgb565_to_rgb888(uint16_t c);

struct Reading {
    float temp1;
    float temp2;
    float setTemp;
    int eta;
    unsigned long timestamp;
};

CircularBuffer<Reading, HISTORY_SIZE> history;

//Adafruit_MAX17048 maxlipo;

//#define MYFONT32 &Roboto_Condensed_32
char prefix;
//Settings:
char auth[] = "DU_j5IxaBQ3Dp-joTLtsB0DM70UZaEDd";
  static bool prevBtn1 = false;
    static bool prevBtn2 = false;
    static unsigned long lastRepeat1 = 0;
    static unsigned long lastRepeat2 = 0;
    const unsigned long repeatInterval = 100; // ms
CRGB leds[NUM_LEDS];
bool speakeron = false;
bool tempAbove = false;
bool infoMode = false;
void waitForButtonsReleased() {
  while (!digitalRead(button1) || !digitalRead(button2)) {
    delay(10); // debounce delay
  }
}

bool flashOn = false;
const size_t bufsize = 256;
 uint8_t buf[bufsize];
File audioFile;


void playWavFromFS(const char* filename) {
    if (isAudioPlaying) {
        Serial.println("Already playing audio");
        return;
    }
    
    if (!LittleFS.exists(filename)) {
        Serial.printf("Error: File %s does not exist\n", filename);
        return;
    }

    Serial.printf("Starting playback of %s\n", filename);
    digitalWrite(MUTE_PIN, HIGH); // Unmute speaker
    file = new AudioFileSourceLittleFS(filename);
    id3 = new AudioFileSourceID3(file);
    id3->RegisterMetadataCB(MDCallback, (void*)"ID3TAG");

    mp3->begin(id3, out);

    Serial.println("Playback started successfully");
    isAudioPlaying = true;
}





float estimateBatteryTime(float voltage) {

const int numPoints = 20;
static const float voltages[numPoints] = {
  4.018, 4.014, 3.9366, 3.8871, 3.8464, 3.7935, 3.7291, 3.6661, 3.6133,
  3.5758, 3.5382, 3.4916, 3.4286, 3.3474, 3.216, 3.146, 3.028, 2.758,
  2.69, 2.604
};
static const float times[numPoints] = {
  835, 834, 782, 722, 662, 602, 542, 482, 422,
  362, 302, 242, 182, 122, 32, 22, 12, 2,
  1, 0
};


  if (voltage >= voltages[0]) return times[0];
  if (voltage <= voltages[numPoints - 1]) return 0;

  for (int i = 0; i < numPoints - 1; i++) {
    if (voltage <= voltages[i] && voltage > voltages[i + 1]) {
      float v1 = voltages[i];
      float v2 = voltages[i + 1];
      float t1 = times[i];
      float t2 = times[i + 1];
      return t1 + (voltage - v1) * (t2 - t1) / (v2 - v1);
    }
  }

  return 0; // fallback
}

static inline uint32_t rgb565_to_rgb888(uint16_t c)
{
  uint8_t r5 = (c >> 11) & 0x1F;
  uint8_t g6 = (c >> 5) & 0x3F;
  uint8_t b5 = c & 0x1F;
  // expand to 8 bits with decent accuracy
  uint8_t r8 = (r5 * 527 + 23) >> 6;
  uint8_t g8 = (g6 * 259 + 33) >> 6;
  uint8_t b8 = (b5 * 527 + 23) >> 6;
  return (uint32_t)r8 << 16 | (uint32_t)g8 << 8 | b8;
}

bool playSound = false;
bool isPlaying = false;

  
uint16_t cmap[24];
const char* cmapNames[24];
unsigned long tempAlarmStart = 0;
bool tempAlarmActive = false;

void initializeCmap() {
    cmap[0] =  TFT_BLACK;
    cmapNames[0] = "BLACK";
    cmap[1] =  TFT_NAVY;
    cmapNames[1] = "NAVY";
    cmap[2] =  TFT_DARKGREEN;
    cmapNames[2] = "DARKGREEN";
    cmap[3] =  TFT_DARKCYAN;
    cmapNames[3] = "DARKCYAN";
    cmap[4] =  TFT_MAROON;
    cmapNames[4] = "MAROON";
    cmap[5] =  TFT_PURPLE;
    cmapNames[5] = "PURPLE";
    cmap[6] =  TFT_OLIVE;
    cmapNames[6] = "OLIVE";
    cmap[7] =  TFT_LIGHTGREY;
    cmapNames[7] = "LIGHTGREY";
    cmap[8] =  TFT_DARKGREY;
    cmapNames[8] = "DARKGREY";
    cmap[9] =  TFT_BLUE;
    cmapNames[9] = "BLUE";
    cmap[10] =  TFT_GREEN;
    cmapNames[10] = "GREEN";
    cmap[11] =  TFT_CYAN;
    cmapNames[11] = "CYAN";
    cmap[12] =  TFT_RED;
    cmapNames[12] = "RED";
    cmap[13] =  TFT_MAGENTA;
    cmapNames[13] = "MAGENTA";
    cmap[14] =  TFT_YELLOW;
    cmapNames[14] = "YELLOW";
    cmap[15] =  TFT_WHITE;
    cmapNames[15] = "WHITE";
    cmap[16] =  TFT_ORANGE;
    cmapNames[16] = "ORANGE";
    cmap[17] =  TFT_GREENYELLOW;
    cmapNames[17] = "GREENYELLOW";
    cmap[18] =  TFT_PINK;
    cmapNames[18] = "PINK";
    cmap[19] =  TFT_BROWN;
    cmapNames[19] = "BROWN";
    cmap[20] =  TFT_GOLD;
    cmapNames[20] = "GOLD";
    cmap[21] =  TFT_SILVER;
    cmapNames[21] = "SILVER";
    cmap[22] =  TFT_SKYBLUE;
    cmapNames[22] = "SKYBLUE";
    cmap[23] =  TFT_VIOLET;
    cmapNames[23] = "VIOLET";
}


float oldtemp, tempdiff, eta, eta2, oldtemp2, tempdiff2;
int etamins, etasecs;

int settemp = 145;
bool is2connected = false;
bool is1connected = false;
uint8_t channel = 0;
uint8_t setSelection = 0;
uint8_t setAlarm, setUnits, setBGC;
uint8_t setFGC = 15;
uint8_t setVolume = 100;
uint8_t setLEDmode = 0;

bool b1pressed = false;
bool b2pressed = false;
bool settingspage = false;
bool kincreased = false;
uint8_t setIcons = 1;

float tempC, tempF, tempA0, tempA1, tempA0f, tempA1f;
long adc0, adc1, adc2, adc3, therm1, therm2, therm3; //had to change to long since uint16 wasn't long enough
float temp1, temp2, temp3;
float volts0, volts1, volts2, volts3;



uint8_t probeSet = 0; // 0 = A, 1 = B, 2 = C

SteinhartHart thermistor(16323,37612,81308, 74.88 + 273.15, 49.88  + 273.15, 30 + 273.15); //these are the default values for a Weber probe

Adafruit_ADS1115 ads;  

 AsyncWebServer* server;

AsyncEventSource* events;

void loadProbeSet(uint8_t idx);


void loadProbeSet(uint8_t idx) {
  // Use the passed index (idx) instead of the global probeSet,
  // and do NOT call preferences.begin()/end() here â€” caller (setup) already opens Preferences.
  char prefix;
  if (idx == 0) {
    prefix = 'A';
  } else if (idx == 1) {
    prefix = 'B';
  } else {
    prefix = 'C';
  }

  char key[16];

  // Read probe-specific values from the already-open Preferences
  snprintf(key, sizeof(key), "%c_temp1", prefix);
  temp1 = preferences.getFloat(key, 0);
  snprintf(key, sizeof(key), "%c_temp2", prefix);
  temp2 = preferences.getFloat(key, 0);
  snprintf(key, sizeof(key), "%c_temp3", prefix);
  temp3 = preferences.getFloat(key, 0);

  snprintf(key, sizeof(key), "%c_therm1", prefix);
  therm1 = preferences.getInt(key, 0);
  snprintf(key, sizeof(key), "%c_therm2", prefix);
  therm2 = preferences.getInt(key, 0);
  snprintf(key, sizeof(key), "%c_therm3", prefix);
  therm3 = preferences.getInt(key, 0);

  // Apply calibration if valid
  if ((temp3 > 0) && (temp2 > 0) && (temp1 > 0)) {
    thermistor.setTemperature1(temp1 + 273.15);
    thermistor.setTemperature2(temp2 + 273.15);
    thermistor.setTemperature3(temp3 + 273.15);
    thermistor.setResistance1(therm1);
    thermistor.setResistance2(therm2);
    thermistor.setResistance3(therm3);
    thermistor.calcCoefficients();
  }
}

// Json Variable to Hold Sensor Readings
StaticJsonDocument<200> readings;


int32_t ADSToOhms(int16_t ADSreading, float voltageBus) { //convert raw ADS reading to a measured resistance in ohms, knowing R1 is 22000 ohms
      float voltsX = ads.computeVolts(ADSreading);
      return (voltsX * 22000) / (voltageBus - voltsX);
}

String getSensorReadings() {
  readings["sensor1"] = String(tempA0f);
  readings["sensor2"] = String(tempA1f);
  readings["sensor3"] = String(settemp);
  readings["sensor4"] = String(etamins);

  String jsonString;
  serializeJson(readings, jsonString);
  return jsonString;
}




#define SCREEN_WIDTH 240
#define SCREEN_HEIGHT 240
#define TIME_INTERVAL 750                      //Time interval among sensor readings [milliseconds]

OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature sensors(&oneWire);


uint8_t findDevices(int pin)
{
  OneWire ow(pin);

  uint8_t address[8];
  uint8_t count = 0;


  if (ow.search(address))
  {
    Serial.print("\nuint8_t pin");
    Serial.print(pin, DEC);
    Serial.println("[][8] = {");
    do {
      count++;
      Serial.println("  {");
      for (uint8_t i = 0; i < 8; i++)
      {
        Serial.print("0x");
        if (address[i] < 0x10) Serial.print("0");
        Serial.print(address[i], HEX);
        if (i < 7) Serial.print(", ");
      }
      Serial.println("  },");
    } while (ow.search(address));

    Serial.println("};");
    Serial.print("// nr devices found: ");
    Serial.println(count);
  }

  return count;
}


// LovyanGFX / sprite
class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_ST7789 _panel_instance;
  lgfx::Bus_SPI _bus_instance;
  lgfx::Light_PWM _light_instance;   // add backlight (PWM) controller

public:
  LGFX(void) {
    { // bus cfg
      auto cfg = _bus_instance.config();
      cfg.spi_host = SPI3_HOST;
      cfg.spi_mode = 3;               // per your note
      cfg.freq_write = 40000000;
      cfg.freq_read  = 16000000;
      cfg.spi_3wire  = true;
      cfg.use_lock   = true;
      cfg.dma_channel = SPI_DMA_CH_AUTO;
      cfg.pin_sclk = TFT_SCLK;
      cfg.pin_mosi = TFT_MOSI;
      cfg.pin_miso = -1;
      cfg.pin_dc   = TFT_DC;
      _bus_instance.config(cfg);
      _panel_instance.setBus(&_bus_instance);
    }

    { // panel cfg
      auto cfg = _panel_instance.config();
      cfg.pin_rst = TFT_RST;
      cfg.pin_cs  = -1;
      cfg.panel_width  = 240;
      cfg.panel_height = 240;
      cfg.readable = false;
      cfg.invert = true;
      cfg.rgb_order = false;
      cfg.bus_shared = false;
      _panel_instance.config(cfg);
    }

    { // backlight cfg
      auto cfg = _light_instance.config();
      cfg.pin_bl = TFTBKL_PIN;    // your backlight pin
      cfg.invert = false;         // set true if HIGH=off, LOW=on
      cfg.freq   = 12000;         // PWM frequency
      cfg.pwm_channel = 7;        // pick a free LEDC channel (0â€“15 on ESP32)
      _light_instance.config(cfg);
      _panel_instance.setLight(&_light_instance);
    }

    setPanel(&_panel_instance);
  }
};


LGFX tft;
lgfx::LGFX_Sprite img(&tft);

int i;
bool dallasConnected = false;
bool calibrationMode = false;
bool saved = false;
String b1String, b2String;
int animpos = 110;
float barx;
int32_t rssi;

//Macro for 'every' 
#define every(interval) \        
  static uint32_t __every__##interval = millis(); \
  if (millis() - __every__##interval >= interval && (__every__##interval = millis()))





double mapf(float x, float in_min, float in_max, float out_min, float out_max)  //like default map function but returns float instead of int
{
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}


String dallasString,  temp1string,temp2string,temp3string, coeffAstring,  coeffBstring,  coeffCstring;
  
void drawWiFiSignalStrength(int32_t x, int32_t y, int32_t radius) { //chatGPT-generated function to draw a wifi icon with variable rings
    // Get the RSSI value
    
    
    // Define colors
    uint16_t fg16 = TFT_SKYBLUE;
    uint32_t color = rgb565_to_rgb888(fg16); // convert to 24-bit for LovyanGFX draw calls that expect 0xRRGGBB
    int numArcs = 3;

    // Determine the color and number of arcs to draw based on RSSI value
    if (rssi > -60) {
        numArcs = 3;
    } else if (rssi > -75) {
        numArcs = 2;
    } else if (rssi > -85) {
        numArcs = 2;
    } else if (rssi > -90) {
        numArcs = 1;
    }

    // Draw the base circle/dot (use converted 24-bit color)
    img.fillCircle(x, y, 1, color);

    // Draw arcs rotated 90 degrees clockwise (change start/end angles)
    if (numArcs >= 1) {
      img.drawArc(x, y, radius / 3, radius / 3 - 1, 225, 315, color);  // Arc 1
    }
    if (numArcs >= 2) {
      img.drawArc(x, y, 2 * radius / 3, 2 * radius / 3 - 1, 225, 315, color);  // Arc 2
    }
    if (numArcs >= 3) {
      img.drawArc(x, y, radius, radius - 1, 225, 315, color);  // Arc 3
    }
}

void drawConnected();

void drawConnected() {
          //if you get here you have connected to the WiFi    
        tft.fillScreen(TFT_GREEN);
        tft.setCursor(0, 0);
        tft.println("Connected!");
        preferences.begin("my-app", true);
        preferences.putString("ssid", wm.getWiFiSSID());
        preferences.putString("password", wm.getWiFiPass());
        preferences.end();
        tft.println("Browse to: ");
        tft.println(WiFi.localIP());
        tft.println("Or");
        tft.println("http://mrmeat2.local");
        tft.println(" to view charts!");
        tft.println("");
        tft.println("Press any button to continue.");
        leds[0] = CRGB(0, 0, 255);
        FastLED.show(); 
        delay(250);
  if (!digitalRead(button1) || !digitalRead(button2)){
    connectedMode = false;
    waitForButtonsReleased();
  }
}

void drawTemps() { //main screen


    bool btn1 = !digitalRead(button1);
    bool btn2 = !digitalRead(button2);

    // If both pressed at the same time -> enter settings immediately and wait for release
    if (btn1 && btn2) {
      if (!(prevBtn1 && prevBtn2)) { // only on the first detection of both pressed
        settingspage = true;
        waitForButtonsReleased();
        // reset repeat timers / previous states so next presses behave correctly
        prevBtn1 = prevBtn2 = false;
        lastRepeat1 = lastRepeat2 = millis();
      }
    } else {
      // single button handling: instant change on press, then repeat every 100ms while held
      if (btn1) {
        if (!prevBtn1) { // first press edge -> immediate increment
          settemp++;
          lastRepeat1 = millis();
        } else if (millis() - lastRepeat1 >= repeatInterval) { // held -> repeat
          settemp++;
          lastRepeat1 = millis();
        }
      } else {
        // release resets the repeat timer so next press is immediate
        lastRepeat1 = millis();
      }

      if (btn2) {
        if (!prevBtn2) { // first press edge -> immediate decrement
          settemp--;
          lastRepeat2 = millis();
        } else if (millis() - lastRepeat2 >= repeatInterval) { // held -> repeat
          settemp--;
          lastRepeat2 = millis();
        }
      } else {
        lastRepeat2 = millis();
      }
    }

    prevBtn1 = btn1;
    prevBtn2 = btn2;
  // ...existing code...
  

  if (tempAbove && flashOn) {img.fillSprite(TFT_RED);} //if temperature is above the set temperature, flash the screen red
  else {img.fillSprite(TFT_BLACK);} //else fill with the selected background color


  img.setTextDatum(TC_DATUM);

  img.setCursor(0,0);
  img.setTextSize(1);
  img.setTextColor(TFT_WHITE);
  img.setTextDatum(TC_DATUM);
  img.loadFont(Calibri_96);



    if (is1connected) {img.drawFloat(tempA0f, 1, 115,0);}  //draw the main temperature
    if (is2connected) {img.drawFloat(tempA1f, 1, 115,70);}  //draw the main temperature

  img.drawFastHLine(0,155,240,TFT_WHITE);  //draw a horizontal line
  img.setTextSize(1);
  img.setFont(&tinyfont);
  img.setTextDatum(TR_DATUM); //draw text from the top right

    if (setUnits == 0) { img.drawString("° C", 239,1);} //Celsius
    else if (setUnits == 1) { img.drawString("° F", 239,1);}  //Farenheit
    //else if (setUnits == 2) {img.drawString("K", 239,1);} //don't draw the degrees symbol if we're in Kelvin

  
  
  img.setTextDatum(TL_DATUM); //draw text from the top left
  img.setTextSize(1);
  img.loadFont(MiriamMonoCLM_Bold_34);
  img.setCursor(5,160);
  String settempstring = ">" + String(settemp) + "<";
  img.setTextColor(0xf965);
  img.print("Set:"); //draw text where we have setcursor
  img.setTextDatum(TR_DATUM);
  img.setTextColor(0xfc55);
  img.drawString(settempstring, 230, 160);  //draw string at explicit location
  img.setTextDatum(BL_DATUM);

  img.setCursor(5,225);
  img.setTextColor(0xff0c);
  img.print("ETA:"); 
  img.setTextColor(0xfff0);
  String etastring;
  if ((etamins < 1000) && (etamins >= 0) && (is1connected || is2connected))  {  //if ETA isn't a wacky number
    etastring = String(etamins) + "mins"; //display it
    }
  else {
    etastring = "---mins"; //otherwise display '---' to indicate it's out of range
  }
  img.setTextDatum(BR_DATUM);
  img.drawString(etastring, 230, 225);
  img.setFont(&fonts::Font0);


  img.drawFastHLine(0,226,240,TFT_WHITE); //draw the bottom horizontal line
  if (volts2 < 3.4 && flashOn) {
    img.fillRect(0, 227, 240, 13, TFT_RED); //if battery is low, flash a red bar at the bottom
  }
  img.setTextDatum(TL_DATUM);
  img.setTextSize(1);
  /*if (setIcons == 0) {
    // Text info bar: RSSI and battery voltage
    
    img.setCursor(1,231);
    img.print(WiFi.localIP());
    img.setTextColor(TFT_CYAN);
    String v2String = String(rssi) + "dB/" + String(volts2,2) + "v";
    img.setTextDatum(BR_DATUM);
    img.drawString(v2String, 239,239);
  } else if (setIcons == 1) {
    // Graphical battery and WiFi icons, show IP address
    img.setCursor(1,231);
    img.print(WiFi.localIP());
    img.setTextDatum(BR_DATUM);
    img.drawRect(214,230,20,9,TFT_WHITE);
    img.fillRect(214,230,barx,9,TFT_CYAN);
    img.drawFastVLine(234,232,4,TFT_WHITE);
    img.drawFastVLine(235,232,4,TFT_WHITE);
    if (WiFi.status() == WL_CONNECTED) {drawWiFiSignalStrength(200,237,9);}
  } else if (setIcons == 2) {*/
    // Battery time left, graphical battery and WiFi icons
    float minsLeft = estimateBatteryTime(volts2);
    int hours = minsLeft / 60;
    int mins = (int)minsLeft % 60;
    int battX = 240 - BATTERY_BAR_WIDTH - 3;  // Position from right edge with small margin
    img.setTextColor(TFT_WHITE);
    img.setTextDatum(TR_DATUM);
    img.drawString("Batt:", battX - 3, 230);
    img.drawRect(battX, 230, BATTERY_BAR_WIDTH, 9, TFT_WHITE);
    img.fillRect(battX, 230, barx, 9, TFT_CYAN);
    img.drawFastVLine(battX + BATTERY_BAR_WIDTH, 232, 4, TFT_WHITE);
    img.drawFastVLine(battX + BATTERY_BAR_WIDTH + 1, 232, 4, TFT_WHITE);
    img.setTextColor(TFT_BLACK);
    img.setTextDatum(ML_DATUM);  // Center text in bar
    img.setCursor(battX+1, 235);
    img.printf("%dh%dm", hours, mins);
    if (WiFi.status() == WL_CONNECTED) {drawWiFiSignalStrength(6,237,9);
    img.setTextDatum(BL_DATUM);
    img.setTextColor(TFT_WHITE);
    img.drawString("mrmeat2.local", 16, 239);
  }

  img.fillRect(animpos, 232, 4, 4, TFT_GREEN); //draw our little status indicator
  animpos += 1; //make it fly
  if (animpos > 140) {animpos = 100;} //make it wrap around

  img.pushSprite(0, 0);  //and DRAW THAT MOTHERFUCKER
}

void drawInfo() {
  img.fillSprite(TFT_BLACK);
  img.setCursor(0,0);
  img.setTextSize(1);
  img.setFont(&fonts::Font4);
  
  img.setTextDatum(TL_DATUM);
  img.setTextWrap(true); // Wrap on width
  img.setTextColor(TFT_BLACK, TFT_CYAN);
  img.printf("%s\n", WiFi.localIP().toString().c_str());
  if (WiFi.status() == WL_CONNECTED) {img.println("http://mrmeat2.local");}
  else {img.println("Not connected");}
  img.setTextColor(TFT_WHITE);

  img.printf("Signal Str: %ddB\n", rssi);
  img.printf("vBat: %.2fv\n", volts2);
    img.setFont(&fonts::Font0);
    img.println("");
  char probeLetter = 'A' + (probeSet % 3);
  img.printf("Probe Set: %c\n", probeLetter);
  img.printf("Temp1: %.2f, Therm1: %ld\n", temp1, therm1);
  img.printf("Temp2: %.2f, Therm2: %ld\n", temp2, therm2);
  img.printf("Temp3: %.2f, Therm3: %ld\n", temp3, therm3);
  coeffAstring = "A: " + String(thermistor.getCoeffA(), 8); //print them
  coeffBstring = "B: " + String(thermistor.getCoeffB(), 8);
  coeffCstring = "C: " + String(thermistor.getCoeffC(), 8);
  img.println(coeffAstring);
  img.println(coeffBstring);
  img.println(coeffCstring);
  img.println("ADC0: " + String(adc0) + ", " + String(ads.computeVolts(adc0)) + "V " + String(ADSToOhms(adc0, vBus)) + " ohms");
  img.println("ADC1: " + String(adc1) + ", " + String(ads.computeVolts(adc1)) + "V " + String(ADSToOhms(adc1, vBus)) + " ohms");
  img.println("vBus: " + String(vBus, 3) + "v");
  img.printf("V2.21 Compiled: %s %s\n", __DATE__, __TIME__);

  
  //img.setCursor(120, 240);
  img.setTextDatum(BC_DATUM);
  img.drawString("PRESS BUTTON TO EXIT", 120, 240);
  img.pushSprite(0, 0);
  if (!digitalRead(button1) || !digitalRead(button2)){
    infoMode = false;
    waitForButtonsReleased();
  }
}



void drawCalib(){  //if we're in calibration mode
  img.fillSprite(TFT_MAROON); //fill the sprite ya maroon
  img.setTextSize(2);
  img.setTextColor(TFT_WHITE);
  img.setTextWrap(true); // Wrap on width
  img.setFont(&fonts::Font0);
  img.setTextDatum(TL_DATUM);
  img.setCursor(0,0);
  img.println("Calibrating!");
  img.setTextSize(1);
  img.setCursor(0,200);
  img.println("Please wait for all 3 temperature points to be measured...");
  img.setTextSize(2);
  long activeProbe;
  if (is2connected) {activeProbe = adc1;} //if probe 1 is connected, use that
  else {activeProbe = adc0;} //otherwise use probe 2

  dallasString = String(tempC, 2) + " C, A0: " + String(ADSToOhms(activeProbe, vBus));  //draw the calibration probe temp and meat probe resistance in ohms
  img.drawString(dallasString, 0,20);

  if ((tempC >= 75.0) && (tempC <= 75.2)) { //grab a measurement when we're within 0.2C of 75C, wide range in case we're dropping fast
    temp1 = tempC;  //remember which temperature we used
    therm1 = ADSToOhms(activeProbe, vBus); //and apply this raw meat probe reading
  }
  if ((tempC >= 50.0) && (tempC <= 50.2)) {
    temp2 = tempC;
    therm2 = ADSToOhms(activeProbe, vBus);
  }
  if ((tempC >= 29.8) && (tempC <= 30.0)) {
    if (!saved) {
      temp3 = tempC;
      therm3 = ADSToOhms(activeProbe, vBus);
    }
  }

  temp1string = String(temp1) + "C = " +String(therm1);
  img.drawString(temp1string, 0,40);  //draw those readings

  temp2string = String(temp2) + "C = " +String(therm2);
  img.drawString(temp2string, 0,60);

  temp3string = String(temp3) + "C = " +String(therm3);
  img.drawString(temp3string, 0,80);

  if ((temp3 > 0) && (temp2 > 0) && (temp1 > 0)) {  //when we've taken 3 readings
    
        if (!saved) {  //save it only once
          //digitalWrite(MUTE_PIN, HIGH);  //speaker didn't work in this mode
          thermistor.setTemperature1(temp1 + 273.15);  //save the temperatures and raw readings
          thermistor.setTemperature2(temp2 + 273.15);
          thermistor.setTemperature3(temp3 + 273.15);
          thermistor.setResistance1(therm1);
          thermistor.setResistance2(therm2);
          thermistor.setResistance3(therm3);
          thermistor.calcCoefficients();
          coeffAstring = "A: " + String(thermistor.getCoeffA(), 8); //print them
          coeffBstring = "B: " + String(thermistor.getCoeffB(), 8);
          coeffCstring = "C: " + String(thermistor.getCoeffC(), 8);

          // Save under probe-specific keys: A_*, B_* or C_*
          
          if (probeSet == 0) { prefix = 'A';}
          else if (probeSet == 1) { prefix = 'B';}
          else { prefix = 'C';}
          char key[16];
          preferences.begin("my-app", false);
          snprintf(key, sizeof(key), "%c_temp1", prefix);
          preferences.putFloat(key, temp1);
          snprintf(key, sizeof(key), "%c_temp2", prefix);
          preferences.putFloat(key, temp2);
          snprintf(key, sizeof(key), "%c_temp3", prefix);
          preferences.putFloat(key, temp3);
          snprintf(key, sizeof(key), "%c_therm1", prefix);
          preferences.putInt(key, therm1);
          snprintf(key, sizeof(key), "%c_therm2", prefix);
          preferences.putInt(key, therm2);
          snprintf(key, sizeof(key), "%c_therm3", prefix);
          preferences.putInt(key, therm3);
          preferences.putInt("probeSet", probeSet);
          preferences.end();

          saved = true;
             // if(Music.Playing==false) {DacAudio.Play(&Music);}
             out->SetGain(1.0);
             playWavFromFS("/b7.mp3");
        }
        img.fillSprite(TFT_DARKGREEN);
        img.setCursor(0,0);
        img.println("FINISHED!");
        img.println("Saved to slot " + String(prefix));
        img.println("Please reboot!");
        img.setTextSize(2);
        leds[0] = CRGB(0, 255, 0);
        
        img.println(temp1string);
        img.println(temp2string);
        img.println(temp3string);
        img.println(coeffAstring);
        img.println(coeffBstring);
        img.println(coeffCstring);

  }
  else {
    leds[0] = CRGB(20, 20, 0);
    
  }
  FastLED.show(); //turn on the red LED
  img.pushSprite(0, 0);  //draw it all
}
void drawSettings() {  //if we're in settings mode
  img.fillSprite(TFT_BLACK);
  img.setCursor(0,0);
  img.setTextSize(3);
  img.setTextColor(TFT_WHITE);
  img.setTextDatum(TL_DATUM);
  img.setTextWrap(true); // Wrap on width
  img.setFont(&fonts::Font0);
  bool btn1 = !digitalRead(button1); // "enter/edit" button
  bool btn2 = !digitalRead(button2); // "next/select" button

  // handle btn1: trigger b1pressed instantly on press edge and repeatedly while held
  if (btn1) {
    if (!prevBtn1) {
      b1pressed = true;
      lastRepeat1 = millis();
    } else if (millis() - lastRepeat1 >= repeatInterval) {
      b1pressed = true;
      lastRepeat1 = millis();
    }
  } else {
    lastRepeat1 = millis();
  }

  // handle btn2: advance selection instantly and repeatedly while held
  if (btn2) {
    if (!prevBtn2) {
      setSelection++;
      lastRepeat2 = millis();
    } else if (millis() - lastRepeat2 >= repeatInterval) {
      setSelection++;
      lastRepeat2 = millis();
    }
  } else {
    lastRepeat2 = millis();
  }

  prevBtn1 = btn1;
  prevBtn2 = btn2;
  if (setSelection > 8) {setSelection = 0;}  //wrap around on the 8th menu item

  // Layout:
  // 0 Alarm
  // 1 Units
  // 2 Probe Set (A/B/C)
  // 3 Volume
  // 4 LED Mode
  // 5 >Test Spk<
  // 6 >Connect Wifi<
  // 7 >INFO<
  // 8 >Save<

  if (setSelection == 0) {img.setTextColor(TFT_BLACK, TFT_WHITE); if (b1pressed) {setAlarm++; b1pressed = false;}} else {img.setTextColor(TFT_WHITE);}
  img.println("Alarm:");

  if (setSelection == 1) {img.setTextColor(TFT_BLACK, TFT_WHITE); if (b1pressed) {setUnits++; b1pressed = false;}} else {img.setTextColor(TFT_WHITE);}
  img.println("Units:");

  if (setSelection == 2) {img.setTextColor(TFT_BLACK, TFT_WHITE); if (b1pressed) {
      // cycle probeSet A->B->C and load coefficients immediately
      probeSet = (probeSet + 1) % 3;
      preferences.begin("my-app", false);
      loadProbeSet(probeSet);
      preferences.end();
      b1pressed = false;
    }} else {img.setTextColor(TFT_WHITE);}
  img.println("Probe Set:");

  if (setSelection == 3) {img.setTextColor(TFT_BLACK, TFT_WHITE); if (b1pressed) {setVolume+=2;   out->SetGain(((float)setVolume)/ 25.6); b1pressed = false;}} else {img.setTextColor(TFT_WHITE);}
  img.println("Volume:");

  if (setSelection == 4) {img.setTextColor(TFT_BLACK, TFT_WHITE); if (b1pressed) {setLEDmode++; b1pressed = false;}} else {img.setTextColor(TFT_WHITE);}
  img.println("LED Mode:");

  if (setSelection == 5) {img.setTextColor(TFT_BLACK, TFT_WHITE); if (b1pressed) {playSound = true; b1pressed = false;}} else {img.setTextColor(TFT_WHITE);}
  img.println(">Test Spk<");

  if (setSelection == 6) {
    img.setTextColor(TFT_BLACK, TFT_WHITE); 
    if (b1pressed) {
      preferences.begin("my-app", false);
      preferences.putBool("connectWifi", true);
      preferences.end();
      b1pressed = false;
      waitForButtonsReleased();
      delay(100);
      ESP.restart();  //restart the ESP to connect to WiFi
    }
} else {img.setTextColor(TFT_WHITE);}
  img.println(">Wifi<");


  if (setSelection == 7) {
    img.setTextColor(TFT_BLACK, TFT_WHITE);
    if (b1pressed) {
      infoMode = true;
      b1pressed = false;
      waitForButtonsReleased();
      drawInfo();
      return;
    }
  } else {
    img.setTextColor(TFT_WHITE);
  }
  img.println(">INFO<");

  if (setSelection == 8) {img.setTextColor(TFT_BLACK, TFT_WHITE); if (b1pressed) {savePrefs(); b1pressed = false; waitForButtonsReleased();}} else {img.setTextColor(TFT_WHITE);}
  img.println(">Save<");


  img.setTextColor(TFT_WHITE);
  if (setAlarm > 4) {setAlarm = 0;}
  if (setLEDmode > 1) {setLEDmode = 0;}
  if (setUnits > 1) {setUnits = 0;}  //change the alarm set temp too when we switch to kelvin so we don't set off the alarm
  if (setVolume > 100) {setVolume = 0;}
  img.setCursor(240,0);
  img.setTextDatum(TR_DATUM);
  img.drawNumber(setAlarm, 240, 0);
  String setUnitString;
  if (setUnits == 0) {setUnitString = "C";} else if (setUnits == 1) {setUnitString = "F";} 
  img.drawString(setUnitString, 240, 24);
  // show probe set letter at same area where FG/BG used to be shown
  img.drawString(String(char('A' + (probeSet % 3))), 240, 24+24);
  img.drawNumber(setVolume, 240, 24+24+24);
  img.drawNumber(setLEDmode, 240, 24+24+24+24);
  img.setTextDatum(TL_DATUM);
  img.setCursor(0,194);
  //img.setTextDatum(BL_DATUM);
  img.setTextColor(TFT_DARKGREY);
  img.setTextSize(1);
 // img.print(WiFi.localIP());
 // img.println(", " + String(rssi)+ "dB, " + String(volts2,2) + "v");

  // draw two little cut-off boxes on the bottom-left and bottom-right
  
    // box dimensions
    const int boxW = 86;
    const int boxH = 21;
    img.loadFont(MiriamMonoCLM_Bold_34);
    img.fillRect(0, 240-boxH, boxW, boxH, TFT_GOLD); // bottom left box (button 1)
    img.fillRect(240-boxW, 240-boxH, boxW, boxH, TFT_GOLD); // bottom right box (button 2)
    if (btn2) {img.fillRect(0, 240-boxH, boxW, boxH, TFT_WHITE);} // bottom left box (button 1)
    if (btn1) {img.fillRect(240-boxW, 240-boxH, boxW, boxH, TFT_WHITE);} // bottom right box (button 2)
    img.drawWideLine(-1, (240-boxH), boxW, 240-boxH, 2, TFT_GOLD); // inner face (lower part)
    img.drawWideLine(240-boxW, (240-boxH), 240, 240-boxH, 2, TFT_GOLD); // inner face (lower part)
    img.drawWideLine(boxW, (240-boxH), boxW, 240, 2, TFT_GOLD); // inner face (lower part)
    img.drawWideLine(240-boxW, (240-boxH), 240-boxW, 240, 2, TFT_GOLD); // inner face (lower part)
    
    
    //img.drawRect(240-boxW+1, 210, boxW, boxH, TFT_YELLOW);      // top face (smaller to show inner)
    // label "NEXT" centered on the visible part
    img.setTextDatum(BL_DATUM);
    img.setTextSize(1);
    img.setTextColor(TFT_BLACK);
    // choose an x that will place text inside visible portion
    img.drawString("NEXT", 0, 248);

   // bool plusMode = (setSelection == 0 || setSelection == 1 || setSelection == 2 || setSelection == 3 || setSelection == 4);

     img.setTextDatum(BR_DATUM);
   if (setSelection == 8) {
     img.drawString("SAVE", 240, 248);
   }
   //   img.drawString("INCR", 200, 239);
    else {
     img.drawString("EDIT", 240, 248);
   }

  img.pushSprite(0, 0);  //draw everything

}

void doADC() {  //take measurements from the ADC without blocking
  if (ads.conversionComplete()) {
    if (channel == 0) {
      adc0 = ads.getLastConversionResults();
      if (setUnits == 0) {tempA0f = thermistor.resistanceToTemperature(ADSToOhms(adc0, vBus)) - 273.15;}
      else if (setUnits == 1) {
        tempA0 = thermistor.resistanceToTemperature(ADSToOhms(adc0, vBus)) - 273.15;
        tempA0f = (tempA0 * 1.8) + 32;
      }
      else if (setUnits == 2) {tempA0f = thermistor.resistanceToTemperature(ADSToOhms(adc0, vBus));}

      ads.startADCReading(ADS1X15_REG_CONFIG_MUX_SINGLE_1, false);
      channel = 1;
      return;
    }
    if (channel == 1) {
      adc1 = ads.getLastConversionResults();
      if (setUnits == 0) {tempA1f = thermistor.resistanceToTemperature(ADSToOhms(adc1, vBus)) - 273.15;}
      else if (setUnits == 1) {
        tempA1 = thermistor.resistanceToTemperature(ADSToOhms(adc1, vBus)) - 273.15;
        tempA1f = (tempA1 * 1.8) + 32;
      }
      else if (setUnits == 2) {tempA1f = thermistor.resistanceToTemperature(ADSToOhms(adc1, vBus));}
      ads.startADCReading(ADS1X15_REG_CONFIG_MUX_SINGLE_2, false);
      channel = 2;
      return;
    }
    if (channel == 2) {  //channel for measuring battery voltage
      adc2 = ads.getLastConversionResults();
      ads.startADCReading(ADS1X15_REG_CONFIG_MUX_SINGLE_3, false);
      channel = 3;
      return;
    }
    if (channel == 3) {  //channel for measuring battery voltage
      adc3 = ads.getLastConversionResults();
      vBus = ads.computeVolts(adc3) * 2.0;  //voltage divider of 10k and 1k gives us a factor of 11
      ads.startADCReading(ADS1X15_REG_CONFIG_MUX_SINGLE_0, false);
      channel = 0;
      return;
    }
  }
}

void forceADC() {  //force an ADC measurement and block the CPU to do it
  adc0 = ads.readADC_SingleEnded(0);
  adc1 = ads.readADC_SingleEnded(1);
  adc2 = ads.readADC_SingleEnded(2);
  volts2 = ads.computeVolts(adc2) * 2.0;  //battery voltage measurement
  //volts2 = maxlipo.cellVoltage();
  //adc0 = ads.getLastConversionResults();
  if (setUnits == 0) {tempA0f = thermistor.resistanceToTemperature(ADSToOhms(adc0, vBus)) - 273.15; tempA1f = thermistor.resistanceToTemperature(ADSToOhms(adc1, vBus)) - 273.15;}
  else if (setUnits == 1) {
    tempA0 = thermistor.resistanceToTemperature(ADSToOhms(adc0, vBus)) - 273.15;
    tempA0f = (tempA0 * 1.8) + 32;
    tempA1 = thermistor.resistanceToTemperature(ADSToOhms(adc1, vBus)) - 273.15;
    tempA1f = (tempA1 * 1.8) + 32;
  }
  else if (setUnits == 2) {tempA0f = thermistor.resistanceToTemperature(ADSToOhms(adc0, vBus)); tempA1f = thermistor.resistanceToTemperature(ADSToOhms(adc1, vBus));}
  barx = mapf(volts2, 3.2, 4.0, 0, BATTERY_BAR_WIDTH);
}

void savePrefs() { //save settings routine
  if (setFGC == setBGC) {setFGC = 15; setBGC = 0;}
  preferences.begin("my-app", false);
  preferences.putInt("setAlarm", setAlarm);
  preferences.putInt("setUnits", setUnits);
  preferences.putInt("setFGC", setFGC);
  preferences.putInt("setBGC", setBGC);
  preferences.putInt("setVolume", setVolume); 
  preferences.putInt("setIcons", setIcons);
  preferences.putInt("setLEDmode", setLEDmode);
  preferences.putInt("settemp", settemp);
  preferences.end();
  settingspage = false;
}

void doSound() {    //play the sound
  if (playSound) {  //if sound is enabled
    //Serial.println("Playing sound");
    playSound = false;
    switch (setAlarm) {
      case 0:
        //Serial.println("Playing 0");
        playWavFromFS("/geetar.mp3");
        break;
      case 1:
        //Serial.println("Playing 1");
        
        playWavFromFS("/b7.mp3");
        break;
      case 2:
        //Serial.println("Playing 2");
        
        playWavFromFS("/ringoffire.mp3");
        break;
      case 3:
        //Serial.println("Playing 3");
        
        playWavFromFS("/triangle.mp3");
        break;
      case 4:
        //Serial.println("Playing 4");
        
        playWavFromFS("/alarm.mp3");
        break;
    }
  }
}

bool tft_output(int16_t x, int16_t y, uint16_t w, uint16_t h, uint16_t* bitmap);

bool tft_output(int16_t x, int16_t y, uint16_t w, uint16_t h, uint16_t* bitmap) {
  // Stop further decoding as image is running off bottom of screen
  if (y >= tft.height()) return 0;

  // This function will clip the image block rendering automatically at the TFT boundaries
  tft.pushImage(x, y, w, h, bitmap);

  // This might work instead if you adapt the sketch to use the Adafruit_GFX library
  // tft.drawRGBBitmap(x, y, bitmap, w, h);

  // Return 1 to decode next block
  return 1;
}

void setup() {  //do this on bootup
  setCpuFrequencyMhz(160);

  LittleFS.begin(true);
  tft.init();
  TJpgDec.setJpgScale(1);
  // The decoder must be given the exact name of the rendering function above
  TJpgDec.setCallback(tft_output);
  tft.setBrightness(255);
  tft.setRotation(2);
  tft.fillScreen(TFT_BLACK);
  tft.drawJpgFile(LittleFS, "/splash.jpg", 0, 0);
  //Serial.begin(115200);
  audioLogger = &Serial;
  Serial.println("Hello!");
  Wire.begin(SDA_PIN, SCL_PIN);
  initializeCmap();  //do the color map thing
  FastLED.addLeds<WS2812, RGB_PIN, GRB>(leds, NUM_LEDS);


    tft.setFont(&fonts::Font4);
    tft.setTextSize(1);

  img.setColorDepth(16);  //WE DONT HAVE ENOUGH RAM LEFT FOR 16 BIT AND JOHNNY CASH, MUST USE 8 BIT COLOUR!
  img.setPsram(true); 
  img.createSprite(240, 240);
  img.fillSprite(TFT_BLUE);
  if (psramFound()) {
    Serial.printf("PSRAM found: %d bytes\n", ESP.getPsramSize());
    Serial.printf("Free PSRAM: %d bytes\n", ESP.getFreePsram());
  } else {
    Serial.println("PSRAM not found");
  }


  
  /*if (!maxlipo.begin()) {
    Serial.println(F("Couldnt find Adafruit MAX17048?\nMake sure a battery is plugged in!"));
    delay(2000);
  }
  
  Serial.print(F("Found MAX17048"));
  Serial.print(F(" with Chip ID: 0x")); 
  Serial.println(maxlipo.getChipID(), HEX);
  maxlipo.setResetVoltage(2.5);*/

  ads.begin();  //fire up the ADC
  ads.setGain(GAIN_ONE);  //1x gain setting is perfect
  ads.setDataRate(RATE_ADS1115_16SPS);
  ads.startADCReading(ADS1X15_REG_CONFIG_MUX_SINGLE_0, false);
  pinMode(MUTE_PIN, OUTPUT);
  pinMode(PWRLED_PIN, OUTPUT);
  digitalWrite(PWRLED_PIN, HIGH);  //turn on the power LED
  
  digitalWrite(MUTE_PIN, LOW);  //mute the speaker when we're not playing anything so we don't hear the wifi hiss
  leds[0] = CRGB(0, 0, 255);
FastLED.show(); //turn on the red LED
  pinMode(button1, INPUT_PULLUP); //use internal pullup resistors for the switches so we don't have to solder any
  pinMode(button2, INPUT_PULLUP);
  preferences.begin("my-app", false); //read preferences from flash, with default values if none are found
  probeSet = preferences.getInt("probeSet", 0);
  loadProbeSet(probeSet);
  setAlarm = preferences.getInt("setAlarm", 0);
  setUnits = preferences.getInt("setUnits", 1);
  setFGC = preferences.getInt("setFGC", 12);
  setBGC = preferences.getInt("setBGC", 4);
  setVolume = preferences.getInt("setVolume", 100);
  setLEDmode = preferences.getInt("setLEDmode", 2);
  setIcons = preferences.getInt("setIcons", 1);
  settemp = preferences.getInt("settemp", 145);
  bool connectWifi = preferences.getBool("connectWifi", false);
  preferences.end();



    
  if (setFGC == setBGC) {setFGC = 15; setBGC = 0;}  //do not allow foreground and background colour to be the same
  if ((temp3 > 0) && (temp2 > 0) && (temp1 > 0)) {  //if probe temp calibration has been saved to flash, use it
        thermistor.setTemperature1(temp1 + 273.15);
        thermistor.setTemperature2(temp2 + 273.15);
        thermistor.setTemperature3(temp3 + 273.15);
        thermistor.setResistance1(therm1);
        thermistor.setResistance2(therm2);
        thermistor.setResistance3(therm3);
        thermistor.calcCoefficients();
  }
  rssi = WiFi.RSSI();
  forceADC();  // Make sure we have valid temperature readings
  Reading firstReading = {
      tempA0f,
      tempA1f,
      (float)settemp,
      0,  // Initial ETA of 0 since we don't have oldtemp yet
      millis()
  };
  history.push(firstReading);
  oldtemp = tempA0f;  // Initialize oldtemp for future ETA calculations
  oldtemp2 = tempA1f;
  //draw one bogus temperature screen while we're booting up

  WiFi.mode(WIFI_STA);  //precharge the wifi
  WiFi.setHostname("MrMeatSetup"); 
  WiFi.begin();
if (!digitalRead(button1) && !digitalRead(button2)) {
    nvs_flash_erase(); // erase the NVS partition to wipe all settings
    nvs_flash_init(); // initialize the NVS partition.
}

  if (connectWifi){  //If either both buttons are pressed on bootup OR no wifi info is saved
    tft.setCursor(0, 0);
    tft.setFont(&fonts::Font4);
    tft.setTextSize(1);
    tft.drawJpgFile(LittleFS, "/wifi.jpg", 0, 0);
    preferences.begin("my-app", false);
    preferences.putBool("connectWifi", false);
    preferences.end();
    delay(100);

    bool res = wm.startConfigPortal("MrMeatSetup"); 
    // res = wm.autoConnect(); // auto generated AP name from chipid
    // res = wm.autoConnect("AutoConnectAP"); // anonymous ap
    
    WiFi.setTxPower(WIFI_POWER_8_5dBm);
    if(!res) {  //if the wifi manager failed to connect to wifi
        tft.fillScreen(TFT_RED);
        tft.setCursor(0, 0);
        tft.println("Failed to connect.");
        delay(3000);
    } 
    else {
        //if you get here you have connected to the WiFi    
        tft.fillScreen(TFT_GREEN);
        tft.setCursor(0, 0);
        tft.println("Connected!");
        tft.println(WiFi.localIP());
        leds[0] = CRGB(0, 0, 255);
        FastLED.show(); 
        delay(250);
        leds[0] = CRGB(0, 0, 0);
        FastLED.show();
        delay(250);
        leds[0] = CRGB(0, 0, 255);
        FastLED.show();
        delay(250);
        leds[0] = CRGB(0, 0, 0);
        FastLED.show();
        delay(250);
        leds[0] = CRGB(0, 0, 255);
        FastLED.show();
        delay(250);
        leds[0] = CRGB(0, 0, 0);
        FastLED.show();
        delay(250);
        leds[0] = CRGB(0, 0, 255);
        FastLED.show();
        delay(250);
        leds[0] = CRGB(0, 0, 0);
        FastLED.show();
        delay(250);
        tft.fillScreen(TFT_BLACK);
    }
  }

  leds[0] = CRGB(0, 0, 0);
FastLED.show(); //make sure red power LED is still on

  sensors.begin();
  if (findDevices(ONE_WIRE_BUS) > 0) //check and see if the probe is connected, if it is,
  {
    
    temp1 = 0;  //reset all saved temperatures
    temp2 = 0;
    temp3 = 0;
    therm1 = 0;
    therm2 = 0;
    therm3 = 0;
    calibrationMode = true;  //we're in Calibration town baby
    //temperatureSensors.onTemperatureChange(handleTemperatureChange);
    forceADC();
    forceADC();  //make sure we have a valid temperature reading
    sensors.requestTemperatures(); tempC = sensors.getTempCByIndex(0);
    sensors.requestTemperatures(); tempC = sensors.getTempCByIndex(0);
    if (adc0 < is2connectedthreshold) {
      is1connected = true;
    } else {
      is1connected = false;
    }  //check for probe2 connection
    if (adc1 < is2connectedthreshold) {
      is2connected = true;
    } else {
      is2connected = false;
    }  //check for p
    uint8_t sel = 0;
    bool prevLeft = false;
    bool prevRight = false;
    tft.drawJpgFile(LittleFS, "/calib.jpg", 0, 0);
    // selection loop: left decreases set, right increases set, both starts

    // initialize display of current selection
    tft.setTextDatum(BC_DATUM);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.setFont(&fonts::Font2);
    tft.drawString("Selected Set:", 120, 225);
    tft.drawString(" " + String((char)('A' + sel)) + " ", 120, 240);
  while (true) {
    doADC();
    if (adc0 < is2connectedthreshold) {
      is1connected = true;
    } else {
      is1connected = false;
    }  //check for probe2 connection
    if (adc1 < is2connectedthreshold) {
      is2connected = true;
    } else {
      is2connected = false;
    }



      // left pressed edge
      if (!digitalRead(button2)) {
        sel = (sel + 1) % 3;
        tft.drawString(" " + String((char)('A' + sel)) + " ", 120, 240);
        while (!digitalRead(button2)) {}
      }
      // right pressed edge
      if (!digitalRead(button1)) {
        while (!digitalRead(button1)) {}
        if (!is1connected && !is2connected) {
          tft.setTextColor(TFT_RED, TFT_BLACK);
          tft.setCursor(120,120);
          tft.setTextDatum(MC_DATUM);
          tft.println("No probe connected!");
          delay(2000);
          tft.drawJpgFile(LittleFS, "/calib.jpg", 0, 0);
          tft.setTextDatum(BC_DATUM);
          tft.setTextColor(TFT_WHITE, TFT_BLACK);
          tft.setFont(&fonts::Font2);
          tft.setCursor(120, 220);
          tft.printf("Selected Set:");
          tft.setCursor(120, 240);
          tft.printf("%c", 'A' + sel);
        }
        else {
          probeSet = sel;
          // small debounce/delay so user releases buttons before proceeding
          delay(300);
          break;
        }
      }
      delay(50);
    }
  }
  server = new AsyncWebServer(80);
  events = new AsyncEventSource("/events");

  server->on("/", HTTP_GET, [](AsyncWebServerRequest *request){  //If someone connects to the root of our HTTP site, serve index.html
    request->send(LittleFS, "/index.html", "text/html");
  });
  
  server->serveStatic("/", LittleFS, "/");

  // Request for the latest sensor readings
  server->on("/readings", HTTP_GET, [](AsyncWebServerRequest *request){  //Serve the raw JSON data on /readings
    String json = getSensorReadings();
    request->send(200, "application/json", json);
    json = String();
  });

server->on("/history", HTTP_GET, [](AsyncWebServerRequest *request){
  StaticJsonDocument<2048> historyArray;
  JsonArray array = historyArray.to<JsonArray>();
  const int maxPoints = 30;
  
  int startIdx = max(0, (int)history.size() - maxPoints);
  int count = 0;
  
  for(unsigned int i = startIdx; i < history.size() && count < maxPoints; i++) {
    JsonObject reading = array.createNestedObject();
    reading["sensor1"] = String(history[i].temp1);
    reading["sensor2"] = String(history[i].temp2);
    reading["sensor3"] = String(history[i].setTemp);
    reading["sensor4"] = String(history[i].eta);
    reading["timestamp"] = history[i].timestamp;
    count++;
  }
  
  String jsonString;
  serializeJson(historyArray, jsonString);
  request->send(200, "application/json", jsonString);
});

  events->onConnect([](AsyncEventSourceClient *client){
    if(client->lastId()){
      Serial.printf("Client reconnected! Last message ID that it got is: %u\n", client->lastId());
    }
    // send event with message "hello!", id current millis
    // and set reconnect delay to 1 second
    client->send("hello!", NULL, millis(), 10000);
  });
  server->addHandler(events);
  server->begin(); //begin all webservers


  Serial.println("starting audio stuff");
    out = new AudioOutputI2S();
    out->SetPinout(BCLK, LRCLK, DOUT);
    out->SetGain(((float)setVolume)/ 25.6);
    // Force sample rate to 22050 Hz
    out->SetRate(22050);
    out->SetOutputModeMono(true); 
    // Force mono output, left channel only
    out->SetChannels(1);            
    mp3 = new AudioGeneratorMP3();
  xTaskCreatePinnedToCore(
    audioTask,         // Task function
    "AudioTask",       // Name
    8192,             // Stack size
    NULL,             // Parameter
    2,                // Priority (higher than default)
    &audioTaskHandle, // Handle
    0                 // Core 0 (Arduino loop runs on core 1)
  );
  Serial.println("audio started");
    forceADC();
  drawTemps();
} //end of setup routine

void loop() {  //do this all the time, main CPU loop
  if (WiFi.status() == WL_CONNECTED && !connected) {
    connected = true;
    Serial.println("Connected to WiFi");
    ArduinoOTA.setHostname("mrmeat2");
    ArduinoOTA.begin(); //begin the OTA update system
  }
  else if (WiFi.status() == WL_CONNECTED && connected) {
    ArduinoOTA.handle(); //check for OTA updates
  }


  
  doADC(); //update meat probe temperatures
    if (adc0 < is2connectedthreshold) {
      is1connected = true;
    } else {
      is1connected = false;
    }  //check for probe2 connection
    if (adc1 < is2connectedthreshold) {
      is2connected = true;
    } else {
      is2connected = false;
    }  //check for p
  every (500) {
    flashOn = !flashOn;
  }
  every(2000) {
    rssi = WiFi.RSSI(); //every 2 seconds update the wifi signal strength variable
    if (calibrationMode) {sensors.requestTemperatures(); tempC = sensors.getTempCByIndex(0);}
  }
  every(10000) {       //every 10 seconds
    volts2 = ads.computeVolts(adc2) * 2.0; //update the battery voltage
    //volts2 = maxlipo.cellVoltage();
    barx = mapf(volts2, 3.2, 4.0, 0, BATTERY_BAR_WIDTH); //update the battery icon length
    events->send("ping",NULL,millis());  //update the web interface
    events->send(getSensorReadings().c_str(),"new_readings" ,millis());


    //Blynk.virtualWrite(V11, maxlipo.chargeRate());
    //Blynk.virtualWrite(V12, maxlipo.cellPercent());
  }

  every(20){ //every 100 milliseconds, so we don't waste battery power
    if (!calibrationMode) {  //if it's not calibration town
      if (setLEDmode == 0) {leds[0] = CRGB(0, 0, 0);
        }  //configure the red power LED based on settings
      else if (setLEDmode == 1) {  //the fancy 4th setting
          float activeTemp;
          // Determine which temperature to use
          if (is1connected && is2connected) {
            activeTemp = max(tempA0f, tempA1f);
          } else if (is1connected) {
            activeTemp = tempA0f;
          } else if (is2connected) {
            activeTemp = tempA1f;
          }

          if (is1connected || is2connected) {
            // Constrain temperature between 70°F and settemp
            float tempPercent = constrain(activeTemp, 70.0f, (float)settemp);
            // Map to 0-100 range for color calculation
            tempPercent = mapf(tempPercent, 70.0f, (float)settemp, 0.0f, 100.0f);
            
            // Create gradient: green (0) -> yellow (50) -> red (100)
            if (tempPercent <= 50) {
              // Green to Yellow (increase red)
              uint8_t red = map(tempPercent, 0, 50, 0, 255);
              leds[0] = CRGB(red, 255, 0);
            } else {
              // Yellow to Red (decrease green)
              uint8_t green = map(tempPercent, 50, 100, 255, 0);
              leds[0] = CRGB(255, green, 0);
            }
          } else {
            leds[0] = CRGB(0, 0, 0); // No probes connected
          }
        }
        if (tempAbove && flashOn) {leds[0] = CRGB(255, 0, 0);} //if the temperature alarm is active, flash the red LED
        if (tempAbove && !flashOn) {leds[0] = CRGB(0, 0, 0);} //if the temperature alarm is active, flash the red LED
      FastLED.show();

      if (!settingspage) {drawTemps();}  //if we're not in settings mode, draw the main screen
      else if (infoMode) {drawInfo();} 
      else if (connectedMode) {drawConnected();}
      else {drawSettings();} //else draw the settings screen
      }
    else {
      drawCalib();
      } //else draw the calibration screen
     tempAbove = ((tempA0f >= settemp) || (tempA1f >= settemp)) && (!calibrationMode) && (is1connected || is2connected) && (setVolume > 0) && (millis() > 8000);

    if (tempAbove) {
      if (!tempAlarmActive) {
        tempAlarmActive = true;
        tempAlarmStart = millis();
      } else if (millis() - tempAlarmStart > 500) {
        playSound = true;
      }
    } else {
      tempAlarmActive = false;
      tempAlarmStart = 0;
    }
  }

 doSound(); //play any sounds if needed





  

  every (15000) {  //manually set this to ETA_INTERVAL*1000, can't hardcode due to macro
    tempdiff = tempA0f - oldtemp;
    if (is2connected) {  //If 2nd probe is connected, calculate whichever ETA is sooner in seconds
      tempdiff2 = tempA1f - oldtemp2;
      eta = (((settemp - tempA0f)/tempdiff) * ETA_INTERVAL);
      eta2 = (((settemp - tempA1f)/tempdiff2) * ETA_INTERVAL);
      if ((eta2 > 0) && (eta2 < 1000) && (eta2 < eta)) {eta = eta2;}
      oldtemp2 = tempA1f;
    }
    else  //Else if only one probe is connected, calculate the ETA in seconds
    {
      eta = (((settemp - tempA0f)/tempdiff) * ETA_INTERVAL);
    }
    etamins = eta / 60;  //cast it to int and divide it by 60 to get minutes with no remainder, ignore seconds because of inaccuracy
    oldtemp = tempA0f;
    Reading newReading = {
      tempA0f,
      tempA1f,
      (float)settemp,
      etamins,
      millis()
    };
    history.push(newReading);

  }

} //end of main CPU loop