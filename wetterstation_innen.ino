/*
  ESP32 Outdoor-Wetterstation (Clean Room) – stabil, wartbar, ohne Zusatzfeatures
*/

#include <WiFi.h>
#include <WebServer.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BME280.h>
#include <FS.h>
#include <LittleFS.h>
#include <time.h>
#include <math.h>
#include <esp_system.h>

#define WIFI_SSID       "Bohnenstengel3"
#define WIFI_PASSWORD   "Duisburg-15"
#define HOSTNAME        "esp32-wx"
#define NTP_SERVER      "de.pool.ntp.org"
#define TZ_INFO         "CET-1CEST,M3.5.0,M10.5.0/3"
#define ONE_WIRE_BUS    4
#define ALTITUDE        291.0f

static const uint32_t SENSOR_INTERVAL_MS        = 2000;
static const uint32_t HISTORY_SAVE_INTERVAL_MS  = 900000;
static const uint32_t STATS_SAVE_INTERVAL_MS    = 60000;
static const int      maxPoints                 = 96;
static const uint32_t UI_AUTO_REFRESH_S         = 20;

static const char* STATS_PATH     = "/stats_v5.txt";
static const char* HISTORY_PATH   = "/history_v3.txt";
static const char* BOOTCOUNT_PATH = "/bootcount_v1.txt";
static const char* FW_VERSION     = "v5.3";

WebServer server(80);
OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature ds18b20(&oneWire);
Adafruit_BME280 bme;

bool bmeOK = false;
bool fsOK = false;

float currentTempDS = NAN;
float currentHum = NAN;
float currentPress = NAN;
int32_t rssiValue = 0;

float tempHistory[maxPoints];
float humHistory[maxPoints];
float pressHistory[maxPoints];
char  timeHistory[maxPoints][6];
int historyIndex = 0;
int dataCount = 0;

struct MinMaxStat {
  bool initialized = false;
  float minVal = NAN;
  float maxVal = NAN;
  String minTs;
  String maxTs;
};

MinMaxStat statTemp, statHum, statPress;

static const uint8_t TREND_FALLING = 0;
static const uint8_t TREND_STEADY  = 1;
static const uint8_t TREND_RISING  = 2;

struct ForecastMapItem {
  const char* text;
  bool precipLikely;
};

static const ForecastMapItem zText[33] = {
  { "", false },
  { "Beständig schön.", false }, { "Schönes Wetter.", false }, { "Schön, aber weniger stabil werdend.", false },
  { "Ziemlich schön, später Schauer möglich.", true }, { "Schauer, zunehmend unbeständig.", true },
  { "Unbeständig, später Regen möglich.", true }, { "Zeitweise Regen, später schlechter.", true },
  { "Zeitweise Regen, sehr unbeständig werdend.", true }, { "Sehr unbeständig, Regen.", true },
  { "Beständig schön.", false }, { "Schönes Wetter.", false }, { "Schön, evtl. einzelne Schauer.", true },
  { "Ziemlich schön, Schauer wahrscheinlich.", true }, { "Schauer, mit sonnigen Abschnitten.", true },
  { "Wechselhaft, etwas Regen möglich.", true }, { "Unbeständig, zeitweise Regen.", true },
  { "Regen in häufigen Abständen.", true }, { "Sehr unbeständig, Regen.", true },
  { "Stürmisch, viel Regen.", true },
  { "Beständig schön.", false }, { "Schönes Wetter.", false }, { "Wetter wird schön.", false },
  { "Ziemlich schön, besser werdend.", false }, { "Ziemlich schön, früh evtl. Schauer.", true },
  { "Früh Schauer, dann besser.", true }, { "Wechselhaft, Besserung möglich.", false },
  { "Eher unbeständig, später aufklarend.", false }, { "Unbeständig, wahrscheinlich besser.", true },
  { "Unbeständig, kurze freundliche Abschnitte.", true }, { "Sehr unbeständig, zeitweise freundlicher.", true },
  { "Stürmisch, evtl. Besserung.", true }, { "Stürmisch, viel Regen.", true }
};

static uint32_t lastForecastCalcMs = 0;
static String forecastText = "Warte auf Sensor…";
static bool fcReadyCached = false;
static int fcReadyCountAtCalc = -1;
static bool fcReadyTimeWasValid = false;
static String fcReadyAtHHMM = "--:--";

static uint32_t lastSensorMs = 0;
static uint32_t lastDebugMs = 0;
static uint32_t lastSaveMs = 0;
static uint32_t lastStatsSaveMs = 0;
static bool statsDirty = false;
static bool dsPrimed = false;
static bool pendingRestart = false;
static uint32_t pendingRestartAtMs = 0;

static const uint8_t WIFI_STATE_IDLE = 0;
static const uint8_t WIFI_STATE_SCANNING = 1;
static const uint8_t WIFI_STATE_CONNECTING = 2;

static uint8_t wifiState = WIFI_STATE_IDLE;
static uint32_t wifiStateSinceMs = 0;
static uint32_t wifiNextActionMs = 0;
static uint8_t bestBssid[6] = {0};
static int32_t bestRssi = -9999;
static int32_t bestChannel = 0;
static bool bestFound = false;

static uint32_t bootCounter = 0;

static bool timeIsValid() {
  return time(nullptr) >= 1577836800;
}

static bool getLocalTm(struct tm &outTm) {
  time_t now = time(nullptr);
  if (now < 1577836800) return false;
  localtime_r(&now, &outTm);
  return true;
}

static String twoDigits(int v) {
  if (v < 10) return "0" + String(v);
  return String(v);
}

static String formatHHMM() {
  struct tm t;
  if (!getLocalTm(t)) return "--:--";
  return twoDigits(t.tm_hour) + ":" + twoDigits(t.tm_min);
}

static void formatHHMMToBuffer(char out[6]) {
  String h = formatHHMM();
  snprintf(out, 6, "%s", h.c_str());
}

static String formatStampDDMM_HHMM() {
  struct tm t;
  if (!getLocalTm(t)) return "--.--. --:--";
  return twoDigits(t.tm_mday) + "." + twoDigits(t.tm_mon + 1) + ". " + twoDigits(t.tm_hour) + ":" + twoDigits(t.tm_min);
}

static bool validTemp(float t) { return (!isnan(t) && t > -50.0f && t < 80.0f); }
static bool validHum(float h) { return (!isnan(h) && h >= 0.0f && h <= 100.0f); }
static bool validPress(float p) { return (!isnan(p) && p >= 800.0f && p <= 1200.0f); }

static float calculateDewPoint(float tempC, float hum) {
  if (!validTemp(tempC) || !validHum(hum) || hum <= 0.0f) return NAN;
  const float a = 17.62f, b = 243.12f;
  float gamma = log(hum / 100.0f) + (a * tempC) / (b + tempC);
  return (b * gamma) / (a - gamma);
}

static float getSeaLevelPressure(float P_station_hPa, float tempC) {
  if (isnan(P_station_hPa) || P_station_hPa <= 0 || !validTemp(tempC)) return NAN;
  const float h = ALTITUDE;
  float denom = tempC + (0.0065f * h) + 273.15f;
  if (denom <= 0.0f) return NAN;
  float factor = 1.0f - (0.0065f * h) / denom;
  if (factor <= 0.0f) return NAN;
  return P_station_hPa * powf(factor, -5.257f);
}

static String makeTempPath(const char* path) {
  String p(path);
  p.replace("/", "_");
  return String("/temp") + p;
}

static String makeBakPath(const char* path) {
  String p(path);
  p.replace("/", "_");
  return String("/bak") + p;
}

static bool safeWrite(const char* path, const String &content) {
  if (!fsOK) return false;

  String tempPath = makeTempPath(path);
  String bakPath  = makeBakPath(path);

  File tf = LittleFS.open(tempPath, "w");
  if (!tf) return false;
  size_t written = tf.print(content);
  tf.flush();
  tf.close();
  if (written != content.length()) {
    LittleFS.remove(tempPath);
    return false;
  }

  bool hadTarget = LittleFS.exists(path);
  if (LittleFS.exists(bakPath)) LittleFS.remove(bakPath);
  if (hadTarget && !LittleFS.rename(path, bakPath)) {
    LittleFS.remove(tempPath);
    return false;
  }

  if (!LittleFS.rename(tempPath, path)) {
    if (hadTarget && LittleFS.exists(bakPath)) LittleFS.rename(bakPath, path);
    LittleFS.remove(tempPath);
    return false;
  }

  if (LittleFS.exists(bakPath)) LittleFS.remove(bakPath);
  return true;
}

static void clearHistory() {
  for (int i = 0; i < maxPoints; i++) {
    tempHistory[i] = humHistory[i] = pressHistory[i] = NAN;
    timeHistory[i][0] = '\0';
  }
  historyIndex = 0;
  dataCount = 0;
}

static void pushHistoryPoint(const char *hhmm, float t, float h, float p) {
  snprintf(timeHistory[historyIndex], sizeof(timeHistory[historyIndex]), "%s", hhmm ? hhmm : "??:??");
  tempHistory[historyIndex] = t;
  humHistory[historyIndex] = h;
  pressHistory[historyIndex] = p;
  historyIndex = (historyIndex + 1) % maxPoints;
  if (dataCount < maxPoints) dataCount++;
}

static int startIndexChronological() {
  int start = historyIndex - dataCount;
  while (start < 0) start += maxPoints;
  return start;
}

static void buildHistoryFile(String &out) {
  out = "";
  out.reserve(2048);
  int start = startIndexChronological();
  for (int i = 0; i < dataCount; i++) {
    int idx = (start + i) % maxPoints;
    String ts = (timeHistory[idx][0] == '\0') ? "??:??" : String(timeHistory[idx]);
    String tStr = isnan(tempHistory[idx]) ? "nan" : String(tempHistory[idx], 1);
    String hStr = isnan(humHistory[idx]) ? "nan" : String((int)lroundf(humHistory[idx]));
    String pStr = isnan(pressHistory[idx]) ? "nan" : String((int)lroundf(pressHistory[idx]));
    out += ts + ";" + tStr + ";" + hStr + ";" + pStr + "\n";
  }
}

static void saveHistoryToFS() {
  if (!fsOK) return;
  String content;
  buildHistoryFile(content);
  safeWrite(HISTORY_PATH, content);
}

static void loadHistoryFromFS() {
  if (!fsOK || !LittleFS.exists(HISTORY_PATH)) return;
  File f = LittleFS.open(HISTORY_PATH, "r");
  if (!f) return;

  clearHistory();
  while (f.available()) {
    String line = f.readStringUntil('\n');
    line.trim();
    if (!line.length()) continue;
    int p1 = line.indexOf(';');
    int p2 = line.indexOf(';', p1 + 1);
    int p3 = line.indexOf(';', p2 + 1);
    if (p1 < 0 || p2 < 0 || p3 < 0) continue;

    String ts = line.substring(0, p1);
    float t = strtof(line.substring(p1 + 1, p2).c_str(), nullptr);
    float h = strtof(line.substring(p2 + 1, p3).c_str(), nullptr);
    float p = strtof(line.substring(p3 + 1).c_str(), nullptr);
    pushHistoryPoint(ts.c_str(), t, h, p);
  }
  f.close();
}

static void clearStats() { statTemp = MinMaxStat(); statHum = MinMaxStat(); statPress = MinMaxStat(); }

static bool updateMinMax(MinMaxStat &st, float v, bool isValid) {
  if (!isValid) return false;
  String ts = formatStampDDMM_HHMM();

  if (!st.initialized || isnan(st.minVal) || isnan(st.maxVal)) {
    st.initialized = true;
    st.minVal = st.maxVal = v;
    st.minTs = st.maxTs = ts;
    return true;
  }

  bool changed = false;
  if (v < st.minVal) { st.minVal = v; st.minTs = ts; changed = true; }
  if (v > st.maxVal) { st.maxVal = v; st.maxTs = ts; changed = true; }
  return changed;
}

static void updateStatsFromCurrent() {
  bool changed = false;
  changed |= updateMinMax(statTemp,  currentTempDS, validTemp(currentTempDS));
  changed |= updateMinMax(statHum,   currentHum,    validHum(currentHum));
  changed |= updateMinMax(statPress, currentPress,  validPress(currentPress));
  if (changed) statsDirty = true;
}

static void buildStatsFile(String &out) {
  out = "";
  out.reserve(512);
  auto lineFor = [&](const char* key, const MinMaxStat &s, int decimals) {
    String minV = (s.initialized && !isnan(s.minVal)) ? String(s.minVal, decimals) : "nan";
    String maxV = (s.initialized && !isnan(s.maxVal)) ? String(s.maxVal, decimals) : "nan";
    String minT = s.initialized ? s.minTs : "";
    String maxT = s.initialized ? s.maxTs : "";
    out += String(key) + ";" + minV + ";" + minT + ";" + maxV + ";" + maxT + "\n";
  };
  lineFor("TEMP", statTemp, 1);
  lineFor("HUM", statHum, 0);
  lineFor("PRESS", statPress, 0);
}

static void saveStatsToFS() {
  if (!fsOK) return;
  String content;
  buildStatsFile(content);
  if (safeWrite(STATS_PATH, content)) {
    statsDirty = false;
    lastStatsSaveMs = millis();
  }
}

static void loadStatsFromFS() {
  if (!fsOK || !LittleFS.exists(STATS_PATH)) return;
  File f = LittleFS.open(STATS_PATH, "r");
  if (!f) return;

  clearStats();
  while (f.available()) {
    String line = f.readStringUntil('\n');
    line.trim();
    if (!line.length()) continue;
    int p1 = line.indexOf(';'), p2 = line.indexOf(';', p1 + 1), p3 = line.indexOf(';', p2 + 1), p4 = line.indexOf(';', p3 + 1);
    if (p1 < 0 || p2 < 0 || p3 < 0 || p4 < 0) continue;

    String key = line.substring(0, p1);
    MinMaxStat *target = nullptr;
    if (key == "TEMP") target = &statTemp;
    else if (key == "HUM") target = &statHum;
    else if (key == "PRESS") target = &statPress;
    else continue;

    target->initialized = true;
    target->minVal = strtof(line.substring(p1 + 1, p2).c_str(), nullptr);
    target->minTs = line.substring(p2 + 1, p3);
    target->maxVal = strtof(line.substring(p3 + 1, p4).c_str(), nullptr);
    target->maxTs = line.substring(p4 + 1);
  }
  f.close();
}

static void saveBootCounter() {
  if (!fsOK) return;
  safeWrite(BOOTCOUNT_PATH, String(bootCounter) + "\n");
}

static void loadBootCounter() {
  bootCounter = 0;
  if (!fsOK || !LittleFS.exists(BOOTCOUNT_PATH)) return;
  File f = LittleFS.open(BOOTCOUNT_PATH, "r");
  if (!f) return;
  String s = f.readStringUntil('\n');
  s.trim();
  bootCounter = (uint32_t)strtoul(s.c_str(), nullptr, 10);
  f.close();
}

static const char* resetReasonToStr(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_UNKNOWN: return "UNKNOWN";
    case ESP_RST_POWERON: return "POWERON";
    case ESP_RST_EXT: return "EXTERNAL";
    case ESP_RST_SW: return "SOFTWARE";
    case ESP_RST_PANIC: return "PANIC";
    case ESP_RST_INT_WDT: return "INT_WDT";
    case ESP_RST_TASK_WDT: return "TASK_WDT";
    case ESP_RST_WDT: return "OTHER_WDT";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    case ESP_RST_SDIO: return "SDIO";
    default: return "N/A";
  }
}

static void wifiClearBest(){ bestFound=false; bestRssi=-9999; bestChannel=0; memset(bestBssid,0,sizeof(bestBssid)); }
static void wifiPickBestFromScan(int n){ wifiClearBest(); for(int i=0;i<n;i++){ if(WiFi.SSID(i)!=String(WIFI_SSID)) continue; int32_t r=WiFi.RSSI(i), ch=WiFi.channel(i); const uint8_t* b=WiFi.BSSID(i); if(!bestFound||r>bestRssi){bestFound=true;bestRssi=r;bestChannel=ch;if(b) memcpy(bestBssid,b,6);} } }

static void wifiBeginWithBestCandidate(){
  if(bestFound) WiFi.begin(WIFI_SSID,WIFI_PASSWORD,bestChannel,bestBssid,true);
  else WiFi.begin(WIFI_SSID,WIFI_PASSWORD);
  wifiState=WIFI_STATE_CONNECTING; wifiStateSinceMs=millis();
}

static void wifiStartAsyncScan(){ WiFi.scanDelete(); WiFi.scanNetworks(true,true); wifiState=WIFI_STATE_SCANNING; wifiStateSinceMs=millis(); }

static void wifiEnsureConnectedTick(){
  uint32_t now=millis();
  if(WiFi.status()==WL_CONNECTED){wifiState=WIFI_STATE_IDLE;return;}
  if(wifiState==WIFI_STATE_IDLE){ if(now<wifiNextActionMs) return; wifiStartAsyncScan(); return; }
  if(wifiState==WIFI_STATE_SCANNING){ int n=WiFi.scanComplete(); if(n==WIFI_SCAN_RUNNING) return; if(n<0){wifiState=WIFI_STATE_IDLE;wifiNextActionMs=now+5000;return;} wifiPickBestFromScan(n); WiFi.scanDelete(); wifiBeginWithBestCandidate(); return; }
  if(wifiState==WIFI_STATE_CONNECTING && (now-wifiStateSinceMs)>15000UL){ WiFi.disconnect(false,false); wifiState=WIFI_STATE_IDLE; wifiNextActionMs=now+5000; }
}

static bool wifiConnectBestBlocking(uint32_t totalTimeoutMs){
  WiFi.mode(WIFI_STA);
  if(HOSTNAME[0]!='\0') WiFi.setHostname(HOSTNAME);
  WiFi.disconnect(true,true); delay(100);
  int n=WiFi.scanNetworks(false,true); if(n>0) wifiPickBestFromScan(n); WiFi.scanDelete(); wifiBeginWithBestCandidate();
  uint32_t start=millis(); while(WiFi.status()!=WL_CONNECTED && (millis()-start)<totalTimeoutMs) delay(250);
  if(WiFi.status()==WL_CONNECTED){ wifiState=WIFI_STATE_IDLE; return true; }
  wifiState=WIFI_STATE_IDLE; wifiNextActionMs=millis()+2000; return false;
}

static void updateForecastReadyAtCacheIfNeeded(){
  if(dataCount>=12){fcReadyCached=false;fcReadyCountAtCalc=-1;fcReadyTimeWasValid=false;fcReadyAtHHMM="--:--";return;}
  bool tv=timeIsValid();
  if(fcReadyCached&&fcReadyCountAtCalc==dataCount){ if(fcReadyTimeWasValid||!tv) return; }
  fcReadyCountAtCalc=dataCount; fcReadyCached=true; fcReadyTimeWasValid=tv;
  if(!tv){ fcReadyAtHHMM="--:--"; return; }
  int remainingMin=(12-dataCount)*15;
  time_t ready=time(nullptr)+(remainingMin*60);
  struct tm rt; localtime_r(&ready,&rt);
  fcReadyAtHHMM=twoDigits(rt.tm_hour)+":"+twoDigits(rt.tm_min);
}

static uint8_t classifyTrend(float diff){ if(diff>0.5f) return TREND_RISING; if(diff<-0.5f) return TREND_FALLING; return TREND_STEADY; }
static const char* trendToStr(uint8_t t){ if(t==TREND_RISING) return "rising"; if(t==TREND_FALLING) return "falling"; return "steady"; }

static int computeZambrettiIndex(float p0,uint8_t trend,int month){
  int z=0;
  if(trend==TREND_FALLING) z=(int)floorf(127.0f-0.12f*p0);
  else if(trend==TREND_STEADY) z=(int)floorf(144.0f-0.13f*p0);
  else z=(int)floorf(185.0f-0.16f*p0);
  bool isWinter=(month==11||month==12||month==1||month==2||month==3);
  if(isWinter&&trend==TREND_FALLING) z-=1;
  if(!isWinter&&trend==TREND_RISING) z+=1;
  if(z<1)z=1; if(z>32)z=32; return z;
}

static String computeForecast(bool debugLog){
  if(!validPress(currentPress)) return "Warte auf Sensor…";
  if(dataCount<12){ updateForecastReadyAtCacheIfNeeded(); return "Sammle Daten. Prognose ab "+fcReadyAtHHMM; }
  int idx3h=historyIndex-12; while(idx3h<0) idx3h+=maxPoints; idx3h%=maxPoints;
  float p3=pressHistory[idx3h];
  if(!validPress(p3)) return "Sammle Daten. Prognose in Kürze…";
  float diff=currentPress-p3;
  uint8_t trend=classifyTrend(diff);
  int month=1; struct tm lt; if(getLocalTm(lt)) month=lt.tm_mon+1;
  int z=computeZambrettiIndex(currentPress,trend,month);
  String text=String(zText[z].text);
  if(zText[z].precipLikely && validTemp(currentTempDS) && currentTempDS<=1.5f) text += " Eher Schnee/Schneeregen möglich.";
  if(diff<=-2.0f) text += " Achtung: Sturm/Unwetter möglich.";
  if(validHum(currentHum)&&currentHum>90.0f&&trend==TREND_FALLING) text += " Hohe Luftfeuchte: Regen/Nebel wahrscheinlicher.";
  if(debugLog) Serial.printf("[Forecast] P0=%.1f P0_3h=%.1f diff=%.1f trend=%s Z=%d\n",currentPress,p3,diff,trendToStr(trend),z);
  return text;
}

static void updateForecastIfDue(bool force,bool debugLog){ uint32_t now=millis(); if(!force&&(now-lastForecastCalcMs)<60000UL) return; lastForecastCalcMs=now; forecastText=computeForecast(debugLog); }

static void measureSensors(){
  rssiValue=(WiFi.status()==WL_CONNECTED)?WiFi.RSSI():0;
  if(!dsPrimed){ ds18b20.requestTemperatures(); dsPrimed=true; }
  else {
    float t=ds18b20.getTempCByIndex(0);
    currentTempDS=(t>-127.0f&&t<125.0f&&validTemp(t))?t:NAN;
    ds18b20.requestTemperatures();
  }

  if(bmeOK){
    float h=bme.readHumidity();
    float p_station=bme.readPressure()/100.0f;
    float t_bme=bme.readTemperature();
    float t_for_p0=validTemp(currentTempDS)?currentTempDS:t_bme;
    float p0=getSeaLevelPressure(p_station,t_for_p0);
    currentHum=validHum(h)?h:NAN;
    currentPress=validPress(p0)?p0:NAN;
  } else {
    currentHum=NAN; currentPress=NAN;
  }

  updateStatsFromCurrent();
}

static void debugEvery2s(){ uint32_t now=millis(); if(now-lastDebugMs<2000UL) return; lastDebugMs=now; Serial.println("[2s] T="+String(validTemp(currentTempDS)?String(currentTempDS,1):"NAN")+"C H="+String(validHum(currentHum)?String(currentHum,0):"NAN")+"% P0="+String(validPress(currentPress)?String(currentPress,0):"NAN")+"hPa RSSI="+String(rssiValue)); }

static void saveHistoryTick(){
  if(!timeIsValid() || !validPress(currentPress)) return;
  char hhmm[6]; formatHHMMToBuffer(hhmm);
  float t=validTemp(currentTempDS)?currentTempDS:NAN;
  float h=validHum(currentHum)?currentHum:NAN;
  pushHistoryPoint(hhmm,t,h,currentPress);
  updateForecastReadyAtCacheIfNeeded();
  if(fsOK){ saveHistoryToFS(); saveStatsToFS(); }
  updateForecastIfDue(true,true);
}

static String htmlEscape(const String &in){ String s=in; s.replace("&","&amp;"); s.replace("<","&lt;"); s.replace(">","&gt;"); s.replace("\"","&quot;"); s.replace("'","&#39;"); return s; }

static void buildHistoryJson(String &labels,String &tArr,String &hArr,String &pArr){
  labels="["; tArr="["; hArr="["; pArr="[";
  int start=startIndexChronological();
  for(int i=0;i<dataCount;i++){
    int idx=(start+i)%maxPoints;
    String ts=(timeHistory[idx][0]=='\0')?"??:??":String(timeHistory[idx]);
    labels += "\""+ts+"\"";
    tArr += isnan(tempHistory[idx])?"null":String(tempHistory[idx],1);
    hArr += isnan(humHistory[idx])?"null":String((int)lroundf(humHistory[idx]));
    pArr += isnan(pressHistory[idx])?"null":String((int)lroundf(pressHistory[idx]));
    if(i!=dataCount-1){ labels += ","; tArr += ","; hArr += ","; pArr += ","; }
  }
  labels += "]"; tArr += "]"; hArr += "]"; pArr += "]";
}

static String fmtTempUI(float v){ return isnan(v)?"--.-":String(v,1);} 
static String fmtHumUI(float v){ return isnan(v)?"--":String((int)lroundf(v)); }
static String fmtPressUI(float v){ return isnan(v)?"--":String((int)lroundf(v)); }
static String fmtStatVal(const MinMaxStat &s,int decimals,const char* unit,bool isMin){ if(!s.initialized) return "--"; float v=isMin?s.minVal:s.maxVal; if(isnan(v)) return "--"; return String(v,decimals)+" "+unit; }
static String fmtStatTs(const MinMaxStat &s,bool isMin){ if(!s.initialized) return ""; return isMin?s.minTs:s.maxTs; }

static void handleRoot(){
  updateForecastIfDue(false,false);
  String labels,tArr,hArr,pArr; buildHistoryJson(labels,tArr,hArr,pArr);
  String nowHHMM=formatHHMM();
  String fc=htmlEscape(forecastText);
  String tempBig=fmtTempUI(currentTempDS), humVal=fmtHumUI(currentHum), pressVal=fmtPressUI(currentPress);
  String rssiStr=(WiFi.status()==WL_CONNECTED)?String(rssiValue):String("--");

  String sTempMin=fmtStatVal(statTemp,1,"°C",true), sTempMax=fmtStatVal(statTemp,1,"°C",false);
  String sHumMin=fmtStatVal(statHum,0,"%",true), sHumMax=fmtStatVal(statHum,0,"%",false);
  String sPressMin=fmtStatVal(statPress,0,"hPa",true), sPressMax=fmtStatVal(statPress,0,"hPa",false);
  String sTempMinTs=htmlEscape(fmtStatTs(statTemp,true)), sTempMaxTs=htmlEscape(fmtStatTs(statTemp,false));
  String sHumMinTs=htmlEscape(fmtStatTs(statHum,true)), sHumMaxTs=htmlEscape(fmtStatTs(statHum,false));
  String sPressMinTs=htmlEscape(fmtStatTs(statPress,true)), sPressMaxTs=htmlEscape(fmtStatTs(statPress,false));

  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/html; charset=utf-8", "");
  server.sendContent("<!doctype html><html lang='de'><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'><meta http-equiv='refresh' content='"+String(UI_AUTO_REFRESH_S)+"'><title>Wetterstation</title><script src='https://cdn.jsdelivr.net/npm/chart.js'></script><style>:root{--bg:#0b1220;--card:#121c2f;--text:#e7eefc;--muted:#a6b3d1;--accent:#4aa3ff;}body{margin:0;font-family:system-ui,-apple-system,Segoe UI,Roboto,Arial,sans-serif;background:var(--bg);color:var(--text);} .wrap{max-width:920px;margin:0 auto;padding:14px;} .top{display:flex;gap:12px;flex-wrap:wrap;align-items:stretch;} .big{flex:2;min-width:240px;background:var(--card);border-radius:16px;padding:16px;box-shadow:0 8px 24px rgba(0,0,0,.25);} .big .label{color:var(--muted);font-size:14px;} .big .val{font-size:54px;line-height:1.05;margin-top:6px;font-weight:700;letter-spacing:-1px;} .cards{flex:1;min-width:220px;display:grid;grid-template-columns:1fr;gap:12px;} .card{background:var(--card);border-radius:16px;padding:14px;box-shadow:0 8px 24px rgba(0,0,0,.25);} .card .label{color:var(--muted);font-size:14px;} .card .val{font-size:28px;margin-top:6px;font-weight:700;} .fc{margin-top:12px;background:var(--card);border-radius:16px;padding:14px;box-shadow:0 8px 24px rgba(0,0,0,.25);} .fc .label{color:var(--muted);font-size:14px;margin-bottom:6px;} .fc .txt{font-size:16px;line-height:1.35;} .controls{margin-top:12px;display:flex;gap:10px;flex-wrap:wrap;align-items:center;} .btn{border:0;border-radius:12px;padding:10px 12px;background:#1b2a46;color:var(--text);font-weight:700;cursor:pointer;} .btn.active{background:var(--accent);color:#061021;} .stats{margin-top:12px;background:var(--card);border-radius:16px;padding:14px;box-shadow:0 8px 24px rgba(0,0,0,.25);} .stats .row{display:flex;gap:12px;flex-wrap:wrap;} .statBox{flex:1;min-width:220px;background:#0f1729;border-radius:14px;padding:12px;} .statBox .h{color:var(--muted);font-size:13px;margin-bottom:6px;} .statBox .v{font-size:18px;font-weight:800;} .statBox .t{color:var(--muted);font-size:13px;margin-top:4px;} .chartWrap{margin-top:12px;background:var(--card);border-radius:16px;padding:12px;box-shadow:0 8px 24px rgba(0,0,0,.25);} canvas{width:100%!important;height:320px!important;} .footer{margin-top:12px;color:var(--muted);font-size:13px;display:flex;justify-content:space-between;gap:10px;flex-wrap:wrap;} .footer a{color:var(--muted);text-decoration:none;border-bottom:1px dotted var(--muted);}</style></head><body><div class='wrap'>");
  server.sendContent("<div class='top'><div class='big'><div class='label'>Au&szlig;entemperatur</div><div class='val'>"+tempBig+"&deg;C</div></div><div class='cards'><div class='card'><div class='label'>Feuchte</div><div class='val'>"+humVal+" %</div></div><div class='card'><div class='label'>Druck (NN)</div><div class='val'>"+pressVal+" hPa</div></div></div></div>");
  server.sendContent("<div class='fc'><div class='label'>Forecast / Tendenz</div><div class='txt' id='fcTxt'>"+fc+"</div></div>");
  server.sendContent("<div class='controls'><button class='btn active' id='bTemp' onclick=\"setMode('temp')\">TEMP</button><button class='btn' id='bHum' onclick=\"setMode('hum')\">FEUCHTE</button><button class='btn' id='bPress' onclick=\"setMode('press')\">DRUCK</button></div>");
  server.sendContent("<div class='stats'><div class='row'><div class='statBox'><div class='h'>Minimum</div><div class='v' id='minVal'></div><div class='t' id='minTs'></div></div><div class='statBox'><div class='h'>Maximum</div><div class='v' id='maxVal'></div><div class='t' id='maxTs'></div></div></div></div><div class='chartWrap'><canvas id='c'></canvas></div>");
  server.sendContent("<div class='footer'><div>RSSI: "+rssiStr+" dBm</div><div>Uhr: "+nowHHMM+"</div><div><a href='/reset'>Reset</a></div></div>");
  server.sendContent("<script>const labels="+labels+"; const series={temp:"+tArr+",hum:"+hArr+",press:"+pArr+"}; const stats={temp:{min:'"+htmlEscape(sTempMin)+"',minTs:'"+sTempMinTs+"',max:'"+htmlEscape(sTempMax)+"',maxTs:'"+sTempMaxTs+"'},hum:{min:'"+htmlEscape(sHumMin)+"',minTs:'"+sHumMinTs+"',max:'"+htmlEscape(sHumMax)+"',maxTs:'"+sHumMaxTs+"'},press:{min:'"+htmlEscape(sPressMin)+"',minTs:'"+sPressMinTs+"',max:'"+htmlEscape(sPressMax)+"',maxTs:'"+sPressMaxTs+"'}}; let mode='temp'; const ctx=document.getElementById('c').getContext('2d'); const chart=new Chart(ctx,{type:'line',data:{labels:labels,datasets:[{label:'Temperatur (°C)',data:series.temp,fill:false,tension:0.2}]},options:{responsive:true,maintainAspectRatio:false,plugins:{legend:{display:true}},scales:{x:{ticks:{maxRotation:0}},y:{beginAtZero:false}}}}); function setActiveButtons(){document.getElementById('bTemp').classList.toggle('active',mode==='temp');document.getElementById('bHum').classList.toggle('active',mode==='hum');document.getElementById('bPress').classList.toggle('active',mode==='press');} function applyStats(){const s=stats[mode];document.getElementById('minVal').textContent=s.min||'--';document.getElementById('minTs').textContent=s.minTs||'';document.getElementById('maxVal').textContent=s.max||'--';document.getElementById('maxTs').textContent=s.maxTs||'';} function setMode(m){mode=m;chart.data.datasets[0].data=series[m];chart.data.datasets[0].label=(m==='temp'?'Temperatur (°C)':(m==='hum'?'Feuchte (%)':'Druck (hPa NN)'));chart.update();setActiveButtons();applyStats();} applyStats();</script></div></body></html>");
}

static void handleApi(){
  updateForecastIfDue(false,false);
  float dp=calculateDewPoint(currentTempDS,currentHum);
  float tOut=validTemp(currentTempDS)?currentTempDS:0.0f;
  int hOut=validHum(currentHum)?(int)lroundf(currentHum):0;
  int pOut=validPress(currentPress)?(int)lroundf(currentPress):0;
  float dOut=!isnan(dp)?dp:0.0f;
  String fc=forecastText; if(fc.length()==0) fc="Warte auf Sensor…"; fc.replace("\"","'");
  char buf[512]; snprintf(buf,sizeof(buf),"{\"temp\":%.1f,\"hum\":%d,\"press\":%d,\"dp\":%.1f,\"fc\":\"%s\"}",tOut,hOut,pOut,dOut,fc.c_str());
  server.send(200,"application/json; charset=utf-8",buf);
}

static void handleSet(){
  if(!server.hasArg("reset")||server.arg("reset")!="1"){ server.send(400,"text/plain; charset=utf-8","Bad Request"); return; }
  bool okT=validTemp(currentTempDS), okH=validHum(currentHum), okP=validPress(currentPress);
  if(!okT&&!okH&&!okP){ server.send(400,"text/plain; charset=utf-8","Bad Request"); return; }
  String ts=formatStampDDMM_HHMM();
  if(okT){ statTemp.initialized=true; statTemp.minVal=statTemp.maxVal=currentTempDS; statTemp.minTs=statTemp.maxTs=ts; } else statTemp=MinMaxStat();
  if(okH){ statHum.initialized=true; statHum.minVal=statHum.maxVal=currentHum; statHum.minTs=statHum.maxTs=ts; } else statHum=MinMaxStat();
  if(okP){ statPress.initialized=true; statPress.minVal=statPress.maxVal=currentPress; statPress.minTs=statPress.maxTs=ts; } else statPress=MinMaxStat();
  statsDirty=true;
  if(fsOK) saveStatsToFS();
  server.send(200,"text/plain; charset=utf-8","Reset OK");
}

static void handleReset(){
  if(fsOK){ if(LittleFS.exists(STATS_PATH)) LittleFS.remove(STATS_PATH); if(LittleFS.exists(HISTORY_PATH)) LittleFS.remove(HISTORY_PATH); }
  server.send(200,"text/plain; charset=utf-8","Rebooting...");
  pendingRestart=true; pendingRestartAtMs=millis()+250;
}

static void setupTimeNTP(){ configTzTime(TZ_INFO,NTP_SERVER); uint32_t start=millis(); while(!timeIsValid()&&(millis()-start)<8000UL) delay(250); }

static void setupFS(){ fsOK=LittleFS.begin(); if(!fsOK){ Serial.println("[FS] LittleFS mount FAILED (Webserver läuft ohne Persistenz)."); return; } Serial.println("[FS] LittleFS mount OK."); }

static void setupBME(){ Wire.begin(); if(bme.begin(0x76)){bmeOK=true;Serial.println("[BME280] init OK @0x76");} else if(bme.begin(0x77)){bmeOK=true;Serial.println("[BME280] init OK @0x77");} else {bmeOK=false;Serial.println("[BME280] init FAILED (Feuchte/Druck bleiben NAN).");} }

static void setupDS(){ ds18b20.begin(); ds18b20.setWaitForConversion(false); dsPrimed=false; Serial.printf("[DS18B20] init OK (devices=%d, non-blocking)\n",(int)ds18b20.getDeviceCount()); }

static void setupWeb(){ server.on("/",HTTP_GET,handleRoot); server.on("/api",HTTP_GET,handleApi); server.on("/set",HTTP_GET,handleSet); server.on("/reset",HTTP_GET,handleReset); server.begin(); Serial.println("[WEB] Server started on port 80."); }

static void printBanner(){
  Serial.println(); Serial.println("==============================================");
  Serial.println(String("ESP32 Outdoor-Wetterstation – Version ")+FW_VERSION);
  Serial.println(String("Build: ")+__DATE__+" "+__TIME__); Serial.println("----------------------------------------------");
  Serial.println(String("WiFi: ")+(WiFi.status()==WL_CONNECTED?"CONNECTED":"NOT CONNECTED"));
  if(WiFi.status()==WL_CONNECTED){ Serial.println(String("IP: ")+WiFi.localIP().toString()); Serial.println(String("RSSI: ")+String(WiFi.RSSI())+" dBm"); }
  else { Serial.println("IP: -"); Serial.println("RSSI: -"); }
  Serial.println(String("Time valid: ")+(timeIsValid()?"YES":"NO"));
  Serial.println(String("FS: ")+(fsOK?"OK":"DISABLED"));
  Serial.println(String("BME280: ")+(bmeOK?"OK":"FAILED"));
  Serial.printf("BootCounter: %lu\n", (unsigned long)bootCounter);
  Serial.printf("Reset reason: %s\n", resetReasonToStr(esp_reset_reason()));
  Serial.println("==============================================");
}

void setup(){
  Serial.begin(115200); delay(50);
  clearHistory(); clearStats(); updateForecastReadyAtCacheIfNeeded();

  wifiConnectBestBlocking(15000UL);
  setupTimeNTP();
  setupFS();

  if(fsOK){
    loadHistoryFromFS();
    loadStatsFromFS();
    loadBootCounter();
    bootCounter++;
    saveBootCounter();
  }

  updateForecastReadyAtCacheIfNeeded();
  setupDS(); setupBME();
  measureSensors();
  updateForecastIfDue(true,true);
  setupWeb();
  printBanner();
}

void loop(){
  server.handleClient();
  if(pendingRestart && millis()>=pendingRestartAtMs) ESP.restart();

  wifiEnsureConnectedTick();

  uint32_t now=millis();
  if(now-lastSensorMs>=SENSOR_INTERVAL_MS){
    lastSensorMs=now;
    measureSensors();
    debugEvery2s();
    updateForecastIfDue(false,true);
  }

  if(now-lastSaveMs>=HISTORY_SAVE_INTERVAL_MS){
    lastSaveMs=now;
    saveHistoryTick();
  }

  if(fsOK && statsDirty && (now-lastStatsSaveMs>=STATS_SAVE_INTERVAL_MS)) {
    saveStatsToFS();
  }
}
