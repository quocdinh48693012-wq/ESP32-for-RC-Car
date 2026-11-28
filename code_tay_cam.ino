// Separate ADC-based RPM edition. Pair only with the matching RC_ADC_RPM sketch.
// ESP32 NodeMCU-32S / Arduino-ESP32 Core 3.x
#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include <Adafruit_SSD1306.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_system.h>
#include <string.h>

#include <stdint.h>
#include <cmath>
#include <algorithm>

constexpr uint32_t PACKET_MAGIC = 0x52435633;
constexpr uint32_t LINK_TIMEOUT_MS = 300;
constexpr uint32_t NEUTRAL_HOLD_MS = 2000;
constexpr int SETTLE_SAMPLES = 50, CENTER_SAMPLES = 200;
constexpr float FILTER_ALPHA = 0.4f;

struct ControlPacket {
  uint32_t magic, session, sequence;
  uint16_t raw[2], filtered[2], center[2];
  uint16_t reserved;      // Always zero; protocol V3 requires matching TX and RX
  int16_t steer;          // -1000 right ... +1000 left
  int16_t throttle;       // -1000 brake/reverse, 0 neutral, +1000 forward
  uint8_t ready, neutral; // neutral means trigger physically near calibrated center
};
static_assert(sizeof(ControlPacket) == 32, "Packet layout mismatch");

enum CalibState : uint8_t { WAIT_MOVE, WAIT_RETURN, MEASURE_CENTER, READY };
struct Axis {
  int expected, window, spread, deadband;
  int raw = 0, center = 0;
  float filtered = 0;
  CalibState state = WAIT_MOVE;
  uint32_t sum = 0;
  int count = 0, lo = 4095, hi = 0, settle = 0;
  uint32_t retries = 0;
  Axis(int e, int w, int s, int db): expected(e), window(w), spread(s), deadband(db), center(e), filtered(e) {}
  void resetSamples() { sum=0; count=0; lo=4095; hi=0; settle=0; }
  void update(int value) {
    raw=value;
    filtered += FILTER_ALPHA * (raw-filtered);
    const bool returned=std::abs(raw-expected)<=window;
    switch(state) {
      case WAIT_MOVE:
        if(std::abs(raw-expected)>=std::max(350,window+150)) state=WAIT_RETURN;
        break;
      case WAIT_RETURN:
        if(returned) { resetSamples(); state=MEASURE_CENTER; }
        break;
      case MEASURE_CENTER:
        if(!returned) { ++retries; resetSamples(); state=WAIT_RETURN; break; }
        // Allow EMA to settle after the trigger/wheel returns before measuring center.
        if(settle<SETTLE_SAMPLES) { ++settle; break; }
        {
          const int sample=(int)std::lround(filtered);
          lo=std::min(lo,sample); hi=std::max(hi,sample);
          if(hi-lo>spread) { ++retries; resetSamples(); break; }
          sum+=sample; ++count;
        }
        if(count>=CENTER_SAMPLES) { center=(sum+count/2)/count; filtered=center; state=READY; }
        break;
      case READY: break;
    }
  }
  bool neutral() const {
    return state==READY && std::abs(raw-center)<=deadband &&
           std::fabs(filtered-center)<=deadband;
  }
};
inline int16_t steerCommand(const Axis &a) {
  if(a.state!=READY) return 0;
  float lower=a.center-a.deadband, upper=a.center+a.deadband, cmd=0;
  if(a.filtered<lower) cmd=-1000*(lower-a.filtered)/lower;
  else if(a.filtered>upper) cmd=1000*(a.filtered-upper)/(4095-upper);
  return (int16_t)std::lround(std::max(-1000.0f,std::min(1000.0f,cmd)));
}
inline int16_t throttleCommand(const Axis &a) {
  if(a.state!=READY) return 0;
  const float lower=a.center-a.deadband, upper=a.center+a.deadband;
  if(lower<=0 || upper>=4095) return 0;
  float cmd=0;
  // Raw and filtered values must agree on direction. Release cuts drive
  // immediately; EMA from the previous direction cannot keep driving.
  if(a.raw<lower && a.filtered<lower)
    cmd=1000*(lower-a.filtered)/lower;
  else if(a.raw>upper && a.filtered>upper)
    cmd=-1000*(a.filtered-upper)/(4095-upper);
  return (int16_t)std::lround(std::max(-1000.0f,std::min(1000.0f,cmd)));
}
inline bool validPacket(const ControlPacket &p) {
  if(p.magic!=PACKET_MAGIC || p.ready>1 || p.neutral>1 || p.reserved!=0 ||
     p.steer < -1000 || p.steer >1000 || p.throttle < -1000 || p.throttle>1000) return false;
  for(int i=0;i<2;i++) {
    if(p.raw[i]>4095 || p.filtered[i]>4095 || p.center[i]<100 || p.center[i]>3995) return false;
  }
  if(!p.ready && (p.steer!=0 || p.throttle!=0 || p.neutral)) return false;
  if(p.neutral && p.throttle!=0) return false;
  return true;
}
struct ArmGate {
  bool armed=false, timing=false;
  uint32_t since=0;
  void reset() { armed=false; timing=false; }
  void update(bool active, bool neutral, uint32_t now) {
    if(!active) { reset(); return; }
    if(armed) return;
    if(!neutral) { timing=false; return; }
    if(!timing) { since=now; timing=true; }
    if((uint32_t)(now-since)>=NEUTRAL_HOLD_MS) armed=true;
  }
};
inline int steeringPulse(int command, int minUs, int centerUs, int maxUs, bool reverse) {
  command=std::max(-1000,std::min(1000,command));
  if(reverse) command=-command;
  return centerUs+command*(command>=0 ? maxUs-centerUs : centerUs-minUs)/1000;
}
inline int escPulse(int command) { return 1500+std::max(-1000,std::min(1000,command))*500/1000; }

// Modular sequence comparison: handles uint32 wrap, rejects duplicate/old packets.
inline bool newerSequence(uint32_t current, uint32_t previous) {
  const uint32_t difference=current-previous;
  return difference!=0 && difference<0x80000000UL;
}
// Once timed out, old data must not become fresh again when millis wraps.
struct LinkFreshness {
  bool alive=false;
  uint32_t generation=0;
  bool update(bool seen,uint32_t receivedGeneration,uint32_t at,uint32_t now) {
    if(seen && receivedGeneration!=generation) {
      generation=receivedGeneration; alive=true;
    }
    if(!seen || (uint32_t)(now-at)>LINK_TIMEOUT_MS) alive=false;
    return alive;
  }
};


#include <Arduino.h>
#include <stdarg.h>
#include <stdio.h>
// Set false for quiet operation. Fixed stack buffer, no String/heap allocation here.
constexpr bool DEBUG_LOG = true;
inline void logLine(const char *format, ...) {
  if(!DEBUG_LOG) return;
  char text[128];
  va_list args; va_start(args,format);
  int n=vsnprintf(text,sizeof(text),format,args); va_end(args);
  // Drop a log rather than wait for room in the serial TX buffer.
  if(n>0 && n<(int)sizeof(text) && Serial.availableForWrite()>=n)
    Serial.write((const uint8_t*)text,n);
}



constexpr uint8_t TRIM_PIN=32;
constexpr int TRIM_CENTER_ADC=2048, TRIM_DEADBAND_ADC=40;
constexpr int TRIM_LIMIT_US=150, TRIM_UPDATE_US=2;
constexpr float TRIM_ALPHA=0.15f;
constexpr bool REVERSE_TRIM=false;
// Keep these three values consistent with the RX steering configuration.
constexpr int STEER_TOTAL_DEG=180, STEER_REDUCTION_DEG=35;
constexpr int STEER_DELTA_US=(STEER_REDUCTION_DEG*2000+STEER_TOTAL_DEG/2)/STEER_TOTAL_DEG;
constexpr int STEER_HALF_US=1000-STEER_DELTA_US;
constexpr bool RX_REVERSE_STEERING=true;
static_assert(STEER_HALF_US>TRIM_LIMIT_US, "Trim exceeds steering range");
float trimFiltered=TRIM_CENTER_ADC;
int trimUs=0;

int trimFromAdc(int adc) {
  const int offset=adc-TRIM_CENTER_ADC;
  if (std::abs(offset)<=TRIM_DEADBAND_ADC) return 0;
  const int span=offset>0 ? 4095-TRIM_CENTER_ADC : TRIM_CENTER_ADC;
  int value=(std::abs(offset)-TRIM_DEADBAND_ADC)*TRIM_LIMIT_US /
            (span-TRIM_DEADBAND_ADC);
  if (offset<0) value=-value;
  return REVERSE_TRIM ? -value : value;
}

int16_t steeringWithTrim(int command, int offsetUs) {
  int correction=(int)std::lround(offsetUs*1000.0f/STEER_HALF_US);
  if (RX_REVERSE_STEERING) correction=-correction;
  // Offset is greatest at neutral and fades to zero at both endpoints.
  return command+correction*(1000-std::abs(command))/1000;
}

enum class DisplayMode : uint8_t { Drive, Reverse };
constexpr uint32_t MODE_DEBOUNCE_MS=100;
DisplayMode shownMode=DisplayMode::Drive, pendingMode=DisplayMode::Drive;
uint32_t pendingModeMs=0;
void updateDisplayMode(int throttle, uint32_t now) {
  const DisplayMode requested=throttle>0 ? DisplayMode::Drive :
                              throttle<0 ? DisplayMode::Reverse : shownMode;
  if (requested!=pendingMode) {
    pendingMode=requested;
    pendingModeMs=now;
  }
  if (now-pendingModeMs>=MODE_DEBOUNCE_MS) shownMode=pendingMode;
}

constexpr uint8_t ADC_PINS[2]={35,34}; // steering / throttle
constexpr uint8_t LED_PIN=2, WIFI_CHANNEL=1;
constexpr uint8_t LED_ON=HIGH; // change to LOW if your board LED is active-low
const uint8_t BROADCAST[6]={255,255,255,255,255,255};
// Axis(expected center, calibration return window, allowed spread, running deadband)
Axis axes[2]={Axis(1825,200,100,80),Axis(2070,180,60,130)};
const char *names[2]={"LAI","GA"};
bool radioReady=false;
uint32_t sessionId=0, sequence=0, errors=0;
uint32_t lastSample=0, lastSend=0, lastPrint=0;
ControlPacket outgoing={};
bool announcedReady=false;
// Gói dòng điện gửi từ xe về tay cầm, độc lập với gói điều khiển.
struct CurrentPacket {
  uint32_t magic, session, controlSequence;
  float amps;
  uint32_t estimatedRpm; // Command estimate, NOT a physical speed measurement.
  uint32_t flags; // AMPS_OK marks a valid current reading.
};
constexpr uint32_t AMPS_OK=1;
constexpr uint32_t MAX_ESTIMATED_RPM=15000;
constexpr uint32_t CURRENT_MAGIC = 0x52504D31;
static_assert(sizeof(CurrentPacket) == 24, "CurrentPacket size");

portMUX_TYPE currentMux = portMUX_INITIALIZER_UNLOCKED;
CurrentPacket latestCurrent = {};
bool haveCurrent = false;
uint32_t currentReceivedMs = 0;
bool controlsCalibrated = false;
CalibState displayedCalibration[2]={WAIT_MOVE,WAIT_MOVE};
int displayedTrimUs=0;
DisplayMode displayedMode=DisplayMode::Drive;
constexpr uint32_t TELEMETRY_TIMEOUT_MS=2000;

constexpr uint32_t DIAGNOSTIC_MS = 1000;
struct RadioDiagnostics {
  uint32_t packets=0, rejected=0, lastMs=0, maxGapMs=0, lost=0;
  int rssi=0;
  bool seen=false, expired=false, hasRssi=false;

  // Caller holds the radio state lock. No printing from callbacks.
  void accept(uint32_t now, const esp_now_recv_info_t *info, uint32_t timeout) {
    if (seen) {
      const uint32_t gap=now-lastMs;
      maxGapMs=std::max(maxGapMs,gap);
      if (gap>timeout && !expired) ++lost;
    }
    ++packets;
    lastMs=now;
    seen=true;
    expired=false;
    hasRssi=info->rx_ctrl!=nullptr;
    if (hasRssi) rssi=info->rx_ctrl->rssi;
  }
  void check(uint32_t now, uint32_t timeout) {
    if (seen && !expired && now-lastMs>timeout) {
      ++lost;
      expired=true;
    }
  }
};
RadioDiagnostics radioStats;
uint32_t diagnosticMs=0, sendAttempts=0, sendFailures=0;

void reportRadio(uint32_t now) {
  if (now-diagnosticMs<DIAGNOSTIC_MS) return;
  const uint32_t elapsed=now-diagnosticMs;
  diagnosticMs=now;
  portENTER_CRITICAL(&currentMux);
  radioStats.check(millis(),TELEMETRY_TIMEOUT_MS);
  const RadioDiagnostics snapshot=radioStats;
  radioStats.packets=0;
  const uint32_t age=snapshot.seen ? millis()-snapshot.lastMs : 0;
  portEXIT_CRITICAL(&currentMux);
  logLine("[LINK TX] tx=%.1f/s rx=%.1f/s err=%lu lost=%lu reject=%lu\n",
    sendAttempts*1000.0/elapsed,snapshot.packets*1000.0/elapsed,
    (unsigned long)sendFailures,(unsigned long)snapshot.lost,(unsigned long)snapshot.rejected);
  logLine("[LINK TX] seen=%u gapMax=%lums age=%lums RSSI=%s%d dBm\n",
    snapshot.seen,(unsigned long)snapshot.maxGapMs,(unsigned long)age,
    snapshot.hasRssi ? "" : "NA/",snapshot.rssi);
  sendAttempts=sendFailures=0;
}


const char *calibrationHint(uint8_t state, bool steering) {
  switch (state) {
    case WAIT_MOVE: return steering ? "xoay vo lang" : "bop co";
    case WAIT_RETURN: return "tha ve tam";
    case MEASURE_CENTER: return "giu yen";
    case READY: return "xong";
    default: return "?";
  }
}

// Tác vụ OLED riêng để việc cập nhật màn hình không làm chậm gửi lệnh ga/lái.
void oledTask(void *) {
  Adafruit_SSD1306 oled(128, 64, &Wire, -1);
  uint8_t address = 0;
  if (Wire.begin(21, 22)) {
    for (uint8_t candidate = 0x3C; candidate <= 0x3D; ++candidate) {
      Wire.beginTransmission(candidate);
      if (Wire.endTransmission() == 0) { address = candidate; break; }
    }
  }
  if (address && oled.begin(SSD1306_SWITCHCAPVCC, address, false, false)) {
    logLine("OLED OK: 0x%02X\n", address);
    oled.setTextColor(SSD1306_WHITE);
    bool readyShown = false;
    for (;;) {
      portENTER_CRITICAL(&currentMux);
      const bool ready = controlsCalibrated;
      const CalibState steeringState=displayedCalibration[0];
      const CalibState throttleState=displayedCalibration[1];
      const bool fresh = haveCurrent && millis() - currentReceivedMs <= TELEMETRY_TIMEOUT_MS;
      const CurrentPacket packet=latestCurrent;
      const int trim=displayedTrimUs;
      const DisplayMode mode=displayedMode;
      portEXIT_CRITICAL(&currentMux);
      oled.clearDisplay();
      if (!ready || !readyShown) {
        oled.setTextSize(2);
        if (ready) {
          oled.setCursor(0, 24);
          oled.print("Ready");
        } else {
          oled.setCursor(0, 8);
          oled.print("Calib mode");
          oled.setTextSize(1);
          oled.setCursor(0, 34);
          oled.printf("Lai: %s",calibrationHint(steeringState,true));
          oled.setCursor(0, 48);
          oled.printf("Ga:  %s",calibrationHint(throttleState,false));
        }
        oled.display();
        readyShown = ready;
        vTaskDelay(pdMS_TO_TICKS(ready ? 1500 : 250));
        continue;
      }
      oled.setTextSize(1);
      oled.setCursor(0, 4);
      oled.println(mode==DisplayMode::Drive ? "DRIVE MODE" : "REVERSE MODE");
      oled.setCursor(0, 24);
      if (fresh && (packet.flags & AMPS_OK)) {
        oled.printf("Current: %+.2f A",packet.amps);
        oled.setCursor(0, 38);
        oled.printf("RPM est: %lu",(unsigned long)packet.estimatedRpm);
      } else {
        oled.print("waiting for signal");
        if (fresh) {
          oled.setCursor(0, 36);
          oled.print("Cho moc 0 A");
        }
      }
      oled.setCursor(0, 52);
      if (trim>0) oled.printf("TRIM +%d us",trim);
      else oled.printf("TRIM %d us",trim);
      oled.display();
      vTaskDelay(pdMS_TO_TICKS(100));
    }
  }
  logLine("OLED: kiem tra VCC, GND, SDA21, SCL22\n");
  vTaskDelete(nullptr);
}

void onCurrent(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (!info || !data) return;
  CurrentPacket packet={};
  if (len==sizeof(packet)) memcpy(&packet,data,sizeof(packet));
  portENTER_CRITICAL(&currentMux);
  if (len!=sizeof(packet) || packet.magic!=CURRENT_MAGIC ||
      packet.session!=sessionId || packet.estimatedRpm>MAX_ESTIMATED_RPM ||
      ((packet.flags & AMPS_OK) && !std::isfinite(packet.amps)) ||
      (haveCurrent && !newerSequence(packet.controlSequence,latestCurrent.controlSequence))) {
    ++radioStats.rejected;
  } else {
    latestCurrent=packet;
    currentReceivedMs=millis();
    haveCurrent=true;
    radioStats.accept(currentReceivedMs,info,TELEMETRY_TIMEOUT_MS);
  }
  portEXIT_CRITICAL(&currentMux);
}

void printCurrent() {
  // Chỉ in ở vòng lặp chính. Quá hạn thì bỏ giá trị cũ.
  portENTER_CRITICAL(&currentMux);
  const bool fresh = haveCurrent && millis() - currentReceivedMs <= TELEMETRY_TIMEOUT_MS;
  const CurrentPacket packet = latestCurrent;
  portEXIT_CRITICAL(&currentMux);
  static bool signReported=false;
  const bool positiveReverse=fresh && (packet.flags & AMPS_OK) &&
                             shownMode==DisplayMode::Reverse && packet.amps>0;
  if (positiveReverse && !signReported)
    logLine("[CURRENT] Reverse command, measured current positive: %+.3f A\n",packet.amps);
  signReported=positiveReverse;
  if (fresh && (packet.flags & AMPS_OK))
    logLine("[DONG TU XE] I=%+.3f A | RPM est=%lu | goi=%lu\n", packet.amps, (unsigned long)packet.estimatedRpm, (unsigned long)packet.controlSequence);
  else if (fresh)
    logLine("[DONG TU XE] DA NHAN GOI, RX CHUA CO MOC 0 A\n");
  else
    logLine("[DONG TU XE] CHO DU LIEU\n");
}

// Median of nine reads rejects isolated ADC spikes. Analog voltage must still be valid.
int readADCStable(uint8_t pin) {
  int values[9];
  analogRead(pin); // discard first reading after channel switch
  for(int i=0;i<9;i++) values[i]=analogRead(pin);
  std::sort(values,values+9);
  return values[4];
}
const char *stateName(CalibState s) {
  switch(s) {
    case WAIT_MOVE: return "CHO_XOAY/BOP";
    case WAIT_RETURN: return "CHO_THA_VE_TAM";
    case MEASURE_CENTER: return "DANG_DO_TAM";
    case READY: return "XONG";
  }
  return "?";
}

bool initRadio() {
  WiFi.mode(WIFI_STA); WiFi.setSleep(false);
  if(esp_wifi_set_channel(WIFI_CHANNEL,WIFI_SECOND_CHAN_NONE)!=ESP_OK) return false;
  if(esp_now_init()!=ESP_OK) return false;
  esp_now_peer_info_t peer={};
  memcpy(peer.peer_addr,BROADCAST,6);
  peer.channel=WIFI_CHANNEL; peer.ifidx=WIFI_IF_STA; peer.encrypt=false;
  return esp_now_add_peer(&peer)==ESP_OK;
}
void buildPacket() {
  outgoing={}; outgoing.magic=PACKET_MAGIC;
  outgoing.session=sessionId;
  outgoing.ready=axes[0].state==READY && axes[1].state==READY;
  for(int i=0;i<2;i++) {
    outgoing.raw[i]=axes[i].raw;
    outgoing.filtered[i]=(uint16_t)std::lround(axes[i].filtered);
    outgoing.center[i]=axes[i].center;
  }
  if(outgoing.ready) {
    outgoing.steer=steeringWithTrim(steerCommand(axes[0]),trimUs);
    outgoing.throttle=throttleCommand(axes[1]);
    outgoing.neutral=axes[1].neutral();
  }
}
void setup() {
  Serial.setTxBufferSize(512);
  Serial.begin(115200);
  logLine("[BOOT TX v2] reset=%d\n",(int)esp_reset_reason());
  pinMode(LED_PIN,OUTPUT); digitalWrite(LED_PIN,LED_ON);
  analogReadResolution(12);
  pinMode(TRIM_PIN,INPUT);
  analogSetPinAttenuation(TRIM_PIN,ADC_11db);
  trimFiltered=readADCStable(TRIM_PIN);
  trimUs=trimFromAdc((int)std::lround(trimFiltered));
  displayedTrimUs=trimUs;
  for(int i=0;i<2;i++) {
    pinMode(ADC_PINS[i],INPUT);
    analogSetPinAttenuation(ADC_PINS[i],ADC_11db);
    axes[i].raw=readADCStable(ADC_PINS[i]); axes[i].filtered=axes[i].raw;
  }
  sessionId=esp_random(); radioReady=initRadio();
  if (radioReady && esp_now_register_recv_cb(onCurrent) != ESP_OK)
    logLine("LOI DANG KY NHAN DONG TU XE\n");
  logLine("TX: Xoay lai roi tha; bop ga roi nha. Thu tu bat ky.\n");
  logLine("Giu tha moi kenh khoang 2.5 s. Ca hai xong -> LED tat.\n");
  logLine("Reverse ON: keo co tien, day co phanh/lui. TRIM GPIO32: -150..+150 us.\n");
  if(!radioReady) logLine("LOI ESP-NOW. Reset de thu lai.\n");
  buildPacket();
  if (xTaskCreate(oledTask, "oled", 4096, nullptr, 1, nullptr) != pdPASS)
    logLine("OLED: loi tao tac vu\n");
}
void loop() {
  if(!radioReady) { vTaskDelay(pdMS_TO_TICKS(100)); return; }
  uint32_t now=millis();
  if((uint32_t)(now-lastSample)>=10) {
    lastSample=now;
    trimFiltered+=TRIM_ALPHA*(readADCStable(TRIM_PIN)-trimFiltered);
    const int nextTrim=trimFromAdc((int)std::lround(trimFiltered));
    if (nextTrim==0 || std::abs(nextTrim-trimUs)>=TRIM_UPDATE_US) trimUs=nextTrim;
    for(int i=0;i<2;i++) {
      CalibState old=axes[i].state;
      axes[i].update(readADCStable(ADC_PINS[i]));
      if(old!=axes[i].state) {
        logLine("[%s] Buoc:%u Tam:%d\n",
          names[i],(unsigned)axes[i].state,axes[i].center);
      }
    }
    buildPacket();
    updateDisplayMode(outgoing.throttle,now);
    portENTER_CRITICAL(&currentMux);
    displayedTrimUs=trimUs;
    displayedMode=shownMode;
    displayedCalibration[0]=axes[0].state;
    displayedCalibration[1]=axes[1].state;
    portEXIT_CRITICAL(&currentMux);
    digitalWrite(LED_PIN,outgoing.ready ? !LED_ON : LED_ON);
    if(outgoing.ready && !announcedReady) {
      announcedReady=true;
      portENTER_CRITICAL(&currentMux);
      controlsCalibrated = true;
      portEXIT_CRITICAL(&currentMux);
      logLine("CALIB XONG CA HAI - DA RA LENH TAT LED GPIO2.\n");
      logLine("Neu LED van sang: kiem tra LED nguon va muc LED_ON.\n");
    }
  }
  if((uint32_t)(now-lastSend)>=10) {
    lastSend=now; outgoing.sequence=++sequence;
    ++sendAttempts;
    if(esp_now_send(BROADCAST,(const uint8_t*)&outgoing,sizeof(outgoing))!=ESP_OK) {
      ++errors;
      ++sendFailures;
    }
  }
  if((uint32_t)(now-lastPrint)>=500) {
    lastPrint=now;
    printCurrent();
    if(!outgoing.ready) {
      for(int i=0;i<2;i++) {
        const Axis &a=axes[i];
        logLine("%s %s ADC:%d F:%d V:%d..%d S:%d/50 N:%d/200 D:%d/%d R:%lu\n",
          names[i],stateName(a.state),a.raw,(int)std::lround(a.filtered),
          a.expected-a.window,a.expected+a.window,a.settle,a.count,
          a.count>0 ? a.hi-a.lo : 0,a.spread,(unsigned long)a.retries);
      }
    } else {
      logLine("READY:1 LAI:%u C:%u CMD:%d GA:%u C:%u GA(+/-):%.1f%% N:%u ERR:%lu\n",
        (unsigned)outgoing.filtered[0],(unsigned)outgoing.center[0],(int)outgoing.steer,
        (unsigned)outgoing.filtered[1],(unsigned)outgoing.center[1],outgoing.throttle/10.0,
        (unsigned)outgoing.neutral,(unsigned long)errors);
    }
  }
  reportRadio(millis());
  vTaskDelay(1);
}
