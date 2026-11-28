// Separate ADC-based RPM edition. Pair only with the matching RC_ADC_RPM sketch.
// ESP32 NodeMCU-32S / Arduino-ESP32 Core 3.x
#include <Arduino.h>
#include <WiFi.h>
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
constexpr float FILTER_ALPHA = 0.2f;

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


#include <stdint.h>
constexpr bool REVERSE_BRAKE=true;
constexpr int BRAKE_RELEASE_US=1500;
constexpr int BRAKE_TOTAL_DEG=180, BRAKE_EXTRA_DEG=5;
constexpr int BRAKE_EXTRA_US=(BRAKE_EXTRA_DEG*2000+BRAKE_TOTAL_DEG/2)/BRAKE_TOTAL_DEG;
constexpr int BRAKE_TRAVEL_US=300+BRAKE_EXTRA_US;
constexpr int BRAKE_APPLY_US=BRAKE_RELEASE_US+(REVERSE_BRAKE ? -BRAKE_TRAVEL_US : BRAKE_TRAVEL_US);
constexpr uint32_t BRAKE_RELEASE_MS=150;
struct BrakeGate {
 bool applied=false, waiting=false;
 uint32_t since=0;
 int update(bool enabled, bool neutral, uint32_t now) {
   if(!enabled) { applied=false; waiting=false; return BRAKE_RELEASE_US; }
   if(neutral) { applied=true; waiting=false; return BRAKE_APPLY_US; }
   if(applied) { applied=false; waiting=true; since=now; }
   if(waiting && (uint32_t)(now-since)>=BRAKE_RELEASE_MS) waiting=false;
   return BRAKE_RELEASE_US;
 }
 bool blocksMotor() const { return applied || waiting; }
};


constexpr uint8_t STEER_PIN=23, ESC_PIN=19, BRAKE_PIN=18, WIFI_CHANNEL=1;
// Steering only. Use 500..2500 only after checking your servo/mechanical travel.
constexpr int STEER_TOTAL_DEG=180, STEER_REDUCTION_DEG=35;
static_assert(STEER_TOTAL_DEG>2*STEER_REDUCTION_DEG, "Invalid steering range");
constexpr int STEER_DELTA_US=(STEER_REDUCTION_DEG*2000+STEER_TOTAL_DEG/2)/STEER_TOTAL_DEG;
constexpr int STEER_MIN_US=500+STEER_DELTA_US, STEER_CENTER_US=1500;
constexpr int STEER_MAX_US=2500-STEER_DELTA_US;
constexpr bool REVERSE_STEERING=true;
// ESC is 1000..2000 us, neutral 1500 us. Never apply the steering range to the ESC.
constexpr uint32_t PWM_HZ=50, PERIOD_US=20000;
constexpr uint8_t PWM_BITS=16;
constexpr uint32_t PWM_STEPS=1UL<<PWM_BITS;

portMUX_TYPE rxMux=portMUX_INITIALIZER_UNLOCKED;
ControlPacket latest={};
bool received=false;
uint8_t boundMAC[6]={};
uint32_t receiveMs=0, linkEpoch=0, receiveGeneration=0;
uint32_t observedEpoch=0, lastPrint=0;
bool systemReady=false;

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
  portENTER_CRITICAL(&rxMux);
  radioStats.check(millis(),LINK_TIMEOUT_MS);
  const RadioDiagnostics snapshot=radioStats;
  radioStats.packets=0;
  const uint32_t age=snapshot.seen ? millis()-snapshot.lastMs : 0;
  portEXIT_CRITICAL(&rxMux);
  logLine("[LINK RX] rx=%.1f/s tx=%.1f/s err=%lu lost=%lu reject=%lu\n",
    snapshot.packets*1000.0/elapsed,sendAttempts*1000.0/elapsed,
    (unsigned long)sendFailures,(unsigned long)snapshot.lost,(unsigned long)snapshot.rejected);
  logLine("[LINK RX] seen=%u gapMax=%lums age=%lums RSSI=%s%d dBm\n",
    snapshot.seen,(unsigned long)snapshot.maxGapMs,(unsigned long)age,
    snapshot.hasRssi ? "" : "NA/",snapshot.rssi);
  sendAttempts=sendFailures=0;
}
ArmGate gate;
LinkFreshness freshness;
BrakeGate brake;
int previousSteerUs=-1, previousMotorUs=-1, previousBrakeUs=-1;


// 0 to full ESC command in 350 ms after brake release.
constexpr uint32_t THROTTLE_RAMP_MS=350;
static_assert(THROTTLE_RAMP_MS>0, "Ramp time must be positive");
struct ThrottleRamp {
 float output=0;
 uint32_t last=0;
 bool initialized=false;
 int update(int pulse,uint32_t now) {
   uint32_t dt=initialized ? (uint32_t)(now-last) : 0;
   initialized=true; last=now;
   if(dt>20) dt=20; // Do not jump after a stalled loop.
   int target=std::max(-500,std::min(500,pulse-1500));
   if(target==0 || (output>0 && target<0) || (output<0 && target>0)) output=0;
   else if(std::abs(target)<std::fabs(output)) output=target;
   else {
     const float step=500.0f*dt/THROTTLE_RAMP_MS;
     if(target>output) output=std::min((float)target,output+step);
     else output=std::max((float)target,output-step);
   }
   return 1500+(int)std::lround(output);
 }
};
ThrottleRamp throttleRamp;

constexpr uint8_t CURRENT_PIN = 34;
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

// Derived from the applied ESC command, after arming, brake and ramp logic.
// A reverse/brake ESC command does not prove that the motor is rotating.
uint32_t estimatedRpm=0;
float telemetryAmps=0;
bool telemetryAmpsValid=false;
constexpr uint32_t TELEMETRY_PERIOD_MS=100;
uint32_t lastTelemetryMs=0;
inline uint32_t rpmFromEscPulse(int pulseUs) {
  const int magnitude=std::min(500,std::abs(pulseUs-1500));
  return uint32_t(magnitude)*MAX_ESTIMATED_RPM/500;
}
void sendCurrent(float amps, bool ampsValid) {
  esp_now_peer_info_t peer = {};
  CurrentPacket packet = {};
  portENTER_CRITICAL(&rxMux);
  const bool hasTx = received;
  const uint32_t commandMs = receiveMs;
  memcpy(peer.peer_addr, boundMAC, sizeof(boundMAC));
  packet.session = latest.session;
  packet.controlSequence = latest.sequence;
  portEXIT_CRITICAL(&rxMux);
  if (!hasTx || millis() - commandMs > LINK_TIMEOUT_MS) return;

  // Chỉ gửi về tay cầm mà xe đang nhận lệnh.
  if (!esp_now_is_peer_exist(peer.peer_addr)) {
    peer.channel = WIFI_CHANNEL;
    peer.ifidx = WIFI_IF_STA;
    if (esp_now_add_peer(&peer) != ESP_OK) {
      ++sendFailures;
      logLine("[ACS712] LOI THEM TAY CAM\n");
      return;
    }
  }
  packet.magic = CURRENT_MAGIC;
  packet.amps = amps;
  packet.estimatedRpm = estimatedRpm;
  packet.flags=ampsValid ? AMPS_OK : 0;
  ++sendAttempts;
  if (esp_now_send(peer.peer_addr, (const uint8_t*)&packet, sizeof(packet)) != ESP_OK) {
    ++sendFailures;
    logLine("[ACS712] LOI GUI DONG\n");
  }
}
// Lay moc mot lan sau khi bat nguon. Motor phai dung trong giai doan nay.
constexpr uint32_t CURRENT_SETTLE_MS=2000, CURRENT_SAMPLE_MS=5;
constexpr uint16_t CURRENT_REPORT_SAMPLES=100, ZERO_SAMPLES=400;
// Tuning threshold for spread of 4 block averages, not a sensor specification.
constexpr float ZERO_MAX_BLOCK_SPREAD_MV=5.0f;
constexpr float CURRENT_POLARITY=1.0f; // Set -1 only after verifying reversed current direction.
static_assert(ZERO_SAMPLES % CURRENT_REPORT_SAMPLES == 0, "Whole zero blocks required");
uint32_t currentStartMs=0;
bool currentZeroReady=false;
// Bản 30 A ở 5 V: 66 mV/A tại OUT, qua hai trở bằng nhau còn 33 mV/A.
constexpr float SENSITIVITY_MV_PER_A = 66.0f / 2.0f;

// Mỗi lần chỉ lấy một cặp mẫu, để vòng điều khiển tiếp tục chạy.
void reportCurrentInput(uint32_t now) {
  static uint32_t lastSampleMs = 0;
  static uint32_t rawSum = 0, mvSum = 0;
  static uint16_t count = 0;
  static uint32_t zeroSum = 0;
  static uint32_t zeroBlockSum = 0;
  static uint16_t zeroCount = 0;
  static float zeroBlockMin = 10000, zeroBlockMax = 0;
  static float zeroMv = 0;
  if (now - lastSampleMs < CURRENT_SAMPLE_MS) return;
  lastSampleMs = now;
  const uint32_t sampleRaw = analogRead(CURRENT_PIN);
  rawSum += sampleRaw;
  const uint32_t sampleMv = analogReadMilliVolts(CURRENT_PIN);
  mvSum += sampleMv;
  // Dinh nghia dong khi khoi dong la 0 A, giu nguyen moc den lan reset sau.
  if (!currentZeroReady && now-currentStartMs>=CURRENT_SETTLE_MS) {
    if (sampleRaw==0 || sampleRaw>=4095 || sampleMv==0) {
      // Do not accept a disconnected/railed ADC as a valid zero.
      // A floating input in the middle of the ADC range cannot be detected here.
      zeroSum=zeroBlockSum=0; zeroCount=0;
      zeroBlockMin=10000; zeroBlockMax=0;
    } else {
      zeroSum += sampleMv;
      zeroBlockSum += sampleMv;
      ++zeroCount;
      if (zeroCount % CURRENT_REPORT_SAMPLES == 0) {
        const float blockMv=float(zeroBlockSum)/CURRENT_REPORT_SAMPLES;
        zeroBlockMin=std::min(zeroBlockMin,blockMv);
        zeroBlockMax=std::max(zeroBlockMax,blockMv);
        zeroBlockSum=0;
      }
      if (zeroCount == ZERO_SAMPLES) {
        if (zeroBlockMax-zeroBlockMin<=ZERO_MAX_BLOCK_SPREAD_MV) {
          zeroMv = float(zeroSum) / ZERO_SAMPLES;
          currentZeroReady=true;
          logLine("[ACS712] ZERO_OK = %.2f mV; nha ga 2 s de ARMED\n", zeroMv);
          // First valid report must contain only samples taken after calibration.
          count=0; rawSum=mvSum=0;
          return;
        }
        logLine("[ACS712] ZERO RETRY: nguon/tin hieu chua on dinh, spread=%.1f mV\n",
                zeroBlockMax-zeroBlockMin);
        zeroSum=zeroBlockSum=0; zeroCount=0;
        zeroBlockMin=10000; zeroBlockMax=0;
      }
    }
  }
  if (++count == CURRENT_REPORT_SAMPLES) {
    const float meanMv = float(mvSum) / CURRENT_REPORT_SAMPLES;
    if (currentZeroReady) {
      const float amps = CURRENT_POLARITY * (meanMv - zeroMv) / SENSITIVITY_MV_PER_A;
      telemetryAmps=amps; telemetryAmpsValid=true;
      logLine("[ACS712] V=%.1f mV | ZERO=%.1f | dV=%+.1f | I=%+.3f A\n",
              meanMv, zeroMv, meanMv-zeroMv, amps);
    } else {
      telemetryAmps=0; telemetryAmpsValid=false;
      logLine("[ACS712] CHO MOC 0 A | %.1f mV | %u/%u\n",
              meanMv, (unsigned)zeroCount, (unsigned)ZERO_SAMPLES);
    }
    count = 0;
    rawSum = mvSum = 0;
  }
}

void writeUs(uint8_t pin,int us) {
  uint32_t duty=((uint64_t)us*PWM_STEPS+PERIOD_US/2)/PERIOD_US;
  ledcWrite(pin,duty);
}
void onReceive(const esp_now_recv_info_t *info,const uint8_t *data,int len) {
  if(!info || !data) return;
  ControlPacket p={};
  if(len==sizeof(p)) memcpy(&p,data,sizeof(p));
  if(len!=sizeof(p) || !validPacket(p)) {
    portENTER_CRITICAL(&rxMux);
    ++radioStats.rejected;
    portEXIT_CRITICAL(&rxMux);
    return;
  }
  const uint32_t now=millis();
  portENTER_CRITICAL(&rxMux);
  // First valid TX is bound until RX reset. Not encryption/authentication.
  if(received && memcmp(boundMAC,info->src_addr,6)!=0) {
    ++radioStats.rejected;
    portEXIT_CRITICAL(&rxMux); return;
  }
  if(received && p.session==latest.session &&
     !newerSequence(p.sequence,latest.sequence)) {
    ++radioStats.rejected;
    portEXIT_CRITICAL(&rxMux); return; // duplicates do not renew timeout
  }
  if(!received || p.session!=latest.session ||
     (uint32_t)(now-receiveMs)>LINK_TIMEOUT_MS || !p.ready) ++linkEpoch;
  if(!received) memcpy(boundMAC,info->src_addr,6);
  radioStats.accept(now,info,LINK_TIMEOUT_MS);
  latest=p; receiveMs=now; received=true; ++receiveGeneration;
  portEXIT_CRITICAL(&rxMux);
}
void setup() {
  Serial.setTxBufferSize(512);
  Serial.begin(115200);
  logLine("[BOOT RX v2] reset=%d\n",(int)esp_reset_reason());
  // Different channels prevent servo and ESC from sharing duty cycle.
  if(!ledcAttachChannel(ESC_PIN,PWM_HZ,PWM_BITS,2)) {
    logLine("LOI PWM ESC\n"); return;
  }
  writeUs(ESC_PIN,1500);
  if(!ledcAttachChannel(STEER_PIN,PWM_HZ,PWM_BITS,0)) {
    logLine("LOI PWM servo. ESC giu neutral.\n"); return;
  }
  writeUs(STEER_PIN,STEER_CENTER_US);
  if(!ledcAttachChannel(BRAKE_PIN,PWM_HZ,PWM_BITS,4)) {
    logLine("LOI PWM thang. ESC giu neutral.\n"); return;
  }
  writeUs(BRAKE_PIN,BRAKE_RELEASE_US);
  // GPIO34 thuộc ADC1, đọc được khi ESP-NOW hoạt động.
  pinMode(CURRENT_PIN, INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(CURRENT_PIN, ADC_11db);
  currentStartMs=millis();
  WiFi.mode(WIFI_STA); WiFi.setSleep(false);
  if(esp_wifi_set_channel(WIFI_CHANNEL,WIFI_SECOND_CHAN_NONE)!=ESP_OK ||
     esp_now_init()!=ESP_OK || esp_now_register_recv_cb(onReceive)!=ESP_OK) {
    logLine("LOI radio. ESC giu neutral.\n"); return;
  }
  systemReady=true;
  currentStartMs=millis(); // Settle after WiFi and PWM have started.
  logLine("[ACS712] AUTO ZERO: giu motor dung, cho khoang 4 s; moc giu den reset.\n");
  logLine("RX: LAI GPIO23 / ESC GPIO19 / THANG GPIO18, 50 Hz.\n");
  logLine("Cho TX calib xong va nha ga o tam 2 s -> ARMED.\n");
  logLine("Mat song/reset TX -> neutral; phai nha ga 2 s de mo lai.\n");
}
void loop() {
  if(!systemReady) { vTaskDelay(pdMS_TO_TICKS(100)); return; }
  ControlPacket p; bool seen; uint32_t at,epoch,generation;
  portENTER_CRITICAL(&rxMux);
  p=latest; seen=received; at=receiveMs; epoch=linkEpoch; generation=receiveGeneration;
  portEXIT_CRITICAL(&rxMux);
  const uint32_t now=millis();
  const bool linkOK=freshness.update(seen,generation,at,now);
  const bool active=linkOK && p.ready;
  if(epoch!=observedEpoch) { gate.reset(); observedEpoch=epoch; }
  gate.update(active && currentZeroReady,p.neutral && p.throttle==0,now);
  int steerUs=STEER_CENTER_US, motorUs=1500;
  if(active) {
    steerUs=steeringPulse(p.steer,STEER_MIN_US,STEER_CENTER_US,STEER_MAX_US,REVERSE_STEERING);
    if(gate.armed) motorUs=escPulse(p.throttle);
  }
  const int brakeUs=brake.update(active && gate.armed,p.throttle==0,now);
  // Mechanical brake has priority over motor drive.
  if(brake.blocksMotor()) motorUs=1500;
  motorUs=throttleRamp.update(motorUs,now);
  estimatedRpm=rpmFromEscPulse(motorUs);
  if(brakeUs!=previousBrakeUs) { writeUs(BRAKE_PIN,brakeUs); previousBrakeUs=brakeUs; }
  if(steerUs!=previousSteerUs) { writeUs(STEER_PIN,steerUs); previousSteerUs=steerUs; }
  if(motorUs!=previousMotorUs) { writeUs(ESC_PIN,motorUs); previousMotorUs=motorUs; }
  if((uint32_t)(now-lastPrint)>=500) {
    lastPrint=now;
    const char *status=!linkOK ? "MAT SONG/CHO TX" : !p.ready ? "CHO CALIB" :
                        !currentZeroReady ? "CHO ZERO DONG" :
                        gate.armed ? "ARMED" : "NHA GA VE TAM 2s";
    logLine("[%s] LAI:%u High:%dus GA:%u High:%dus Ga(+/-):%.1f%% B:%d\n",
      status,(unsigned)p.filtered[0],steerUs,(unsigned)p.filtered[1],motorUs,
      active ? p.throttle/10.0 : 0.0,brakeUs);
  }
  reportCurrentInput(now);
  if (now-lastTelemetryMs>=TELEMETRY_PERIOD_MS) {
    lastTelemetryMs=now;
    sendCurrent(telemetryAmps,telemetryAmpsValid);
  }
  reportRadio(millis());
  vTaskDelay(1); 
}
