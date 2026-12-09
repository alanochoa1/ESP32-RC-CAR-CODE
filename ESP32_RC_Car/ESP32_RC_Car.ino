#include <Arduino.h>
#include <esp_system.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESP32Servo.h>
#include <freertos/FreeRTOS.h>
#include <freertos/taskh>
#include <math.h>

const char *SSID = "DKS-Basic";
const char *PASSWORD = "DKS12345";
const uint8_t TRIG[3] = {26, 13, 25}; // left, right, rear
const uint8_t ECHO[3] = {33, 35, 32};
const int STEER_PIN = 27, ESC_PIN = 14;
const int NEUTRAL = 1500, FORWARD = 1570;
const int REVERSE_PWM = 1350; // Command only; reverse depends on the ESC running mode and calibration.
static_assert(REVERSE_PWM < NEUTRAL && NEUTRAL < FORWARD);
const int CENTER = 1500, LEFT = 1300, RIGHT = 1700;
const float WARNING_CM = 60.0f, STOP_CM = 30.0f;
const uint32_t PING_INTERVAL = 60, SENSOR_MAX_AGE = 350;
const uint32_t HOLD_TIMEOUT = 500;
const uint32_t STARTUP_MS = 3000;

// Track avoidance steering on one side of a single obstacle.
// These are conservative prototype bounds, NOT measured vehicle calibration.
const uint32_t MIN_RETURN_REFERENCE_MS = 150;
// Longer avoidance turns still get a return. Bound the open-loop correction
// to 3000 ms of counter-steer and 1500 ms of final alignment.
const uint32_t MAX_RETURN_REFERENCE_MS = 1500;
// From the first front-clear pair. Both fronts must confirm on new samples.
// A timed pass cannot measure the clearance beside the rear bumper.
const uint32_t RETURN_START_MS = 800, RETURN_DEADLINE_MS = 1000, MIN_CLEAR_MS = 400;
enum RecoveryPhase { TRACK_IDLE, TRACK_AWAY, TRACK_OUTBOUND, TRACK_INVALID,
                     RETURN_COUNTER, RETURN_STRAIGHT, RETURN_ALIGN, TRACK_DONE };

Servo steering, esc;
WebServer server(80);
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
enum class Echo : uint8_t { Unseen, Range, NoEcho, BeyondRange, Invalid };
struct Sensor { float cm; uint32_t stamp; Echo echo; };
struct Shared {
  Sensor s[3];
  bool armed, held, ready;
  uint32_t heartbeat;
  int throttle, steer;
  const char *status, *reason;
  uint32_t session;
  const char *recoveryReport;
  uint32_t measuredTurnMs;
  bool reverse;
};
Shared shared = {{},
                 false,false,false,0,NEUTRAL,CENTER,"STOPPED","Starting up",0,
                 "No avoidance turn recorded",0,false};
const char *echoLabel(const Sensor &s, uint32_t now) {
  if (s.echo == Echo::Unseen) return "NOT SAMPLED";
  if ((uint32_t)(now-s.stamp) > SENSOR_MAX_AGE) return "STALE";
  switch (s.echo) {
    case Echo::Range: return "MEASURED";
    case Echo::NoEcho: return "NO ECHO";
    case Echo::BeyondRange: return "OUT OF RANGE";
    default: return "INVALID";
  }
}
#include "StopTrace.h"

bool returning(RecoveryPhase p) {
  return p == RETURN_COUNTER || p == RETURN_STRAIGHT || p == RETURN_ALIGN;
}

Shared snapshot() {
  portENTER_CRITICAL(&mux);
  Shared v = shared;
  portEXIT_CRITICAL(&mux);
  return v;
}

bool fresh(const Sensor &s, uint32_t now) {
  return s.echo != Echo::Unseen && s.echo != Echo::Invalid &&
         (uint32_t)(now - s.stamp) <= SENSOR_MAX_AGE;
}

bool within(const Sensor &s, float threshold) {
  return s.echo == Echo::Range && s.cm <= threshold;
}

bool sensorsOK(const Shared &v, uint32_t now) {
  for (int i=0;i<3;i++) if (!fresh(v.s[i], now)) return false;
  return true;
}

bool emergency(const Shared &v) {
  for (int i=0;i<3;i++) if (within(v.s[i], STOP_CM)) return true;
  return false;
}

// Both front channels must refresh after the first clear pair. Re-reading
// the same snapshot on faster control ticks cannot complete the turn.
struct AvoidanceTurn {
  int direction = CENTER;
  bool confirming = false;
  uint32_t firstClearLeft = 0, firstClearRight = 0, firstClearAt = 0;
  enum Check { FIRST_SAMPLE, ELIGIBLE, CHECKING, USED };
  Check check = FIRST_SAMPLE;
  uint32_t firstObstacleStamp = 0, turnSideStamp = 0;

  constexpr int update(bool leftWarn, bool rightWarn, const Sensor &left,
                       const Sensor &right, uint32_t now) {
    if (leftWarn && rightWarn) {
      const uint32_t stamp = direction == RIGHT ? right.stamp : left.stamp;
      if (check == ELIGIBLE) {
        turnSideStamp = stamp;
        check = CHECKING;
      }
      confirming = false;
      // Only the first conflicting echo in an established turn can qualify.
      // A repeat from the turn side or one scan period ends the check.
      if (check == CHECKING && stamp == turnSideStamp &&
          (uint32_t)(now - stamp) < 3 * PING_INTERVAL) return direction;
      direction = CENTER;
      check = FIRST_SAMPLE;
      return direction;
    }
    if (check == CHECKING) check = USED;
    if (leftWarn || rightWarn) {
      const int next = leftWarn ? RIGHT : LEFT;
      const uint32_t stamp = leftWarn ? left.stamp : right.stamp;
      if (next != direction) {
        check = FIRST_SAMPLE;
        firstObstacleStamp = stamp;
      } else if (confirming && check != USED) {
        check = FIRST_SAMPLE;
        firstObstacleStamp = stamp;
      } else if (check == FIRST_SAMPLE && stamp != firstObstacleStamp) {
        check = ELIGIBLE;
      }
      direction = next;
      confirming = false;
    } else if (direction != CENTER) {
      if (!confirming) {
        confirming = true;
        firstClearAt = now;
        firstClearLeft = left.stamp;
        firstClearRight = right.stamp;
      } else if (left.stamp != firstClearLeft && right.stamp != firstClearRight) {
        direction = CENTER;
        confirming = false;
        check = FIRST_SAMPLE;
      }
    }
    return direction;
  }
};

void disarm(const char *why, const char *source, const Shared *decision, uint32_t at) {
  portENTER_CRITICAL(&mux);
  StopTrace::capture(source, why, decision ? at : millis(), decision ? *decision : shared,
                     StopTrace::lastPhase);
  shared.armed = false;
  shared.held = false;
  ++shared.session;
  shared.status = "STOPPED";
  shared.reason = why;
  portEXIT_CRITICAL(&mux);
}

Sensor classifyEcho(unsigned long duration, uint32_t stamp) {
  if (duration == 0) return {0, stamp, Echo::NoEcho};
  float cm = duration * 0.0343f / 2.0f;
  if (cm < 2.0f) return {cm, stamp, Echo::Invalid};
  if (cm > 400.0f) return {cm, stamp, Echo::BeyondRange};
  return {cm, stamp, Echo::Range};
}

Sensor readSensor(int i) {
  digitalWrite(TRIG[i], LOW);
  delayMicroseconds(3);
  digitalWrite(TRIG[i], HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG[i], LOW);
  unsigned long duration = pulseIn(ECHO[i], HIGH, 25000UL);
  return classifyEcho(duration, millis());
}

// Only this task writes motor/steering outputs. Wi-Fi handlers do not.
void controlTask(void *) {
  const uint32_t boot = millis();
  uint32_t lastPing = millis() - PING_INTERVAL;
  int nextSensor = 0;
  RecoveryPhase phase = TRACK_IDLE;
  uint32_t phaseStart = 0, awayMs = 0, outboundMs = 0;
  uint32_t trackedSession = 0;
  int away = CENTER, toward = CENTER;
  AvoidanceTurn turn;
  const char *report = "No avoidance turn recorded";
  uint32_t measuredTurnMs = 0;
  uint32_t clearSince = 0;
  bool timingClear = false;
  for (;;) {
    uint32_t now = millis();
    if ((uint32_t)(now-lastPing) >= PING_INTERVAL) {
      lastPing = now;
      Sensor measurement = readSensor(nextSensor);
      portENTER_CRITICAL(&mux);
      shared.s[nextSensor] = measurement;
      portEXIT_CRITICAL(&mux);
      nextSensor = (nextSensor+1)%3;
    }
    // Age the inputs at the instant of the snapshot. A heartbeat arriving
    // between a prior clock read and this copy used to underflow its age.
    portENTER_CRITICAL(&mux);
    Shared v = shared;
    now = millis();
    portEXIT_CRITICAL(&mux);
    int t = NEUTRAL, s = CENTER;
    const char *state = "STOPPED";
    const char *why = v.reason;
    bool fault = false;
    const RecoveryPhase phaseAtDecision = phase;
    if (!v.armed || !v.held || v.session != trackedSession) {
      if (v.armed && v.session != trackedSession) {
        measuredTurnMs = 0;
        report = v.reverse ? "Straight reverse selected" : "No avoidance turn recorded";
      } else if (phase == TRACK_AWAY || phase == TRACK_OUTBOUND || returning(phase))
        report = "Drive session ended before return completed";
      phase = TRACK_IDLE;
      turn = AvoidanceTurn{};
      trackedSession = v.session;
    }
    bool ready = (uint32_t)(now-boot) >= STARTUP_MS;
    if (!ready) {
      why = "ESC neutral startup";
    } else if (!sensorsOK(v,now)) {
      why = "Sensor invalid, stale or not sampled";
      fault = true;
    } else if (emergency(v)) {
      why = "Emergency distance - re-arm after clearing";
      fault = true;
    } else if (v.armed && v.held && (uint32_t)(now-v.heartbeat)>HOLD_TIMEOUT) {
      why = "Drive command timeout - re-arm";
      fault = true;
    } else if (v.armed && !v.held) {
      state = "ARMED"; why = v.reverse ? "Hold to reverse straight" : "Hold drive to operate";
    } else if (v.armed && v.held && v.reverse) {
      measuredTurnMs = 0;
      report = "Straight reverse";
      if (within(v.s[2], WARNING_CM)) {
        fault = true;
        why = "Rear obstacle during reverse - stopped; re-arm";
      } else {
        t = REVERSE_PWM;
        state = "REVERSE"; why = "Operator holding reverse";
      }
    } else if (v.armed && v.held) {
      const bool leftWarn = within(v.s[0], WARNING_CM);
      const bool rightWarn = within(v.s[1], WARNING_CM);
      const bool rearWarn = within(v.s[2], WARNING_CM);
      const int avoidSteer = returning(phase) ? CENTER :
        turn.update(leftWarn, rightWarn, v.s[0], v.s[1], now);
      // During recovery any caution cancels the attempt. The global
      // emergency, freshness and heartbeat checks above always run first.
      if (returning(phase) && (leftWarn || rightWarn || rearWarn)) {
        fault = true;
        why = "Recovery cancelled - caution detected; re-arm";
      } else if (returning(phase)) {
        report = "Return in progress";
        uint32_t elapsed = now - phaseStart;
        if (phase == RETURN_COUNTER && elapsed >= 2 * awayMs) {
          phase = RETURN_STRAIGHT; phaseStart = now;
        } else if (phase == RETURN_STRAIGHT && elapsed >= outboundMs) {
          phase = RETURN_ALIGN; phaseStart = now;
        } else if (phase == RETURN_ALIGN && elapsed >= awayMs) {
          phase = TRACK_DONE;
          report = "Return sequence completed";
        }
        t = FORWARD;
        if (phase == RETURN_COUNTER) {
          s = toward; state = "RETURN TURN"; why = "Estimated return - supervised";
        } else if (phase == RETURN_STRAIGHT) {
          s = CENTER; state = "RETURN STRAIGHT"; why = "Estimated return - supervised";
        } else if (phase == RETURN_ALIGN) {
          s = away; state = "REALIGN"; why = "Estimated heading correction";
        } else {
          s = CENTER; state = "FORWARD"; why = "Recovery estimate completed; verify path";
        }
      } else if (leftWarn && rightWarn && avoidSteer == CENTER) {
        // No established escape direction, repeated caution or expired check.
        if (phase == TRACK_AWAY) measuredTurnMs += now - phaseStart;
        if (phase == TRACK_IDLE) {
          // A neutral hold before a turn has no movement to invalidate.
          measuredTurnMs = 0;
          report = "Both front sensors in HOLD; waiting for one side to clear";
        } else if (phase != TRACK_DONE) {
          report = "Both front sensors interrupted the maneuver";
          phase = TRACK_INVALID;
        }
        state = "HOLD"; why = "Both front zones caution - clearance uncertain";
      } else if (phase == TRACK_INVALID) {
        fault = true;
        why = "Return interrupted by both front cautions - re-arm";
      } else if ((phase == TRACK_AWAY || phase == TRACK_OUTBOUND) &&
                 avoidSteer != CENTER && avoidSteer == toward) {
        // One obstacle is being bypassed. A warning in the turning path
        // must not send the car back toward the box before the pass.
        fault = true;
        why = "Turn path obstructed - stopped before steering back; re-arm";
      } else if (avoidSteer != CENTER) {
        s = avoidSteer; t = FORWARD;
        state = s == RIGHT ? "RIGHT" : "LEFT";
        if (turn.check == AvoidanceTurn::CHECKING) {
          state = s == RIGHT ? "CHECK RIGHT" : "CHECK LEFT";
          why = "Both fronts caution - checking new echo on turn side";
        } else if (turn.confirming) {
          state = s == RIGHT ? "CLEARING RIGHT" : "CLEARING LEFT";
          why = "Holding turn until both fronts confirm clear";
        } else {
          why = leftWarn ? "Left caution / no right caution detected" : "Right caution / no left caution detected";
        }
        if (phase == TRACK_IDLE) {
          phase = TRACK_AWAY; phaseStart = now;
          report = "Measuring the avoidance turn";
          measuredTurnMs = 0;
          away = s; toward = (s == RIGHT ? LEFT : RIGHT);
        } else if (phase == TRACK_OUTBOUND) {
          // The conflict guard above stops an opposite command. Seeing the
          // same side of the box again restarts the full pass after clearing.
          phase = TRACK_AWAY; phaseStart = now;
          report = "Same side detected again; continuing the avoidance turn";
        }
      } else {
        // Recovery records the duration of the entire commanded turn.
        t = FORWARD; state = "FORWARD"; why = "No front caution detected";
        if (phase == TRACK_AWAY) {
          measuredTurnMs += now - phaseStart;
          awayMs = constrain(measuredTurnMs, MIN_RETURN_REFERENCE_MS, MAX_RETURN_REFERENCE_MS);
          phase = TRACK_OUTBOUND; phaseStart = now;
          timingClear = false;
        }
        if (phase == TRACK_OUTBOUND) {
          uint32_t elapsed = now - phaseStart;
          state = "PASS OBSTACLE";
          why = "Driving straight past the obstacle";
          if (!rearWarn && !timingClear) clearSince = now;
          timingClear = !rearWarn;
          const uint32_t sinceFrontClear = now - turn.firstClearAt;
          if (sinceFrontClear >= RETURN_DEADLINE_MS) {
            fault = true;
            why = "Return decision late - stopped; re-arm";
          } else if (sinceFrontClear >= RETURN_START_MS &&
              (rearWarn || (uint32_t)(now-clearSince) < MIN_CLEAR_MS)) {
            fault = true;
            why = "Return blocked - rear clearance unconfirmed; re-arm";
          } else if (sinceFrontClear >= RETURN_START_MS) {
            outboundMs = elapsed;
            phase = RETURN_COUNTER; phaseStart = now;
            report = "Automatic return started";
            s = toward; state = "RETURN TURN";
            why = s == LEFT ? "Steering left toward the original line" :
                              "Steering right toward the original line";
          } else if (rearWarn) {
            report = "Waiting for rear clearance before return";
          } else {
            report = toward == LEFT ? "Passing obstacle; next steering command is LEFT" :
                                      "Passing obstacle; next steering command is RIGHT";
          }
        }
      }
    }
    // Recheck permission before committing an output in case a STOP arrived.
    portENTER_CRITICAL(&mux);
    shared.ready = ready;
    if (fault) {
      if (shared.armed) report = why;
      if (shared.armed) StopTrace::capture("control", why, now, v, phaseAtDecision);
      if (shared.armed) ++shared.session;
      shared.armed = false;
      shared.held = false;
    }
    if (!shared.armed || !shared.held || shared.session != v.session) {
      if (!fault && (phase == TRACK_AWAY || phase == TRACK_OUTBOUND || returning(phase)))
        report = "Drive session ended before return completed";
      t = NEUTRAL; s = CENTER;
      phase = TRACK_IDLE;
      turn = AvoidanceTurn{};
      if (!shared.armed) {
        state = "STOPPED";
        if (!fault && ready && v.armed) why = shared.reason;
      } else {
        state = "ARMED"; why = "Hold drive to operate";
      }
    }
    bool changed = shared.throttle != t || shared.steer != s ||
                   strcmp(shared.status,state) != 0 || phase != StopTrace::lastPhase;
    shared.recoveryReport = report;
    shared.measuredTurnMs = measuredTurnMs;
    shared.throttle = t;
    shared.steer = s;
    shared.status = state;
    shared.reason = why;
    StopTrace::lastPhase = phase;
    if (changed) StopTrace::capture("command", why, now, shared, phase);
    portEXIT_CRITICAL(&mux);
    // Neutral first when stopping; steering first when moving.
    if (t == NEUTRAL) {
      esc.writeMicroseconds(NEUTRAL);
      steering.writeMicroseconds(s);
    } else {
      steering.writeMicroseconds(s);
      esc.writeMicroseconds(t);
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

const char PAGE[] PROGMEM = R"DKSHTML(
<!doctype html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>DKS Dashboard V5.12-R2</title><style>
*{box-sizing:border-box}body{margin:0;background:#0b1629;color:#e9f4ff;font:16px system-ui,sans-serif}main{max-width:850px;margin:auto;padding:24px 16px}h1{margin:0;font-size:28px}small{color:#a2b9cf}h2{font-size:12px;color:#a2b9cf;letter-spacing:1.4px;margin-top:24px}.panel,.tile{background:#142a46;border:1px solid #28496c;border-radius:14px;padding:16px}.panel{text-align:center;margin:16px 0}.grid{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:8px}.tile strong{display:block;font-size:clamp(17px,4vw,28px);margin:8px 0}.tile small{font-size:11px}.clear{color:#59e0b1}.warn{color:#ffd36a}.stop{color:#ff8da5}.unknown{color:#a6b3c1}.actions{display:grid;grid-template-columns:1fr 2fr 1fr;gap:8px}button{font:700 14px system-ui;border:0;border-radius:12px;padding:17px 8px;touch-action:none;user-select:none;color:white;background:#235b94}#drive{background:#146b55}#stop{background:#a92d48}button:active{filter:brightness(1.4)}button:disabled{opacity:.45}.telemetry{display:grid;grid-template-columns:1fr 1fr;gap:8px}.car{width:42px;height:76px;border-radius:10px;background:#54b7b8;position:relative;margin:12px auto;transition:transform .12s}.car:before,.car:after{content:"";position:absolute;width:56px;height:14px;left:-7px;background:linear-gradient(90deg,#8ba0b7 0 13%,transparent 13% 87%,#8ba0b7 87%);border-radius:4px}.car:before{top:8px}.car:after{bottom:8px}p{font-size:13px;color:#a2b9cf;line-height:1.5}#connection{float:right;font-size:12px}.message{min-height:20px}
</style></head><body><main>
<header><span id="connection">CONNECTING</span><h1>DKS / BASIC</h1><small>SUPERVISED RC VEHICLE &bull; DASHBOARD V5.12-R2</small></header>
<div class="panel"><strong id="state">STOPPED</strong><p id="reason" class="message">Connecting...</p></div>
<h2>PROXIMITY MONITORING</h2><div class="grid">
<div class="tile"><small>FRONT LEFT</small><strong id="d0">--</strong><small id="z0">UNKNOWN</small></div>
<div class="tile"><small>FRONT RIGHT</small><strong id="d1">--</strong><small id="z1">UNKNOWN</small></div>
<div class="tile"><small>REAR</small><strong id="d2">--</strong><small id="z2">UNKNOWN</small></div></div>
<h2>VEHICLE STEERING</h2><div class="panel"><div id="car" class="car"></div><strong id="direction">CENTER</strong><p>Commanded steering only</p></div>
<h2>VEHICLE TELEMETRY</h2><div class="telemetry"><div class="tile"><small>THROTTLE COMMAND</small><strong id="throttle">1500</strong><small>MICROSECONDS</small></div><div class="tile"><small>STEERING COMMAND</small><strong id="steer">1500</strong><small>MICROSECONDS</small></div></div>
<h2>SUPERVISED CONTROL</h2><p><label for="travel">Drive direction</label> <select id="travel"><option value="forward">Forward</option><option value="reverse">Reverse · stop at 60 cm behind</option></select></p>
<div class="actions"><button id="arm">ARM</button><button id="drive" disabled>HOLD TO DRIVE</button><button id="stop">STOP</button></div>
<p>Hold DRIVE to avoid one obstacle and automatically steer back toward the original line. Supervise the entire path and release DRIVE to stop.</p>
<p><strong>Return status</strong> &bull; <span id="returnHelp">Waiting for telemetry</span></p><p id="feedback" aria-live="polite"></p>
<p>Release HOLD TO DRIVE to stop and disarm. An emergency, invalid sensor, or lost command requires re-arming. During an established avoidance turn, CHECK LEFT or CHECK RIGHT verifies one new caution on the turning side for up to 180 ms. Continued caution on both fronts gives HOLD. NO ECHO and OUT OF RANGE allow motion. A disconnected echo wire can also show NO ECHO. Recovery estimates movement from command timing, not actual position. Any caution during recovery cancels it.</p>
<script>
const $=id=>document.getElementById(id);let pressed=false,busy=false,polling=false,armed=false;
let driveOwner=null;
async function post(path){const r=await fetch(path,{method:'POST',cache:'no-store'});return {ok:r.ok,text:await r.text()};}
function endDrive(via){
  driveOwner=null;pressed=false;armed=false;$('drive').disabled=true;
  fetch('/stop?via='+via,{method:'POST',keepalive:true}).catch(()=>{});
}
const travel=$('travel');
function showDirection(){ $('drive').textContent=travel.value==='reverse'?'HOLD TO REVERSE':'HOLD TO DRIVE'; }
travel.onchange=showDirection;
let arming=false;
async function heartbeat(){if(!pressed||busy)return;busy=true;try{const r=await post('/hold?dir='+travel.value);if(!r.ok){$('feedback').textContent=r.text;endDrive('hold-rejected');}}catch(e){endDrive('hold-network');}finally{busy=false;}}
$('arm').onclick=async()=>{
  if(pressed||armed||arming)return;
  arming=true;travel.disabled=true;
  try{const r=await post('/arm?dir='+travel.value);$('feedback').textContent=r.text;armed=r.ok;$('drive').disabled=!armed;}
  catch(e){endDrive('arm-network');}
  finally{arming=false;travel.disabled=armed;}
};
$('stop').onclick=()=>endDrive('button');
const drive=$('drive');
function beginHold(owner){
  if(!armed||pressed||drive.disabled)return;
  driveOwner=owner;pressed=true;heartbeat();
}
drive.onpointerdown=e=>{
  if(e.button!==0||!armed||pressed)return;
  e.preventDefault();drive.setPointerCapture(e.pointerId);beginHold(e.pointerId);
};
for(const event of ['pointerup','pointercancel','lostpointercapture']){
  drive.addEventListener(event,e=>{if(e.pointerId===driveOwner)endDrive(event);});
}
drive.onkeydown=e=>{
  if(e.key!==' '&&e.key!=='Enter')return;
  e.preventDefault();if(!e.repeat)beginHold(e.key);
};
drive.onkeyup=e=>{if(e.key===driveOwner){e.preventDefault();endDrive('released');}};
drive.onblur=()=>{if(typeof driveOwner==='string')endDrive('blur');};
window.addEventListener('blur',()=>{if(pressed)endDrive('blur');});window.addEventListener('pagehide',()=>endDrive('pagehide'));
document.addEventListener('visibilitychange',()=>{if(document.hidden)endDrive('hidden');});
setInterval(heartbeat,120);
async function poll(){if(polling)return;polling=true;try{const r=await fetch('/data',{cache:'no-store'});if(!r.ok)throw Error();const d=await r.json();$('connection').textContent='LIVE';$('connection').className='clear';$('state').textContent=d.status;$('reason').textContent=d.reason;$('state').className=d.status==='STOPPED'?'stop':(d.status==='HOLD'||d.status.startsWith('CHECK '))?'warn':'clear';
for(let i=0;i<3;i++){const x=d.dist[i];let z=x===null?(d.sonar?.[i]||'UNKNOWN'):x<=30?'STOP ZONE':x<=60?'CAUTION':'CLEAR';let cl=x===null?'unknown':x<=30?'stop':x<=60?'warn':'clear';$('d'+i).textContent=x===null?'--':x.toFixed(1)+' cm';$('d'+i).className=cl;$('z'+i).textContent=z;$('z'+i).className=cl;}
$('returnHelp').textContent=d.firmware==='V5.12-R2' ? d.recoveryReport+(d.measuredTurnMs?' ('+d.measuredTurnMs+' ms at turn decision)':'') : 'Firmware and dashboard versions differ. Reload this page.';
$('throttle').textContent=d.throttle;$('steer').textContent=d.steer;$('direction').textContent=d.steer<1500?'LEFT':d.steer>1500?'RIGHT':'CENTER';$('car').style.transform='rotate('+(d.steer<1500?-20:d.steer>1500?20:0)+'deg)';if(pressed&&!d.armed)endDrive('poll-disarmed');armed=d.armed;$('drive').disabled=!armed;
travel.disabled=armed||arming;
if(armed && !pressed){travel.value=d.reverse?'reverse':'forward';showDirection();}

}catch(e){$('connection').textContent='OFFLINE';$('connection').className='stop';if(pressed||armed)endDrive('poll-error');}finally{polling=false;}}
setInterval(poll,250);poll();
</script></main></body></html>
)DKSHTML";

void sendData() {
  Shared v = snapshot();
  uint32_t now = millis();
  String j = "{\"dist\":[";
  for(int i=0;i<3;i++) {
    if(i) j += ',';
    if(fresh(v.s[i],now) && v.s[i].echo==Echo::Range) j += String(v.s[i].cm,1); else j += "null";
  }
  j += "],\"sonar\":[";
  for(int i=0;i<3;i++) {
    if(i) j += ',';
    j += '"'; j += echoLabel(v.s[i],now); j += '"';
  }
  j += "],\"status\":\""; j += v.status;
  j += "\",\"reason\":\""; j += v.reason;
  j += "\",\"armed\":"; j += (v.armed?"true":"false");
  j += ",\"reverse\":"; j += (v.reverse?"true":"false");
  j += ",\"firmware\":\"V5.12-R2\",\"recoveryReport\":\""; j += v.recoveryReport; j += '"';
  j += ",\"measuredTurnMs\":"; j += String(v.measuredTurnMs);
  j += ",\"throttle\":"; j += String(v.throttle);
  j += ",\"steer\":"; j += String(v.steer); j += '}';
  server.sendHeader("Cache-Control","no-store");
  server.send(200,"application/json",j);
}

void setup() {
  Serial.begin(115200);
  Serial.println("DKS V5.12-R2 avoidance | PWM=throttle/steer us | sonar=cm/result/ageMs");
  esp_reset_reason_t reset = esp_reset_reason();
  Serial.printf("Boot resetReason=%d brownout=%d\n", (int)reset, reset == ESP_RST_BROWNOUT);
  for(int i=0;i<3;i++) {
    pinMode(TRIG[i],OUTPUT); digitalWrite(TRIG[i],LOW);
    pinMode(ECHO[i],INPUT);
  }
  steering.setPeriodHertz(50); esc.setPeriodHertz(50);
  steering.attach(STEER_PIN,1000,2000);
  esc.attach(ESC_PIN,1000,2000);
  steering.writeMicroseconds(CENTER); esc.writeMicroseconds(NEUTRAL);
  if(!steering.attached() || !esc.attached()) {
    Serial.println("PWM attach failed. Do not operate.");
    while(true) delay(1000);
  }
  if(xTaskCreate(controlTask,"control",4096,nullptr,2,nullptr)!=pdPASS) {
    Serial.println("Control task failed. Do not operate.");
    while(true) delay(1000);
  }
  WiFi.mode(WIFI_AP);
  if (!WiFi.softAP(SSID,PASSWORD)) Serial.println("Dashboard access point startup failed");
  server.on("/",HTTP_GET,[](){server.sendHeader("Cache-Control","no-store");server.send_P(200,"text/html",PAGE);});
  server.on("/data",HTTP_GET,sendData);
  server.on("/arm",HTTP_POST,[](){
    const String dir=server.hasArg("dir")?server.arg("dir"):String("forward");
    if(dir!="forward" && dir!="reverse"){server.send(400,"text/plain","Invalid direction");return;}
    const bool reverse=dir=="reverse";
    Shared v=snapshot();
    uint32_t at = millis();
    if(v.armed || v.throttle!=NEUTRAL){
      server.send(409,"text/plain","Stop before arming again.");return;
    }
    if(!v.ready || !sensorsOK(v,at) || emergency(v)) {
      disarm("Cannot arm - sensors or startup", !v.ready ? "arm/startup" :
             !sensorsOK(v,at) ? "arm/sensor" : "arm/emergency", &v, at);
      server.send(409,"text/plain","Cannot arm: check startup and sensor clearance.");return;
    }
    if(reverse && within(v.s[2],WARNING_CM)){
      server.send(409,"text/plain","Cannot arm reverse: rear obstacle within 60 cm.");return;
    }
    portENTER_CRITICAL(&mux);
    StopTrace::capture("arm", "accepted", at, shared, StopTrace::lastPhase);
    shared.armed=true;shared.held=false;shared.reverse=reverse;
    shared.reason=reverse?"Hold to reverse straight":"Hold drive to operate";
    ++shared.session;
    portEXIT_CRITICAL(&mux);
    server.send(200,"text/plain",reverse?"Armed for straight reverse.":"Armed. Hold drive to operate.");
  });
  server.on("/hold",HTTP_POST,[](){
    const String dir=server.hasArg("dir")?server.arg("dir"):String("forward");
    const bool reverse=dir=="reverse";
    const bool valid=reverse || dir=="forward";
    bool accepted;
    portENTER_CRITICAL(&mux);
    uint32_t now=millis();
    accepted=shared.armed && valid && shared.reverse==reverse;
    if(accepted && shared.held && (uint32_t)(now-shared.heartbeat)>HOLD_TIMEOUT) {
      StopTrace::capture("hold", "late heartbeat", now, shared, StopTrace::lastPhase);
      shared.armed=false;shared.held=false;shared.reason="Drive command timeout - re-arm";accepted=false;
      ++shared.session;
    }
    if(accepted){shared.held=true;shared.heartbeat=now;}
    portEXIT_CRITICAL(&mux);
    server.send(accepted?200:409,"text/plain",accepted?"OK":"Stopped. Re-arm first.");
  });
  server.on("/stop",HTTP_POST,[](){
    const String tag = server.arg("via");
    const char *source = "stop/unspecified";
    static const char *const sources[] = {"stop/button","stop/pointerup","stop/pointercancel",
      "stop/lostpointercapture","stop/blur","stop/pagehide","stop/hidden","stop/hold-rejected",
      "stop/hold-network","stop/arm-network","stop/released","stop/poll-disarmed","stop/poll-error"};
    for (const char *label : sources) if (tag == label+5) { source=label; break; }
    disarm("Operator stop / released hold", source, nullptr, 0);
    server.send(200,"text/plain","Stopped");
  });
  server.begin();
  Serial.print("Dashboard: http://");Serial.println(WiFi.softAPIP());
}
void loop(){server.handleClient();StopTrace::service();delay(2);}
