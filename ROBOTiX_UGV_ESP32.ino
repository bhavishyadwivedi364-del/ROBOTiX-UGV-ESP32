#include <WiFi.h>
#include <WebServer.h>
#include "BluetoothSerial.h"

// Requires Arduino-ESP32 core 3.x, classic ESP32, "Huge APP" partition scheme.
const int MOTOR_PWM_CHANNEL = 0;
const int SERVO_PWM_CHANNEL = 4;   // separate timer from the motor PWM

// Small stand-in for the Servo library
class ScanServo {
  int pin = -1;
  bool on = false;
 public:
  void attach(int p) { pin = p; on = ledcAttachChannel(pin, 50, 14, SERVO_PWM_CHANNEL); }
  void write(int deg) { if (on) ledcWrite(pin, map(deg, 0, 180, 500, 2400) * 16383L / 20000); }
  void detach() { if (on) ledcDetach(pin); on = false; }
  bool attached() { return on; }
};

// ================================================================
// ROBOTiX UGV controller - ESP32 (Web + Bluetooth)
// Wi-Fi AP: configure AP_SSID/AP_PASSWORD | URL: 192.168.4.1
// Bluetooth name: ESP_Robot_BT
// ESP32 wiring differs from the NodeMCU version: see the pin list below.
// ================================================================

const char* AP_SSID = "YOUR_WIFI_SSID";
const char* AP_PASSWORD = "YOUR_WIFI_PASSWORD";

WebServer server(80);
BluetoothSerial SerialBT;
bool driveFromBluetooth = false;
ScanServo scannerServo;

// Motor wiring. ENA and ENB are both connected to GPIO14.
const uint8_t MOTOR_ENABLE_PIN = 14;
const uint8_t LEFT_IN1 = 27;
const uint8_t LEFT_IN2 = 26;
const uint8_t RIGHT_IN1 = 25;
const uint8_t RIGHT_IN2 = 33;

// Existing obstacle-avoidance hardware.
const uint8_t SERVO_PIN = 13;
const uint8_t ULTRASONIC_TRIG_PIN = 18;
const uint8_t ULTRASONIC_ECHO_PIN = 19; // Level-shift to <= 3.3 V.

// Existing two-sensor line-following wiring.
const uint8_t LEFT_IR_ANALOG_PIN = 34;
const uint8_t RIGHT_IR_DIGITAL_PIN = 35;

// Selectable PWM presets apply to manual, obstacle-avoidance, and line-follow modes.
// GPIO14 drives both L298N enable inputs, so both motors share one duty cycle.
int motorSpeedPercent = 30; // Default after every reboot.

int motorSpeedPwm() {
  // 10-bit PWM range is 0..1023; round to the nearest integer.
  return (motorSpeedPercent * 1023 + 50) / 100;
}
const int SENSOR_THRESHOLD = 2048; // ESP32 ADC range is 0..4095
const bool BLACK_IS_HIGH = true; // Change to false if black tape reads LOW on BOTH sensors.
const int OBSTACLE_DISTANCE_CM = 25;
const int SCAN_LEFT_ANGLE = 145;  // If servo scans opposite to expected, swap 145 and 35.
const int SCAN_RIGHT_ANGLE = 35;

IPAddress localIP(192, 168, 4, 1);
IPAddress gateway(192, 168, 4, 1);
IPAddress subnet(255, 255, 255, 0);

enum RobotMode : uint8_t { MODE_REMOTE, MODE_AVOID, MODE_LINE };
enum MoveCommand : uint8_t { MOVE_STOP, MOVE_FORWARD, MOVE_BACKWARD, MOVE_LEFT, MOVE_RIGHT, MOVE_FORWARD_LEFT, MOVE_FORWARD_RIGHT, MOVE_BACKWARD_LEFT, MOVE_BACKWARD_RIGHT };
enum AvoidState : uint8_t { AVOID_CRUISE, AVOID_WAIT_LEFT, AVOID_WAIT_RIGHT, AVOID_TURNING, AVOID_REVERSING, AVOID_REVERSE_TURN };

// Explicit declarations keep the Arduino sketch preprocessor from generating
// prototypes before these enum types are known.
const char* modeName(RobotMode mode);
const char* moveName(MoveCommand move);
void applyRemoteMove(MoveCommand move);
void setRobotMode(RobotMode newMode);

RobotMode robotMode = MODE_REMOTE;
MoveCommand remoteMove = MOVE_STOP;
unsigned long lastRemoteCommandMs = 0;
const unsigned long REMOTE_COMMAND_TIMEOUT_MS = 700;

AvoidState avoidState = AVOID_CRUISE;
unsigned long avoidStateStartedMs = 0;
unsigned long lastDistanceCheckMs = 0;
int leftScanDistanceCm = 0;
int rightScanDistanceCm = 0;
int lastDistanceCm = 0;
int avoidTurnDirection = -1; // -1 = left, +1 = right

int lastLineTurn = -1;
unsigned long lineLostSinceMs = 0;
const unsigned long LINE_SEARCH_LIMIT_MS = 1400;

const char* behaviourState = "Ready for manual driving";

static const char PAGE[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no,viewport-fit=cover">
<meta name="theme-color" content="#0a0f18">
<title>ROBOTiX • Bot Control</title>
<style>
:root{color-scheme:dark;--bg:#080d15;--panel:#101925;--panel2:#121f2b;--line:rgba(181,214,225,.13);--text:#eff9fb;--muted:#8ca3b2;--mint:#78f2c5;--cyan:#59d9f5;--purple:#a99bff;--orange:#ffbd77;--red:#ff647c;--radius:23px;--shadow:0 18px 50px rgba(0,0,0,.28)}
*{box-sizing:border-box}html{background:var(--bg);scroll-behavior:smooth}body{margin:0;background:radial-gradient(ellipse at 15% 0%,rgba(46,137,156,.19),transparent 35%),radial-gradient(ellipse at 100% 20%,rgba(101,78,190,.13),transparent 34%),var(--bg);color:var(--text);font-family:Inter,ui-sans-serif,system-ui,-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif;min-height:100vh}button{font:inherit;color:inherit;border:0;cursor:pointer;-webkit-tap-highlight-color:transparent}button:focus-visible{outline:2px solid var(--mint);outline-offset:3px}.app{width:min(100%,760px);margin:0 auto;padding:calc(15px + env(safe-area-inset-top)) 16px calc(26px + env(safe-area-inset-bottom))}.topbar{display:flex;align-items:center;justify-content:space-between;gap:12px;margin:2px 1px 19px}.brand{display:flex;align-items:center;gap:10px;min-width:0}.brand-mark{width:43px;height:43px;border-radius:15px;background:linear-gradient(140deg,var(--mint),var(--cyan));display:grid;place-items:center;color:#06121a;box-shadow:0 7px 24px rgba(89,217,245,.2);flex-shrink:0}.brand-mark svg{width:25px;height:25px}.brand-name{font-size:13px;letter-spacing:.16em;font-weight:900}.brand-sub{font-size:10px;color:var(--muted);letter-spacing:.13em;margin-top:4px}.link-pill{display:flex;gap:7px;align-items:center;padding:9px 10px;border:1px solid var(--line);border-radius:99px;background:rgba(15,26,37,.8);font-size:10px;letter-spacing:.06em;color:#bdd0d9;white-space:nowrap}.status-dot{width:7px;height:7px;border-radius:50%;background:var(--orange);box-shadow:0 0 0 4px rgba(255,189,119,.10)}.link-pill.online .status-dot{background:var(--mint);box-shadow:0 0 0 4px rgba(120,242,197,.10)}.hero{position:relative;border:1px solid rgba(147,206,222,.16);border-radius:29px;overflow:hidden;background:linear-gradient(145deg,rgba(21,39,52,.98),rgba(10,19,29,.98));box-shadow:var(--shadow);padding:21px 18px 18px;margin-bottom:25px}.hero:before{content:"";position:absolute;width:270px;height:270px;right:-100px;top:-135px;border-radius:50%;border:1px solid rgba(120,242,197,.10);box-shadow:0 0 0 22px rgba(120,242,197,.025),0 0 0 46px rgba(120,242,197,.02);pointer-events:none}.hero-head{display:flex;justify-content:space-between;align-items:flex-start;gap:10px;position:relative;z-index:1}.eyebrow{font-size:10px;letter-spacing:.19em;color:var(--mint);font-weight:850;text-transform:uppercase}.hero h1{margin:7px 0 6px;font-size:clamp(25px,6vw,35px);line-height:1.05;letter-spacing:-.05em;font-weight:900}.hero p{margin:0;color:#9fb5c0;font-size:12px;line-height:1.5;max-width:300px}.halt{background:rgba(255,100,124,.10);color:#ff9aaa;border:1px solid rgba(255,100,124,.32);border-radius:13px;padding:10px 12px;font-size:10px;font-weight:900;letter-spacing:.08em;display:flex;align-items:center;gap:7px;white-space:nowrap}.halt:active{transform:scale(.97);background:rgba(255,100,124,.22)}.bot-stage{height:220px;position:relative;display:flex;align-items:center;justify-content:center;margin:2px -4px -2px;overflow:hidden}.stage-grid{position:absolute;inset:0;background-image:linear-gradient(rgba(114,182,197,.075) 1px,transparent 1px),linear-gradient(90deg,rgba(114,182,197,.075) 1px,transparent 1px);background-size:24px 24px;mask-image:radial-gradient(ellipse at center,#000 6%,transparent 75%);opacity:.72}.floor-glow{position:absolute;width:210px;height:65px;bottom:20px;border-radius:50%;background:rgba(89,217,245,.13);filter:blur(20px)}.radar{position:absolute;width:192px;height:192px;border:1px solid rgba(120,242,197,.13);border-radius:50%;box-shadow:0 0 0 19px rgba(120,242,197,.025),0 0 0 39px rgba(120,242,197,.018)}.radar:after{content:"";position:absolute;inset:12px;border:1px dashed rgba(120,242,197,.18);border-radius:50%}.radar-sweep{position:absolute;inset:0;border-radius:50%;background:conic-gradient(from 0deg,transparent 0 76%,rgba(120,242,197,.26) 95%,transparent 100%);animation:spin 5s linear infinite;opacity:.7}.bot-visual{position:relative;width:205px;height:145px;z-index:2;filter:drop-shadow(0 12px 20px rgba(0,0,0,.28));transition:transform .25s ease}.bot-stage[data-mode="avoid"] .bot-visual{animation:float 2.5s ease-in-out infinite}.bot-stage[data-mode="line"] .bot-visual{animation:bob 1.8s ease-in-out infinite}.bot-stage[data-moving="left"] .bot-visual{transform:rotate(-7deg) translateX(-4px)}.bot-stage[data-moving="right"] .bot-visual,.bot-stage[data-moving="forward-right"] .bot-visual,.bot-stage[data-moving="backward-right"] .bot-visual{transform:rotate(7deg) translateX(4px)}.bot-stage[data-moving="left"] .bot-visual,.bot-stage[data-moving="forward-left"] .bot-visual,.bot-stage[data-moving="backward-left"] .bot-visual{transform:rotate(-7deg) translateX(-4px)}.bot-stage[data-moving="backward"] .bot-visual,.bot-stage[data-moving="backward-left"] .bot-visual,.bot-stage[data-moving="backward-right"] .bot-visual{transform:translateY(5px) scale(.97)}.bot-stage[data-moving="forward"] .bot-visual,.bot-stage[data-moving="forward-left"] .bot-visual,.bot-stage[data-moving="forward-right"] .bot-visual{transform:translateY(-3px) scale(1.02)}.wheel-spin{transform-box:fill-box;transform-origin:center;animation:wheel 1s linear infinite;animation-play-state:paused}.bot-stage.is-moving .wheel-spin{animation-play-state:running}.bot-stage[data-mode="avoid"] .radar-sweep{opacity:1}.bot-stage[data-mode="line"] .line-beam{opacity:1;animation:linePulse 1s ease-in-out infinite}.line-beam{opacity:.3}.bot-stage[data-mode="remote"] .radar-sweep{opacity:.22}.stage-label{position:absolute;bottom:4px;left:0;right:0;display:flex;justify-content:center;align-items:center;gap:7px;font-size:9px;letter-spacing:.18em;text-transform:uppercase;font-weight:800;color:#b3c8d2}.stage-label span{width:5px;height:5px;border-radius:50%;background:var(--mint)}.section-heading{display:flex;align-items:flex-end;justify-content:space-between;gap:12px;margin:25px 2px 13px}.section-heading h2{font-size:16px;letter-spacing:-.02em;margin:0;font-weight:850}.section-heading p{font-size:10px;color:var(--muted);margin:5px 0 0}.step-index{font-size:10px;letter-spacing:.15em;color:#6e8a9b;font-weight:800}.mode-grid{display:grid;grid-template-columns:1fr;gap:10px}.mode-card{width:100%;position:relative;display:flex;align-items:center;gap:13px;padding:14px 14px;border:1px solid var(--line);border-radius:19px;background:linear-gradient(135deg,rgba(18,31,43,.97),rgba(12,21,31,.97));text-align:left;transition:border-color .18s,transform .18s,background .18s;overflow:hidden}.mode-card:active{transform:scale(.985)}.mode-card.active{border-color:rgba(120,242,197,.58);background:linear-gradient(135deg,rgba(24,54,57,.92),rgba(13,32,39,.98));box-shadow:inset 0 0 0 1px rgba(120,242,197,.08)}.mode-icon{width:48px;height:48px;border-radius:15px;display:grid;place-items:center;flex-shrink:0}.mode-icon svg{width:25px;height:25px}.mode-icon.mint{background:rgba(120,242,197,.11);color:var(--mint)}.mode-icon.purple{background:rgba(169,155,255,.13);color:var(--purple)}.mode-icon.orange{background:rgba(255,189,119,.12);color:var(--orange)}.mode-copy{min-width:0;flex:1}.mode-kicker{font-size:9px;letter-spacing:.16em;font-weight:850;color:var(--muted);margin-bottom:5px}.mode-title{font-size:14px;font-weight:900;letter-spacing:.02em}.mode-desc{font-size:11px;line-height:1.4;color:#91a8b5;margin-top:4px}.mode-arrow{color:#718897;font-size:21px;padding:0 2px}.mode-card.active .mode-arrow{color:var(--mint)}.active-tag{display:none;position:absolute;top:8px;right:34px;color:var(--mint);font-size:8px;letter-spacing:.1em;font-weight:900}.mode-card.active .active-tag{display:block}.panel{margin-top:22px;border:1px solid var(--line);border-radius:25px;background:linear-gradient(145deg,rgba(16,28,40,.97),rgba(10,18,27,.97));padding:17px;box-shadow:var(--shadow)}.panel-top{display:flex;justify-content:space-between;align-items:flex-start;gap:12px}.panel-title{font-size:18px;font-weight:900;letter-spacing:-.03em;margin:0}.panel-sub{font-size:11px;color:var(--muted);margin:5px 0 0;line-height:1.45}.mode-badge{font-size:9px;letter-spacing:.1em;font-weight:900;color:var(--mint);border:1px solid rgba(120,242,197,.23);background:rgba(120,242,197,.07);padding:8px 9px;border-radius:99px;white-space:nowrap}.mode-content{margin-top:18px}.controller-wrap{display:flex;flex-direction:column;align-items:center;gap:15px}.dpad{width:min(100%,310px);display:grid;grid-template-columns:repeat(3,1fr);grid-template-rows:repeat(3,80px);gap:9px;touch-action:none}.dir{position:relative;border:1px solid rgba(137,196,211,.19);background:linear-gradient(150deg,#1b2b39,#111d29);border-radius:19px;display:flex;align-items:center;justify-content:center;flex-direction:column;gap:3px;box-shadow:0 6px 0 #08111b,0 10px 18px rgba(0,0,0,.16);touch-action:none;user-select:none;-webkit-user-select:none;transition:transform .08s,border-color .08s,background .08s}.dir svg{width:27px;height:27px;color:#d9f9fb;stroke-width:2.4}.dir span{font-size:9px;letter-spacing:.1em;text-transform:uppercase;color:#92aab7;font-weight:850}.dir:active,.dir.pressed{transform:translateY(4px);box-shadow:0 2px 0 #08111b;background:linear-gradient(150deg,#21474c,#142c36);border-color:rgba(120,242,197,.8)}.dir:active svg,.dir.pressed svg{color:var(--mint)}.dir-up{grid-column:2;grid-row:1}.dir-left{grid-column:1;grid-row:2}.dir-stop{grid-column:2;grid-row:2;background:linear-gradient(150deg,#42222e,#291722);border-color:rgba(255,100,124,.36)}.dir-stop svg{color:#ff8196}.dir-stop span{color:#ff9aaa}.dir-right{grid-column:3;grid-row:2}.dir-down{grid-column:2;grid-row:3}.controller-note{display:flex;align-items:center;justify-content:center;gap:7px;text-align:center;color:#91a8b5;font-size:10px;line-height:1.5}.controller-note svg{width:14px;height:14px;color:var(--mint);flex-shrink:0}.joystick-topline{width:min(100%,330px);display:flex;justify-content:space-between;align-items:center;gap:8px;margin-bottom:2px}.joystick-hint{font-size:9px;letter-spacing:.13em;color:#89a6b4;font-weight:850}.speed-pill{display:inline-flex;align-items:center;gap:6px;padding:7px 9px;border-radius:99px;border:1px solid rgba(120,242,197,.23);background:rgba(120,242,197,.07);font-size:9px;letter-spacing:.08em;color:#bcefe0;font-weight:850;white-space:nowrap}.speed-pill strong{font-size:11px;color:var(--mint)}.speed-chip{display:inline-flex;align-items:center;gap:7px;margin-top:10px;padding:7px 10px;border:1px solid rgba(120,242,197,.2);border-radius:99px;background:rgba(120,242,197,.06);color:#b8dbd7;font-size:9px;font-weight:850;letter-spacing:.1em}.speed-chip-dot{width:6px;height:6px;border-radius:50%;background:var(--mint);box-shadow:0 0 10px rgba(120,242,197,.65)}.joystick-base{position:relative;width:min(78vw,300px);aspect-ratio:1;border:1px solid rgba(120,242,197,.28);border-radius:50%;overflow:hidden;touch-action:none;user-select:none;-webkit-user-select:none;background:radial-gradient(circle at 50% 43%,rgba(50,108,119,.65),rgba(19,39,53,.97) 56%,rgba(9,18,28,.99) 100%);box-shadow:inset 0 0 0 8px rgba(6,14,23,.32),inset 0 0 30px rgba(0,0,0,.32),0 15px 32px rgba(0,0,0,.28);cursor:grab;flex-shrink:0}.joystick-base:before{content:"";position:absolute;inset:12%;border:1px dashed rgba(120,242,197,.2);border-radius:50%;pointer-events:none}.joystick-base:after{content:"";position:absolute;inset:27%;border:1px solid rgba(120,242,197,.12);border-radius:50%;pointer-events:none}.joystick-base.dragging{cursor:grabbing;border-color:rgba(120,242,197,.7);box-shadow:inset 0 0 0 8px rgba(6,14,23,.32),inset 0 0 30px rgba(0,0,0,.32),0 0 28px rgba(120,242,197,.10)}.joy-cross{position:absolute;background:rgba(120,242,197,.09);pointer-events:none}.joy-cross-x{height:1px;width:72%;top:50%;left:14%}.joy-cross-y{width:1px;height:72%;left:50%;top:14%}.joy-direction{position:absolute;z-index:1;color:rgba(190,224,228,.68);font-size:21px;font-weight:700;line-height:1;pointer-events:none;text-shadow:0 2px 8px rgba(0,0,0,.3)}.joy-n{left:50%;top:7%;transform:translateX(-50%)}.joy-s{left:50%;bottom:7%;transform:translateX(-50%)}.joy-w{left:7%;top:50%;transform:translateY(-50%)}.joy-e{right:7%;top:50%;transform:translateY(-50%)}.joy-ne{right:18%;top:17%;font-size:15px}.joy-nw{left:18%;top:17%;font-size:15px}.joy-se{right:18%;bottom:17%;font-size:15px}.joy-sw{left:18%;bottom:17%;font-size:15px}.joystick-knob{position:absolute;z-index:3;left:50%;top:50%;width:31%;aspect-ratio:1;transform:translate(-50%,-50%);border-radius:50%;display:grid;place-items:center;border:1px solid rgba(226,255,248,.8);background:radial-gradient(circle at 35% 25%,#e6fff8 0%,#91f0d8 30%,#41c3c4 68%,#21818f 100%);box-shadow:0 7px 0 #15505a,0 13px 22px rgba(0,0,0,.38),inset 0 2px 4px rgba(255,255,255,.7);transition:left .055s linear,top .055s linear;pointer-events:none}.joystick-base.dragging .joystick-knob{transition:none;box-shadow:0 5px 0 #15505a,0 10px 18px rgba(0,0,0,.34),inset 0 2px 4px rgba(255,255,255,.7)}.joystick-knob svg{width:46%;height:46%;color:#083640;filter:drop-shadow(0 1px 0 rgba(255,255,255,.2))}.joystick-state{display:flex;align-items:center;justify-content:center;gap:8px;color:#b4d1d8;font-size:10px;letter-spacing:.14em;font-weight:900;margin-top:1px}.joystick-state-dot{width:7px;height:7px;border-radius:50%;background:var(--mint);box-shadow:0 0 0 4px rgba(120,242,197,.08)}.joystick-state.moving .joystick-state-dot{animation:pulse 1.2s ease infinite}.joy-stop-button{width:min(100%,330px);min-height:45px;border-radius:15px;background:linear-gradient(135deg,#512534,#321823);border:1px solid rgba(255,100,124,.38);color:#ffb4c0;display:flex;align-items:center;justify-content:center;gap:8px;font-size:11px;letter-spacing:.14em;font-weight:950;box-shadow:0 5px 0 #1d0e14}.joy-stop-button:active{transform:translateY(3px);box-shadow:0 2px 0 #1d0e14}.joy-stop-button svg{width:17px;height:17px}.controller-wrap{gap:12px}.controller-note{max-width:330px}.auto-panel{display:none;border:1px solid rgba(169,155,255,.18);background:linear-gradient(135deg,rgba(169,155,255,.085),rgba(89,217,245,.04));border-radius:20px;padding:18px;text-align:center}.auto-panel.show{display:block;animation:fadeIn .25s ease}.auto-orbit{position:relative;margin:0 auto 14px;width:68px;height:68px;border-radius:50%;display:grid;place-items:center;border:1px solid rgba(169,155,255,.35);color:var(--purple)}.auto-orbit:before,.auto-orbit:after{content:"";position:absolute;inset:-7px;border:1px dashed rgba(169,155,255,.28);border-radius:50%;animation:spin 9s linear infinite}.auto-orbit:after{inset:7px;border-style:solid;opacity:.4;animation-direction:reverse}.auto-orbit svg{width:30px;height:30px;z-index:1}.auto-panel h3{font-size:16px;font-weight:900;margin:0 0 7px}.auto-panel p{color:#a5b8c5;font-size:12px;line-height:1.6;margin:0 auto;max-width:290px}.auto-status{display:inline-flex;align-items:center;gap:7px;margin-top:15px;padding:9px 11px;border-radius:99px;color:var(--mint);background:rgba(120,242,197,.08);border:1px solid rgba(120,242,197,.18);font-size:9px;letter-spacing:.12em;font-weight:900}.auto-status i{width:6px;height:6px;border-radius:50%;background:var(--mint);animation:pulse 1.6s ease infinite}.auto-warning{margin-top:12px;color:#8099a9;font-size:10px;line-height:1.5}.telemetry{display:grid;grid-template-columns:1fr 1fr;gap:9px;margin-top:14px}.metric{padding:12px;border:1px solid var(--line);background:rgba(7,15,23,.36);border-radius:16px}.metric-label{color:#718c9d;font-size:9px;letter-spacing:.13em;font-weight:800}.metric-value{margin-top:6px;font-size:13px;font-weight:850}.metric-value small{font-size:10px;color:var(--muted);font-weight:600}.footer{padding:19px 5px 5px;color:#607988;text-align:center;font-size:10px;line-height:1.7}.footer strong{color:#a9c0cb;letter-spacing:.08em}.toast{position:fixed;left:50%;bottom:calc(18px + env(safe-area-inset-bottom));z-index:10;width:calc(100% - 32px);max-width:440px;transform:translate(-50%,18px);padding:13px 15px;border:1px solid rgba(255,100,124,.3);border-radius:16px;background:#20151d;color:#ffced6;font-size:12px;box-shadow:var(--shadow);opacity:0;pointer-events:none;transition:opacity .2s,transform .2s}.toast.show{opacity:1;transform:translate(-50%,0)}.visually-hidden{position:absolute;width:1px;height:1px;padding:0;margin:-1px;overflow:hidden;clip:rect(0,0,0,0);white-space:nowrap;border:0}
@keyframes spin{to{transform:rotate(360deg)}}@keyframes pulse{50%{opacity:.35;box-shadow:0 0 0 5px rgba(120,242,197,.07)}}@keyframes float{0%,100%{transform:translateY(0)}50%{transform:translateY(-4px)}}@keyframes bob{0%,100%{transform:translateY(0)}50%{transform:translateY(-3px)}}@keyframes wheel{to{transform:rotate(360deg)}}@keyframes linePulse{0%,100%{opacity:.25}50%{opacity:1}}@keyframes fadeIn{from{opacity:0;transform:translateY(5px)}to{opacity:1;transform:translateY(0)}}
@media(min-width:580px){.app{padding-left:24px;padding-right:24px}.mode-grid{grid-template-columns:repeat(3,minmax(0,1fr))}.mode-card{flex-direction:column;align-items:flex-start;min-height:185px;padding:15px}.mode-arrow{position:absolute;right:12px;top:15px}.active-tag{top:auto;bottom:13px;right:13px}.mode-icon{width:43px;height:43px}.mode-title{font-size:13px}.mode-desc{font-size:10px}.bot-stage{height:235px}.hero{padding:24px}.section-heading h2{font-size:18px}}
@media(prefers-reduced-motion:reduce){*,*:before,*:after{animation-duration:.01ms!important;animation-iteration-count:1!important;scroll-behavior:auto!important;transition:none!important}}
</style>
<style>
.speed-panel{margin:0 0 24px;padding:18px 16px 15px;border:1px solid rgba(147,206,222,.16);border-radius:24px;background:linear-gradient(145deg,rgba(17,29,42,.97),rgba(10,18,28,.98));box-shadow:0 16px 38px rgba(0,0,0,.20)}
.speed-panel-head{display:flex;justify-content:space-between;align-items:flex-start;gap:12px;margin-bottom:17px}.speed-panel-head h2{margin:6px 0 5px;font-size:20px;font-weight:900;letter-spacing:-.035em}.speed-panel-head p{margin:0;max-width:330px;color:var(--muted);font-size:11px;line-height:1.5}.current-speed-chip{flex-shrink:0;display:flex;flex-direction:column;align-items:center;gap:3px;padding:8px 10px;border:1px solid rgba(120,242,197,.28);border-radius:14px;background:rgba(120,242,197,.07);min-width:69px}.current-speed-chip strong{font-size:20px;line-height:1;color:var(--mint);font-variant-numeric:tabular-nums}.current-speed-chip span{font-size:8px;letter-spacing:.12em;color:#aac6ca;font-weight:800}
.speed-panel-content{display:grid;grid-template-columns:148px minmax(0,1fr);gap:17px;align-items:center}.speed-dial-wrap{display:flex;align-items:center;flex-direction:column;gap:8px}.speed-dial-label,.speed-dial-foot{font-size:9px;letter-spacing:.14em;color:var(--muted);font-weight:850;text-align:center;text-transform:uppercase}.speed-dial-foot{font-size:8px;letter-spacing:.03em;text-transform:none;font-weight:600}.speed-dial{position:relative;width:146px;height:146px;flex-shrink:0;border-radius:50%;border:1px solid rgba(120,242,197,.25);background:radial-gradient(circle at 50% 43%,rgba(89,217,245,.12),rgba(16,31,43,.95) 68%);box-shadow:inset 0 0 0 7px rgba(89,217,245,.035),0 0 28px rgba(89,217,245,.06);touch-action:none;user-select:none;cursor:grab;outline:none}.speed-dial:focus-visible{box-shadow:0 0 0 3px rgba(120,242,197,.22),inset 0 0 0 7px rgba(89,217,245,.035)}.speed-dial.dragging{cursor:grabbing;border-color:var(--mint)}.dial-mark{position:absolute;z-index:2;color:#8098a7;font-size:10px;line-height:1;font-weight:900;pointer-events:none}.mark-30{left:17px;top:19px}.mark-50{right:17px;top:19px}.mark-70{right:15px;bottom:19px}.mark-100{left:10px;bottom:19px}.speed-knob-face{position:absolute;width:78px;height:78px;left:50%;top:50%;transform:translate(-50%,-50%);border-radius:50%;border:1px solid rgba(120,242,197,.35);background:linear-gradient(145deg,#233949,#0a141f);box-shadow:inset 0 2px 6px rgba(255,255,255,.04),0 7px 16px rgba(0,0,0,.35);pointer-events:none}.speed-needle{position:absolute;width:4px;height:29px;left:calc(50% - 2px);top:calc(50% - 29px);border-radius:5px 5px 2px 2px;background:var(--mint);box-shadow:0 0 12px rgba(120,242,197,.55);transform-origin:50% 29px;transform:rotate(-45deg);transition:transform .18s cubic-bezier(.2,.8,.2,1)}.speed-knob-cap{position:absolute;left:50%;top:50%;width:13px;height:13px;border-radius:50%;background:#d8fff3;border:3px solid #497c7b;transform:translate(-50%,-50%);box-shadow:0 0 12px rgba(120,242,197,.2)}
.speed-presets{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:8px}.speed-preset{min-width:0;min-height:62px;padding:9px 8px;display:flex;flex-direction:column;justify-content:center;align-items:flex-start;gap:5px;text-align:left;border-radius:14px;border:1px solid rgba(181,214,225,.13);background:rgba(255,255,255,.025);transition:background .18s,border-color .18s,transform .18s}.speed-preset:active{transform:scale(.98)}.speed-preset strong{font-size:19px;line-height:1;color:#e5f1f5;font-variant-numeric:tabular-nums}.speed-preset span{font-size:8px;letter-spacing:.11em;color:#78919f;font-weight:900}.speed-preset.active{border-color:rgba(120,242,197,.6);background:linear-gradient(145deg,rgba(120,242,197,.15),rgba(89,217,245,.06));box-shadow:inset 0 0 0 1px rgba(120,242,197,.06)}.speed-preset.active strong{color:var(--mint)}.speed-preset.active span{color:#adddcf}.speed-footnote{display:flex;align-items:flex-start;gap:8px;margin-top:15px;padding-top:12px;border-top:1px solid rgba(181,214,225,.10);color:#91a8b4;font-size:10px;line-height:1.5}.speed-footnote-icon{display:grid;place-items:center;width:19px;height:19px;flex-shrink:0;border-radius:7px;background:rgba(120,242,197,.1);color:var(--mint);font-weight:900}.speed-preset:disabled{opacity:.6;cursor:wait}
@media(max-width:370px){.speed-panel{padding:15px 12px}.speed-panel-content{grid-template-columns:128px minmax(0,1fr);gap:10px}.speed-dial{width:128px;height:128px}.speed-knob-face{width:70px;height:70px}.speed-needle{height:25px;top:calc(50% - 25px);transform-origin:50% 25px}.mark-30{left:14px;top:16px}.mark-50{right:14px;top:16px}.mark-70{right:12px;bottom:16px}.mark-100{left:7px;bottom:16px}.speed-preset{min-height:58px;padding:8px 6px}.speed-preset strong{font-size:17px}}
@media(max-width:335px){.speed-panel-content{grid-template-columns:1fr}.speed-dial{width:146px;height:146px}.speed-knob-face{width:78px;height:78px}.speed-needle{height:29px;top:calc(50% - 29px);transform-origin:50% 29px}.speed-presets{grid-template-columns:repeat(4,minmax(0,1fr))}.speed-preset{align-items:center;text-align:center;min-height:58px}.speed-preset strong{font-size:14px}.speed-preset span{font-size:7px}}
</style>
</head>
<body>
<div class="app">
  <header class="topbar">
    <div class="brand">
      <div class="brand-mark" aria-hidden="true"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round"><rect x="4" y="7" width="16" height="13" rx="4"/><path d="M12 3v4M9 12h.01M15 12h.01M9 16h6"/><path d="M2 11v5M22 11v5"/></svg></div>
      <div><div class="brand-name">ROBOTiX <span style="color:var(--mint)">LAB</span></div><div class="brand-sub">UGV CONTROL SYSTEM</div></div>
    </div>
    <div class="link-pill" id="linkPill"><span class="status-dot"></span><span id="linkLabel">CHECKING LINK</span></div>
  </header>

  <section class="hero" aria-label="Interactive robot visual">
    <div class="hero-head">
      <div><div class="eyebrow">FIELD UNIT / 01</div><h1>Meet your<br>bot's cockpit.</h1><p>One tiny robot. Three ways to explore. Choose a mode and bring it to life.</p><div class="speed-chip"><span class="speed-chip-dot"></span> MOTOR OUTPUT <span id="heroSpeedPercent">30%</span> · ALL MODES</div></div>
      <button class="halt" id="haltBtn" aria-label="Emergency stop"><svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.5"><rect x="5" y="5" width="14" height="14" rx="3"/><path d="M9 9l6 6m0-6l-6 6"/></svg> HALT</button>
    </div>
    <div class="bot-stage" id="botStage" data-mode="remote" data-moving="stop">
      <div class="stage-grid"></div><div class="radar"><div class="radar-sweep"></div></div><div class="floor-glow"></div>
      <svg class="bot-visual" viewBox="0 0 240 170" role="img" aria-label="Animated illustration of the robot">
        <defs><linearGradient id="body" x1="0" y1="0" x2="1" y2="1"><stop stop-color="#d6fff5"/><stop offset=".44" stop-color="#83e9d1"/><stop offset="1" stop-color="#2da8bd"/></linearGradient><linearGradient id="top" x1="0" y1="0" x2="1" y2="1"><stop stop-color="#294657"/><stop offset="1" stop-color="#142430"/></linearGradient><linearGradient id="tire" x1="0" y1="0" x2="1" y2="1"><stop stop-color="#435c69"/><stop offset="1" stop-color="#101922"/></linearGradient><filter id="glow"><feGaussianBlur stdDeviation="3" result="b"/><feMerge><feMergeNode in="b"/><feMergeNode in="SourceGraphic"/></feMerge></filter></defs>
        <ellipse cx="120" cy="145" rx="78" ry="13" fill="#04090e" opacity=".5"/>
        <g class="wheel-spin"><rect x="32" y="72" width="26" height="61" rx="9" fill="url(#tire)" stroke="#6b8791" stroke-width="2"/><path d="M39 79v47m7-48v47m7-44v40" stroke="#6b8791" stroke-width="2" stroke-linecap="round" opacity=".7"/></g>
        <g class="wheel-spin"><rect x="182" y="72" width="26" height="61" rx="9" fill="url(#tire)" stroke="#6b8791" stroke-width="2"/><path d="M189 79v47m7-48v47m7-44v40" stroke="#6b8791" stroke-width="2" stroke-linecap="round" opacity=".7"/></g>
        <path d="M48 68Q48 59 59 59H181Q192 59 192 70V120Q192 132 180 132H60Q48 132 48 120Z" fill="url(#body)" stroke="#b5fff0" stroke-width="1.5"/>
        <path d="M59 61H181L169 43H71Z" fill="url(#top)" stroke="#5ca7b4" stroke-width="1.2"/>
        <path d="M77 45L86 32H154L163 45" fill="#1a3443" stroke="#5aa7b3" stroke-width="1.5"/>
        <rect x="91" y="21" width="58" height="27" rx="9" fill="url(#top)" stroke="#4b8294" stroke-width="1.3"/>
        <rect x="99" y="28" width="42" height="12" rx="6" fill="#071722" stroke="#417b8c"/>
        <circle cx="109" cy="34" r="3.1" fill="#78f2c5" filter="url(#glow)"/><circle cx="131" cy="34" r="3.1" fill="#59d9f5" filter="url(#glow)"/>
        <path d="M120 21V13" stroke="#b4fced" stroke-width="2"/><circle cx="120" cy="10" r="4" fill="#78f2c5" filter="url(#glow)"/>
        <rect x="72" y="78" width="96" height="33" rx="8" fill="#102632" opacity=".95" stroke="#488695"/>
        <path d="M87 93h20m6 0h8m6 0h25" stroke="#78f2c5" stroke-width="2" stroke-linecap="round"/><circle cx="90" cy="105" r="2" fill="#59d9f5"/><circle cx="150" cy="105" r="2" fill="#59d9f5"/>
        <rect x="58" y="117" width="124" height="5" rx="2.5" fill="#1e6f7b" opacity=".8"/>
        <path class="line-beam" d="M86 132L72 154H168L154 132Z" fill="#78f2c5" opacity=".17" stroke="#78f2c5" stroke-width="1" stroke-dasharray="3 3"/>
        <g fill="#ffbd77"><circle cx="58" cy="81" r="3"/><circle cx="182" cy="81" r="3"/></g>
      </svg>
      <div class="stage-label"><span></span><b id="stageLabel">JOYSTICK DRIVE READY</b></div>
    </div>
  </section>

  <div class="section-heading"><div><h2>Choose your mode</h2><p>Tap a mode to change how your bot moves.</p></div><span class="step-index">01 / 03</span></div>
  <section class="mode-grid" aria-label="Robot modes">
    <button class="mode-card active" data-mode="remote" aria-pressed="true">
      <span class="mode-icon mint"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round"><path d="M12 3v5m-4 5v-2a4 4 0 0 1 8 0v2M5 13h14l2 7H3l2-7Z"/><path d="M8 16v1m8-1v1"/></svg></span>
      <span class="mode-copy"><span class="mode-kicker">01 · MANUAL CONTROL</span><div class="mode-title">JOYSTICK DRIVE</div><div class="mode-desc">Use the joystick to steer in any direction.</div></span><span class="mode-arrow">›</span><span class="active-tag">SELECTED</span>
    </button>
    <button class="mode-card" data-mode="avoid" aria-pressed="false">
      <span class="mode-icon purple"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round"><path d="M12 22s8-4 8-11V5l-8-3-8 3v6c0 7 8 11 8 11Z"/><path d="M8 12h8M12 8v8"/><path d="M4 2L2 4m18-2 2 2" opacity=".6"/></svg></span>
      <span class="mode-copy"><span class="mode-kicker">02 · AUTONOMOUS NAV</span><div class="mode-title">SMART AVOID</div><div class="mode-desc">Find a clear path around nearby obstacles.</div></span><span class="mode-arrow">›</span><span class="active-tag">SELECTED</span>
    </button>
    <button class="mode-card" data-mode="line" aria-pressed="false">
      <span class="mode-icon orange"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round"><path d="M4 21c6-1 1-8 7-10s3-5 9-8"/><path d="M4 15c2 0 2 2 2 3" opacity=".6"/><circle cx="18.5" cy="4.5" r="2.5"/><path d="M11 11l-2-2m2 2 3 1"/></svg></span>
      <span class="mode-copy"><span class="mode-kicker">03 · PATH TRACKING</span><div class="mode-title">LINE FOLLOW</div><div class="mode-desc">Follow the track using both IR sensors.</div></span><span class="mode-arrow">›</span><span class="active-tag">SELECTED</span>
    </button>
  </section>

  <section class="speed-panel" aria-labelledby="speedPanelTitle">
    <div class="speed-panel-head">
      <div><div class="eyebrow">POWER CONTROL / 4 DETENTS</div><h2 id="speedPanelTitle">Choose your speed.</h2><p>One setting controls Joystick Drive, Smart Avoid and Line Follow.</p></div>
      <div class="current-speed-chip"><strong id="speedCurrentLabel">30%</strong><span>SELECTED</span></div>
    </div>
    <div class="speed-panel-content">
      <div class="speed-dial-wrap">
        <div class="speed-dial-label">TURN THE DIAL</div>
        <div class="speed-dial" id="speedDial" role="slider" tabindex="0" aria-label="Discrete motor PWM control: tap to cycle presets or drag to choose" aria-valuemin="30" aria-valuemax="100" aria-valuenow="30" aria-valuetext="30 percent">
          <span class="dial-mark mark-30">30</span><span class="dial-mark mark-50">50</span><span class="dial-mark mark-70">70</span><span class="dial-mark mark-100">100</span>
          <div class="speed-knob-face"><span class="speed-needle" id="speedNeedle"></span><span class="speed-knob-cap"></span></div>
        </div>
        <div class="speed-dial-foot">Tap to cycle · drag to select</div>
      </div>
      <div class="speed-presets" role="group" aria-label="Allowed motor speed presets">
        <button class="speed-preset active" data-speed="30" aria-pressed="true"><strong>30%</strong><span>GENTLE</span></button>
        <button class="speed-preset" data-speed="50" aria-pressed="false"><strong>50%</strong><span>BALANCED</span></button>
        <button class="speed-preset" data-speed="70" aria-pressed="false"><strong>70%</strong><span>FAST</span></button>
        <button class="speed-preset" data-speed="100" aria-pressed="false"><strong>100%</strong><span>MAX</span></button>
      </div>
    </div>
    <div class="speed-footnote"><span class="speed-footnote-icon">↗</span><span>Applies to every driving mode. These percentages set PWM output; actual wheel speed depends on the battery, motor load and driver voltage drop. Use 100% only after testing at lower speeds.</span></div>
  </section>

  <section class="panel" aria-live="polite">
    <div class="panel-top"><div><div class="eyebrow" id="panelEyebrow">CONTROL DECK / MANUAL</div><h2 class="panel-title" id="panelTitle">Take the controls.</h2><p class="panel-sub" id="panelSub">Drag the joystick to steer. Let go to stop.</p></div><div class="mode-badge" id="modeBadge">JOYSTICK DRIVE</div></div>
    <div class="mode-content" id="remoteContent">
      <div class="controller-wrap">
        <div class="joystick-topline"><span class="joystick-hint">DRAG TO STEER</span><span class="speed-pill">MOTOR SPEED <strong id="joystickSpeedPercent">30%</strong></span></div>
        <div class="joystick-base" id="joystickBase" role="application" aria-label="Virtual joystick. Drag in a direction to drive; release to stop." tabindex="0">
          <div class="joy-cross joy-cross-x"></div><div class="joy-cross joy-cross-y"></div>
          <span class="joy-direction joy-n" aria-hidden="true">↑</span><span class="joy-direction joy-ne" aria-hidden="true">↗</span>
          <span class="joy-direction joy-e" aria-hidden="true">→</span><span class="joy-direction joy-se" aria-hidden="true">↘</span>
          <span class="joy-direction joy-s" aria-hidden="true">↓</span><span class="joy-direction joy-sw" aria-hidden="true">↙</span>
          <span class="joy-direction joy-w" aria-hidden="true">←</span><span class="joy-direction joy-nw" aria-hidden="true">↖</span>
          <div class="joystick-knob" id="joystickKnob" aria-hidden="true"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.4" stroke-linecap="round" stroke-linejoin="round"><path d="M12 4V1m0 0L8 5m4-4 4 4M12 20v3m0 0-4-4m4 4 4-4M4 12H1m0 0 4-4m-4 4 4 4M20 12h3m0 0-4-4m4 4-4 4"/></svg></div>
        </div>
        <div class="joystick-state" id="joystickState"><span class="joystick-state-dot"></span><span id="joystickDirectionLabel">STOPPED</span></div>
        <button class="joy-stop-button" id="stopPad" aria-label="Stop the robot now"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.6" stroke-linecap="round"><rect x="5" y="5" width="14" height="14" rx="3"/></svg> STOP NOW</button>
        <div class="controller-note"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><path d="M12 22s8-4 8-11V5l-8-3-8 3v6c0 7 8 11 8 11Z"/><path d="m9 12 2 2 4-4"/></svg>Drag to steer · Release to stop · Test with wheels raised first</div>
      </div>
    </div>
    <div class="mode-content auto-panel" id="autoContent">
      <div class="auto-orbit" id="autoOrbit"><svg id="autoIcon" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round"><path d="M12 22s8-4 8-11V5l-8-3-8 3v6c0 7 8 11 8 11Z"/><path d="M8 12h8M12 8v8"/></svg></div>
      <h3 id="autoTitle">Look at your bot!</h3>
      <p id="autoDescription">Smart Avoid is now active. Your bot is checking its surroundings and navigating automatically.</p>
      <div class="auto-status"><i></i><span id="autoStatusText">AUTONOMOUS MODE ACTIVE</span></div>
      <div class="auto-warning" id="autoWarning">Keep the bot on a clear, flat surface and stay near the power switch.</div>
      <div class="telemetry"><div class="metric"><div class="metric-label">ACTIVE MISSION</div><div class="metric-value" id="missionValue">Obstacle avoid</div></div><div class="metric"><div class="metric-label">BOT BEHAVIOUR</div><div class="metric-value" id="behaviorValue">Starting…</div></div></div>
    </div>
  </section>

  <div class="footer"><strong>ROBOTiX CLUB · NIT RAIPUR</strong><br>Connect to the bot's Wi-Fi, then open <strong>192.168.4.1</strong><br>Local control only · No internet required</div>
</div>
<div class="toast" id="toast" role="alert"></div>
<script>
(() => {
  const API_BASE = location.hostname === '192.168.4.1' ? '' : 'http://192.168.4.1';
  const $ = id => document.getElementById(id);
  let currentMode = 'remote';
  let activeMove = 'stop';
  let keepAliveTimer = null;
  let toastTimer = null;
  let linkOnline = false;
  const modeInfo = {
    remote: {label:'JOYSTICK DRIVE',stage:'JOYSTICK DRIVE READY',eyebrow:'CONTROL DECK / MANUAL',title:'Take the controls.',sub:'Drag the joystick to steer. Let go to stop.'},
    avoid: {label:'SMART AVOID',stage:'SCANNING FOR A CLEAR PATH',eyebrow:'AUTONOMY DECK / AVOID',title:'Let it find a way.',sub:'Your bot checks ahead, scans left and right, then steers around obstacles.'},
    line: {label:'LINE FOLLOW',stage:'TRACK FOLLOWING ACTIVE',eyebrow:'AUTONOMY DECK / LINE',title:'Stay on the track.',sub:'Place both IR sensors over the track and let the bot correct its own path.'}
  };
  function showToast(message){ const toast=$('toast');toast.textContent=message;toast.classList.add('show');clearTimeout(toastTimer);toastTimer=setTimeout(()=>toast.classList.remove('show'),3200); }
  function setLink(online){ linkOnline=online;$('linkPill').classList.toggle('online',online);$('linkLabel').textContent=online?'BOT LINK ONLINE':'WAITING FOR BOT'; }
  function applyModeUI(mode,state){
    currentMode=mode;
    document.querySelectorAll('.mode-card').forEach(btn=>{const active=btn.dataset.mode===mode;btn.classList.toggle('active',active);btn.setAttribute('aria-pressed',String(active));});
    const info=modeInfo[mode]||modeInfo.remote;
    $('botStage').dataset.mode=mode;
    $('stageLabel').textContent=info.stage;
    $('panelEyebrow').textContent=info.eyebrow;
    $('panelTitle').textContent=info.title;
    $('panelSub').textContent=info.sub;
    $('modeBadge').textContent=info.label;
    $('remoteContent').style.display=mode==='remote'?'block':'none';
    $('autoContent').classList.toggle('show',mode!=='remote');
    if(mode==='remote'){
      $('autoIcon').innerHTML='<path d="M12 3v5m-4 5v-2a4 4 0 0 1 8 0v2M5 13h14l2 7H3l2-7Z"/><path d="M8 16v1m8-1v1"/>';
      $('autoTitle').textContent='Manual control ready';
      $('autoDescription').textContent='Drag the joystick to steer. Release at any time to stop the motors.';
      $('autoStatusText').textContent='MANUAL MODE ACTIVE';
      $('autoWarning').textContent='Test direction controls with the wheels raised before placing the bot on the floor.';
      $('missionValue').textContent='Manual drive';
      $('behaviorValue').textContent=state||'Ready';
    } else if(mode==='avoid'){
      $('autoIcon').innerHTML='<path d="M12 22s8-4 8-11V5l-8-3-8 3v6c0 7 8 11 8 11Z"/><path d="M8 12h8M12 8v8"/>';
      $('autoTitle').textContent='Look at your bot!';
      $('autoDescription').textContent='Smart Avoid is now active. Your bot is checking its surroundings and navigating around obstacles automatically.';
      $('autoStatusText').textContent='AUTONOMOUS MODE ACTIVE';
      $('autoWarning').textContent='Keep the ultrasonic sensor facing forward and stay near the power switch while testing.';
      $('missionValue').textContent='Smart Avoid';
      $('behaviorValue').textContent=state||'Scanning…';
    } else {
      $('autoIcon').innerHTML='<path d="M4 21c6-1 1-8 7-10s3-5 9-8"/><circle cx="18.5" cy="4.5" r="2.5"/><path d="M5 15l2 3m5-7-2-2"/>';
      $('autoTitle').textContent='Look at your bot!';
      $('autoDescription').textContent='Line Follow is now active. Your bot is reading its IR sensors and adjusting its path to follow the line.';
      $('autoStatusText').textContent='LINE FOLLOWING ACTIVE';
      $('autoWarning').textContent='Keep the sensors close to the floor and make sure they distinguish black tape from the floor.';
      $('missionValue').textContent='Line Follow';
      $('behaviorValue').textContent=state||'Searching…';
    }
  }
  async function api(path,timeout=1000){
    const controller=new AbortController();const timer=setTimeout(()=>controller.abort(),timeout);
    try{const response=await fetch(API_BASE+path,{method:'GET',cache:'no-store',signal:controller.signal});if(!response.ok)throw new Error('HTTP '+response.status);return response;}finally{clearTimeout(timer);}
  }
  const SPEED_LEVELS = [30, 50, 70, 100];
  const SPEED_NEEDLE_ANGLES = [-45, 45, 135, 225]; // 30 upper-left, 50 upper-right, 70 lower-right, 100 lower-left.
  let currentMotorSpeed = 30;
  let speedRequestSequence = 0;
  let speedChangeBusy = false;
  let speedDialPointerId = null;
  let speedDialStartX = 0, speedDialStartY = 0;
  let speedDialMoved = false;
  let speedDialPreview = 30;

  function paintSpeedUI(speed) {
    const idx = SPEED_LEVELS.indexOf(Number(speed));
    if (idx < 0) return;
    $('speedCurrentLabel').textContent = speed + '%';
    $('heroSpeedPercent').textContent = speed + '%';
    $('joystickSpeedPercent').textContent = speed + '%';
    $('speedNeedle').style.transform = 'rotate(' + SPEED_NEEDLE_ANGLES[idx] + 'deg)';
    $('speedDial').setAttribute('aria-valuenow', String(speed));
    $('speedDial').setAttribute('aria-valuetext', speed + ' percent');
    document.querySelectorAll('.speed-preset').forEach(btn => {
      const active = Number(btn.dataset.speed) === Number(speed);
      btn.classList.toggle('active', active);
      btn.setAttribute('aria-pressed', String(active));
    });
  }

  async function setMotorSpeed(speed) {
    speed = Number(speed);
    if (!SPEED_LEVELS.includes(speed) || speedChangeBusy) return;
    if (speed === currentMotorSpeed) { paintSpeedUI(currentMotorSpeed); return; }
    const previous = currentMotorSpeed;
    const requestId = ++speedRequestSequence;
    speedChangeBusy = true;
    document.querySelectorAll('.speed-preset').forEach(btn => { btn.disabled = true; });
    $('speedDial').classList.add('busy');
    paintSpeedUI(speed);
    try {
      const response = await api('/api/speed?value=' + encodeURIComponent(speed), 1600);
      const data = await response.json();
      if (!data.ok || !SPEED_LEVELS.includes(Number(data.speed))) throw new Error('Speed change rejected');
      if (requestId === speedRequestSequence) {
        currentMotorSpeed = Number(data.speed);
        paintSpeedUI(currentMotorSpeed);
        setLink(true);
        showToast('Motor output set to ' + currentMotorSpeed + '% across all modes.');
      }
    } catch (e) {
      if (requestId === speedRequestSequence) {
        currentMotorSpeed = previous;
        paintSpeedUI(currentMotorSpeed);
        setLink(false);
        showToast('Could not update speed. Reconnect to ESP_Robot and try again.');
      }
    } finally {
      if (requestId === speedRequestSequence) {
        speedChangeBusy = false;
        document.querySelectorAll('.speed-preset').forEach(btn => { btn.disabled = false; });
        $('speedDial').classList.remove('busy');
      }
    }
  }

  function speedAtDialPoint(event) {
    const rect = $('speedDial').getBoundingClientRect();
    const dx = event.clientX - (rect.left + rect.width / 2);
    const dy = event.clientY - (rect.top + rect.height / 2);
    const angle = Math.atan2(dy, dx) * 180 / Math.PI;
    let best = SPEED_LEVELS[0], bestDiff = 1000;
    const targetAngles = [-135, -45, 45, 135];
    targetAngles.forEach((target, i) => {
      const diff = Math.abs((((angle - target + 180) % 360) + 360) % 360 - 180);
      if (diff < bestDiff) { bestDiff = diff; best = SPEED_LEVELS[i]; }
    });
    return best;
  }

  const speedDial = $('speedDial');
  speedDial.addEventListener('pointerdown', event => {
    if (speedChangeBusy) return;
    event.preventDefault();
    speedDialPointerId = event.pointerId;
    speedDialStartX = event.clientX; speedDialStartY = event.clientY;
    speedDialMoved = false; speedDialPreview = currentMotorSpeed;
    try { speedDial.setPointerCapture(event.pointerId); } catch (_) {}
    speedDial.classList.add('dragging');
  });
  speedDial.addEventListener('pointermove', event => {
    if (event.pointerId !== speedDialPointerId) return;
    if (Math.hypot(event.clientX - speedDialStartX, event.clientY - speedDialStartY) > 9) {
      speedDialMoved = true;
      speedDialPreview = speedAtDialPoint(event);
      paintSpeedUI(speedDialPreview);
    }
  });
  function finishSpeedDial(event, cancelled=false) {
    if (speedDialPointerId === null || (event && event.pointerId !== speedDialPointerId)) return;
    const moved = speedDialMoved, preview = speedDialPreview;
    speedDialPointerId = null; speedDial.classList.remove('dragging');
    if (cancelled) { paintSpeedUI(currentMotorSpeed); return; }
    if (moved) setMotorSpeed(preview);
    else {
      const idx = SPEED_LEVELS.indexOf(currentMotorSpeed);
      setMotorSpeed(SPEED_LEVELS[(idx + 1) % SPEED_LEVELS.length]);
    }
  }
  speedDial.addEventListener('pointerup', event => finishSpeedDial(event, false));
  speedDial.addEventListener('pointercancel', event => finishSpeedDial(event, true));
  speedDial.addEventListener('lostpointercapture', event => finishSpeedDial(event, true));
  speedDial.addEventListener('keydown', event => {
    if (!['ArrowLeft','ArrowDown','ArrowRight','ArrowUp','Enter',' '].includes(event.key)) return;
    event.preventDefault();
    const idx = SPEED_LEVELS.indexOf(currentMotorSpeed);
    const backwards = event.key === 'ArrowLeft' || event.key === 'ArrowDown';
    const next = (idx + (backwards ? SPEED_LEVELS.length - 1 : 1)) % SPEED_LEVELS.length;
    setMotorSpeed(SPEED_LEVELS[next]);
  });
  document.querySelectorAll('.speed-preset').forEach(btn => {
    btn.addEventListener('click', () => setMotorSpeed(Number(btn.dataset.speed)));
  });
  paintSpeedUI(currentMotorSpeed);

  const moveLabels={stop:'STOPPED',forward:'FORWARD',backward:'BACKWARD',left:'TURN LEFT',right:'TURN RIGHT','forward-left':'FORWARD LEFT','forward-right':'FORWARD RIGHT','backward-left':'BACKWARD LEFT','backward-right':'BACKWARD RIGHT'};
  async function sendMove(move){
    activeMove=move;$('botStage').dataset.moving=move;$('botStage').classList.toggle('is-moving',move!=='stop');
    $('joystickDirectionLabel').textContent=moveLabels[move]||move.toUpperCase();
    $('joystickState').classList.toggle('moving',move!=='stop');
    try{await api('/api/cmd?move='+encodeURIComponent(move));setLink(true);}catch(e){setLink(false);if(move!=='stop')showToast('Cannot reach the bot. Join ESP_Robot Wi-Fi and open 192.168.4.1.');}
  }
  function clearKeepAlive(){if(keepAliveTimer!==null){clearInterval(keepAliveTimer);keepAliveTimer=null;}}
  function resetJoystickVisual(){
    const base=$('joystickBase');const knob=$('joystickKnob');
    knob.style.left='50%';knob.style.top='50%';base.classList.remove('dragging');
  }
  function updateJoystickMove(move){
    if(currentMode!=='remote')return;
    if(move==='stop'){
      const wasMoving=activeMove!=='stop';clearKeepAlive();
      if(wasMoving)sendMove('stop');else{$('joystickDirectionLabel').textContent='STOPPED';$('joystickState').classList.remove('moving');$('botStage').dataset.moving='stop';$('botStage').classList.remove('is-moving');}
      return;
    }
    if(move!==activeMove)sendMove(move);
    if(keepAliveTimer===null)keepAliveTimer=setInterval(()=>{if(currentMode==='remote'&&activeMove!=='stop')sendMove(activeMove);},260);
  }
  let joystickPointerId=null;
  function joystickMoveFromPointer(event){
    const base=$('joystickBase');const rect=base.getBoundingClientRect();
    let dx=event.clientX-(rect.left+rect.width/2);let dy=event.clientY-(rect.top+rect.height/2);
    const distance=Math.hypot(dx,dy);const maxRadius=rect.width*0.30;
    if(distance>maxRadius){const scale=maxRadius/distance;dx*=scale;dy*=scale;}
    $('joystickKnob').style.left=`calc(50% + ${dx}px)`;$('joystickKnob').style.top=`calc(50% + ${dy}px)`;
    if(distance<rect.width*0.12){updateJoystickMove('stop');return;}
    // Map the joystick angle to eight directions; the selected PWM preset is shared by all modes.
    const angle=Math.atan2(dx,-dy)*180/Math.PI;
    const sector=(Math.round(angle/45)+8)%8;
    const moves=['forward','forward-right','right','backward-right','backward','backward-left','left','forward-left'];
    updateJoystickMove(moves[sector]);
  }
  const joystickBase=$('joystickBase');
  joystickBase.addEventListener('pointerdown',event=>{
    if(currentMode!=='remote'){showToast('Switch to Joystick Drive before manual steering.');return;}
    event.preventDefault();joystickPointerId=event.pointerId;
    try{joystickBase.setPointerCapture(event.pointerId);}catch(_){}
    joystickBase.classList.add('dragging');joystickMoveFromPointer(event);
    if(navigator.vibrate)navigator.vibrate(8);
  });
  joystickBase.addEventListener('pointermove',event=>{if(event.pointerId!==joystickPointerId)return;event.preventDefault();joystickMoveFromPointer(event);});
  function endJoystick(event){
    if(joystickPointerId===null||(event&&event.pointerId!==joystickPointerId))return;
    joystickPointerId=null;resetJoystickVisual();clearKeepAlive();
    if(currentMode==='remote')sendMove('stop');else{$('joystickDirectionLabel').textContent='STOPPED';$('joystickState').classList.remove('moving');}
  }
  joystickBase.addEventListener('pointerup',endJoystick);joystickBase.addEventListener('pointercancel',endJoystick);joystickBase.addEventListener('lostpointercapture',endJoystick);
  joystickBase.addEventListener('contextmenu',event=>event.preventDefault());
  function stopMovement(force=true){joystickPointerId=null;clearKeepAlive();resetJoystickVisual();if(currentMode==='remote'&&force)sendMove('stop');}
  async function setMode(mode){
    joystickPointerId=null;clearKeepAlive();resetJoystickVisual();activeMove='stop';$('joystickDirectionLabel').textContent='STOPPED';$('joystickState').classList.remove('moving');$('botStage').dataset.moving='stop';$('botStage').classList.remove('is-moving');
    try{const response=await api('/api/mode?mode='+encodeURIComponent(mode),1400);const data=await response.json();applyModeUI(mode,data.state||'Ready');setLink(true);if(mode!=='remote')showToast(mode==='avoid'?'Smart Avoid is running — look at your bot!':'Line Follow is running — look at your bot!');}
    catch(e){setLink(false);showToast('The bot did not respond. Connect to ESP_Robot Wi-Fi, then reopen 192.168.4.1.');}
  }
  document.querySelectorAll('.mode-card').forEach(btn=>btn.addEventListener('click',()=>setMode(btn.dataset.mode)));
  $('stopPad').addEventListener('click',()=>stopMovement(true));
  async function emergencyStop(){joystickPointerId=null;clearKeepAlive();resetJoystickVisual();activeMove='stop';$('joystickDirectionLabel').textContent='STOPPED';$('joystickState').classList.remove('moving');$('botStage').dataset.moving='stop';$('botStage').classList.remove('is-moving');try{await api('/api/stop',1200);applyModeUI('remote','Stopped');setLink(true);}catch(e){setLink(false);showToast('Stop command could not reach the bot. Use the hardware power switch if needed.');}}
  $('haltBtn').addEventListener('click',emergencyStop);
  document.addEventListener('keydown',event=>{if(event.repeat||currentMode!=='remote')return;const keys={ArrowUp:'forward',w:'forward',ArrowDown:'backward',s:'backward',ArrowLeft:'left',a:'left',ArrowRight:'right',d:'right'};if(keys[event.key]){event.preventDefault();updateJoystickMove(keys[event.key]);}});
  document.addEventListener('keyup',event=>{if(['ArrowUp','ArrowDown','ArrowLeft','ArrowRight','w','a','s','d'].includes(event.key))stopMovement(true);});
  async function pollStatus(){try{const response=await api('/api/status',1400);const data=await response.json();setLink(true);if(data.mode&&data.mode!==currentMode)applyModeUI(data.mode,data.state);if(data.state)$('behaviorValue').textContent=data.state;if(data.speed!==undefined&&SPEED_LEVELS.includes(Number(data.speed))&&speedDialPointerId===null&&!speedChangeBusy){currentMotorSpeed=Number(data.speed);paintSpeedUI(currentMotorSpeed);}if(data.distance!==undefined&&data.distance>0&&currentMode==='avoid')$('missionValue').textContent='Obstacle: '+data.distance+' cm';}catch(e){setLink(false);}}
  applyModeUI('remote','Ready');pollStatus();setInterval(pollStatus,1100);
})();
</script>
</body>
</html>

)HTML";

const char* modeName(RobotMode mode) {
  switch (mode) {
    case MODE_AVOID: return "avoid";
    case MODE_LINE: return "line";
    default: return "remote";
  }
}

const char* moveName(MoveCommand move) {
  switch (move) {
    case MOVE_FORWARD: return "forward";
    case MOVE_BACKWARD: return "backward";
    case MOVE_LEFT: return "left";
    case MOVE_RIGHT: return "right";
    case MOVE_FORWARD_LEFT: return "forward-left";
    case MOVE_FORWARD_RIGHT: return "forward-right";
    case MOVE_BACKWARD_LEFT: return "backward-left";
    case MOVE_BACKWARD_RIGHT: return "backward-right";
    default: return "stop";
  }
}

void addApiHeaders() {
  // Helpful if the separate preview HTML file is opened from a laptop.
  // The normal method is to use this page served directly by the NodeMCU.
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Access-Control-Allow-Methods", "GET, OPTIONS");
  server.sendHeader("Access-Control-Allow-Headers", "Content-Type");
  server.sendHeader("Cache-Control", "no-store");
}

void sendJson(int statusCode, const String& payload) {
  addApiHeaders();
  server.send(statusCode, "application/json", payload);
}

String makeStatusJson() {
  String json;
  json.reserve(180);
  json += F("{\"ok\":true,\"mode\":\"");
  json += modeName(robotMode);
  json += F("\",\"state\":\"");
  json += behaviourState;
  json += F("\",\"move\":\"");
  json += moveName(remoteMove);
  json += F("\",\"distance\":");
  json += String(lastDistanceCm);
  json += F(",\"speed\":");
  json += String(motorSpeedPercent);
  json += F("}");
  return json;
}

// Set each motor direction independently. The L298N enable lines share PWM,
// so both motors use the same speed, but they can rotate in opposite directions.
void setMotorPair(int leftDirection, int rightDirection, int pwm) {
  if (leftDirection > 0) {
    digitalWrite(LEFT_IN1, HIGH);
    digitalWrite(LEFT_IN2, LOW);
  } else if (leftDirection < 0) {
    digitalWrite(LEFT_IN1, LOW);
    digitalWrite(LEFT_IN2, HIGH);
  } else {
    digitalWrite(LEFT_IN1, LOW);
    digitalWrite(LEFT_IN2, LOW);
  }

  if (rightDirection > 0) {
    digitalWrite(RIGHT_IN1, HIGH);
    digitalWrite(RIGHT_IN2, LOW);
  } else if (rightDirection < 0) {
    digitalWrite(RIGHT_IN1, LOW);
    digitalWrite(RIGHT_IN2, HIGH);
  } else {
    digitalWrite(RIGHT_IN1, LOW);
    digitalWrite(RIGHT_IN2, LOW);
  }

  if (leftDirection == 0 && rightDirection == 0) {
    ledcWrite(MOTOR_ENABLE_PIN, 0);
  } else {
    ledcWrite(MOTOR_ENABLE_PIN, constrain(pwm, 0, 1023));
  }
}

void stopMotors() {
  ledcWrite(MOTOR_ENABLE_PIN, 0);
  digitalWrite(LEFT_IN1, LOW);
  digitalWrite(LEFT_IN2, LOW);
  digitalWrite(RIGHT_IN1, LOW);
  digitalWrite(RIGHT_IN2, LOW);
  remoteMove = MOVE_STOP;
}

void pivotLeft(int pwm)  { setMotorPair(-1,  1, pwm); }
void pivotRight(int pwm) { setMotorPair( 1, -1, pwm); }

void applyRemoteMove(MoveCommand move) {
  switch (move) {
    case MOVE_FORWARD:
      setMotorPair(1, 1, motorSpeedPwm());
      behaviourState = "Driving forward";
      break;
    case MOVE_BACKWARD:
      setMotorPair(-1, -1, motorSpeedPwm());
      behaviourState = "Reversing";
      break;
    case MOVE_LEFT:
      pivotLeft(motorSpeedPwm());
      behaviourState = "Turning left";
      break;
    case MOVE_RIGHT:
      pivotRight(motorSpeedPwm());
      behaviourState = "Turning right";
      break;
    case MOVE_FORWARD_LEFT:
      setMotorPair(0, 1, motorSpeedPwm());
      behaviourState = "Steering forward-left";
      break;
    case MOVE_FORWARD_RIGHT:
      setMotorPair(1, 0, motorSpeedPwm());
      behaviourState = "Steering forward-right";
      break;
    case MOVE_BACKWARD_LEFT:
      setMotorPair(0, -1, motorSpeedPwm());
      behaviourState = "Steering backward-left";
      break;
    case MOVE_BACKWARD_RIGHT:
      setMotorPair(-1, 0, motorSpeedPwm());
      behaviourState = "Steering backward-right";
      break;
    default:
      stopMotors();
      behaviourState = "Motors stopped";
      break;
  }
}

void setRobotMode(RobotMode newMode) {
  stopMotors();
  robotMode = newMode;

  if (scannerServo.attached()) {
    scannerServo.detach();
  }

  if (robotMode == MODE_REMOTE) {
    behaviourState = "Ready for manual driving";
  } else if (robotMode == MODE_AVOID) {
    scannerServo.attach(SERVO_PIN);
    scannerServo.write(90);
    avoidState = AVOID_CRUISE;
    avoidStateStartedMs = millis();
    lastDistanceCheckMs = 0;
    leftScanDistanceCm = 0;
    rightScanDistanceCm = 0;
    lastDistanceCm = 0;
    behaviourState = "Starting obstacle scan";
  } else {
    lastLineTurn = -1;
    lineLostSinceMs = millis();
    behaviourState = "Looking for the black line";
  }
}

long readDistanceCm() {
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);
  delayMicroseconds(3);
  digitalWrite(ULTRASONIC_TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);

  unsigned long duration = pulseIn(ULTRASONIC_ECHO_PIN, HIGH, 22000UL);
  if (duration == 0) return 0; // No echo usually means no close obstacle detected.
  long cm = (long)(duration * 0.0343 / 2.0);
  if (cm < 2 || cm > 350) return 0;
  return cm;
}

int distanceScore(int cm) {
  // No echo is treated as a clear/open direction for the scan.
  return (cm == 0) ? 180 : cm;
}

void handleRemoteMode() {
  if (remoteMove == MOVE_STOP) return;

  if (driveFromBluetooth && !SerialBT.hasClient()) {
    stopMotors();
    behaviourState = "Bluetooth disconnected; stopped";
    return;
  }
  if (!driveFromBluetooth && millis() - lastRemoteCommandMs > REMOTE_COMMAND_TIMEOUT_MS) {
    remoteMove = MOVE_STOP;
    stopMotors();
    behaviourState = "Command timed out; stopped safely";
    return;
  }

  applyRemoteMove(remoteMove);
}

void handleAvoidMode() {
  unsigned long now = millis();

  switch (avoidState) {
    case AVOID_CRUISE: {
      if (now - lastDistanceCheckMs < 90) return;
      lastDistanceCheckMs = now;
      scannerServo.write(90);
      long distance = readDistanceCm();
      lastDistanceCm = (int)distance;

      if (distance > 0 && distance <= OBSTACLE_DISTANCE_CM) {
        stopMotors();
        scannerServo.write(SCAN_LEFT_ANGLE);
        avoidState = AVOID_WAIT_LEFT;
        avoidStateStartedMs = now;
        behaviourState = "Obstacle ahead; scanning left";
      } else {
        setMotorPair(1, 1, motorSpeedPwm());
        behaviourState = (distance == 0) ? "Path appears clear" : "Moving forward; path clear";
      }
      break;
    }

    case AVOID_WAIT_LEFT:
      if (now - avoidStateStartedMs >= 300) {
        leftScanDistanceCm = (int)readDistanceCm();
        scannerServo.write(SCAN_RIGHT_ANGLE);
        avoidState = AVOID_WAIT_RIGHT;
        avoidStateStartedMs = now;
        behaviourState = "Scanning right";
      }
      break;

    case AVOID_WAIT_RIGHT:
      if (now - avoidStateStartedMs >= 300) {
        rightScanDistanceCm = (int)readDistanceCm();
        scannerServo.write(90);
        int leftFree = distanceScore(leftScanDistanceCm);
        int rightFree = distanceScore(rightScanDistanceCm);
        avoidTurnDirection = (leftFree >= rightFree) ? -1 : 1;

        if (leftFree > OBSTACLE_DISTANCE_CM || rightFree > OBSTACLE_DISTANCE_CM) {
          if (avoidTurnDirection < 0) {
            pivotLeft(motorSpeedPwm());
            behaviourState = "Turning left toward open space";
          } else {
            pivotRight(motorSpeedPwm());
            behaviourState = "Turning right toward open space";
          }
          avoidState = AVOID_TURNING;
          avoidStateStartedMs = now;
        } else {
          setMotorPair(-1, -1, motorSpeedPwm());
          avoidState = AVOID_REVERSING;
          avoidStateStartedMs = now;
          behaviourState = "Blocked on both sides; reversing";
        }
      }
      break;

    case AVOID_TURNING:
      if (now - avoidStateStartedMs >= 430) {
        stopMotors();
        scannerServo.write(90);
        avoidState = AVOID_CRUISE;
        lastDistanceCheckMs = now - 90;
        behaviourState = "Checking the new path";
      }
      break;

    case AVOID_REVERSING:
      if (now - avoidStateStartedMs >= 360) {
        if (avoidTurnDirection < 0) pivotLeft(motorSpeedPwm());
        else pivotRight(motorSpeedPwm());
        avoidState = AVOID_REVERSE_TURN;
        avoidStateStartedMs = now;
        behaviourState = "Turning to escape";
      }
      break;

    case AVOID_REVERSE_TURN:
      if (now - avoidStateStartedMs >= 520) {
        stopMotors();
        scannerServo.write(90);
        avoidState = AVOID_CRUISE;
        lastDistanceCheckMs = now - 90;
        behaviourState = "Checking the new path";
      }
      break;
  }
}

bool readLeftOnBlack() {
  long total = 0;
  for (uint8_t i = 0; i < 3; i++) {
    total += analogRead(LEFT_IR_ANALOG_PIN);
    delay(1);
  }
  int value = (int)(total / 3);
  return BLACK_IS_HIGH ? (value > SENSOR_THRESHOLD) : (value < SENSOR_THRESHOLD);
}

bool readRightOnBlack() {
  uint8_t highCount = 0;
  for (uint8_t i = 0; i < 5; i++) {
    if (digitalRead(RIGHT_IR_DIGITAL_PIN) == HIGH) highCount++;
    delay(1);
  }
  bool isHigh = highCount >= 3;
  return BLACK_IS_HIGH ? isHigh : !isHigh;
}

void handleLineMode() {
  bool leftBlack = readLeftOnBlack();
  bool rightBlack = readRightOnBlack();
  unsigned long now = millis();

  if (leftBlack && rightBlack) {
    lineLostSinceMs = 0;
    setMotorPair(1, 1, motorSpeedPwm());
    behaviourState = "Both sensors see the line; moving straight";
  } else if (leftBlack && !rightBlack) {
    lineLostSinceMs = 0;
    lastLineTurn = -1;
    pivotLeft(motorSpeedPwm());
    behaviourState = "Correcting left";
  } else if (!leftBlack && rightBlack) {
    lineLostSinceMs = 0;
    lastLineTurn = 1;
    pivotRight(motorSpeedPwm());
    behaviourState = "Correcting right";
  } else {
    if (lineLostSinceMs == 0) lineLostSinceMs = now;
    if (now - lineLostSinceMs <= LINE_SEARCH_LIMIT_MS) {
      if (lastLineTurn < 0) pivotLeft(motorSpeedPwm());
      else pivotRight(motorSpeedPwm());
      behaviourState = "Line lost; searching in last correction direction";
    } else {
      stopMotors();
      behaviourState = "Line not detected; reposition the bot";
    }
  }
}

void handleCommandEndpoint() {
  if (robotMode != MODE_REMOTE) {
    sendJson(409, F("{\"ok\":false,\"error\":\"Switch to remote mode first\"}"));
    return;
  }

  driveFromBluetooth = false;
  String value = server.arg("move");
  if (value == "forward") remoteMove = MOVE_FORWARD;
  else if (value == "backward") remoteMove = MOVE_BACKWARD;
  else if (value == "left") remoteMove = MOVE_LEFT;
  else if (value == "right") remoteMove = MOVE_RIGHT;
  else if (value == "forward-left") remoteMove = MOVE_FORWARD_LEFT;
  else if (value == "forward-right") remoteMove = MOVE_FORWARD_RIGHT;
  else if (value == "backward-left") remoteMove = MOVE_BACKWARD_LEFT;
  else if (value == "backward-right") remoteMove = MOVE_BACKWARD_RIGHT;
  else if (value == "stop") {
    remoteMove = MOVE_STOP;
    stopMotors();
    behaviourState = "Motors stopped";
  } else {
    sendJson(400, F("{\"ok\":false,\"error\":\"Unknown move\"}"));
    return;
  }

  if (remoteMove != MOVE_STOP) lastRemoteCommandMs = millis();
  sendJson(200, F("{\"ok\":true}"));
}

void handleModeEndpoint() {
  String value = server.arg("mode");
  if (value == "remote") setRobotMode(MODE_REMOTE);
  else if (value == "avoid") setRobotMode(MODE_AVOID);
  else if (value == "line") setRobotMode(MODE_LINE);
  else {
    sendJson(400, F("{\"ok\":false,\"error\":\"Unknown mode\"}"));
    return;
  }
  sendJson(200, makeStatusJson());
}

void applySpeedToCurrentMovement() {
  const int pwm = motorSpeedPwm();
  if (robotMode == MODE_REMOTE) {
    if (remoteMove != MOVE_STOP) applyRemoteMove(remoteMove);
    else behaviourState = "Motor speed updated";
    return;
  }

  if (robotMode == MODE_AVOID) {
    switch (avoidState) {
      case AVOID_CRUISE:
        setMotorPair(1, 1, pwm);
        break;
      case AVOID_WAIT_LEFT:
      case AVOID_WAIT_RIGHT:
        stopMotors();
        break;
      case AVOID_TURNING:
      case AVOID_REVERSE_TURN:
        if (avoidTurnDirection < 0) pivotLeft(pwm);
        else pivotRight(pwm);
        break;
      case AVOID_REVERSING:
        setMotorPair(-1, -1, pwm);
        break;
    }
    behaviourState = "Smart Avoid active";
    return;
  }

  handleLineMode(); // Re-read sensors and apply the new PWM immediately.
}

void handleSpeedEndpoint() {
  if (!server.hasArg("value")) {
    sendJson(400, F("{\"ok\":false,\"error\":\"Missing speed value\"}"));
    return;
  }

  String speedText = server.arg("value");
  if (speedText != "30" && speedText != "50" && speedText != "70" && speedText != "100") {
    sendJson(400, F("{\"ok\":false,\"error\":\"Speed must be 30, 50, 70, or 100\"}"));
    return;
  }
  int requestedSpeed = speedText.toInt();

  motorSpeedPercent = requestedSpeed;
  applySpeedToCurrentMovement();
  sendJson(200, makeStatusJson());
}

void handleEmergencyStop() {
  setRobotMode(MODE_REMOTE);
  behaviourState = "Emergency stop; motors stopped";
  sendJson(200, makeStatusJson());
}

// Bluetooth: F B L R drive, G I forward-left/right, H J back-left/right, S stop,
// M manual, A avoid, T line follow, 1-4 speed (30/50/70/100 %)
void handleBluetooth() {
  while (SerialBT.available()) {
    char c = SerialBT.read();
    if (c == 'M') { setRobotMode(MODE_REMOTE); continue; }
    if (c == 'A') { setRobotMode(MODE_AVOID); continue; }
    if (c == 'T') { setRobotMode(MODE_LINE); continue; }
    if (c >= '1' && c <= '4') {
      const int levels[] = {30, 50, 70, 100};
      motorSpeedPercent = levels[c - '1'];
      applySpeedToCurrentMovement();
      continue;
    }
    MoveCommand move;
    switch (c) {
      case 'F': move = MOVE_FORWARD; break;
      case 'B': move = MOVE_BACKWARD; break;
      case 'L': move = MOVE_LEFT; break;
      case 'R': move = MOVE_RIGHT; break;
      case 'G': move = MOVE_FORWARD_LEFT; break;
      case 'I': move = MOVE_FORWARD_RIGHT; break;
      case 'H': move = MOVE_BACKWARD_LEFT; break;
      case 'J': move = MOVE_BACKWARD_RIGHT; break;
      case 'S': move = MOVE_STOP; break;
      default: continue;   // ignore newlines and unknown characters
    }
    if (robotMode != MODE_REMOTE) {
      if (move == MOVE_STOP) continue;   // use M to leave an auto mode
      setRobotMode(MODE_REMOTE);
    }
    driveFromBluetooth = true;
    remoteMove = move;
    applyRemoteMove(move);
  }
}

void setup() {
  pinMode(MOTOR_ENABLE_PIN, OUTPUT);
  pinMode(LEFT_IN1, OUTPUT);
  pinMode(LEFT_IN2, OUTPUT);
  pinMode(RIGHT_IN1, OUTPUT);
  pinMode(RIGHT_IN2, OUTPUT);

  pinMode(ULTRASONIC_TRIG_PIN, OUTPUT);
  pinMode(ULTRASONIC_ECHO_PIN, INPUT);
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);
  pinMode(RIGHT_IR_DIGITAL_PIN, INPUT);

  ledcAttachChannel(MOTOR_ENABLE_PIN, 1000, 10, MOTOR_PWM_CHANNEL);
  SerialBT.begin("ESP_Robot_BT");
  stopMotors();

  WiFi.persistent(false);
  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(localIP, gateway, subnet);
  WiFi.softAP(AP_SSID, AP_PASSWORD, 1, false, 4);

  server.on("/", HTTP_GET, []() {
    server.sendHeader("Cache-Control", "no-store");
    server.send_P(200, "text/html", PAGE);
  });
  server.on("/api/status", HTTP_GET, []() {
    sendJson(200, makeStatusJson());
  });
  server.on("/api/cmd", HTTP_GET, handleCommandEndpoint);
  server.on("/api/mode", HTTP_GET, handleModeEndpoint);
  server.on("/api/speed", HTTP_GET, handleSpeedEndpoint);
  server.on("/api/stop", HTTP_GET, handleEmergencyStop);
  server.onNotFound([]() {
    if (server.method() == HTTP_OPTIONS) {
      addApiHeaders();
      server.send(204);
    } else {
      server.send(404, "text/plain", "Not found. Open http://192.168.4.1/");
    }
  });
  server.begin();
}

void loop() {
  server.handleClient();
  handleBluetooth();

  switch (robotMode) {
    case MODE_REMOTE: handleRemoteMode(); break;
    case MODE_AVOID: handleAvoidMode(); break;
    case MODE_LINE: handleLineMode(); break;
  }
  delay(1); // Give the Wi-Fi stack regular CPU time.
}