// Text protocol of the V1 HLS hand (protocol 2). One command per line, one reply line per command.
// Full reference with examples: firmware/README.md ("V1 hand firmware"). N = 16 joints, i = 1..N
// (0 = all where noted), angles in rad, positive = closing.
//
//   P q1 .. qN        all joint targets -> OK | OK offline <mask of joints that did not take it>
//   J i q             one joint's target
//   S                 status -> S q1 .. qN <moving mask>          (measured positions)
//   F                 feedback -> F q,load%,degC,V,mA,state ... per joint (nan,0,0,0,0,state if offline)
//   X                 stop all (smooth)          R   release all: torque off, joints limp
//   Z                 every online joint: zero = here (straighten them by hand, torque off first)
//   M i n             raw move by n servo ticks (positive = closing), ignores joint limits
//   K i s             scale [servo ticks per joint rad]     V i v a   max vel [rad/s], acc [rad/s^2]
//   T i mA            torque (current) limit per joint [mA]
//   B                 scan the bus -> B id id ..   (torque off first)
//   I                 info -> I tendra-hand fw .. hand=v1-hls joints=N proto=2 cal=.. name:tpr:zero:online ..
//   C                 calibration -> C dirty=.. flash=.. budget=.. name:zero:dir:tpr:mA:zeroed:setup:lo:hi ..
//   C save|load|defaults        keep in flash / reload from flash / header defaults (RAM)
//   C i zero|dir 1|dir -1|init|limits|center   per joint: see README
//   W ms [hold_ms]    watchdog (W 0 = off, W = show)
//   E                 faults -> E <system> <joint 1> .. <joint N>   (joint = fault bits | servo error << 8)
//   E clear           clear latched faults (joints stay limp until their next target)
//   H                 health -> H key=value ..
//   G mA              supply current budget
//   N old new         change a servo's bus ID (EEPROM; only that servo should be connected)
//   ?                 command list
//
// Replies: "OK ..", "ERR <reason>", or the requested data. Nothing moves until P, J, M or C i center.
#pragma once

#include <stdint.h>

#include "cal_store.h"
#include "hand.h"

class Out {
 public:
  virtual ~Out() = default;
  virtual void write(const char* s) = 0;  // a complete line including '\n'
  void printf(const char* fmt, ...)
#if defined(__GNUC__)
      __attribute__((format(printf, 2, 3)))
#endif
      ;
};

class CommandHandler {
 public:
  CommandHandler(HlsHand& hand, CalStorage& store, Out& out) : hand_(hand), store_(store), out_(out) {}
  // `line` is modified (tokenised). Every line counts as a sign of life for the watchdog.
  void handleLine(char* line, uint32_t now_ms);

 private:
  void cmdP();
  void cmdJ();
  void cmdS();
  void cmdF();
  void cmdZ();
  void cmdM();
  void cmdK();
  void cmdV();
  void cmdT();
  void cmdB();
  void cmdI();
  void cmdC();
  void cmdW(uint32_t now_ms);
  void cmdE();
  void cmdH();
  void cmdG();
  void cmdN();
  void help();

  const char* next();
  bool nextJoint(int& i, bool allow_all);  // i = 0-based, -1 = all
  bool nextFloat(float& v);
  bool nextLong(long& v);
  bool end();  // no more tokens
  void ok() { out_.printf("OK\n"); }
  void err(const char* why) { out_.printf("ERR %s\n", why); }

  HlsHand& hand_;
  CalStorage& store_;
  Out& out_;
  char* save_ = nullptr;
};
