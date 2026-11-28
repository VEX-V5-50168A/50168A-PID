#!/usr/bin/env python3
"""Compile and exercise the actual anti-tip math without VEX hardware."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
SOURCE = r'''
#include "anti_tip_math.h"
#include <cassert>
#include <limits>
#include <cstdio>
static bool near(float a, float b) { return std::fabs(a-b)<0.001f; }
int main() {
  // Immediate startup in both directions; release and reversal are immediate when the IMU is level.
  for (int sign : {-1,1}) {
    AntiTipController c;
    float l=12*sign,r=l;
    c.update(l,r,0,0,0); assert(near(l,12.0f*sign));
    for(int ms=10;ms<=600;ms+=10){l=r=12*sign;c.update(l,r,0,0,ms);}
    assert(near(l,12*sign));
    l=r=0;c.update(l,r,0,0,610);assert(l==0 && r==0);
    l=r=-12*sign;c.update(l,r,0,0,620);assert(near(l,-12*sign));
    for(int ms=630;ms<=1900;ms+=10){l=r=0;c.update(l,r,0,0,ms);}
    assert(c.settled());
    c.reset();l=r=12*sign;c.update(l,r,0,0,2000);assert(near(l,12.0f*sign));
    l=r=0;c.update(l,r,0,0,2010);assert(l==0 && r==0);
    l=r=12*sign;c.update(l,r,0,0,2020);assert(near(l,12*sign));
    for(int ms=2030;ms<=3500;ms+=10){l=r=-12*sign;c.update(l,r,0,0,ms);}
    assert(near(l,-12*sign));
  }
  // Static nose-down gives forward recovery, nose-up gives reverse, small tilt gives none.
  for(int sign : {-1,1}) {
    AntiTipController c;float l=0,r=0;
    c.update(l,r,sign*5,0,0);assert(near(l,sign*0.54f)&&near(l,r));
  }
  AntiTipController small;float l=0,r=0;small.update(l,r,1,0,0);assert(l==0&&r==0);
  // D responds before a large lean, and reverses when the lean returns toward level.
  AntiTipController rate;l=r=0;rate.update(l,r,0,0,0);
  l=r=0;rate.update(l,r,1,100,10);assert(l>0);
  l=r=0;rate.update(l,r,-1,-200,20);assert(l<0);
  // A jump in the orientation reading alone must not invent a D impulse.
  AntiTipController no_difference;l=r=0;no_difference.update(l,r,0,0,0);
  l=r=0;no_difference.update(l,r,1,0,10);assert(l==0);
  AntiTipController first_rate;l=r=0;first_rate.update(l,r,0,40,0);assert(l>0);
  l=r=0;first_rate.update(l,r,0,std::numeric_limits<float>::quiet_NaN(),10);
  assert(l==0 && first_rate.settled());
  // Correction is bounded and sustained tilt cannot drive forever.
  AntiTipController limit;l=r=0;limit.update(l,r,19,0,0);assert(near(l,2));
  for(int ms=10;ms<=700;ms+=10){l=r=0;limit.update(l,r,19,0,ms);}
  assert(l==0);
  for(int ms=710;ms<=2000;ms+=10){l=r=0;limit.update(l,r,0,0,ms);}
  l=r=0;limit.update(l,r,5,0,2010);assert(l>0); // Level re-arms recovery.
  AntiTipController beyond;l=r=0;beyond.update(l,r,21,0,0);assert(l==0);
  l=r=0;beyond.update(l,r,5,0,10);assert(l==0); // Remains latched until level.
  // Steering plus recovery never exceeds motor voltage limits; forward recovery has priority.
  AntiTipController saturation;
  for(int ms=0;ms<=1000;ms+=10){l=24;r=0;saturation.update(l,r,0,0,ms);
    assert(std::fabs(l)<=12&&std::fabs(r)<=12);}
  // A late loop resets the derivative; a fresh command is now immediate.
  l=r=0;saturation.update(l,r,5,0,3000);assert(near(l,0.54f)&&near(l,r));
  // Invalid sensor value resets state and passes the original command through.
  l=3;r=-2;saturation.update(l,r,std::numeric_limits<float>::quiet_NaN(),0,3010);
  assert(l==3&&r==-2&&saturation.settled());
  l=r=0;saturation.update(l,r,0,0,3020);assert(l==0&&r==0);
  puts("anti-tip control checks passed");
}
'''
with tempfile.TemporaryDirectory(prefix="50168a-anti-tip-") as tmp:
    tmp = Path(tmp)
    (tmp / "check.cpp").write_text(SOURCE)
    subprocess.run(["c++", "-std=c++11", "-Wall", "-Wextra", "-Werror", "-I", str(ROOT / "include"),
                    str(tmp / "check.cpp"), "-o", str(tmp / "check")], check=True)
    subprocess.run([str(tmp / "check")], check=True)


# Exercise the actual runtime switch and startup reference with fake IMU readings.
with tempfile.TemporaryDirectory(prefix="50168a-tip-switch-") as folder:
    tmp = Path(folder)
    # Check the shipped switch configuration, then exercise an optional lock override.
    config = (ROOT / "include/anti_tip_config.h").read_text()
    assert "constexpr bool allow_enable = true;" in config
    (tmp / "anti_tip_config.h").write_text(config)
    (tmp / "vex.h").write_text('''#pragma once
constexpr int deg=0, xaxis=0, yaxis=1, dps=2;
struct Sensor {bool connected=true, calibrating=false; float p=0,r=0,gx=0,gy=0;
bool installed(){return connected;} bool isCalibrating(){return calibrating;}
float gyroRate(int axis,int){return axis==xaxis?gx:gy;}
float pitch(int){return p;} float roll(int){return r;}};
struct Chassis {Sensor Gyro;}; extern Chassis chassis;
''')
    (tmp / "switch.cpp").write_text('''#include "vex.h"
#include "anti_tip.h"
#include <cassert>
#include <cmath>
Chassis chassis;
int main(){
assert(!anti_tip_enabled()); assert(!anti_tip_set_enabled(true));
chassis.Gyro.p=3;anti_tip_initialize(); assert(anti_tip_ready());
assert(!anti_tip_enabled()); assert(anti_tip_tilt()==0);
assert(anti_tip_set_enabled(true));assert(anti_tip_enabled());
chassis.Gyro.p=8;assert(anti_tip_tilt()==5);
chassis.Gyro.gx=99;chassis.Gyro.gy=12;assert(anti_tip_rate()==12);
chassis.Gyro.gy=NAN;assert(!anti_tip_set_enabled(true));chassis.Gyro.gy=0;
anti_tip_set_enabled(false);assert(!anti_tip_enabled());
chassis.Gyro.calibrating=true;assert(!anti_tip_set_enabled(true));
chassis.Gyro.calibrating=false;chassis.Gyro.connected=false;
assert(!anti_tip_set_enabled(true));chassis.Gyro.connected=true;
chassis.Gyro.p=NAN;assert(!anti_tip_set_enabled(true));
chassis.Gyro.p=3;assert(anti_tip_set_enabled(true));
anti_tip_initialize();assert(!anti_tip_enabled());
}
''')
    subprocess.run(["c++", "-std=c++11", "-I", str(tmp), "-I", str(ROOT / "include"),
                    str(tmp / "switch.cpp"), str(ROOT / "src/anti_tip.cpp"),
                    "-o", str(tmp / "switch")], check=True)
    subprocess.run([str(tmp / "switch")], check=True)
    (tmp / "anti_tip_config.h").write_text(config.replace("allow_enable = true", "allow_enable = false"))
    (tmp / "locked.cpp").write_text('#include "vex.h"\n#include "anti_tip.h"\n#include <cassert>\nChassis chassis;\nint main(){anti_tip_initialize();assert(!anti_tip_ready());assert(!anti_tip_set_enabled(true));assert(!anti_tip_enabled());}\n')
    subprocess.run(["c++", "-std=c++11", "-I", str(tmp), "-I", str(ROOT / "include"),
                    str(tmp / "locked.cpp"), str(ROOT / "src/anti_tip.cpp"),
                    "-o", str(tmp / "locked")], check=True)
    subprocess.run([str(tmp / "locked")], check=True)
print("anti-tip switch and deployment lock checks passed")


