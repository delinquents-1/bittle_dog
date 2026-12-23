// Actual sketch with simulated ADC, NVS and I2C. No hardware is operated.
#include <cassert>
#include <cstdio>
#include <cstring>
#include "../bittle_bringup/bittle_bringup.ino"

void command(const char *value) {
  char buffer[96]; strcpy(buffer,value); handleCommand(buffer);
}

void samples(BatteryMonitor &monitor,uint32_t &now,uint32_t mv,int count,uint16_t raw=3000) {
  for(int i=0;i<count;++i) { now+=50; monitor.sample(now,mv,raw); }
}

void displayFrame() {
  while(oled.busy()) oled.tick();
  fakeMillis+=500;
  updateDisplay();
  while(oled.busy()) oled.tick();
}

// Verify visible text regions, including clearing stale glyphs after status changes.
void expectText(int y,const char *message,int scale=1) {
  StatusOled expected;
  expected.text(0,y,message,scale);
  for(int row=y;row<y+7*scale;++row) for(int x=0;x<128;++x) {
    uint8_t mask=1U<<(row%8);
    int offset=x+(row/8)*128;
    assert((oled.pixels[offset]&mask)==(expected.pixels[offset]&mask));
  }
}

int main(int argc,char **argv) {
  BatteryMonitor b;
  uint32_t now=0;
  samples(b,now,2500,80);
  assert(b.state==BatteryMonitor::NORMAL && fabsf(b.voltage-7.5f)<0.001f);
  samples(b,now,2250,30); // <3 s dip must not trigger warning.
  assert(b.state==BatteryMonitor::NORMAL);
  samples(b,now,2250,60);
  assert(b.state==BatteryMonitor::LOW_BATTERY);
  samples(b,now,2360,90); // 7.08 V rebound, below 7.2 V hysteresis.
  assert(b.state==BatteryMonitor::LOW_BATTERY);
  samples(b,now,2450,90);
  assert(b.state==BatteryMonitor::NORMAL);
  samples(b,now,2170,90);
  assert(b.state==BatteryMonitor::CRITICAL);
  samples(b,now,2230,90); // 6.69 V, retain critical below 6.8 V.
  assert(b.state==BatteryMonitor::CRITICAL);
  samples(b,now,2300,90);
  assert(b.state==BatteryMonitor::LOW_BATTERY);
  samples(b,now,0,90,0);
  assert(b.state==BatteryMonitor::NO_BATTERY);
  samples(b,now,1500,90);
  assert(b.state==BatteryMonitor::INVALID);
  samples(b,now,3100,90,4095);
  assert(b.state==BatteryMonitor::INVALID);
  assert(!b.calibrate(7.4f));
  samples(b,now,2500,90);
  assert(!b.calibrate(NAN) && !b.calibrate(10) && !b.calibrate(5.5f));
  assert(b.calibrate(7.65f));
  samples(b,now,2500,90);
  assert(fabsf(b.voltage-7.65f)<0.002f);
  now=UINT32_MAX-1000;
  samples(b,now,2100,90);
  assert(b.state==BatteryMonitor::CRITICAL); // Qualification across millis wrap.

  Wire.oledPresent=true;
  Wire.whoAmI=0x70;
  setup();
  assert(stand.active() && stand.persistent);
  command("stop");
  pwmAttachCount=pwmDetachCount=0;
  assert(activeServo==-1 && pwmAttachCount==0 && oled.online);
  assert(oled.address==0x3C);
  for(int i=0;i<500;++i) { fakeMillis+=10; loop(); }
  assert(battery.state==BatteryMonitor::NORMAL);
  expectText(0,"MPU6500 OK");
  expectText(11,"BAT 7.50 V");
  expectText(35,"X +0.00    +0.0");
  expectText(45,"Y +0.00    +0.0");
  expectText(55,"Z +1.00    +0.0");
  // Optional snapshot of the actual rendered framebuffer for visual inspection.
  if(argc==2) {
    FILE *image=fopen(argv[1],"wb");
    assert(image);
    fputs("P5\n128 64\n255\n",image);
    for(int y=0;y<64;++y) for(int x=0;x<128;++x)
      fputc(oled.pixels[x+(y/8)*128] & (1U<<(y%8)) ? 255 : 0,image);
    fclose(image);
  }
  BatteryMonitor savedBattery=battery;
  const BatteryMonitor::State states[]={BatteryMonitor::LOW_BATTERY,BatteryMonitor::CRITICAL,
    BatteryMonitor::WAITING,BatteryMonitor::NO_BATTERY,BatteryMonitor::INVALID};
  for(int i=0;i<5;++i) {
    battery.state=states[i];
    battery.voltage=i==0?6.9f:6.5f;
    displayFrame();
    expectText(11,i==0?"BAT 6.90 V":i==1?"BAT 6.50 V":"BAT --.-- V");
    expectText(55,"Z +1.00    +0.0"); // No charge reminder replaces the axes.
  }
  battery=savedBattery;
  Wire.imuAccel[0]=-8192; Wire.imuAccel[1]=4096;
  Wire.imuGyro[0]=1310; Wire.imuGyro[1]=-2620; Wire.imuGyro[2]=32750;
  gyroBias[0]=1.0f; gyroBias[1]=-2.0f;
  displayFrame();
  expectText(35,"X -0.50    +9.0");
  expectText(45,"Y +0.25   -18.0");
  expectText(55,"Z +1.00  +250.0");
  Wire.failImuRead=true;
  displayFrame();
  expectText(0,"MPU6500 READ ERROR");
  expectText(11,"BAT 7.50 V");
  expectText(35,"X    --      --");
  expectText(45,"Y    --      --");
  expectText(55,"Z    --      --");
  Wire.failImuRead=false;
  displayFrame();
  expectText(0,"MPU6500 OK");
  expectText(35,"X -0.50    +9.0");
  expectText(45,"Y +0.25   -18.0");
  expectText(55,"Z +1.00  +250.0");
  Wire.whoAmI=0x68;
  command("imu-init");
  displayFrame();
  expectText(0,"MPU6050 OK");
  Wire.whoAmI=0x42;
  command("imu-init");
  displayFrame();
  expectText(0,"IMU NOT READY");
  expectText(55,"Z    --      --");
  Wire.whoAmI=0x70;
  command("imu-init");
  displayFrame();
  expectText(0,"MPU6500 OK");
  assert(activeServo==-1 && pwmAttachCount==0);
  Serial.output.clear();
  command("help");
  command("status");
  assert(Serial.output.find("oled-page")==std::string::npos);
  assert(Serial.output.find("page=")==std::string::npos);
  command("battery");
  assert(Serial.output.find("BAT,voltage=7.500")!=std::string::npos);
  command("bat-cal 7.65");
  assert(fabsf(savedBatteryGain-1.02f)<0.001f);
  for(int i=0;i<500;++i) { fakeMillis+=10; loop(); }
  assert(fabsf(battery.voltage-7.65f)<0.002f);
  preferencesAvailable=false;
  command("bat-reset");
  assert(fabsf(battery.gain-1.02f)<0.001f);
  preferencesAvailable=true;
  command("bat-reset");
  assert(savedBatteryGain==1.0f);
  command("arm 1 1500");
  uint32_t lease=lastControlMs;
  command("bat-cal 7.5");
  assert(Serial.output.find("ERR send stop before battery calibration")!=std::string::npos);
  for(int i=0;i<3500;++i) { fakeMillis+=10; loop(); }
  assert(activeServo==-1 && lastControlMs==lease); // Display does not renew PWM.
  command("oled-off");
  assert(!oled.enabled && !oled.busy());
  command("oled-on");
  assert(oled.enabled);
  // Snapshot a text frame; glyph operations must stay within 1024-byte buffer.
  while(oled.busy()) oled.tick();
  oled.clear();
  oled.text(0,0,"BAT 7.50V");
  oled.pixel(-1,-1); oled.pixel(128,64);
  oled.text(123,60,"WIDE",2);
  bool nonzero=false;
  for(uint8_t pixel:oled.pixels) nonzero |= pixel!=0;
  assert(nonzero);
  Wire.transfers.clear();
  oled.startFrame();
  int ticks=0,dataPackets=0;
  while(oled.busy()) { oled.tick(); ++ticks; assert(ticks<=72); }
  assert(ticks==72); // 8 page addresses + 64 bounded 16-byte data packets.
  for(const auto &transfer:Wire.transfers) {
    assert(transfer.bytes.size()<=17);
    if(!transfer.bytes.empty() && transfer.bytes[0]==0x40) { ++dataPackets; assert(transfer.bytes.size()==17); }
  }
  assert(dataPackets==64);
  command("arm 1 1500");
  oled.startFrame();
  Wire.failOled=true;
  oled.tick();
  assert(!oled.online && !oled.busy() && activeServo==0);
  // OLED failure must not emit generic ERR and confuse the serial GUI.
  assert(Serial.output.find("OLED transfer failed; display disabled")!=std::string::npos);
  command("stop");
  Wire.failOled=false;
  command("oled-init");
  assert(oled.online);
  Wire.oledPresent=false;
  command("oled-init");
  assert(!oled.online && activeServo==-1);
  puts("PASS: ADC scaling/filter/hysteresis/calibration/NVS; OLED single-page/voltage/axes/bias/status/chunking/failure; PWM timeout remains independent");
}
