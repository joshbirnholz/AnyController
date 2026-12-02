/*
 * Host-side checks for code that doesn't need a PS5: motion fusion and
 * Switch 2 Pro report parsing. Run with: make -C tests
 */
#define _GNU_SOURCE
#include <stdio.h>
#include <math.h>
#include <string.h>
#include "motion.h"
#include "controllers/switch2_pro.h"
#include "transport/usb.h"

/* The driver's bulk channel isn't exercised here. */
int usb_bulk_write(int fd, const uint8_t *b, int l){(void)fd;(void)b;return l;}
int usb_bulk_read(int fd, uint8_t *b, int m, int t){(void)fd;(void)b;(void)m;(void)t;return 0;}
void usb_audio_unmute(int fd){(void)fd;}
static int fails;
#define CHECK(c, ...) do{ if(!(c)){fails++;printf("FAIL %s:%d ",__FILE__,__LINE__);printf(__VA_ARGS__);printf("\n");} }while(0)
int main(void){
  MotionFilter m; motion_reset(&m);
  float a0[3]={0,0,0};
  for(int i=0;i<250;i++){ float g[3]={0,0,(float)M_PI/2}; motion_update(&m,g,a0,0.004f); }
  CHECK(fabsf(m.q[0]-cosf(M_PI/4))<0.01f && fabsf(m.q[3]-sinf(M_PI/4))<0.01f, "yaw q=%f %f %f %f",m.q[0],m.q[1],m.q[2],m.q[3]);
  /* tilt: controller rolled so gravity appears along +X in body */
  motion_reset(&m);
  for(int i=0;i<3000;i++){ float g[3]={0.5f,0.5f,0.5f}; float a[3]={1,0,0}; g[0]=g[1]=g[2]=0; motion_update(&m,g,a,0.004f);} 
  { float w=m.q[0],x=m.q[1],y=m.q[2],z=m.q[3];
    float vx=2*(x*y+w*z), vy=1-2*(x*x+z*z), vz=2*(y*z-w*x);
    CHECK(fabsf(vx-1)<0.02f && fabsf(vy)<0.05f && fabsf(vz)<0.05f, "tilt v=%f %f %f",vx,vy,vz); }
  /* bias */
  motion_reset(&m);
  float last[3];
  for(int i=0;i<600;i++){ float g[3]={0.02f,-0.01f,0.03f}; float a[3]={0,1,0}; motion_update(&m,g,a,0.004f); memcpy(last,g,sizeof g);} 
  CHECK(fabsf(m.bias[0]-0.02f)<1e-4 && fabsf(m.bias[2]-0.03f)<1e-4, "bias %f %f %f", m.bias[0],m.bias[1],m.bias[2]);
  CHECK(fabsf(last[0])<1e-4 && fabsf(last[2])<1e-4, "corrected %f %f", last[0], last[2]);
  /* switch2 report 0x05 */
  const ControllerDriver *d = switch2_pro_get_driver();
  Controller c; memset(&c,0,sizeof c); d->init(&c);
  uint8_t r[64]={0}; r[0]=0x05;
  uint32_t b = S2_BTN_B|S2_BTN_HOME|S2_BTN_ZL|S2_BTN_UP;
  memcpy(r+5,&b,4);
  /* left stick full right (center 2048 + 1400), y full up */
  uint16_t lx=3448, ly=3448; r[11]=lx&0xff; r[12]=(lx>>8)|((ly&0xf)<<4); r[13]=ly>>4;
  uint16_t rx=2048, ry=648; r[14]=rx&0xff; r[15]=(rx>>8)|((ry&0xf)<<4); r[16]=ry>>4;
  uint32_t ts=1000; memcpy(r+0x2B,&ts,4);
  int16_t acc[3]={0,0,4096}, gy[3]={0,0,(int16_t)(32767/34.8f)};
  memcpy(r+0x31,acc,6); memcpy(r+0x37,gy,6);
  NormalizedInput in; CHECK(d->parse_input(&c,r,64,&in)==0,"parse");
  CHECK(in.cross && in.ps_button && in.l2_analog==255 && in.dpad_up && !in.circle, "buttons");
  CHECK(in.left_stick_x==255 && in.left_stick_y==0 && in.right_stick_x==128 && in.right_stick_y==255, "sticks %d %d %d %d",in.left_stick_x,in.left_stick_y,in.right_stick_x,in.right_stick_y);
  CHECK(in.has_motion && fabsf(in.accel_y-9.80665f)<0.01f && fabsf(in.accel_x)<1e-3, "accel %f %f %f",in.accel_x,in.accel_y,in.accel_z);
  CHECK(fabsf(in.gyro_y-1.0f)<0.01f, "gyro %f %f %f",in.gyro_x,in.gyro_y,in.gyro_z);
  /* 0x09 */
  uint8_t p[64]={0}; p[0]=0x09; p[3]=0x02; p[5]=0x08; p[6]=0x00; p[7]=0x08; p[8]=0x80; p[9]=0x00;p[10]=0x08;p[11]=0x80;
  CHECK(d->parse_input(&c,p,64,&in)==0 && in.circle && in.l3 && !in.has_motion && in.left_stick_x==128, "0x09");
  CHECK(d->parse_input(&c,p,20,&in)==-1, "short");
  /* rumble report */
  { uint8_t o[64]; int n = d->build_output(&c, 255, 0, 0,0,0, o, sizeof o);
    CHECK(n==64 && o[0]==0x02 && (o[1]&0xF0)==0x50 && memcmp(o+0x11,o+0x01,6)==0, "rumble layout");
    /* 5 bytes at o[2]: hi freq, hi amp, lo freq, lo amp (bits 6-15) */
    uint16_t lo_amp = (uint16_t)((o[6] << 8) | (o[5] & 0xC0));
    CHECK(o[2] == 0x87 && (o[3] & 0xFC) == 0 && (o[4] & 0x0F) == 0 && lo_amp >= 28800 && lo_amp <= 29000,
          "rumble amps %02x %02x %02x %02x %02x", o[2],o[3],o[4],o[5],o[6]);
    int n2 = d->build_output(&c, 0, 0, 0,0,0, o, sizeof o);
    CHECK(n2==64 && (o[1]&0x0F)==1 && (o[3]&0xFC)==0 && (o[5]&0xC0)==0 && o[6]==0, "rumble off");
  }
  printf(fails? "%d FAILED\n":"all passed\n", fails); return fails!=0;
}
