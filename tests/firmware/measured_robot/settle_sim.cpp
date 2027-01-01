#define main test_main
#include TESTFILE
#undef main
#include <random>
// robot_sim.cpp plus wheel and floor friction that sticks, for settle.py. Friction settings come from the environment.
// args: J friction delay_ms setpoint_error gainset shake push_N out.csv seed flex_hz flex_gain flex_damping [Kd_scale] [shake_filter_hz]
// LuGre-like: friction holds like a spring (z0 m of give) until it breaks loose, then slides
static double fric(double&z,double rel,double gg,double z0){ z+=(rel-std::fabs(rel)*z/z0*1.0)*.0005; if(z>z0)z=z0; if(z<-z0)z=-z0; return gg*z/z0; }
int main(int ac,char**av){
  const double J=atof(av[1]),fr=atof(av[2]),dl=atof(av[3]),bias=atof(av[4]); const char set=av[5][0]; const bool sh=atoi(av[6]); const double pN=atof(av[7]); const char*out=av[8]; const unsigned seed=atoi(av[9]); const double fn=atof(av[10]),gn=atof(av[11]),ze=atof(av[12]); double y=0,yd=0; auto ev=[](const char*n,double d){const char*e=getenv(n);return e?atof(e):d;}; const double cr=ev("FC",.7),slope=ev("SLOPE",0),z0=ev("Z0",.004); const int TT=(int)ev("TT",120); const double frr=ev("FR",.25),zg=ev("ZG",.002); const bool ONE=ev("ONE",0)>0; const double VS=ev("VS",.03); double z=0,z2=0; const double HB=ev("HB",0),HD=ev("HD",10); bool held=false; double xh=0;
  const double mL=.761,M=10.55,r=.0829,K=.541,G=9.81,D=PI/180;
  boot_and_settle(); sim::tx_room=6144; REQUIRE_VESC_LINK_TO_ARM=false; maxCurrent=3.0f; balancePID.SetOutputLimits(-3,3); yawPID.SetOutputLimits(-3,3); baseSetpoint=.8f; angleFilterAlpha=.25f; leftOdometer={}; rightOdometer={};
  std::mt19937 g(seed); std::normal_distribution<double> nz(0,1); const double th0=.8+bias; double th=th0,w=0,v=0,x=0,vf=0,I=0;
  double tq[16],wq[16]; for(int i=0;i<16;i++){tq[i]=th;wq[i]=0;} double cq[256]={0};
  if(set=='C') sim::inject_rx("3"); else sim::inject_rx("1"); loop();
  if(ev("LIMIT",0)>0){maxCurrent=ev("LIMIT",0); balancePID.SetOutputLimits(-maxCurrent,maxCurrent); yawPID.SetOutputLimits(-maxCurrent,maxCurrent);}
  // Phone: hold DV mm/s from DT for DD s. DL=1: go silent instead of letting go. Sent 20 times a second.
  const int DV=(int)ev("DV",0); const double DT=ev("DT",15),DD=ev("DD",5); const bool DL=ev("DL",0)>0; unsigned pc=1;
  if(set=='B'){Kp=2;Kd=.15;Kp_vel=4;Ki_vel=1;applyBalanceTunings();velocityPID.SetTunings(4,1,0);}
#ifdef NEWFW
  if(!sh) shakeFilterAlpha=1.0f;
  if(sh&&ac>14) shakeFilterAlpha=1.0f-expf(-2.0f*PI*atof(av[14])/500.0f);
#endif
  if(ac>13){Kd*=atof(av[13]);applyBalanceTunings();}
  FILE*f=fopen(out,"w"); fprintf(f,"t,th,w,u,v,x,trim,err\n"); const double cm=(WHEEL_DIAMETER*PI)/(6.0*POLE_PAIRS); const int N=2*60; bool fell=false; const int dn=(int)(dl*2);
  for(int i=0;i<2*1000*TT;i++){ const double t=i*.0005-1; sim::advance_us(500); if(i==2000) sim::inject_rx("#ARM\n");
    tq[i%16]=th; wq[i%16]=w+yd;
    if(i%10==0){int j=(i-7+16*1000)%16; g_ts_us+=5000; bno08x.push_rv_roll_deg((float)-(tq[j]+.01*nz(g)),g_ts_us); g_ts_us+=1; bno08x.push_gyro((float)-((wq[j]+.05*nz(g))*D),0,0,g_ts_us); sim::pin_state[BNO085_INT_PIN]=LOW;}
    if(DV&&i%100==0&&!(DL&&t>=DT+DD)){ const bool on=t>=DT&&t<DT+DD; if(on)pc++; char b[48],l[56]; snprintf(b,48,"DRV,7,%u,%d,0",pc,on?DV:0); unsigned char s=0; for(char*c=b;*c;c++)s^=*c; int n=snprintf(l,56,"%s*%02X\n",b,s); Serial7.inject_bytes((const uint8_t*)l,n); }
    vf+=(v-vf)*.0005/.025;                                  // controller speed estimate lag
    if(i%40==0){ int32_t c=1000+(int32_t)std::floor(x/cm); int32_t e=(int32_t)std::lround(vf/RPM_TO_MPS*POLE_PAIRS); if(std::fabs(vf)<.01)e=0; inject_vesc_get_values(Serial1,e,0,0,c); inject_vesc_get_values(Serial2,e,0,0,c);}
    if(i%4==0) anglePIDTimer.tick(); loop();
    cq[i%256]=(lastTxLeftA+lastTxRightA)*.5; const double c=cq[(i-dn+256*100)%256]; I+=(c-I)*.0005/.001;
    double Fp=0; for(double tp:{15.,50.,85.}) if((!ONE||tp==15.)&&t>=tp&&t<tp+.15) Fp=(tp==50.?-pN:pN);
    const double hp=1.0,rel=v-r*w*D,gg=fr*(cr+(1-cr)*std::exp(-(rel/VS)*(rel/VS))),T=K*(I-fric(z,rel,gg,z0)),thr=(th-th0)*D;
    const double gr=frr*(cr+(1-cr)*std::exp(-(v/VS)*(v/VS))),Fg=K/r*fric(z2,v,gr,zg),a1=T/r+Fp-Fg-8.85*G*std::sin(slope*D),b1=mL*G*thr-T+Fp*hp,det=M*J-mL*mL,a=(J*a1-mL*b1)/det,q=(M*b1-mL*a1)/det;
    {const double wn=2*PI*fn; yd+=(-gn*2*ze*wn*I-2*ze*wn*yd-wn*wn*y)*.0005; y+=yd*.0005;} if(t<.8){w=0;v=0;} else {w+=q/D*.0005;v+=a*.0005;th+=w*.0005;x+=v*.0005;}
    if(HB>0&&t>HB&&t<HB+HD){ if(!held){held=true;xh=x;} x=xh; v=0; }
    if(i%4==0&&t>1) fprintf(f,"%.3f,%.4f,%.3f,%.4f,%.4f,%.4f,%.3f,%.3f\n",t,th,w+yd,cq[i%256],leftVelocity,x,positionHold.trim_deg,positionHold.error_m);
    if(std::fabs(th-th0)>20){fell=true;break;} }
  fclose(f); fprintf(stderr,"%s\n",fell?"FELL":(motorOutputEnabled?"ok":"tripped")); return 0; }
