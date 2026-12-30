// Reduced longitudinal model, used only to screen candidates for three-node SIL.
// Angles in deg, time in s. The plant delay and inertia are never design variables.
#include <cmath>
#include <cstdio>
#include <algorithm>
using namespace std;
double cap=10;
constexpr double pi=3.141592653589793,dt=.002;
struct Filter {
 double a,b,c,x=0,y=0;
 explicit Filter(double fc){
  double v=tan(pi*fc*dt),d=1+sqrt(2.)*v+v*v;
  a=v*v/d; b=2*(v*v-1)/d;c=(1-sqrt(2.)*v+v*v)/d;
 }
 double update(double u){
  double z=u-b*x-c*y,o=a*(z+2*x+y);
  y=x;x=z;return o;
 }
};
struct Score{
 double t90=0,os=0,st=0,iae=0,rms=0,rev=0,tail=0,aerr=0,delta=0,peak=0,rough=0;
 int hits=0;
};
static Score simulate(int K,double G,int fc,int d,int tau,int acc,int ref,int paired,double speed,int pwm,double eff){
 Score z{};
 for(int axis=0;axis<3;axis++){
  Filter gyro(40),af(acc),feedback1(40),feedback2(acc);
  double q=0,t=0,r=0,v=0,prev=0,hat=0,cmd=0,servo=0,dh=0,buf[64]={},inc=0,goal=0;
  double gf=-G*speed*speed/225,ki=2*pi*fc*dt, kr=2*pi*ref*dt;
  int n=axis==0?650:(axis==1?750:320);
  for(int i=0;i<n;i++){
   double qf=gyro.update(q);
   double a=af.update((qf-prev)/dt);prev=qf;
   constexpr double target=1.7866004;
   double u=i<5?.7444168:(i<10?1.4888337:target);
   v+=(clamp((u-goal)/dt,-cap,cap)-v)*kr/(1+kr);goal=u;
   double qr=axis==0?(u-t)*5+v:((i<250)?5:(i<500?-5:0));
   double ar=axis==2?(i<80||i>=240?45.:-45.):K*(qr-qf);
   double base=paired?feedback2.update(feedback1.update(hat)):hat;
   double step=base+.7*(ar-a)/gf-cmd;
   if(abs(step)>1.6) z.hits++;
   double change=clamp(step,-1.6,1.6)*(fc?ki/(1+ki):1);
   cmd=clamp(cmd+change,-20.,20.);
   buf[i%64]=cmd;
   hat+=(buf[(i+64-d/2)%64]-hat)*(2./(2+tau));
   double drive=buf[(i+64-5)%64];
   if(pwm)drive=round(drive/.0909)*.0909;
   double qdot=-.8*speed*q-eff*speed*speed*(.77*servo+.23*dh);
   dh=servo;
   servo+=(drive-servo)*2./17.;
   if(!isfinite(q)||abs(q)>60){z.iae=1000;return z;}
   z.peak=max(z.peak,abs(cmd));
   if(axis==0){
    if(!z.t90 && t>=.9*target)z.t90=i*dt;
    z.os=max(z.os,t-target);
    if(abs(t-target)>.05*target)z.st=(i+1)*dt;
    z.iae+=abs(t-target)*dt;
    if(i>400)z.rough+=a*a/249;
   }else if(axis==1){
    z.rms+=(qr-qf)*(qr-qf)/750.;
    if(i>=250&&i<500)z.rev=max(z.rev,-qf-5);
    if(i>=650)z.tail+=qf*qf/100.;
   }else {
    z.aerr+=(ar-a)*(ar-a)/320.;
    if(i==80)z.delta=q;
   }
   t+=dt*(q+.5*dt*qdot);
   q+=dt*qdot;
  }
 }
 z.rms=sqrt(z.rms);z.tail=sqrt(z.tail);z.aerr=sqrt(z.aerr);z.rough=sqrt(z.rough);
 return z;
}
int main(){
 puts("K,G,fc,delay,tau,acc,ref,paired,V,eff,quant,t90,OS,settle,iae,qrms,reverse,tail,arms,dq,cmd,rough,hits,cap");
 int K,fc,d,tau,acc,ref,paired,pwm;double G,speed,eff;
 while(scanf("%d %lf %d %d %d %d %d %d %lf %lf %d %lf",&K,&G,&fc,&d,&tau,&acc,&ref,&paired,&speed,&eff,&pwm,&cap)==12){
  Score s=simulate(K,G,fc,d,tau,acc,ref,paired,speed,pwm,eff);
  printf("%d,%.4f,%d,%d,%d,%d,%d,%d,%.2f,%.4f,%d,%.4f,%.6f,%.4f,%.6f,%.6f,%.6f,%.6f,%.5f,%.5f,%.5f,%.6f,%d,%.0f\n",K,G,fc,d,tau,acc,ref,paired,speed,eff,pwm,s.t90,s.os,s.st,s.iae,s.rms,s.rev,s.tail,s.aerr,s.delta,s.peak,s.rough,s.hits,cap);
 }
}
