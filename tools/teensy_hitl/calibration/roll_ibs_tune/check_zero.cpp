// Link to the actual allocator and actuator model. No Simulink model is needed.
#include "mixer/ibs_master_mixer.h"
#include "math/units.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>
#include <random>

int main() {
  ControlSample sample{};
  sample.imu.dt = .002f;
  // Isolated first-sample cases, below both limits. Test segment signs and V².
  for (float v : {0.f, 5.f, 10.f, 15.f, 20.f, 27.f, std::numeric_limits<float>::quiet_NaN()}) {
    for (float u : {-.8f, 0.f, .8f}) for (float w : {-.6f, 0.f, .6f, .8f}) {
      IbsAllocator m{};
      RollIbsControlOutput out{};
      sample.rollAirspeed=v;
      out.increment[0]=u; out.increment[1]=w;
      m.update(sample,out);
      const float r=!(v>0) ? 1.f : v<8 ? .8f : v>20 ? 2.f : .1f*v;
      auto &d=out.deflectionRad;
      float a=-103.85833f*d[0]*r*r, b=-100.39639f*d[1]*r*r, c=-100.39639f*d[2]*r*r;
      float common=.1f*(u+w), bending=.05f*(u-w);
      assert(std::abs((a-b)-1.5f*(common+bending))<1.e-6f);
      assert(std::abs((c-a)-1.5f*(common-bending))<1.e-6f);
      assert(std::abs(d[0]+d[1]+d[2])<1.e-7f);
    }
  }
  // Stress asymmetric travel and joint slew limits, including clock wrap.
  std::mt19937 rng(137);
  std::uniform_real_distribution<float> request(-400,400);
  IbsAllocator m{};
  float last[3]{},maxSum=0,maxChange=0;
  sample.sampleUs=0xffff0000u;
  int limited=0,rate=0;
  for (int k=0;k<60000;++k) {
    RollIbsControlOutput out{};
    const int us= k<20000 ? 500 : k<40000 ? 2000 : 10000;
    sample.imu.dt=us*1.e-6f;
    sample.sampleUs+=us;sample.rollAirspeed=10+(k%11);
    out.increment[0]=k<2000 ? 350.f : request(rng);
    out.increment[1]=k<2000 ? -350.f : request(rng);
    m.update(sample,out);
    float sum=0,change=0;
    for(int i=0;i<3;++i){
      const float d=out.deflectionRad[i];
      assert(std::isfinite(d));
      sum+=d;change+=d-out.estimatedRad[i];
      const float step=Units::toRadians(800)*sample.imu.dt;
      assert(std::abs(d-last[i])<=step+2.e-7f);
      assert(d>=-Units::toRadians(12)-2.e-7f && d<=Units::toRadians(24)+2.e-7f);
      if (std::abs(d-last[i])>=step-2.e-7f) ++rate;
      if (d<=-Units::toRadians(12)+2.e-7f || d>=Units::toRadians(24)-2.e-7f) ++limited;
      last[i]=d;
    }
    maxSum=fmaxf(maxSum,fabsf(sum));maxChange=fmaxf(maxChange,fabsf(change));
  }
  assert(limited && rate && maxSum<2.e-7f && maxChange<1.e-6f);
  printf("PASS 84 small-signal cases and 60000 stress steps. Max |sum| = %.9g rad, max |sum of increments| = %.9g rad; %d travel, %d slew samples.\n", maxSum,maxChange,limited,rate);
}
