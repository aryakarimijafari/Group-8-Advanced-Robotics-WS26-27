#pragma once
#include <math.h>

namespace wheel_velocity {
inline double clamp(double x,double lo,double hi){return fmax(lo,fmin(hi,x));}
<<<<<<< HEAD
// Protocol 3: normalized effort * 1000, integer deadband and PWM mapping.
// This exactly reproduces the friend's forward pulse offset mapping.
inline int offsetForDemand(int demand){
  if(demand<=30)return 0;
  if(demand>400)demand=400;
=======

// Protocol 3: normalized effort * 1000, integer deadband and PWM mapping.
// Same pulse offset mapping as before (demand 400 = 120 us), extended linearly
// up to demand 1460 = 400 us.
constexpr int MAX_POINTS = 16;
constexpr int MAX_DEMAND = 1460;           // 400 us; the calibration sets the cap where the servos stop getting faster

inline int offsetForDemand(int demand){
  if(demand<=30)return 0;
  if(demand>MAX_DEMAND)demand=MAX_DEMAND;
>>>>>>> Racetrack-Laboratory
  return 22+98*(demand-30)/370;
}
inline int maxDemand(double cap){
  if(!isfinite(cap)||cap<22)return 0;
<<<<<<< HEAD
  int lo=30,hi=400;
  while(lo<hi){int mid=(lo+hi+1)/2;if(offsetForDemand(mid)<=cap)lo=mid;else hi=mid-1;}
  return lo;
}
struct Profile {
  double speed[5]; // measured forward m/s at .05,.10,.20,.30,.40 effort
  double cap;     // permitted PWM offset within measured effort range
  double kp,ki;   // normalized effort per physical speed error
  bool valid() const {
    if(!isfinite(cap)||cap<22||cap>120||!isfinite(kp)||kp<0||kp>10||!isfinite(ki)||ki<0||ki>10)return false;
    for(int i=0;i<5;i++)if(!isfinite(speed[i])||speed[i]<0||speed[i]>.4||(i&&speed[i]<speed[i-1]))return false;
    return speed[4]>=.005;
  }
  double speedAt(double demand) const {
    if(!valid()||!isfinite(demand)||demand<=30)return 0;
    const int d[5]={50,100,200,300,400};
    double x0=30,y0=0;
    for(int i=0;i<5;i++){
      double y1=speed[i]>.001?speed[i]:0;
      if(demand<=d[i])return y0+(y1-y0)*(demand-x0)/(d[i]-x0);
      x0=d[i];y0=y1;
    }
    return y0;
  }
  double maximumAt(double limit) const {return speedAt(maxDemand(fmin(cap,limit)));}
  double feedforward(double target) const {
    if(!valid()||!isfinite(target)||target<=.0005)return 0;
    const int d[5]={50,100,200,300,400};
    double x0=30,y0=0;
    for(int i=0;i<5;i++){
      double y1=speed[i]>.001?speed[i]:0;
      if(y1>y0&&target<=y1)return (x0+(d[i]-x0)*(target-y0)/(y1-y0))/1000.;
      x0=d[i];y0=y1;
    }
    return .4;
  }
};
=======
  int lo=30,hi=MAX_DEMAND;
  while(lo<hi){int mid=(lo+hi+1)/2;if(offsetForDemand(mid)<=cap)lo=mid;else hi=mid-1;}
  return lo;
}

// Measured speed table of one wheel: forward m/s at each demand (effort * 1000).
struct Profile {
  int count;                  // number of measured points (2..16)
  int demand[MAX_POINTS];     // increasing, 31..1460
  double speed[MAX_POINTS];   // non-decreasing, m/s
  double cap;                 // highest pulse offset (us) the controller may use
  double kp,ki;               // normalized effort per physical speed error
  bool valid() const {
    if(count<2||count>MAX_POINTS)return false;
    if(!isfinite(cap)||cap<22||cap>400||!isfinite(kp)||kp<0||kp>10||!isfinite(ki)||ki<0||ki>10)return false;
    for(int i=0;i<count;i++){
      if(demand[i]<=30||demand[i]>MAX_DEMAND||(i&&demand[i]<=demand[i-1]))return false;
      if(!isfinite(speed[i])||speed[i]<0||speed[i]>1.||(i&&speed[i]<speed[i-1]))return false;
    }
    if(cap>offsetForDemand(demand[count-1]))return false;   // never beyond the measured range
    return speed[count-1]>=.005;
  }
  // highest demand a cap allows, never beyond the measured table
  int demandLimit(double limit) const {
    int m=maxDemand(fmin(cap,limit)),top=demand[count-1];
    return m>top?top:m;
  }
  double speedAt(double d) const {
    if(!valid()||!isfinite(d)||d<=30)return 0;
    double x0=30,y0=0;
    for(int i=0;i<count;i++){
      double y1=speed[i]>.001?speed[i]:0;
      if(d<=demand[i])return y0+(y1-y0)*(d-x0)/(demand[i]-x0);
      x0=demand[i];y0=y1;
    }
    return y0;
  }
  double maximumAt(double limit) const {return speedAt(demandLimit(limit));}
  double feedforward(double target) const {
    if(!valid()||!isfinite(target)||target<=.0005)return 0;
    double x0=30,y0=0;
    for(int i=0;i<count;i++){
      double y1=speed[i]>.001?speed[i]:0;
      if(y1>y0&&target<=y1)return (x0+(demand[i]-x0)*(target-y0)/(y1-y0))/1000.;
      x0=demand[i];y0=y1;
    }
    return demand[count-1]/1000.;
  }
};

>>>>>>> Racetrack-Laboratory
struct PI_C {
  double integral=0;
  void reset(){integral=0;}
  double update(const Profile& p,double target,double measured,double dt,double cap){
    if(!p.valid()||!isfinite(target)||!isfinite(measured)||!isfinite(dt)||dt<=0||dt>.1||!isfinite(cap)||target<=.0005){reset();return 0;}
<<<<<<< HEAD
    int maximum=maxDemand(fmin(cap,p.cap));
=======
    int maximum=p.demandLimit(cap);
>>>>>>> Racetrack-Laboratory
    if(maximum<=30){reset();return 0;}
    double limit=maximum/1000.;
    double ff=clamp(p.feedforward(target),0,limit);
    double error=target-measured;
    double trial=clamp(integral+p.ki*error*dt,-.10,.10);
    double raw=ff+p.kp*error+trial;
    if((raw>=0&&raw<=limit)||(raw>limit&&error<0)||(raw<0&&error>0))integral=trial;
    int demand=(int)round(1000*clamp(ff+p.kp*error+integral,0,limit));
    if(demand>maximum)demand=maximum;
    return offsetForDemand(demand);
  }
};
<<<<<<< HEAD
=======

// Differential-drive wheel targets. Returns false only for invalid inputs.
// A negative inner-wheel target is clamped to 0 and the outer wheel set to 2v,
// which keeps the commanded forward speed v (pivot about the stopped inner wheel).
>>>>>>> Racetrack-Laboratory
inline bool targets(double v,double omega,double base,const Profile& l,const Profile& r,double capL,double capR,double& vl,double& vr){
  vl=vr=0;
  if(!l.valid()||!r.valid()||!isfinite(v)||!isfinite(omega)||!isfinite(base)||!isfinite(capL)||!isfinite(capR)||v<=0||base<=0)return false;
  double maxL=l.maximumAt(capL),maxR=r.maximumAt(capR);
  if(maxL<=.0005||maxR<=.0005)return false;
  vl=v-omega*base*.5;vr=v+omega*base*.5;
<<<<<<< HEAD
  if(vl<0||vr<0){vl=vr=0;return false;}
=======
  if(vl<0){vl=0;vr=2*v;}
  else if(vr<0){vr=0;vl=2*v;}
>>>>>>> Racetrack-Laboratory
  double ratio=fmax(1.,fmax(vl/maxL,vr/maxR));
  vl/=ratio;vr/=ratio;return true;
}
}
