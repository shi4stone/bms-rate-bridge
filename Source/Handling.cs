using System;
namespace FalconRates {
    // All angles below are SRS input cues. They are not platform angles.
    public sealed class Handling {
        public readonly int Lean,ReturnMs,FilterMs,AirRange,Accel,BuildMs,Yaw;
        public static readonly int[] Limits={8,1500,150,60,100,4000,50};
        public static readonly Handling Classic=new Handling(0,0,0,0,0,0,0);
        public static readonly Handling Previous=new Handling(4,550,45,18,80,1500,20);
        public static readonly Handling Flight=new Handling(4,700,45,18,80,1500,20);
        public Handling(params int[] n){
            if(n.Length!=Limits.Length)throw new FormatException("handling fields");
            for(int i=0;i<n.Length;i++)if(n[i]<0||n[i]>Limits[i])throw new ArgumentOutOfRangeException("handling");
            Lean=n[0];ReturnMs=n[1];FilterMs=n[2];AirRange=n[3];Accel=n[4];BuildMs=n[5];Yaw=n[6];
        }
        public override string ToString(){return String.Join(",",Lean,ReturnMs,FilterMs,AirRange,Accel,BuildMs,Yaw);}
        public static Handling Parse(string s){return new Handling(Array.ConvertAll(s.Split(','),int.Parse));}
        public double Limit(Axis r){return AirRange==0?r.Cap:Math.Min(AirRange,r.Cap);}
        // Identity below the knee. At the knee the slope is 1. Above it,
        // progressively fit the rest of the original range into SRS's range.
        public double Compress(Axis r,double cue){
            double cap=Limit(r),knee=.50*cap,x=Math.Abs(cue);
            if(x<=knee||cap==r.Cap)return cue;
            double m=(r.Cap-knee)/(cap-knee);
            return Math.Sign(cue)*(cap-(cap-knee)*Math.Pow(Math.Max(0,(r.Cap-x)/(r.Cap-knee)),m));
        }
    }

    // One instance per filter. Only accepted, fresh BMS samples advance this state.
    public sealed class FlightResponse {
        double filtered,request,air,build;
        bool runway;
        public double BankDeg,BankTerm,SurgeAdd,RollTarget,AirMix,RateCue;
        public void Clear(){
            filtered=request=air=build=0;
            runway=false;
            BankDeg=BankTerm=SurgeAdd=RollTarget=AirMix=RateCue=0;
        }
        public void Begin(Attitude a,bool adaptive=false){
            Clear();
            runway=a.Sensors.Ground && a.SpeedMps<10;
            // A first frame already airborne is not a gear retraction. The
            // output gate still requires stable tracking and a fresh fade-in.
            if(adaptive&&!a.Sensors.Ground&&a.Sensors.Gear>=0&&a.Sensors.Gear<.05)air=1;
        }
        static double Ramp(double x){
            x=Math.Max(0,Math.Min(1,x));return x*x*(3-2*x);
        }
        static double Gain(double dt,double ms){return ms<=0?1:1-Math.Exp(-1000*dt/ms);}
        // Ease the final part of a roll before the ordinary combined slew limit.
        // Preserve the first movement of small inputs and deliberate reversals.
        // This is bypassed entirely on a stale frame, a reset or a software hold.
        public double EaseRoll(Tuning tune,double current,double target,double dt){
            double ms=tune.Plan.EaseMs;
            if(ms==0 || AirMix==0 || dt<=0 || current*target<0)return target;
            double w=AirMix*Ramp((Math.Max(Math.Abs(target),Math.Abs(current))-2)/8);
            if(Math.Abs(target)<Math.Abs(current)){
                w*=1-Ramp((-Math.Sign(current)*filtered-1.5)/7);
                ms*=.65;
            }
            if(w<=0)return target;
            double diff=target-current;
            double step=2.4*tune.R.Cap*Math.Min(.05,dt);
            double eased=step*Math.Tanh(Gain(dt,ms)*diff/step);
            return target+w*(eased-diff);
        }
        public void Update(Attitude a,double dt,double bodyRate,double normalG,Tuning tune,Effects effects){
            var s=a.Sensors;var opt=tune.Air;
            double baseRoll=tune.R.Target(bodyRate),range=opt.Limit(tune.R);
            bool gearOk=s.Gear>=0 && s.Gear<=1.01;
            bool clean=gearOk && !s.Ground && s.Gear<.05;
            if(s.Ground && a.SpeedMps<10)runway=true;
            BankDeg=Math.IEEERemainder(a.Roll/Attitude.D,360);
            // Do not change roll or yaw on the runway or in the landing configuration.
            // Suppress a re-entry between bounces, including brief loss of ground contact.
            if(!gearOk||s.Ground||s.Gear>=.95)air=0;
            else if(clean)air=Math.Min(1,air+dt/.6);
            else air=Math.Max(0,air-dt/.40);
            AirMix=Ramp(air);
            if(clean && air>=1)runway=false;
            if(AirMix==0){
                request=baseRoll;filtered=bodyRate;RateCue=baseRoll;BankTerm=0;RollTarget=baseRoll;
            }else{
                double alpha=Gain(dt,opt.FilterMs);
                filtered+=alpha*(bodyRate-filtered);
                double rate=opt.Compress(tune.R,tune.R.Target(filtered));
                // Components of earth-down in the body frame stay continuous across
                // Euler branch changes, including vertical flight and +/-180 bank.
                double side=Math.Sin(a.Roll)*Math.Cos(a.Pitch);
                double up=Math.Cos(a.Roll)*Math.Cos(a.Pitch);
                double lean=Math.Min(.45*range,opt.Lean)*side*Ramp((up+.57)/.57);
                // A decisive roll takes priority even on the opposite side of inverted.
                double w=(1-Math.Min(1,Math.Abs(rate)/range));
                if(lean*filtered<0)w*=1-Ramp(Math.Abs(filtered)/6);
                double goal=rate+lean*w;
                double direction=Math.Sign(request);
                double opposed=Ramp((-direction*filtered-1.5)/9);
                double aligned=Ramp(direction*side/.42);
                double fall=(direction*(request-goal)>0)?(1-opposed)*(.40+.60*aligned):0;
                double attack=.55*opt.FilterMs;
                double ms=attack+fall*Math.Max(0,opt.ReturnMs-attack);
                // After a roll through inverted, the final bank can be on the
                // other side. Continue easing through centre instead of engaging
                // the fast attack just because the cue crossed zero.
                if(lean*goal>0 && Math.Abs(lean*w)>Math.Abs(rate)){
                    double settle=1-Ramp((Math.Abs(filtered)-1)/5);
                    ms=Math.Max(ms,settle*Math.Min(320,.4*opt.ReturnMs));
                }
                request+=Gain(dt,ms)*(goal-request);
                request=Math.Max(-range,Math.Min(range,request));
                if(Math.Abs(request)<.002 && Math.Abs(goal)<.002)request=0;
                BankTerm=AirMix*lean*w;RateCue=rate;
                RollTarget=baseRoll+AirMix*(request-baseRoll);
            }
            // Legacy specific force for the runway and gear transitions. Adaptive
            // flight replaces it with a speed-change cue once the gear is up.
            var p=effects.Packet;
            double x=p.Surge;
            double launch=runway && gearOk && s.Rpm>=0 && s.Rpm<=120 ? Ramp((s.Rpm-88)/7.0):0;
            // Crossfade the launch assist into the airborne response without
            // dropping the surge channel when the gear finishes retracting.
            double availability=launch+(1-launch)*AirMix;
            double unloaded=1-Ramp((Math.Abs(normalG-1)-.25)/.8);
            double sustained=Ramp((x-.025)/.1)*availability*unloaded;
            if(sustained<=0)build=0;
            else build+=Gain(dt,opt.BuildMs)*(sustained-build);
            double immediate=.5*(1-launch*(1-AirMix));
            double amount=immediate*sustained+(1-immediate)*build;
            SurgeAdd=x>0 && x<1 ? opt.Accel*.01*x*(1-x)*(1-x)*Math.Min(amount,sustained) : 0;
            p.Surge=(float)(x+SurgeAdd);
            // Give small yaw cues a little more authority without increasing the
            // +/-10 endpoint, duplicating rear traction, or changing the yaw gate.
            double y=p.Yaw;
            p.Yaw=(float)(y*(1+AirMix*opt.Yaw*.01*(1-Math.Min(1,Math.Abs(y)/10))));
            effects.Packet=p;
        }
    }
}
