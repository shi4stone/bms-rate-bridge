using System;

namespace FalconRates {
    // All percentages and limits below concern telemetry. The platform controller
    // and SRS decide physical travel. No assumption of equal mechanical gains.
    public sealed class Allocation {
        public readonly bool Enabled;
        public readonly int Hold,Full,Level,Push,Scale,Drop,EaseMs;
        public static readonly int[] Min={0,0,20,0,0,1,0,0}, Max={1,85,70,8,220,60,35,200};
        public static readonly Allocation Flight=new Allocation(1,70,45,2,165,16,10,105);
        public static readonly Allocation Legacy=new Allocation(0,70,45,2,165,16,10,0);
        public Allocation(params int[] args){
            if(args.Length!=Max.Length)throw new FormatException("allocation fields");
            for(int i=0;i<args.Length;i++)
                if(args[i]<Min[i]||args[i]>Max[i])throw new ArgumentOutOfRangeException("allocation");
            Enabled=args[0]==1;Hold=args[1];Full=args[2];Level=args[3];Push=args[4];
            Scale=args[5];Drop=args[6];EaseMs=args[7];
        }
        public double Limit(Axis p){return Math.Min(p.Cap,Scale);}
        public override string ToString(){return String.Join(",",Enabled?1:0,Hold,Full,Level,Push,Scale,Drop,EaseMs);}
        public static Allocation Parse(string line){return new Allocation(Array.ConvertAll(line.Split(','),int.Parse));}
    }

    // One instance per flight filter. Only advance on new simulator frames.
    public sealed class AdaptivePitch {
        public double Rate,Load,Angle,Tap,Target,Path,SpeedG,RawPush,Push,LegacyPart,HoldFraction;
        public bool PathValid;
        public double PitchAssist,SurgeAssist;
        MotionMix.Request demand;
        double noBoost;
        double build,hold,accel,legacyBoost,airBoost,dvFilter;
        public void Clear(){
            Rate=Load=Angle=Tap=Target=Path=SpeedG=RawPush=Push=LegacyPart=HoldFraction=0;
            build=hold=accel=legacyBoost=airBoost=dvFilter=0;PathValid=false;
            PitchAssist=SurgeAssist=noBoost=0;demand=new MotionMix.Request();
        }
        static double Clamp(double x,double m){return Math.Max(-m,Math.Min(m,x));}
        static double Smooth(double x){x=Math.Max(0,Math.Min(1,x));return x*x*(3-2*x);}
        static double Blend(double dt,double seconds){return seconds<=0?1:1-Math.Exp(-dt/seconds);}
        static double Squared(double x){return x*x;}
        static double Speed(Sensors s){
            return Math.Sqrt(Squared(s.North)+Squared(s.East)+Squared(s.Down));
        }
        void Measure(Sensors s,Sensors old,double dt,bool matched){
            // Magnitude, not a component along the nose. A constant-speed turn
            // changes the velocity vector without producing a speed-up cue.
            double v=Speed(s),u=Speed(old);
            double diff2=Squared(s.North-old.North)+Squared(s.East-old.East)+Squared(s.Down-old.Down);
            bool valid=u<=5500 && v<=5500 && diff2<Squared(20*dt*32.174);
            PathValid=valid && v>=50;
            Path=PathValid?Math.Atan2(-s.Down,Math.Sqrt(Squared(s.North)+Squared(s.East)))/Attitude.D:0;
            // Do not turn a missing velocity or a teleport into thrust.
            double dv=valid?Clamp((v-u)/(32.174*dt),3):0;
            if(matched){
                // Exact update of two cascaded 73 ms filters for this frame's
                // speed derivative. Integrate the whole interval at once so a
                // delayed frame does not get the weight of two full samples.
                double k=dt/.073,e=Math.Exp(-k);
                double fast=dvFilter-dv;
                accel=dv+e*(accel-dv+k*fast);
                dvFilter=dv+e*fast;
            }else{
                dvFilter=dv;
                accel+=Blend(dt,.16)*(dv-accel);
            }
            SpeedG=accel*Smooth((Math.Abs(accel)-.006)/.018);
        }
        public void Update(Attitude a,Attitude prev,double dt,Filter f){
            var tune=f.Tune;var cfg=tune.Plan;
            if(!cfg.Enabled)return;
            var fx=f.Extra;var packet=fx.Packet;var mix=tune.Mix;
            double air=f.Flight.AirMix,g=f.FilteredG;
            Measure(a.Sensors,prev.Sensors,dt,tune.Strength.Enabled);
            double nose=Math.Asin(Math.Sin(a.Pitch))/Attitude.D;
            // cos(bank)*cos(pitch) is continuous through Euler branch changes.
            double up=Math.Cos(a.Pitch)*Math.Cos(a.Roll);
            double upright=Smooth((up-.025)/.23);
            // A steady 60 deg climb has only 0.5 G normal to the aircraft.
            // Suppress ballistic/unloaded cues relative to the expected load,
            // so that a steeper sustained climb does not look like a push-over.
            double supportG=Math.Max(.15,Math.Cos(nose*Attitude.D));
            double supported=Smooth((g/supportG-.20)/.55);
            double stable=upright*supported;
            // Respect the actual nose angle, but confirm with vertical motion.
            // At most five degrees of excess nose angle can help a real climb.
            // Near level we deliberately reserve all the steady tilt for push.
            double path=Math.Abs(Path);
            // Velocity components in the BMS mapping are single precision.
            double validPath=PathValid && Path*nose>0 && path>cfg.Level+.00001 ? Smooth((path-cfg.Level)/4):0;
            double matched=Math.Min(Math.Abs(nose),path+Math.Min(5,.5*path));
            double shape=Math.Sin(Math.PI*.5*Math.Min(1,matched/cfg.Full));
            double baseHold=(nose>0?cfg.Hold:-cfg.Drop)*.01*shape*validPath;
            // Do not accumulate a hidden tilt while inverted or weightless.
            if(stable==0)baseHold=0;
            if(air==0)hold=0;
            else hold+=Blend(dt,validPath==0?.30:.40)*(baseHold-hold);
            if(Math.Abs(hold)<.00001 && baseHold==0)hold=0;

            // Do not turn the normal projection of gravity in a steady upright
            // climb into a false push-over. Leave positive pulls and true
            // unloading intact. No reference change when the gear is down.
            double baseline=PathValid?air*stable*(1-Math.Cos(nose*Attitude.D)):0;
            double corrected=g<1?Math.Min(1,g+baseline):g;
            int total=mix.Rate+mix.Load;
            Rate=total==0?0:tune.P.Target(f.PitchRate)*(mix.Rate/(double)total);
            Load=total==0?0:mix.LoadCue(corrected)*(mix.Load/(double)total);
            Tap=(total>0||cfg.Hold>0||cfg.Drop>0)?fx.Tap:0;
            double dynamicPitch=Rate+Load;
            double scale=cfg.Limit(tune.P);
            double weight=stable;
            // Recovering from a dive must never be driven nose-down by the hold.
            if(hold<0)weight*=1-Smooth(Math.Max((g-1.02)/.30,f.PitchRate/3));
            HoldFraction=air*hold*weight;
            double used=Math.Max(0,Math.Sign(HoldFraction)*dynamicPitch);
            Angle=HoldFraction*Math.Max(0,scale-used);
            Target=Clamp(dynamicPitch+Angle+Tap,tune.P.Cap);

            // The gear-down path keeps V5.2's launch, braking and landing
            // behaviour exactly. In flight no sin(pitch) is added to surge.
            // Exclude speed gained simply by falling in a dive.
            double drive=PathValid?SpeedG:0;
            if(drive>0 && Path<0)drive=Math.Max(0,drive+Math.Sin(Path*Attitude.D));
            double surge=tune.Aux.Surge*.01;
            double x=drive*surge;
            double boost=0;
            if(x>0){
                x*=.01*cfg.Push;
                if(x>.8)x=1-.2*Math.Exp(-5*(x-.8));
                double available=Smooth((x-.025)/.1)*(1-Smooth((Math.Abs(g-1)-.25)/.8));
                if(available<=0)build=0;
                else build+=Blend(dt,tune.Air.BuildMs*.001)*(available-build);
                boost=tune.Air.Accel*.01*x*(1-x)*(1-x)*.5*(available+Math.Min(build,available));
                x=(x+boost)*stable;
            }else{
                build=0;
                // Avoid piling deceleration onto a negative-G push or
                // letting speed loss in a hard pull cancel the load cue.
                if(x<-.8)x=-1+.2*Math.Exp(5*(x+.8));
                x*=stable*(1-Smooth((g-1.1)/.8));
            }
            RawPush=x;
            LegacyPart=(1-air)*packet.Surge;
            legacyBoost=(1-air)*f.Flight.SurgeAdd;
            airBoost=air*boost*stable;
            PitchAssist=SurgeAssist=noBoost=0;
            if(tune.Strength.Enabled && air>0){
                var match=tune.Strength;
                demand=match.Demand(tune,Rate,Load,hold*weight,RawPush,g,stable);
                // Smoothly hand over at gear retraction. Keep the unmodified
                // approach, touchdown and launch path when the gear is down.
                Rate+=air*(demand.Rate-Rate);
                Load+=air*(demand.Load-Load);
                Angle=air*demand.Angle;
                PitchAssist=air*demand.PitchExtra;
                double pitchRequest=demand.Rate+demand.Load+demand.Angle+demand.PitchExtra;
                double allowed=Clamp(pitchRequest+Tap,match.PitchLimit(tune))-pitchRequest;
                if(Tap!=0)Tap+=air*(allowed-Tap);
                if(Tap!=0)demand.SurgeExtra=0;
                Target=Clamp(Rate+Load+Angle+PitchAssist+Tap,tune.P.Cap);
                noBoost=match.PushDemand(RawPush-boost*stable);
            }
            if(!f.Ready)Allocate(f);
        }
        public void Allocate(Filter f){
            // Use pitch after the combined slew and ellipse so surge doesn't
            // disappear before tilt can take over, or jump back before it fades.
            // Leave room for both signs of pitch. Do not copy short taps into
            // the acceleration cue. This budget is in telemetry, not seat degrees.
            double scale=f.Tune.Plan.Limit(f.Tune.P);
            double occupied=Math.Min(Math.Abs(f.Pitch),Math.Abs(f.Pitch-Tap));
            double headroom=1-Math.Min(1,occupied/scale);
            Push=f.Flight.AirMix*RawPush*headroom;
            f.Flight.SurgeAdd=legacyBoost+airBoost*headroom;
            var m=f.Tune.Strength;
            if(m.Enabled && f.Flight.AirMix>0){
                double air=f.Flight.AirMix,assist;
                Push=air*m.Allocate(demand,f.Pitch,f.Tune,out assist);
                SurgeAssist=air*assist;
                var baseline=demand;baseline.Push=noBoost;baseline.SurgeExtra=0;
                f.Flight.SurgeAdd=legacyBoost+Math.Max(0,Push-SurgeAssist-air*m.Allocate(baseline,f.Pitch,f.Tune,out assist));
            }
            var packet=f.Extra.Packet;
            packet.Surge=(float)(LegacyPart+Push);
            f.Extra.Packet=packet;
        }
    }
}
