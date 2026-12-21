using System;

namespace FalconRates {
    // A user-entered estimate of the two SRS contributions on a tilt platform.
    // 20 is the reference strength. Surge Max Telemetry is 1.0 in both directions.
    // SRS also has its own filters, mixing, platform limits and boost. No encoders
    // are read; even a 1.0 estimate says nothing about distance to a mechanical stop.
    public sealed class MotionMix {
        public readonly bool Enabled,Share;
        public readonly int Pitch,Acceleration,Braking,Pull10,Push100,Target;
        public static readonly int[] Min={0,0,0,0,25,20,10,0},Max={1,20,20,20,70,90,100,1};
        public static readonly MotionMix Flight=new MotionMix(1,18,15,5,40,28,100,0);
        public static readonly MotionMix Off=new MotionMix(0,18,15,5,40,28,100,0);
        public MotionMix(params int[] n){
            if(n.Length!=Min.Length)throw new FormatException("strengths");
            for(int i=0;i<n.Length;i++)if(n[i]<Min[i]||n[i]>Max[i])throw new ArgumentOutOfRangeException("strengths");
            Enabled=n[0]==1;Pitch=n[1];Acceleration=n[2];Braking=n[3];
            Pull10=n[4];Push100=n[5];Target=n[6];Share=n[7]==1;
            // Keep the existing Response and Effects controls meaningful. Reference
            // points are at H3 defaults, never divided by the user's current gains.
            pullRef=new PitchMix(42,0,55,220,150,60,50).LoadCue(.1*Pull10)*55/97/16;
            double x=.01*Push100*.80*1.65;
            if(x>.8)x=1-.2*Math.Exp(-5*(x-.8));
            pushRef=x+.80*x*(1-x)*(1-x);
        }
        public override string ToString(){return String.Join(",",Enabled?1:0,Pitch,Acceleration,Braking,Pull10,Push100,Target,Share?1:0);}
        public static MotionMix Parse(string s){return new MotionMix(Array.ConvertAll(s.Split(','),int.Parse));}
        readonly double pullRef,pushRef;
        public double Ceiling {get{return Target*.01;}}
        public double PG {get{return Pitch/20.0;}}
        public double SG {get{return Acceleration/20.0;}}
        public double BG {get{return Braking/20.0;}}
        public double PitchTerm(double p,double scale){return Limit(p/scale,1)*PG;}
        public double SurgeTerm(double s){return Limit(s,1)*(s<0?BG:SG);}
        public double PitchLimit(Tuning t){
            return Pitch==0?0:Math.Min(t.Plan.Limit(t.P),Ceiling*t.Plan.Scale/PG);
        }
        // The send gate slews pitch and surge at different speeds. On a fast
        // handoff one can take space before the other releases it. Only trim a
        // growing contribution, never force a faster release or touch roll.
        // A pre-existing excess (gear transition) is allowed to settle normally.
        public void Coordinate(double oldPitch,float oldSurge,ref double pitch,ref float surge,double scale){
            double p=Math.Abs(PitchTerm(pitch,scale)),s=Math.Abs(SurgeTerm(surge));
            if(p+s<=Ceiling+1e-7)return;
            double priorS=Math.Abs(SurgeTerm(oldSurge));
            if(s>priorS){
                double gain=surge<0?BG:SG;
                surge=(float)Limit(surge,Math.Max(priorS,Ceiling-p)/gain);
                s=Math.Abs(SurgeTerm(surge));
            }
            double priorP=Math.Abs(PitchTerm(oldPitch,scale));
            if(p>priorP)pitch=Limit(pitch,Math.Max(priorP,Ceiling-s)*scale/PG);
        }
        static double Limit(double x,double m){return Math.Max(-m,Math.Min(m,x));}
        static double Smooth(double u){u=Math.Max(0,Math.Min(1,u));return u*u*(3-2*u);}
        // Leave small corrections gentle, raise the middle and round the last
        // fifth to zero slope at full demand. Only the positive side is expanded.
        static double Shape(double value,double reference){
            if(value<=0)return value;
            double u=value/reference;
            if(u>=1)return 1;
            if(u<=.8)return value+(u-value)*Smooth(u/.8);
            double k=(u-.8)*5;
            return .8+.2*k*(1+k-k*k);
        }
        public double PushDemand(double raw){return raw>0?Shape(raw,pushRef):.25*raw;}
        public bool CanShare(Tuning t){
            return Enabled && Share && t.Plan.Enabled && !t.FlipP && Pitch>0 && Acceleration>0 &&
                t.Aux.Surge>0 && t.Plan.Push>0 && (t.Mix.Rate+t.Mix.Load+t.Plan.Hold)>0;
        }
        public struct Request {
            public double Rate,Load,Angle,Push,PitchExtra,SurgeExtra;
        }
        public Request Demand(Tuning t,double rate,double load,double hold,double raw,double g,double stable){
            var q=new Request();
            double scale=t.Plan.Scale,cap=t.Plan.Limit(t.P);
            double l=Limit(Shape(load/16.0,pullRef),1);
            // Load is normalized to the default 16-degree H3 pitch scale. Rate is
            // still relative to the selected cue scale and the response controls.
            double r=rate/scale;
            if(l>0 && r>0)r*=1-l;
            double d=r+l;
            double a=hold*Math.Max(0,1-Math.Max(0,Math.Sign(hold)*d));
            double sum=d+a;
            double wanted=Limit(sum,1)*Ceiling;
            // Bound compensation at low effect values. A disabled effect cannot be
            // silently replaced by the other one, even if peak sharing is selected.
            double factor=Pitch==0?0:scale*Ceiling/Math.Max(.5,PG);
            if(Math.Abs(sum)>1e-10)factor=Math.Min(factor,cap/Math.Abs(sum));
            q.Rate=r*factor;q.Load=l*factor;q.Angle=a*factor;
            q.Push=PushDemand(raw);
            if(CanShare(t) && raw>=0 && stable>0){
                double capacity=PitchTerm(cap,scale);
                double baseTerm=PitchTerm(sum*factor,scale);
                // Only a supported positive pull may borrow forward surge.
                // Do not turn a steady climb or a brake input into acceleration.
                double pull=Smooth((g-1.6)/.8)*Smooth(l/.55);
                q.SurgeExtra=stable*pull*Math.Min(.10,Math.Max(0,wanted-capacity));
                // Strong genuine acceleration may borrow up to 25 points of
                // unused pitch. Cross-feed only the excess over the surge gain.
                double overflow=(Ceiling-Math.Abs(wanted))*q.Push-SG;
                q.PitchExtra=stable*Smooth(1+wanted/.10)*Math.Min(Math.Max(0,capacity-baseTerm),
                    Math.Min(.25,Math.Max(0,overflow)))*scale/Math.Max(.50,PG);
            }
            return q;
        }
        public double Allocate(Request q,double pitch,Tuning tune,out double assist){
            double term=PitchTerm(pitch,tune.Plan.Scale);
            double free=Math.Max(0,Ceiling-Math.Abs(term));
            double direct=q.Push*free;
            assist=0;
            if(direct<0)return BG==0?0:Limit(direct/Math.Max(.25,BG),1);
            if(SG==0)return 0;
            double gain=Math.Max(.50,SG);
            if(q.SurgeExtra>0 && term>0){
                // Pitch gets there first. Reduce the assist as genuine thrust
                // takes its place. Never borrow into braking or an event tap.
                double cap=PitchTerm(tune.Plan.Limit(tune.P),tune.Plan.Scale);
                double add=q.SurgeExtra*(1-q.Push)*Smooth((term/cap-.85)/.15);
                assist=Math.Max(0,Math.Min(add,Math.Min(free,gain)-direct))/gain;
            }
            return Limit(direct/gain+assist,1);
        }
    }
}
