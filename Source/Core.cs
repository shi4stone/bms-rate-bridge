using System;
using System.IO;
using System.IO.MemoryMappedFiles;
using System.Text;
using System.Net;
using System.Net.Sockets;

namespace FalconRates {
    // Intrinsic yaw-pitch-roll, aircraft axes forward, right, down.
    public struct Attitude {
        public double Roll, Pitch, Yaw;
        public float X,Y,Z,TrueFps,NormalG;
        public const float MaxFps=5000f;
        public float SpeedMps {get{return (float)(TrueFps*.3048);}}
        public bool Flying;
        public Sensors Sensors;
        public const double D = Math.PI / 180;
        public Attitude(double r, double p, double y) {
            Roll=r; Pitch=p; Yaw=y; X=Y=Z=TrueFps=0; NormalG=1; Flying=true; Sensors=new Sensors();
        }
        public bool Valid {
            get {
                return Flying && !Sensors.Paused && !Sensors.Ended && NormalG>=-10 && NormalG<=20 && TrueFps>=0 && TrueFps<=MaxFps && Math.Abs(Roll)<=6.29 && Math.Abs(Pitch)<=3.15 &&
                    Math.Abs(Yaw)<=6.29 && Math.Abs(X)<1e9 && Math.Abs(Y)<1e9 && Math.Abs(Z)<1e9;
            }
        }
        public bool Same(Attitude b) {
            // A speed-only change cannot keep a frozen attitude stream armed.
            return X==b.X && Y==b.Y && Z==b.Z && Roll==b.Roll && Pitch==b.Pitch && Yaw==b.Yaw && Flying==b.Flying;
        }
    }

    struct Quaternion {
        double w,x,y,z;
        public Quaternion(Attitude a) {
            double cr=Math.Cos(a.Roll/2), sr=Math.Sin(a.Roll/2);
            double cp=Math.Cos(a.Pitch/2), sp=Math.Sin(a.Pitch/2);
            double cy=Math.Cos(a.Yaw/2), sy=Math.Sin(a.Yaw/2);
            w=cr*cp*cy+sr*sp*sy; x=sr*cp*cy-cr*sp*sy;
            y=cr*sp*cy+sr*cp*sy; z=cr*cp*sy-sr*sp*cy;
        }
        // Log of conjugate(previous) * current. Use the shortest rotation.
        public static double Delta(Attitude a, Attitude b, out double r, out double p,out double yaw) {
            Quaternion u=new Quaternion(a), v=new Quaternion(b);
            double w=u.w*v.w+u.x*v.x+u.y*v.y+u.z*v.z;
            double x=u.w*v.x-u.x*v.w-u.y*v.z+u.z*v.y;
            double y=u.w*v.y+u.x*v.z-u.y*v.w-u.z*v.x;
            double z=u.w*v.z-u.x*v.y+u.y*v.x-u.z*v.w;
            double s=Math.Sqrt(x*x+y*y+z*z);
            double angle=2*Math.Atan2(s,Math.Abs(w))/Attitude.D;
            double scale=s<1e-12 ? 0 : (w<0 ? -angle : angle)/s;
            r=x*scale; p=y*scale; yaw=z*scale;return angle;
        }
    }

    public sealed class BmsReader {
        public const string Name="FalconSharedMemoryArea";
        readonly string name;
        readonly OptionalMaps extra;
        readonly System.Diagnostics.Stopwatch clock=System.Diagnostics.Stopwatch.StartNew();
        public BmsReader(string mapping) { name=mapping;extra=new OptionalMaps(mapping); }
        static Attitude Read(MemoryMappedViewAccessor m) {
            // BMS 4.38.2 FlightData.h. Flying flag in hsiBits.
            Attitude a=new Attitude(m.ReadSingle(40),m.ReadSingle(36),m.ReadSingle(44));
            a.X=m.ReadSingle(0); a.Y=m.ReadSingle(4); a.Z=m.ReadSingle(8);
            a.TrueFps=m.ReadSingle(56); // vt, true airspeed in ft/s. kias is at 52.
            a.NormalG=m.ReadSingle(60); // gs, normal load relative to gravity
            a.Flying=(m.ReadUInt32(232)&0x80000000u)!=0; return a;
        }
        internal static bool Matches(Attitude a,Attitude b) {
            return a.Same(b)&&a.TrueFps==b.TrueFps&&a.NormalG==b.NormalG;
        }
        public Attitude Read() {
            // Never create BMS memory or hold the mapping open across simulator restarts.
            using(var f=MemoryMappedFile.OpenExisting(name,MemoryMappedFileRights.Read))
            using(var m=f.CreateViewAccessor(0,236,MemoryMappedFileAccess.Read)) {
                // Retry a torn read in-place. Never reuse the previous poll or
                // let an invalid sample, pause or exit pass as live.
                Attitude a=Read(m);
                for(int attempt=0;attempt<5;attempt++){
                    if(!a.Valid)return a;
                    Sensors primary=Sensors.FromPrimary(m);
                    Attitude b=Read(m);
                    if(!b.Valid)return b;
                    if(Matches(a,b)){
                        b.Sensors=primary;
                        extra.Read(ref b.Sensors,clock.Elapsed.TotalSeconds);
                        return b;
                    }
                    a=b;
                }
                return new Attitude();
            }
        }
    }

    public sealed class Axis {
        public readonly int Cap,Full,Ms,Bend;
        public Axis(int cap,int full,int ms,int bend) {
            if(cap<1 || cap>60 || full<5 || full>480 || ms<0 || ms>400 || bend< -80 || bend>80)
                throw new ArgumentOutOfRangeException("axis");
            Cap=cap;Full=full;Ms=ms;Bend=bend;
        }
        public double Blend(double dt){return Ms==0?1:1-Math.Exp(-1000*dt/Ms);}
        public double Shape(double x){return x+(Bend/100.0)*x*(1-x);}
        public double Target(double rate){
            double x=Math.Min(1,Math.Max(0,Math.Abs(rate)-.6)/(Full-.6));
            return Math.Sign(rate)*Cap*Shape(x);
        }
        public override string ToString(){return String.Join(",",Cap,Full,Ms,Bend);}
        public static Axis Parse(string line){
            var n=Array.ConvertAll(line.Split(','),int.Parse);
            if(n.Length!=4)throw new FormatException();
            return new Axis(n[0],n[1],n[2],n[3]);
        }
    }

    public sealed class PitchMix {
        public static readonly PitchMix Fighter=new PitchMix(50,10,40,100,100,150,0);
        public static readonly PitchMix RateOnly=new PitchMix(100,0,0,100,100,150,0);
        public readonly int Rate,Angle,Load,Positive,Negative,Ms,Curve;
        public int Sum {get{return Rate+Angle+Load;}}
        public PitchMix(int rate,int angle,int load,int pos,int neg,int ms,int curve){
            if(rate<0||rate>100||angle<0||angle>100||load<0||load>100||
               pos<0||pos>300||neg<0||neg>200||ms<0||ms>1000||Math.Abs((double)curve)>80)
                throw new ArgumentOutOfRangeException("pitch blend");
            Rate=rate;Angle=angle;Load=load;Positive=pos;Negative=neg;Ms=ms;Curve=curve;
        }
        public double Fraction(int weight){return Sum==0?0:weight/(double)Sum;}
        public double LoadCue(double g){
            // Piecewise curve referenced to 1 G. Bend changes response, preserving endpoints.
            double x=g<=1 ? (g-1)*2.5 :
                     g<=3 ? (g-1)*2 :
                     g<=5 ? 4+(g-3)*1.5 :
                     g<=7 ? 7+(g-5) : 9+(g-7)*.5;
            double mag=Math.Min(1,Math.Abs(x)/10);
            return Math.Sign(x)*10*(mag+(Curve/100.0)*mag*(1-mag))*(x<0?Negative:Positive)/100.0;
        }
        public override string ToString(){return String.Join(",",Rate,Angle,Load,Positive,Negative,Ms,Curve);}
        public static PitchMix Parse(string line){
            var n=Array.ConvertAll(line.Split(','),int.Parse);
            if(n.Length!=7)throw new FormatException();
            return new PitchMix(n[0],n[1],n[2],n[3],n[4],n[5],n[6]);
        }
    }

    public sealed class Tuning {
        public static readonly Tuning H3Flight=H3(MotionMix.Flight);
        public static readonly Tuning H3Previous=H3(MotionMix.Off);
        public static Tuning H3(MotionMix strength){return new Tuning(new Axis(30,100,0,80),new Axis(18,20,0,80),
            new PitchMix(42,0,55,220,150,60,50),false,false,
            new Channels(1,1,1,0,65,80,70,60,65,45,55),Handling.Flight,Allocation.Flight,strength);}
        public static readonly Tuning F16=new Tuning(new Axis(30,300,95,35),new Axis(20,60,95,35));
        public static readonly Tuning Strong=new Tuning(new Axis(30,185,20,55),new Axis(18,24,40,55),new PitchMix(45,5,50,220,150,95,50),false,false,Channels.H3);
        public readonly Channels Aux;
        public readonly Axis R,P;
        public readonly PitchMix Mix;
        public readonly bool FlipR,FlipP;
        public readonly Handling Air;
        public readonly Allocation Plan;
        public readonly MotionMix Strength;
        public Tuning(Axis roll,Axis pitch,PitchMix mix=null,bool flipR=false,bool flipP=false,Channels aux=null,Handling air=null,Allocation plan=null,MotionMix strength=null){
            Strength=strength??MotionMix.Off;
            Plan=plan??Allocation.Legacy;
            Air=air??Handling.Classic;
            Aux=aux??Channels.Off;R=roll;P=pitch;Mix=mix??PitchMix.Fighter;FlipR=flipR;FlipP=flipP;
        }
        public override string ToString(){return "BMSRateBridge-v5.4\n"+R+"\n"+P+"\n"+Mix+"\n"+(FlipR?"1":"0")+(FlipP?"1":"0")+"\n"+Aux+"\n"+Air+"\n"+Plan+"\n"+Strength;}
        public void Save(string file,bool auto=false){
            string tmp=file+"."+Guid.NewGuid().ToString("N")+".tmp";
            try{
                File.WriteAllText(tmp,ToString()+"\n"+(auto?"AUTO":"PREVIEW"));
                if(File.Exists(file)) File.Replace(tmp,file,null);
                else File.Move(tmp,file);
            }finally{if(File.Exists(tmp))File.Delete(tmp);}
        }
        public static Tuning Load(string file){bool auto;return Load(file,out auto);}
        public static Tuning Load(string file,out bool auto){
            auto=false;
            var rows=File.ReadAllLines(file);
            if(rows.Length==3 && rows[0]=="BMSRateBridge-v2")return new Tuning(Axis.Parse(rows[1]),Axis.Parse(rows[2]));
            bool v4=rows.Length==6 && rows[0]=="BMSRateBridge-v4";
            bool v5=rows.Length==7 && rows[0]=="BMSRateBridge-v5";
            bool v52=rows.Length==8 && rows[0]=="BMSRateBridge-v5.2";
            bool v53=rows.Length==9 && rows[0]=="BMSRateBridge-v5.3";
            bool current=rows.Length==10 && rows[0]=="BMSRateBridge-v5.4";
            if((!v4 && !v5 && !v52 && !v53 && !current) || (rows[rows.Length-1]!="AUTO" && rows[rows.Length-1]!="PREVIEW") || rows[4].Length!=2 ||
                rows[4].Trim('0','1').Length!=0)throw new FormatException();
            var result=new Tuning(Axis.Parse(rows[1]),Axis.Parse(rows[2]),PitchMix.Parse(rows[3]),rows[4][0]=='1',rows[4][1]=='1',v4?Channels.Off:Channels.Parse(rows[5]),current||v53||v52?Handling.Parse(rows[6]):Handling.Classic,current||v53?Allocation.Parse(rows[7]):Allocation.Legacy,current?MotionMix.Parse(rows[8]):MotionMix.Off);
            auto=current&&rows[9]=="AUTO";return result;
        }
        public double Norm(double r,double p){
            return Math.Sqrt(r*r/(R.Cap*R.Cap)+p*p/(P.Cap*P.Cap));
        }
        // Keep the original time to full deflection as cue ranges change.
        public void Move(ref double r,ref double p,double tr,double tp,double dt) {
            double k=Math.Max(1,Norm(tr,tp));
            double dr=tr/k-r, dp=tp/k-p;
            double limit=2.4*Math.Max(0,Math.Min(.05,dt));
            double f=Math.Min(1,limit/Math.Max(1e-12,Norm(dr,dp)));
            r+=f*dr; p+=f*dp;
            if(Math.Abs(r)<1e-10)r=0;
            if(Math.Abs(p)<1e-10)p=0;
        }
    }

    public sealed class Filter {
        public double Roll,Pitch,RollRate,PitchRate;
        public readonly Effects Extra=new Effects();
        public readonly FlightResponse Flight=new FlightResponse();
        public readonly AdaptivePitch Adaptive=new AdaptivePitch();
        public double G=1,FilteredG=1,AngleDeg,RatePart,AnglePart,GPart;
        public float SpeedMps {get; private set;}
        public bool Ready;
        public string State="Waiting for BMS";
        public string ResetReason {get; private set;}
        public const double Gap=.15;
        public Tuning Tune {get; private set;}
        public Filter(){Tune=Tuning.F16;}
        public void Set(Tuning next){
            double r=Roll/Tune.R.Cap,p=Pitch/Tune.P.Cap;
            bool retune=sample>=0 && Tune.Plan.Enabled && next.Plan.Enabled;
            Tune=next;Roll=r*Tune.R.Cap;Pitch=p*Tune.P.Cap;
            // Edits are allowed only in preview or fully held neutral. Keep
            // measurements continuous while turning a control in the demo.
            if(!retune){
                if(sample>=0 && next.Plan.Enabled)Flight.Begin(last,true);
                else Flight.Clear();
                Adaptive.Clear();
            }
        }
        double tick=-1, sample=-1, since;
        Attitude last;
        public void Reset(string reason) {
            ResetReason=reason;
            Flight.Clear();Adaptive.Clear();
            Ready=false; RollRate=PitchRate=0; SpeedMps=0; sample=-1; State=reason;
            Extra.Reset();G=FilteredG=1;AngleDeg=RatePart=AnglePart=GPart=0;
        }
        public void Update(Attitude a,double now) {
            double dt=tick<0 ? 0 : now-tick; tick=now;
            if(!a.Valid || dt<0 || dt>Gap) {
                Reset(!a.Flying ? "Waiting for flight" : a.Sensors.Paused?"BMS paused":a.Sensors.Ended?"Flight ended":
                    !a.Valid?"Invalid sample":dt>Gap?"Late read":"Clock reset");
            } else if(sample<0) {
                Extra.Begin(a);Flight.Begin(a,Tune.Plan.Enabled);Adaptive.Clear();last=a;sample=since=now; G=FilteredG=a.NormalG; State="Acquiring flight data";
            } else if(now-sample>Gap) {
                Reset("No fresh frames");
            } else if(!a.Same(last) && now-sample>=.003) {
                double d=now-sample,r,p,yaw;
                double travel=Quaternion.Delta(last,a,out r,out p,out yaw);
                if(travel>Math.Min(45,540*d+3)) Reset("Attitude jump");
                else {
                    RollRate+=Tune.R.Blend(d)*(r/d-RollRate);
                    PitchRate+=Tune.P.Blend(d)*(p/d-PitchRate);
                    G=a.NormalG;
                    FilteredG+=(G-FilteredG)*(Tune.Mix.Ms==0?1:1-Math.Exp(-1000*d/Tune.Mix.Ms));
                    Ready=now-since>=.35;
                    Extra.Update(a,last,d,yaw/d,now,Tune.Aux,Ready);
                    Flight.Update(a,d,RollRate,FilteredG,Tune,Extra);
                    Adaptive.Update(a,last,d,this);
                    if(Ready) State="Tracking";
                    sample=now; last=a;
                }
            }
            SpeedMps=Ready?last.SpeedMps:0;
            double tr=0,tp=0;
            RatePart=AnglePart=GPart=0;
            if(Ready && now-sample<.085) {
                tr=Flight.RollTarget;
                PitchMix mix=Tune.Mix;
                AngleDeg=Math.Asin(Math.Sin(last.Pitch))/Attitude.D;
                if(Tune.Plan.Enabled){
                    RatePart=Adaptive.Rate;GPart=Adaptive.Load;AnglePart=Adaptive.Angle;
                    tp=Adaptive.Target;
                }else{
                    RatePart=Tune.P.Target(PitchRate)*mix.Fraction(mix.Rate);
                    AnglePart=Math.Max(-Tune.P.Cap,Math.Min(Tune.P.Cap,AngleDeg))*mix.Fraction(mix.Angle);
                    GPart=mix.LoadCue(FilteredG)*mix.Fraction(mix.Load);
                    tp=Math.Max(-Tune.P.Cap,Math.Min(Tune.P.Cap,RatePart+AnglePart+GPart+(mix.Sum>0?Extra.Tap:0)));
                }
                tr=Flight.EaseRoll(Tune,Roll,tr,dt);
            }
            Tune.Move(ref Roll,ref Pitch,tr,tp,dt);
            if(Tune.Plan.Enabled && Ready && now-sample<.085)Adaptive.Allocate(this);
        }
    }

    public static class Protocol {
        public const int Port=33001;
        public const string Game="BMS Rate Bridge";
        public static byte[] Packet(double r,double p,Tuning tune,float speedMps,Extra extra=default(Extra)) {
            if(!(tune.Norm(r,p)<=1+1e-7)) throw new ArgumentOutOfRangeException("cue");
            if(!(speedMps>=0 && speedMps<=Attitude.MaxFps*.3048f)) throw new ArgumentOutOfRangeException("speedMps");
            byte[] data=new byte[236];
            Write(data,0,"api"); data[4]=102;
            Write(data,8,Game); Write(data,58,"BMS Aircraft"); Write(data,108,"Flight");
            // Native alignment v102. Match the installed Falcon reader's m/s convention.
            BitConverter.GetBytes(speedMps).CopyTo(data,160);
            extra.Pack(data);
            BitConverter.GetBytes((float)p).CopyTo(data,176);
            BitConverter.GetBytes((float)r).CopyTo(data,180);
            return data;
        }
        static void Write(byte[] data,int at,string value) { Encoding.ASCII.GetBytes(value).CopyTo(data,at); }
        public static void Send(UdpClient socket,int port,double r,double p,Tuning tune,float speedMps,Extra extra=default(Extra)) {
#if OFFLINE
            if(port<49152)throw new InvalidOperationException("Only a private test port is permitted");
#endif
            byte[] packet=Packet(r,p,tune,speedMps,extra);
            socket.Send(packet,packet.Length,new IPEndPoint(IPAddress.Loopback,port));
        }
    }

    public enum Mode { Preview, Neutral, Active, Ending }
    public sealed class Gate {
        public int Interruptions {get; private set;}
        public string LastInterruption {get;private set;}
        public double LastRecovery {get;private set;}
        public Mode Mode {get; private set;}
        public double Roll, Pitch;
        public Extra Output;
        public float SpeedMps {get; private set;}
        public bool Automatic {get; private set;}
        double at, zeroAt=-1, started,steady=-1,activeSince=-1;
        #if OFFLINE
        public double StartedAt {get{return started;}}
#endif
        public void StartAuto(double now){
            if(Mode==Mode.Preview)Neutral(now);
            if(Mode!=Mode.Neutral)return;
            Automatic=true;steady=-1;started=now;
        }
        public void Hold(){
            Automatic=false;steady=-1;SpeedMps=0;
            if(Mode==Mode.Active) Mode=Mode.Neutral;
        }
        void Neutral(double now) {
            if(Mode!=Mode.Preview)return;
            Roll=Pitch=0; SpeedMps=0; at=started=now; zeroAt=-1; Mode=Mode.Neutral;
        }
        public void End() { Hold(); if(Mode!=Mode.Preview)Mode=Mode.Ending; }
        public void Step(Filter f,double now,bool invertRoll,bool invertPitch) {
            if(Mode==Mode.Preview)return;
            double dt=now-at; at=now;
            if(!f.Ready || dt>Filter.Gap || dt<0) {
                steady=-1;
                if(Mode==Mode.Active){
                    Interruptions++;LastRecovery=0;
                    LastInterruption=!f.Ready?(f.ResetReason??f.State):"Late send";
                    Mode=Mode.Neutral;started=now;
                }
            } else if(Automatic && Mode==Mode.Neutral) {
                bool stable=Math.Abs(f.RollRate)<10 && Math.Abs(f.PitchRate)<6 && f.G>=.5 && f.G<=1.5
                    && Math.Abs(f.Extra.YawRate)<10 && !f.Extra.Busy(now)
                    && Math.Abs(f.AngleDeg)<35 && Roll==0 && Pitch==0 && Output.Zero;
                if(!stable)steady=-1;
                else if(steady<0)steady=now;
                else if(now-steady>=1 && now-started>=2){
                    Mode=Mode.Active;activeSince=now;
                    if(Interruptions>0 && LastRecovery==0)LastRecovery=now-started;
                }
            }
            bool live=Mode==Mode.Active;
            SpeedMps=live?f.SpeedMps:0;
            double gain=!live?0:Math.Min(1,Math.Max(0,now-activeSince));
            double priorPitch=Pitch;
            float priorSurge=Output.Surge;
            f.Tune.Move(ref Roll,ref Pitch,gain*f.Roll*(invertRoll?-1:1),gain*f.Pitch*(invertPitch?-1:1),dt);
            Output.Move(f.Extra.Packet,gain,dt);
            if(live && f.Tune.Plan.Enabled && f.Tune.Strength.Enabled && f.Flight.AirMix==1)
                f.Tune.Strength.Coordinate(priorPitch,priorSurge,ref Pitch,ref Output.Surge,f.Tune.Plan.Scale);
            if(Mode==Mode.Ending && Roll==0 && Pitch==0 && Output.Zero) {
                if(zeroAt<0)zeroAt=now;
                if(now-zeroAt>=.35) Mode=Mode.Preview;
            }
        }
    }

    public static class Demo {
        static double Rise(double t){
            double x=Math.Min(1,Math.Max(0,t/5));
            return .5-.5*Math.Cos(Math.PI*x);
        }
        static double SecondsIn(double t,double start,double end){
            return Math.Max(0,Math.Min(t,end)-start);
        }
        // A telemetry demonstration, not a model of F-16 performance.
        // The speed integral closes exactly at the loop boundary.
        public static Attitude Peaks(double seconds){
            double t=seconds%34;
            double u=Rise(t-14)-Rise(t-24);
            double path=40*u*Attitude.D,nose=(5+40*u)*Attitude.D;
            double v=540+32.174*.30*(SecondsIn(t,9,13)+SecondsIn(t,20,24)-SecondsIn(t,25,33));
            double pull=Math.Min(1,Math.Max(0,Math.Min(t-3,7-t)));
            var a=new Attitude(0,nose,0);
            a.X=(float)(seconds*540);a.TrueFps=(float)v;
            a.Sensors.North=(float)(v*Math.Cos(path));a.Sensors.Down=(float)(-v*Math.Sin(path));
            a.Sensors.Rpm=84;a.NormalG=(float)(Math.Cos(nose)+3.25*pull);
            return a;
        }
        public static string PeakPhase(double seconds){
            double t=seconds%34;
            return t<3?"Steady level flight":t<7?"Hard pull  /  4.25 G":t<9?"Release the pull":
                t<13?"Level acceleration  /  +0.30 G":t<14?"Steady speed":t<19?"Enter a climb":
                t<20?"Steady climb":t<24?"Climb and accelerate":t<25?"Hold the climb":
                t<30?"Level off and slow down":t<33?"Level deceleration":"Steady level flight";
        }
        // Hold normal load at its steady-flight projection to isolate the handoff.
        public static Attitude Climb(double seconds){
            double t=seconds%60;
            double u=Rise(t-6)-Rise(t-17)+Rise(t-25)-Rise(t-42);
            double path=40*u*Attitude.D,nose=(9+36*u)*Attitude.D;
            double v=520+32.174*.25*(SecondsIn(t,3,13)+SecondsIn(t,33,38)-1.5*SecondsIn(t,48,58));
            var a=new Attitude(0,nose,0);
            a.X=(float)(t*520);a.TrueFps=(float)v;
            a.Sensors.North=(float)(v*Math.Cos(path));a.Sensors.Down=(float)(-v*Math.Sin(path));
            a.Sensors.Rpm=84;a.NormalG=(float)Math.Cos(nose);
            return a;
        }
        public static string ClimbPhase(double seconds){
            double t=seconds%60;
            return t<3?"Level, nose up 9°":t<6?"Accelerate while level":t<11?"Climb while accelerating":
                t<13?"Hold climb and acceleration":t<17?"Hold climb at constant speed":t<22?"Level off":
                t<25?"Level, nose up 9°":t<30?"Climb at constant speed":t<33?"Steady climb":
                t<38?"Accelerate in the climb":t<42?"Hold climb at constant speed":t<47?"Level off":
                t<48?"Level":t<58?"Slow down while level":"Level, nose up 9°";
        }
        public static Attitude Flight(double seconds){
            double t=seconds%26;
            if(t>=10)return At(t-10);
            // Hold a 60-degree right bank and roll level again.
            double r=t<1?0:t<2?30*(1-Math.Cos((t-1)*Math.PI)):
                t<6?60:t<7?30*(1+Math.Cos((t-6)*Math.PI)):0;
            var a=new Attitude(r*Attitude.D,0,0);
            a.X=(float)(t*500);a.TrueFps=500;
            a.Sensors.Vibe=true;a.Sensors.FD2=true;a.Sensors.Rpm=83;
            a.Sensors.North=500;
            return a;
        }
        // Continuous left roll, level pause, complete inside loop with Euler branch changes.
        public static Attitude At(double seconds) {
            double t=seconds%16;
            double roll=-120*Math.Min(3,Math.Max(0,t-1));
            double pitch=45*Math.Min(8,Math.Max(0,t-6));
            double yaw=0;
            if(pitch>90 && pitch<270){pitch=180-pitch; roll+=180; yaw=180;}
            if(pitch>=270)pitch-=360;
            Attitude a=new Attitude(Math.IEEERemainder(roll,360)*Attitude.D,pitch*Attitude.D,yaw*Attitude.D);
            if(t>=6 && t<14)a.NormalG=(float)(1+4*Math.Sin((t-6)*Math.PI/8));
            if(t>=14 && t<16)a.NormalG=(float)(1-1.5*Math.Sin((t-14)*Math.PI/2));
            a.X=(float)(seconds*500);a.TrueFps=500;
            a.Sensors.Vibe=true;a.Sensors.FD2=true;a.Sensors.Rpm=83;
            a.Sensors.North=500;a.Sensors.Fire=t>=4.2&&t<5.5;
            a.Sensors.AA=(byte)(t>=8?1:0);a.Sensors.Hit=t>=12?1u:0;
            a.Sensors.Ground=t>=15;
            return a;
        }
    }
}

