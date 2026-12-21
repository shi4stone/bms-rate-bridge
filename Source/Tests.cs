using System;
using System.IO;
using System.IO.MemoryMappedFiles;
using System.Drawing;
using System.Windows.Forms;
using System.Threading;
using System.Net;
using System.Net.Sockets;
using System.Globalization;
using System.Text;
using FalconRates;

partial class Check {
    static void Require(bool ok,string reason){if(!ok)throw new Exception(reason);}
    static void Pass(string text){Console.WriteLine("PASS  "+text);}
    static double Norm(double a,double b){return Math.Sqrt(a*a+b*b);}
    static Attitude A(double r,double p,double y,double t) {
        Attitude a=new Attitude(Math.IEEERemainder(r,360)*Attitude.D,p*Attitude.D,Math.IEEERemainder(y,360)*Attitude.D);
        a.X=(float)(500*t); return a;
    }
    static void Limit(Filter f,double oldR,double oldP,double dt) {
        Require(f.Tune.Norm(f.Roll,f.Pitch)<=1.0000001,"amplitude");
        Require(f.Tune.Norm(f.Roll-oldR,f.Pitch-oldP)<=2.4*dt+1e-8,"slew");
    }
    static void Response(){
        var t=Tuning.F16;
        Require(t.ToString()=="BMSRateBridge-v5.4\n30,300,95,35\n20,60,95,35\n50,10,40,100,100,150,0\n00\n0,0,0,0,0,0,0,0,0,0,0\n0,0,0,0,0,0,0\n0,70,45,2,165,16,10,0\n0,18,15,5,40,28,100,0","F16 values");
        foreach(var a in new Axis[]{t.R,t.P,new Axis(60,480,400,-80),new Axis(1,5,0,80),new Axis(18,30,1,0)}) {
            double prev=-1;
            for(int i=0;i<=1000;i++){
                double v=.6+(a.Full-.6)*i/1000.0, y=a.Target(v);
                Require(y>prev && y<=a.Cap+1e-9 && Math.Abs(y+a.Target(-v))<1e-10,"curve sign/monotonicity");prev=y;
            }
            Require(a.Target(.59)==0 && a.Target(a.Full+50)==a.Cap,"deadband and cap");
        }
        Require(Math.Abs(t.R.Target(150.3)-17.625)<1e-8,"default midpoint");
        Require(t.R.Target(180)>t.R.Target(120) && t.R.Target(300)>t.R.Target(180),"fast roll differentiation");
        var lin=new Axis(16,200,0,0);
        Require(Math.Abs(lin.Target(100.3)-8)<1e-8,"linear midpoint");
        Require(lin.Blend(.01)==1 && Math.Abs(t.P.Blend(.095)-(1-Math.Exp(-1)))<1e-9,"smoothing");
        var custom=new Tuning(lin,new Axis(7,25,400,-60));
        var f=new Filter();f.Set(custom);
        for(int i=0;i<=120;i++)f.Update(A(i<100?0:(i-100)*2.5,0,0,i*.01),i*.01);
        Require(f.RollRate>249 && f.Roll>7 && f.Roll<8,"custom slew");
        for(int i=121;i<200;i++)f.Update(A((i-100)*2.5,0,0,i*.01),i*.01);
        Require(Math.Abs(f.Roll-16)<1e-7,"custom cap");
        f.Set(t);Require(t.Norm(f.Roll,f.Pitch)<=1.000001,"re-scale");
        for(int i=0;i<=200;i++)f.Update(A(i*3.25,0,0,3+i*.01),3+i*.01);
        Require(Math.Abs(f.Roll-30)<1e-7,"F16 maximum roll");
        f.Set(new Tuning(t.R,t.P,PitchMix.RateOnly));
        for(int i=0;i<=120;i++)f.Update(A(0,i*.7,0,6+i*.01),6+i*.01);
        Require(Math.Abs(f.Pitch-20)<1e-6,"F16 maximum pitch");
        bool rejected=false;
        try{ Protocol.Packet(30,20,t,0); }catch(ArgumentOutOfRangeException){rejected=true;}
        Require(rejected,"combined limit");
        custom.Save("scratch.ini");Require(Tuning.Load("scratch.ini").ToString()==custom.ToString(),"save");
        t.Save("scratch.ini");Require(Tuning.Load("scratch.ini").ToString()==t.ToString(),"replace");
        File.WriteAllText("scratch.ini","BMSRateBridge-v2\n30,0,95,99\n20,60,95,35");
        rejected=false;
        try{Tuning.Load("scratch.ini");}catch(ArgumentOutOfRangeException){rejected=true;}
        Require(rejected,"invalid profile");
        Pass(String.Format("F-16 roll at 120, 180 and 300 deg/s gives {0:F2}, {1:F2}, {2:F2} degrees. Full pitch 20.",t.R.Target(120),t.R.Target(180),t.R.Target(300)));
        Pass("Linear and nonlinear mapping, smoothing, custom limits, combined limit, file round-trip and corrupt settings.");
    }
    static void Airspeed(){
        var f=new Filter();var g=new Gate();g.StartAuto(0);
        for(int i=0;i<220;i++){
            var a=A(0,0,0,i*.01);a.TrueFps=1000;
            f.Update(a,i*.01);g.Step(f,i*.01,false,false);
            if(i<200)Require(g.SpeedMps==0,"neutral leaking speed");
        }
        Require(f.Ready && Math.Abs(f.SpeedMps-304.8)<.001,"TAS preview");
        Require(g.Mode==Mode.Active,"armed for speed test");
        double t=2.19;
        foreach(float fps in new float[]{0,3,10,100,500,1000,1500,5000,750}){
            t+=.01; var a=A(0,0,0,t);a.TrueFps=fps;
            f.Update(a,t);g.Step(f,t,false,false);
            Require(Math.Abs(g.SpeedMps-fps*.3048)<.0002,"TAS units");
            var b=Protocol.Packet(g.Roll,g.Pitch,f.Tune,g.SpeedMps);
            Require(BitConverter.ToSingle(b,160)==g.SpeedMps && g.Roll==0 && g.Pitch==0,"speed-only packet");
        }
        g.End();g.Step(f,t+.02,false,false);Require(g.SpeedMps==0,"stop");
        foreach(float bad in new float[]{-1,float.NaN,float.PositiveInfinity,5001}){
            var a=A(0,0,0,t);a.TrueFps=bad;
            f.Update(a,t+=.01);Require(!a.Valid && !f.Ready && f.SpeedMps==0,"invalid input");
            bool failed=false;try{Protocol.Packet(0,0,f.Tune,bad);}catch(ArgumentOutOfRangeException){failed=true;}
            Require(failed,"invalid output");
        }
        Pass("TAS conversion, stationary and taxi speeds, supersonic, neutral, stop and invalid inputs.");
    }
    static void Motion() {
        foreach(int sign in new int[]{-1,1}) {
            foreach(int hz in new int[]{20,30,60,90,144}) {
                Filter f=new Filter();
                for(int i=0;i<=hz*8;i++) {
                    double t=i/(double)hz,x=f.Roll,y=f.Pitch;
                    f.Update(A(sign*180*Math.Min(6,t),0,0,t),t);
                    Limit(f,x,y,1.0/hz);
                    Require(f.Roll*sign>=-1e-8 && Math.Abs(f.Pitch)<.00001,"reversal");
                    if(t>1 && t<=6)Require(Math.Abs(f.RollRate-sign*180)<.01 && Math.Abs(f.Roll*sign-Tuning.F16.R.Target(180))<.01,"roll");
                }
                Require(f.Ready && Math.Abs(f.Roll)<.001,"recenter");
            }
        }
        Pass("Three full rolls both ways, 20/30/60/90/144 Hz. No reversal. Returns to centre.");
        var loop=new Filter();var yaw=new Filter();var turn=new Filter();
        for(int i=0;i<=1600;i++){
            double t=i*.01;
            loop.Update(Demo.At(t),t);yaw.Update(A(0,0,t*65,t),t);
            turn.Update(A(60,30,t*30,t),t);
            if(t>=7 && t<14)Require(Math.Abs(loop.PitchRate-45)<.01 && Math.Abs(loop.RollRate)<.01,"vertical");
            Require(Math.Abs(yaw.Pitch)+Math.Abs(yaw.Roll)<1e-9,"yaw cross talk");
        }
        Require(Math.Abs(turn.RollRate+15)<.01 && Math.Abs(turn.PitchRate-22.5)<.01,"Euler body coupling");
        Pass("Inside loop across both verticals, pure yaw through wrap and known coupled body rates.");
        var mixed=new Filter();var rng=new Random(765);double now=0;
        for(int i=0;i<10000;i++){
            double dt=.006+.022*rng.NextDouble(); now+=dt;
            double x=mixed.Roll,y=mixed.Pitch;
            mixed.Update(A(now*185,40*Math.Sin(now*2),30*Math.Cos(now),now),now);
            Limit(mixed,x,y,dt);
            if(now>1)Require(mixed.Ready && mixed.Roll>0,"mixed axis reversal");
        }
        Pass("10,000 mixed-axis samples with jitter. Elliptical limits and normalised slew cap.");
        var f2=new Filter();var gate=new Gate();
        gate.StartAuto(0);
        for(int i=0;i<=310;i++) {
            double t=i*.01; f2.Update(A(Math.Max(0,t-2.2)*120,0,0,t),t);
            gate.Step(f2,t,true,false);
        }
        Require(gate.Mode==Mode.Active && gate.Roll<-4.9,"arm or invert");
        f2.Update(A(108,0,0,3.1),3.3);gate.Step(f2,3.3,false,false);
        Require(!f2.Ready && gate.Mode==Mode.Neutral,"gap disarm");
        for(int i=331;i<=430;i++){
            double t=i*.01; f2.Update(A(0,0,0,t),t);gate.Step(f2,t,false,false);
        }
        Require(f2.Ready && gate.Mode==Mode.Neutral && gate.Roll==0,"premature auto rearm");
        f2.Update(A(170,0,0,4.31),4.31);Require(!f2.Ready,"warp");
        f2.Update(A(double.NaN,0,0,4.32),4.32);Require(!f2.Ready,"invalid");
        f2.Update(new Attitude(),4.33);Require(!f2.Ready,"menu");
        Pass("Axis inversion, stalled clock, disarm, abrupt jump, invalid angles and flight exit.");
    }
    static void Blend(){
        var m=PitchMix.Fighter;
        double[] input={-1,0,1,2,3,5,7,9},expected={-5,-2.5,0,2,4,7,9,10};
        for(int i=0;i<input.Length;i++)Require(m.LoadCue(input[i])==expected[i],"G map");
        var alt=new PitchMix(0,0,1,50,200,0,0);
        Require(alt.LoadCue(5)==3.5 && alt.LoadCue(0)==-5,"G gains");
        Require(new PitchMix(0,0,1,100,100,0,40).LoadCue(5)>7,"G bend");
        var f=new Filter();var v3=new Filter();var t=Tuning.F16;
        v3.Set(new Tuning(t.R,t.P,PitchMix.RateOnly));
        for(int i=0;i<=400;i++){
            double sec=i*.01;var a=A(0,10,0,sec);a.NormalG=i<100?1:5;
            f.Update(a,sec);v3.Update(a,sec);
            if(i==90)Require(Math.Abs(f.Pitch-1)<.001 && v3.Pitch==0,"angle weight");
            if(i==100)Require(f.G==5 && f.FilteredG>1 && f.FilteredG<1.4,"G filter");
        }
        Require(Math.Abs(f.Pitch-3.8)<.001 && v3.Pitch==0,"sustained 5G and angle");
        f.Set(new Tuning(t.R,t.P,alt));
        for(int i=401;i<=510;i++){var a=A(0,20,0,i*.01);a.NormalG=0;f.Update(a,i*.01);}
        Require(f.Pitch==-5,"negative G only");
        var bad=A(0,0,0,5.11);bad.NormalG=float.NaN;f.Update(bad,5.11);
        Require(!f.Ready && f.SpeedMps==0,"G invalid");
        f=new Filter();v3=new Filter();v3.Set(new Tuning(t.R,t.P,PitchMix.RateOnly));
        for(int i=0;i<800;i++){
            var a=A(210*i*.01,0,0,i*.01);
            f.Update(a,i*.01);v3.Update(a,i*.01);
            Require(f.Roll==v3.Roll && f.Pitch==0,"pure roll changed");
        }
        var strong=new Filter();strong.Set(new Tuning(t.R,t.P,new PitchMix(0,0,100,200,200,0,0)));
        for(int i=0;i<800;i++){
            var a=A(i*3.2,0,0,i*.01);a.NormalG=i<400?9:-3;
            double r=strong.Roll,p=strong.Pitch;strong.Update(a,i*.01);Limit(strong,r,p,.01);
        }
        Pass("G table, gains, curve, smoothing, sustained 5 G, negative G, invalid G, rate-only and simultaneous limits.");
    }
    static void Automatic(){
        var f=new Filter();var gate=new Gate();gate.StartAuto(0);
        for(int i=0;i<=2200;i++){
            double t=i*.01;var a=A(0,10,0,t);a.TrueFps=900;
            if(t<1 || (t>=17 && t<18))a=new Attitude();
            else if(t<3)a.NormalG=6;
            else if(t>=6 && t<7)a=A(0,10,0,6);
            else if(t>=10 && t<12)a=A((t-10)*180,0,0,t);
            else if(t>=20.5)a.NormalG=float.PositiveInfinity;
            if(i==1000)gate.Hold();
            if(i==1400)gate.StartAuto(t);
            f.Update(a,t);gate.Step(f,t,false,false);
            if(t<4 || (t>=6.3 && t<8) || (t>=10 && t<16) || (t>=17 && t<19) || t>=20.5)
                Require(gate.Mode==Mode.Neutral && gate.SpeedMps==0,"unexpected auto-arm at "+t);
            if(i==550 || i==950 || i==1650 || i==2025)Require(gate.Mode==Mode.Active && gate.SpeedMps>0,"auto flight "+t);
            if(i==449)Require(gate.Pitch>0 && gate.Pitch<.9,"gradual engagement");
            if(i==1100)Require(gate.Roll==0 && gate.Pitch==0 && !gate.Automatic,"manual hold latch");
        }
        var settings=new Tuning(Tuning.F16.R,Tuning.F16.P,PitchMix.Fighter,true,false);
        bool auto;settings.Save("prefs.ini",true);
        var loaded=Tuning.Load("prefs.ini",out auto);
        Require(auto && loaded.FlipR && !loaded.FlipP,"remember");
        File.WriteAllText("prefs.ini","BMSRateBridge-v2\n30,300,95,35\n20,60,95,35");
        var legacy=Tuning.Load("prefs.ini",out auto);Require(!auto && legacy.Mix.Load==40,"legacy preview only");
        Pass("Automatic startup, high-G inhibit, fade, freeze, unattended resume, manual hold, flight restart, invalid G and preferences.");
    }
    static void Replay(string file) {
        using(var reader=File.OpenText(file)) {
            var fields=reader.ReadLine().Split(',');
            int ri=Array.IndexOf(fields,"Roll"),pi=Array.IndexOf(fields,"Pitch"),yi=Array.IndexOf(fields,"Yaw Angle");
            Require(ri>=0 && pi>=0 && yi>=0,"CSV header");
            Filter f=new Filter(); int n=0,cross=0,drops=0;string row;
            int gi=Array.IndexOf(fields,"Vert G Heave");double peakLoad=0,minLoad=0,peakContribution=0;
            double peakR=0,peakP=0,peakC=0,prev=0,peakD=0;
            while((row=reader.ReadLine())!=null) {
                var a=row.Split(',');
                double r=double.Parse(a[ri]), p=double.Parse(a[pi]), y=double.Parse(a[yi]);
                if((prev-90)*(r-90)<0 || (prev+90)*(r+90)<0)cross++;
                prev=r;double x=f.Roll,z=f.Pitch;
                var sample=A(r,p,y,n*.05);
                if(gi>=0)sample.NormalG=float.Parse(a[gi]);
                peakLoad=Math.Max(peakLoad,sample.NormalG);minLoad=Math.Min(minLoad,sample.NormalG);
                f.Update(sample,n*.05);Limit(f,x,z,.05);
                peakContribution=Math.Max(peakContribution,Math.Abs(f.GPart));
                if(n>10 && !f.Ready)drops++;
                peakR=Math.Max(peakR,Math.Abs(f.RollRate));peakP=Math.Max(peakP,Math.Abs(f.PitchRate));
                peakC=Math.Max(peakC,Math.Abs(f.Roll));peakD=Math.Max(peakD,Math.Abs(f.Pitch));n++;
            }
            Require(n>50,"empty CSV");
            if(gi>=0)Pass(String.Format("CSV G input {0:F2} to {1:F2}. Peak G term {2:F2} degrees.",minLoad,peakLoad,peakContribution));
            Pass(String.Format("CSV replay at assumed 20 Hz. {0} rows, {1} crossings of +/-90, {2} unready after startup. Peak filtered |p| {3:F2}, |q| {4:F2} deg/s, max roll cue {5:F2}, pitch {6:F2} deg.",n,cross,drops,peakR,peakP,peakC,peakD));
        }
    }
    static string Name(byte[] b,int at){return Encoding.ASCII.GetString(b,at,50).TrimEnd('\0');}
    static void Validate(byte[] b) {
        Require(b.Length==236 && Encoding.ASCII.GetString(b,0,3)=="api" && BitConverter.ToInt32(b,4)==102,"header");
        Require(Name(b,8)=="BMS Rate Bridge" && Name(b,58)=="BMS Aircraft","API names");
        for(int j=164;j<236;j+=4) if(j!=168 && j!=176 && j!=180)Require(BitConverter.ToInt32(b,j)==0,"extra motion");
        Require(Tuning.F16.Norm(BitConverter.ToSingle(b,180),BitConverter.ToSingle(b,176))<=1.000001,"packet limits");
    }
    static void Wire() {
        var r=new Runner();
        using(var rx=new UdpClient(AddressFamily.InterNetwork))
        using(var mem=MemoryMappedFile.CreateNew(r.Mapping,1024))
        using(var view=mem.CreateViewAccessor()) {
            rx.ExclusiveAddressUse=true;
            rx.Client.Bind(new IPEndPoint(IPAddress.Loopback,0));
            r.Port=((IPEndPoint)rx.Client.LocalEndPoint).Port;
            Require(r.Port>=49152,"local test port outside private range");
            var ep=new IPEndPoint(IPAddress.Loopback,0);
            using(var tx=new UdpClient(AddressFamily.InterNetwork)) {
                rx.Client.ReceiveTimeout=1000;
                Protocol.Send(tx,r.Port,-22.5,11.25,Tuning.F16,304.8f);
                var b=rx.Receive(ref ep);Validate(b);
                Require(BitConverter.ToSingle(b,176)==11.25 && BitConverter.ToSingle(b,180)==-22.5 && BitConverter.ToSingle(b,160)==304.8f,"axes and TAS");
                File.WriteAllBytes("packet.bin",b);
            }
            var read=new BmsReader(r.Mapping);
            view.Write(36,.2f);view.Write(40,-.4f);view.Write(44,.8f);
            view.Write(52,350f);view.Write(56,1000f);view.Write(60,4.5f);
            Require(!read.Read().Flying,"menu flag");view.Write(232,0x80000000u);
            var a=read.Read();Require(a.Flying && a.Pitch==.2f && a.Roll==-.4f && a.Yaw==.8f && a.TrueFps==1000f && a.NormalG==4.5f,"shared memory");
            view.Write(60,1f);
            view.Write(36,0f);view.Write(40,0f);view.Write(44,0f);
            Pass("Private BMS mapping with Flying flag and v102 packet through exclusive loopback receiver.");
            var th=new Thread(r.Run){IsBackground=true};
            try {
                r.Toggle();r.Start();th.Start();Thread.Sleep(300);
                lock(r) {Require(rx.Available==0 && r.Gate.Mode==Mode.Preview,"demo transmitted");r.Toggle();}
                Thread.Sleep(260);Require(rx.Available==0,"preview transmitted");
                lock(r){r.Start();Require(!r.SetTune(new Tuning(Tuning.F16.P,Tuning.F16.R)),"lock tune");}
                int count=0,fast=0,slow=0;double start=r.Now,peak=0;bool armed=false;double last=-1,zero=0;
                while(r.Now-start<5.4) {
                    double t=r.Now-start;
                    if(t<3.6) {
                        view.Write(0,(float)(500*t));
                        view.Write(56,t<2.9?1000f:500f);
                        view.Write(40,(float)(Math.IEEERemainder(-180*Math.Max(0,t-2.4),360)*Attitude.D));
                    }
                    lock(r) {
                        if(r.Gate.Mode==Mode.Active)armed=true;
                        if(t>4.6)r.Gate.End();
                    }
                    while(rx.Available>0) {
                        var b=rx.Receive(ref ep);Validate(b); count++;
                        double v=BitConverter.ToSingle(b,180);last=v;
                        Require(v<=0 && BitConverter.ToSingle(b,176)==0,"roll wrap reversal on wire");
                        float speed=BitConverter.ToSingle(b,160);
                        if(t<1.98)Require(v==0 && speed==0,"neutral");
                        if(speed==304.8f)fast++;
                        else if(speed==152.4f)slow++;
                        else Require(speed==0,"unexpected speed");
                        if(t>4.1)Require(speed==0,"stale speed after freeze");
                        if(t>4.3 && v==0 && speed==0)zero++;
                        peak=Math.Max(peak,-v);
                    }
                    Thread.Sleep(9);
                }
                lock(r)Require(armed && peak>17 && fast>=10 && slow>=10 && zero>=8 && last==0 && count>125 && r.Gate.Mode==Mode.Preview,"worker output");
                Pass(String.Format("Private wire TAS at 304.8 and 152.4 m/s in {0} and {1} packets, then zero on freeze.",fast,slow));
                Pass(String.Format("Worker demo/preview silent. {0} private UDP packets. Left roll through inverted, freeze, neutral tail, stop.",count));
            } finally {r.Quit=true;th.Join(1000);}
        }
    }
    static void Extended(){
        var k=Tuning.Strong;var c=k.Aux;
        bool auto;
        File.WriteAllText("legacy.ini","BMSRateBridge-v4\n30,200,20,55\n18,60,20,35\n50,10,40,100,150,150,0\n10\nAUTO");
        Require(Tuning.Load("legacy.ini",out auto).FlipR&&!auto,"legacy startup");
        k.Save("strong.ini");Require(Tuning.Load("strong.ini",out auto).ToString()==k.ToString()&&!auto,"strong roundtrip");
        var raw=new Channels(1,2,1,0,0,0,0,0,0,0,0);
        foreach(int sign in new int[]{-1,1}){
            var f=new Filter();f.Set(k);var g=new Gate();g.StartAuto(0);
            for(int i=0;i<320;i++){
                double t=.01*i;
                var a=A(0,0,sign*(160+20*t),t);
                f.Update(a,t);g.Step(f,t,false,false);
                if(i>60)Require(f.Extra.Packet.Yaw*sign>7.8 && f.Extra.Packet.Rear==0 && f.Roll==0 && f.Pitch==0,"yaw wrap");
            }
            Require(g.Mode==Mode.Neutral && g.Output.Zero,"auto yaw inhibit");
        }
        var x=new Effects();var v=A(0,0,0,0);
        x.Begin(v);
        for(int i=1;i<=200;i++){
            var a=A(0,0,0,i*.01);a.NormalG=5;
            a.Sensors.North=(float)(i*.32174);a.Sensors.East=(float)(-i*.64348);
            x.Update(a,v,.01,0,i*.01,c,true);v=a;
            if(i==10)Require(x.Packet.Heave>1,"onset G");
        }
        Require(Math.Abs(x.Packet.Sway+1.3)<.001 && Math.Abs(x.Packet.Surge-.45)<.001 && Math.Abs(x.Packet.Heave)<.01,"body G");
        x.Update(v,v,.01,0,2.01,raw,true);Require(x.Packet.Heave==5,"raw G");
        var w=v;w.Sensors.North=float.NaN;w.Sensors.Rpm=float.PositiveInfinity;
        x.Update(w,v,.01,double.NaN,2.02,c,true);Require(x.Packet.Valid && x.Packet.Rpm==0,"invalid auxiliary data");
        bool reject=false;
        try{Protocol.Packet(0,0,k,0,new Extra{Rear=float.NaN});}catch(ArgumentOutOfRangeException){reject=true;}
        Require(reject,"invalid wire");
        string key="BMS_TEST_"+Guid.NewGuid().ToString("N");
        using(var ma=MemoryMappedFile.CreateNew(key,1024))
        using(var mb=MemoryMappedFile.CreateNew(key+"-Vibe",52))
        using(var mc=MemoryMappedFile.CreateNew(key+"-FD2",1032))
        using(var a=ma.CreateViewAccessor())
        using(var b=mb.CreateViewAccessor())
        using(var d=mc.CreateViewAccessor()){
            a.Write(232,0x80000000u);a.Write(60,1f);a.Write(84,91f);
            a.Write(140,.1f);a.Write(144,.2f);a.Write(148,.3f);
            b.Write(15,(byte)1);b.Write(0,(byte)255);b.Write(48,200u);
            d.Write(76,24);d.Write(1028,.0f);
            var reader=new BmsReader(key);
            var first=reader.Read();var s=first.Sensors;
            Require(s.FD2&&s.Vibe&&s.Nose==.1f&&s.Left==.2f&&s.Right==.3f&&!s.Ground,"extension offsets");
            x.Begin(first);x.Update(first,first,.01,0,0,c,true);
            Require(x.LastEvent==""&&x.Packet.Rpm==9100,"no historical hit");
            double time=0;
            Action<string> check=delegate(string ev){
                var cur=reader.Read();x.Update(cur,first,.01,0,time+=.40,c,true);
                Require(x.LastEvent==ev,ev+" detection");
                bool impact=(ev=="Touchdown" || ev=="Collision" || ev=="Damage");
                Require((x.EventLevel>0)==impact && (x.Tap>0)==impact,ev+" first frame");
                Require(x.EventLevel<=.39 && x.Tap<=.54,ev+" onset strength");
                x.Update(cur,cur,.04,0,time+.04,c,true);
                Require(x.EventLevel>0 && x.Tap>0 && x.Packet.Heave>0,ev+" response");
                first=cur;
            };
            b.Write(0,(byte)0);check("Missile / rocket");
            b.Write(1,(byte)1);check("Missile / rocket");
            b.Write(2,(byte)1);check("Bomb release");
            b.Write(3,(byte)1);check("Countermeasures");
            b.Write(4,(byte)1);check("Countermeasures");
            b.Write(5,(byte)1);check("Gun");
            b.Write(12,(byte)1);check("Gun");b.Write(12,(byte)0);
            b.Write(8,1);check("Collision");b.Write(48,5500u);check("Damage");
            a.Write(92,1f);check("Gear lock");a.Write(128,0x04000000u);check("Touchdown");
            d.Write(1028,.8f);check("Runway");
            x.Update(first,first,.02,0,time+2,c,true);Require(x.LastEvent==""&&x.Packet.Heave==0&&x.Tap==0,"pulse decay");
            foreach(int offset in new int[]{13,14,16,17,20}){
                b.Write(offset,(byte)1);Require(!reader.Read().Valid,"inhibit "+offset);b.Write(offset,(byte)0);
            }
            d.Write(76,9);b.Write(15,(byte)0);var missing=reader.Read();
            Require(missing.Valid&&!missing.Sensors.Vibe&&!missing.Sensors.FD2,"missing optional feeds");
        }
        Pass("H3 quick, yaw wraps and inhibit, sway, surge, washed and raw G, private IVibe + FD2, gear, touchdown, runway, stores, gun, collision, damage, pause and exit.");
    }
    static void EventResponse(){
        var k=Tuning.Strong;
        foreach(int hz in new int[]{20,30,60,90,144}){
            var f=new Filter();f.Set(k);var gate=new Gate();gate.StartAuto(0);
            double peakH=0,peakP=0;
            for(int i=0;i<6*hz;i++){
                double t=i/(double)hz;
                var a=A(0,0,0,t);
                a.Sensors.Vibe=true;a.Sensors.Hit=t<1.85?0u:t<4?100u:250u;
                double r=f.Roll,p=f.Pitch;
                f.Update(a,t);Limit(f,r,p,1.0/hz);gate.Step(f,t,false,false);
                if(t<3.1)Require(gate.Mode!=Mode.Active,"event during startup");
                if(t<4)Require(gate.Output.Zero && gate.Pitch==0,"queued impact");
                if(i==4*hz)Require(gate.Pitch>.01 && gate.Output.Heave>.01,"first decision");
                if(t>=4&&t<4.4){
                    var packet=Protocol.Packet(gate.Roll,gate.Pitch,k,gate.SpeedMps,gate.Output);
                    peakH=Math.Max(peakH,Math.Abs(BitConverter.ToSingle(packet,196)));
                    peakP=Math.Max(peakP,Math.Abs(BitConverter.ToSingle(packet,176)));
                }
                if(t>=4.5)Require(gate.Output.Zero&&gate.Pitch==0,"impact not released");
            }
            Require(peakH>.08 && peakP>.07,"impact failed to reach packet");
        }
        var x=new Filter();x.Set(k);var g=new Gate();g.StartAuto(0);
        for(int i=0;i<=600;i++){
            double t=i*.01;var a=A(0,0,Math.Max(0,t-3)*20,t);a.Sensors.Rpm=100;
            a.NormalG=i>=300?5:1;a.TrueFps=900;
            if(i==410)g.Hold();
            x.Update(a,t);g.Step(x,t,false,false);
            if(i==408)Require(g.Pitch>8.7&&g.Output.Rear==0&&g.Output.Rpm==10000,"combined strong");
            if(i>=460)Require(!g.Automatic&&g.SpeedMps==0&&g.Pitch==0&&g.Output.Zero,"latched hold with extras");
        }
        Pass("No stale impact on arm. New hit reaches both pitch and heave then decays at 20 to 144 Hz. Manual hold with strong pitch, yaw and RPM.");
    }

    static void ExtraWire(){
        var r=new Runner();r.SetTune(Tuning.Strong);
        using(var rx=new UdpClient(AddressFamily.InterNetwork))
        using(var mem=MemoryMappedFile.CreateNew(r.Mapping,1024))
        using(var view=mem.CreateViewAccessor()){
            rx.ExclusiveAddressUse=true;
            rx.Client.Bind(new IPEndPoint(IPAddress.Loopback,0));
            r.Port=((IPEndPoint)rx.Client.LocalEndPoint).Port;
            Require(r.Port>=49152,"local test port outside private range");
            var ep=new IPEndPoint(IPAddress.Loopback,0);
            var th=new Thread(r.Run){IsBackground=true};
            view.Write(232,0x80000000u);view.Write(84,85f);view.Write(56,1000f);view.Write(60,1f);
            r.Start();th.Start();
            try{
                double start=r.Now;int active=0,zeros=0;
                while(r.Now-start<5.3){
                    double t=r.Now-start;
                    if(t<4.2){
                        double z=Math.Max(0,t-3.1);
                        lock(r){
                            view.Write(0,(float)(500*t));view.Write(44,(float)(z*15*Attitude.D));
                            view.Write(12,(float)(500+32*z));view.Write(16,(float)(24*z));
                            view.Write(60,z>.52?3f:1f);
                        }
                    }
                    while(rx.Available>0){
                        var b=rx.Receive(ref ep);
                        Func<int,float> get=i=>BitConverter.ToSingle(b,i);
                        if(t>3.7&&t<4.15&&get(176)>1&&get(184)>4&&get(188)==0&&get(192)>.05&&get(196)>.1&&get(200)>.15){
                            Require(get(164)==8500 && get(168)==10300 && get(160)==304.8f && b.Length==236,"extended wire");
                            active++;File.WriteAllBytes("flight5.bin",b);
                        }
                        if(t>4.85||t<1.9){
                            for(int i=160;i<=200;i+=4)if(i!=168)Require(get(i)==0,"neutral channel "+i);
                            if(t>4.85)zeros++;
                        }
                    }
                    Thread.Sleep(9);
                }
                Require(active>=6 && zeros>5,"extra wire "+active+" / "+zeros);
                Pass("Private UDP combining TAS, RPM, pitch, yaw, muted rear, sway, surge, heave, then "+zeros+" neutral packets on freeze.");
            }finally{r.Quit=true;th.Join(1000);}
        }
    }

    static void LaunchHidden(Window form) {
        form.Opacity=0;form.ShowInTaskbar=false;
        form.StartPosition=FormStartPosition.Manual;form.Location=new Point(-30000,-30000);
        form.Show();Application.DoEvents();form.RefreshUI();
    }
    static void SavedAuto(){
        const string file="BmsRateBridge-v5.4.ini";
        Tuning.F16.Save(file,true);
        using(var skip=new Window(true)){
            LaunchHidden(skip);Require(skip.remember.Checked && skip.r.Gate.Mode==Mode.Preview,"preview override");
            skip.Close();
        }
        using(var rx=new UdpClient(AddressFamily.InterNetwork))
        using(var form=new Window())
        using(var mem=MemoryMappedFile.CreateNew(form.r.Mapping,1024))
        using(var view=mem.CreateViewAccessor()){
            rx.ExclusiveAddressUse=true;
            rx.Client.Bind(new IPEndPoint(IPAddress.Loopback,0));
            form.r.Port=((IPEndPoint)rx.Client.LocalEndPoint).Port;
            Require(form.r.Port>=49152,"local test port outside private range");
            var ep=new IPEndPoint(IPAddress.Loopback,0);
            LaunchHidden(form);
            Require(form.remember.Checked && form.r.Gate.Automatic,"saved launch");
            int steady=0,pull=0,held=0,resumed=0,paused=0,zero=0;
            double start=form.r.Now,autoStarted=form.r.Gate.StartedAt;
            Console.WriteLine("UI ready "+(start-autoStarted).ToString("F3")+" s after gate start");
            bool hold=false,picture=false;
            while(form.r.Now-start<8.2){
                double t=form.r.Now-start;
                if(t>.3 && (t<3.6 || t>4.25)){
                    view.Write(0,(float)(500*t));view.Write(56,800f);
                    view.Write(60,t>2.65 && t<3.6?5f:1f);
                    view.Write(232,0x80000000u);
                }
                if(t>6.95 && !hold){form.HoldOutput();hold=true;}
                Application.DoEvents();
                if(t>3.32 && !picture){
                    form.RefreshUI();
                    using(var bmp=new Bitmap(form.Width,form.Height)){
                        form.DrawToBitmap(bmp,new Rectangle(Point.Empty,form.Size));bmp.Save("active.png");
                    }
                    picture=true;
                }
                while(rx.Available>0){
                    var b=rx.Receive(ref ep);Validate(b);
                    float speed=BitConverter.ToSingle(b,160),p=BitConverter.ToSingle(b,176),r=BitConverter.ToSingle(b,180);
                    Require(r==0 && p>=0 && p<=2.801,"unexpected synthetic cue");
                    if(form.r.Now-autoStarted<2){Require(speed==0 && p==0,"early movement "+t+" "+autoStarted+" "+form.r.Now);zero++;}
                    if(t>2.1 && t<2.6 && speed>0 && p==0)steady++;
                    if(t>3.1 && t<3.6 && p>2.6 && speed>0){pull++;File.WriteAllBytes("g-pull.bin",b);}
                    if(t>=3.95 && t<5.5){Require(speed==0 && p==0,"movement during freeze");paused++;}
                    if(t>6.4 && t<6.9 && speed>0)resumed++;
                    if(t>7.15){Require(speed==0 && p==0,"manual hold");held++;}
                }
                Thread.Sleep(9);
            }
            Require(zero>30 && steady>4 && pull>4 && paused>15 && resumed>5 && held>10,"automatic run or hold failed");
            form.remember.Checked=false;
            bool enabled;Tuning.Load(file,out enabled);Require(!enabled,"disable auto");
            view.Write(232,0u);Thread.Sleep(120);
            form.Close();for(int i=0;i<100 && !form.IsDisposed;i++){Application.DoEvents();Thread.Sleep(15);}
            Require(form.IsDisposed,"neutral tail and close");
        }
        File.WriteAllText(file,"broken");
        using(var bad=new Window()){
            LaunchHidden(bad);Require(bad.r.Gate.Mode==Mode.Preview&&!bad.remember.Checked,"corrupt file starts preview");bad.Close();
        }
        Pass("Saved automatic launch, 5 G wire cue, pause, automatic return, manual hold, disable, exit, override and corrupt preferences.");
    }
    [STAThread] static void Main(string[] args) {
        Thread.CurrentThread.CurrentCulture=CultureInfo.InvariantCulture;
        try {
            if(!new DirectoryInfo(Environment.CurrentDirectory).Name.StartsWith("BmsBridgeTest_") ||
               !String.Equals(Path.GetFullPath(".").TrimEnd('\\'), AppDomain.CurrentDomain.BaseDirectory.TrimEnd('\\'),StringComparison.OrdinalIgnoreCase) ||
               File.Exists("BmsRateBridge-v5.ini") || File.Exists("BmsRateBridge-v5.1.ini") || File.Exists("BmsRateBridge-v5.2.ini") || File.Exists("BmsRateBridge-v5.3.ini") || File.Exists("BmsRateBridge-v5.4.ini"))
                throw new InvalidOperationException("Run Test.ps1 in a fresh test directory.");
            StrengthChecks();HandlingChecks();AdaptiveChecks();
            Extended();EventResponse();ExtraWire();Airspeed();Response();Motion();Blend();Automatic();if(args.Length>0)Replay(args[0]);Wire();
            Application.EnableVisualStyles();
            const string earlier="BMSRateBridge-v5\n30,100,0,80\n18,20,0,80\n42,3,55,220,150,60,50\n00\n1,1,1,0,65,80,70,60,65,45,55\nAUTO";
            File.WriteAllText("BmsRateBridge-v5.ini",earlier);
            File.WriteAllText("BmsRateBridge-v5.1.ini",earlier);
            File.WriteAllText("BmsRateBridge-v5.3.ini",Reference53);
            File.WriteAllText("BmsRateBridge-v5.2.ini",Reference52);using(var legacy=new Window()){
                LaunchHidden(legacy);
                Require(legacy.r.Gate.Mode==Mode.Preview&&!legacy.remember.Checked&&legacy.r.Filter.Tune.ToString()==Tuning.H3Flight.ToString(),"legacy config unexpectedly armed");
                legacy.Close();
            }
            Pass("V5, V5.1, V5.2 and V5.3 files left alone. New version in preview.");
            using(var form=new Window())
            using(var bmp=new Bitmap(form.Width,form.Height)){
                LaunchHidden(form);
                form.DrawToBitmap(bmp,new Rectangle(Point.Empty,form.Size));bmp.Save("preview.png");
                foreach(Control c in form.Controls) if(c.Text=="Run offline demo")((Button)c).PerformClick();
                // Allow the 700 ms return and final taper to settle at 60 degrees.
                Thread.Sleep(5050);form.RefreshUI();
                Require(form.r.DemoOn&&form.r.Gate.Mode==Mode.Preview&&form.r.Filter.Roll>3.1&&form.r.Filter.Roll<4.2,"demo bank hold");
                form.DrawToBitmap(bmp,new Rectangle(Point.Empty,form.Size));bmp.Save("demo.png");
                Require(form.r.Filter.Tune.ToString()==Tuning.H3Flight.ToString()&&!form.remember.Checked,"preview first launch");
                foreach(Control c in form.Controls) if(c.Text=="End demo")((Button)c).PerformClick();
                CheckStrengthUI(form,bmp);CheckPitchUI(form,bmp);CheckHandlingUI(form);
                foreach(Control c in form.Controls) if(c.Text=="Effects" && c is Button)((Button)c).PerformClick();
                form.RefreshUI();form.DrawToBitmap(bmp,new Rectangle(Point.Empty,form.Size));bmp.Save("effects.png");
                form.fx[3].Value=34;Require(form.r.Filter.Tune.Aux.Rear==34,"effect control");
                form.fx[3].Value=0;
                foreach(Control c in form.Controls) if(c.Text=="Response" && c is Button)((Button)c).PerformClick();
                int[] custom={22,220,75,60,13,38,120,-40};
                for(int i=0;i<8;i++)form.edits[i].Value=custom[i];
                form.RefreshUI();
                int[] mix={55,15,30,125,85,110,-20};
                for(int i=0;i<7;i++)form.mix[i].Value=mix[i];
                form.RefreshUI();
                Require(form.r.Filter.Tune.ToString()=="BMSRateBridge-v5.4\n22,220,75,60\n13,38,120,-40\n55,15,30,125,85,110,-20\n00\n1,1,1,0,65,80,70,60,65,45,55\n3,675,60,19,70,1100,10\n1,70,45,2,165,16,10,105\n0,18,15,5,40,28,100,0","controls");
                form.DrawToBitmap(bmp,new Rectangle(Point.Empty,form.Size));bmp.Save("custom.png");
                foreach(Control c in form.Controls) if(c.Text=="Save tuning")((Button)c).PerformClick();
                Require(Tuning.Load("BmsRateBridge-v5.4.ini").ToString()==form.r.Filter.Tune.ToString(),"saved from UI");
                foreach(Control c in form.Controls) if(c.Text=="V3 rate only")((Button)c).PerformClick();
                Require(form.r.Filter.Tune.Mix.Load==0 && form.r.Filter.Tune.Mix.Angle==0 && form.r.Filter.Tune.R.Cap==22,"rate only preset");
                foreach(Control c in form.Controls) if(c.Text=="H3 flight")((Button)c).PerformClick();
                Require(form.r.Filter.Tune.ToString()==Tuning.H3Flight.ToString(),"reset");
                form.Close();
            }
            using(var again=new Window()){
                Require(again.edits[0].Value==22 && again.edits[7].Value==-40 && again.mix[4].Value==85 && again.air[1].Value==675,"relaunch");
                lock(again.r){again.r.Start();again.RefreshUI();Require(!again.edits[7].Enabled&&!again.fx[7].Enabled&&!again.air[1].Enabled&&!again.adaptive.Enabled&&!again.plan[4].Enabled&&!again.plan[7].Enabled&&!again.matching.Enabled&&!again.strength[2].Enabled&&!again.share.Enabled,"control lock");}
            }
            Pass("Offline dashboard, adaptive controls, presets, save, relaunch and output lock.");
            SavedAuto();
            Require(File.ReadAllText("BmsRateBridge-v5.3.ini")==Reference53&&File.ReadAllText("BmsRateBridge-v5.2.ini")==Reference52&&File.ReadAllText("BmsRateBridge-v5.1.ini")==earlier&&File.ReadAllText("BmsRateBridge-v5.ini")==earlier,"overwrote a previous version");
        }catch(Exception e){Console.Error.WriteLine(e);Environment.ExitCode=1;}
    }
}

