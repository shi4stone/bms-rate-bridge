#if OFFLINE
using System;
using System.IO;
using System.Drawing;
using System.Threading;
using System.Windows.Forms;
using FalconRates;

partial class Check {
    const string Reference52="BMSRateBridge-v5.2\n30,100,0,80\n18,20,0,80\n42,0,55,220,150,60,50\n00\n1,1,1,0,65,80,70,60,65,45,55\n4,550,45,18,80,1500,20\nAUTO";
    static Tuning Config(Allocation cfg,Channels ch=null){
        var t=Tuning.H3Previous;return new Tuning(t.R,t.P,t.Mix,false,false,ch??t.Aux,t.Air,cfg);
    }
    static Attitude Scenario(double t,double nose,double path,double speed,double load,double bank=0,double heading=0){
        var a=A(bank,nose,heading,t);
        a.TrueFps=(float)speed;a.NormalG=(float)load;
        a.Sensors.North=(float)(speed*Math.Cos(path*Attitude.D)*Math.Cos(a.Yaw));
        a.Sensors.East=(float)(speed*Math.Cos(path*Attitude.D)*Math.Sin(a.Yaw));
        a.Sensors.Down=(float)(-speed*Math.Sin(path*Attitude.D));
        return a;
    }
    static Filter Steady(int hz,double nose,double path,double accel,double g=1,double bank=0,double omega=0,Tuning tune=null){
        var f=Pilot(tune);
        for(int i=0;i<=hz*10;i++){
            double t=i/(double)hz;
            var a=Scenario(t,nose,path,750+32.174*accel*t,g,bank,omega*t);
            f.Update(a,t);
            Require(f.Extra.Packet.Valid&&f.Tune.Norm(f.Roll,f.Pitch)<=1.00001,"finite steady outputs");
            if(f.Ready)Require(Math.Abs(f.Adaptive.Push)<=1-Math.Min(1,Math.Abs(f.Pitch)/f.Tune.Plan.Limit(f.Tune.P))+.00001,"headroom");
        }
        return f;
    }
    static void AdaptiveChecks(){
        var k=Tuning.H3Previous;
        Require(k.Plan.Enabled&&k.Plan.Hold==70&&k.Air.ReturnMs==700&&k.Plan.Scale==16,"defaults");
        for(int j=0;j<Allocation.Max.Length;j++)foreach(int bad in new[]{Allocation.Min[j]-1,Allocation.Max[j]+1}){
            var n=Array.ConvertAll(k.Plan.ToString().Split(','),int.Parse);
            n[j]=bad;bool caught=false;
            try{new Allocation(n);}catch(ArgumentOutOfRangeException){caught=true;}
            Require(caught,"allocation bound "+j);
        }
        File.WriteAllText("legacy52.ini",Reference52);
        bool auto;
        var old=Tuning.Load("legacy52.ini",out auto);
        Require(!auto && !old.Plan.Enabled&&old.Plan.EaseMs==0,"legacy 52 import");
        var reference=Steady(100,45,45,0,1,0,0,old);
        Require(Math.Abs(reference.Extra.Packet.Surge-.651)<.002&&reference.Pitch==0,"legacy 45");
        foreach(int hz in new[]{20,30,60,90,100,144}){
            foreach(double nose in new[]{0,3,9,16,25})foreach(double path in new[]{-1.99,0,1.99}){
                var pass=Steady(hz,nose,path,0,Math.Cos(nose*Attitude.D));
                Require(Math.Abs(pass.AnglePart)<.00001&&Math.Abs(pass.Extra.Packet.Surge)<.00001&&Math.Abs(pass.Pitch)<.00001,"false level hold");
            }
            var idle=Steady(hz,45,45,0,Math.Sqrt(.5));
            var level=Steady(hz,9,0,.25);
            var both=Steady(hz,45,40,.25,Math.Sqrt(.5));
            Require(Math.Abs(idle.Pitch-11.2)<.0001&&Math.Abs(idle.GPart)<.00001&&idle.Extra.Packet.Surge==0,"steady climb");
            Require(level.AnglePart==0&&level.Extra.Packet.Surge>.4&&level.Extra.Packet.Surge<.5,"acceleration");
            Require(Math.Abs(both.Pitch-11.2)<.0001&&Math.Abs(both.Extra.Packet.Surge-.3*level.Extra.Packet.Surge)<.002,"hold and remaining push");
            Require(Math.Abs(Steady(hz,9,0,-.25).Extra.Packet.Surge+.2)<.001,"real deceleration");
            Require(Steady(hz,9,0,0,1,0,8).Extra.Packet.Surge==0,"constant speed turn");
            Require(Steady(hz,45,40,0,1,180).AnglePart==0,"inverted hold");
            Require(Steady(hz,45,40,.1,0).Pitch<0,"unloaded pitch");
            Require(Steady(hz,-6,30,-1.5,-1.36).Extra.Packet.Surge==0,"negative G and speed loss combined");
            Require(Math.Abs(Steady(hz,60,55,0,.5).Pitch-11.2)<.0001,"60 degree climb load projection");
            Require(Math.Abs(Steady(hz,70,65,0,Math.Cos(70*Attitude.D)).Pitch-11.2)<.0001,"70 degree climb load projection");
            var dive=Steady(hz,-23,-28,.24);
            Require(dive.Extra.Packet.Surge==0 && dive.Pitch<0 && dive.Pitch>=-1.601,"gravity dive");
            var pull=Steady(hz,-23,-28,-.35,4);
            Require(pull.Pitch>8&&pull.AnglePart==0&&pull.Extra.Packet.Surge==0,"recovery priority");
            var noFx=Steady(hz,9,0,.25,1,0,0,Config(k.Plan,Channels.Off));
            Require(noFx.Extra.Packet.Zero,"surge disabled");
        }
        Pass("V5.3 compatibility. Adaptive pitch from 20 to 144 Hz. Steady 45 deg climb +11.2 with zero surge. Level nose +9 deg stays neutral. Positive and negative speed changes, turn, dive, recovery, inverted and unloaded cases.");
        double prev=-1;
        for(int i=0;i<=60;i++){
            var f=Steady(60,i,Math.Max(0,i-5),0);
            Require(f.Pitch>=prev-.0001&&f.Pitch<=11.20001,"hold monotonic at "+i);
            prev=f.Pitch;
        }
        var c=Config(new Allocation(1,50,45,4,0,10,0,60));
        Require(Math.Abs(Steady(60,45,45,.3,1,0,0,c).Pitch-5)<.001&&Steady(60,45,45,.3,1,0,0,c).Extra.Packet.Surge==0,"custom angle and push off");
        Require(Steady(60,20,4,0,1,0,0,c).AnglePart==0&&Steady(60,-20,-25,0,1,0,0,c).AnglePart==0,"custom band and descent off");
        Pass("Monotone climb response through 60 degrees, custom scale, disabled push, descent and surge, 16 setting boundaries and legacy startup isolation.");

        foreach(int hz in new[]{20,60,144}){
            var f=Pilot();var gate=new Gate();gate.StartAuto(0);
            bool first=false,second=false;
            double firstCue=0,secondCue=0;
            for(int i=0;i<=60*hz;i++){
                double t=i/(double)hz;
                var a=Demo.Climb(t);
                f.Update(a,t);gate.Step(f,t,false,false);
                var b=Protocol.Packet(gate.Roll,gate.Pitch,k,gate.SpeedMps,gate.Output);
                double pitch=BitConverter.ToSingle(b,176),surge=BitConverter.ToSingle(b,200);
                if(t>=3)Require(gate.Mode==Mode.Active,"lost climb demo "+t);
                if(t>=4.5&&t<6)Require(surge>.36&&Math.Abs(pitch)<.001,"first push "+t);
                if(t>=6&&t<16.9)Require(pitch/16+surge>.35,"centre dip "+t+" "+pitch+" "+surge);
                if(t>=12.5&&t<=12.95){first=true;firstCue=pitch/16+surge;}
                if(t>37.5&&t<=37.95){second=true;secondCue=pitch/16+surge;}
                if((t>15&&t<17)||(t>32&&t<33)||(t>40&&t<42)){
                    Require(Math.Abs(pitch-11.2)<.04&&Math.Abs(surge)<.001,"hold after acceleration "+t+" "+pitch+" "+surge);
                    if(hz==60&&i==16*hz)File.WriteAllBytes("steady-climb.bin",b);
                }
                if(t>36&&t<38){
                    Require(Math.Abs(pitch-11.2)<.04&&surge>.11&&surge<.15,"push after climb");
                    if(hz==60&&i==37*hz)File.WriteAllBytes("climb-push.bin",b);
                }
            }
            Require(first&&second&&Math.Abs(firstCue-secondCue)<.01,"sequence convergence");
        }
        Pass("Both entry orders through the real filter, output gate and 236-byte encoder. No dip through centre. Same steady climb after releasing acceleration.");
        foreach(int hz in new[]{30,60,100,144}){
            double[] v=new double[2],jump=new double[2],peak=new double[2],half=new double[2];
            var pair=new[]{Pilot(old),Pilot()};
            for(int i=0;i<=hz*6;i++){
                double t=i/(double)hz;var a=Scenario(t,0,0,750,1,60*Math.Min(1,Math.Max(0,t-1)));
                for(int j=0;j<2;j++){
                    var f=pair[j];double before=f.Roll;
                    f.Update(a,t);
                    double speed=(f.Roll-before)*hz;
                    if(t>1.15 && t<1.85)jump[j]=Math.Max(jump[j],v[j]-speed);
                    if(half[j]==0&&f.Roll>=9)half[j]=t;
                    peak[j]=Math.Max(peak[j],f.Roll);
                    v[j]=speed;
                }
            }
            Require(peak[1]>17 && jump[1]<jump[0]*.5 && half[1]-half[0]<.045,"peak taper "+hz+" "+peak[1]+" "+jump[1]+" vs "+jump[0]+" onset "+(half[1]-half[0]));
        }
        Pass("Progressive roll deceleration at 30, 60, 100 and 144 Hz. Largest one-frame speed drop on the approach to a scripted peak less than half V5.2, time to 9 deg within 45 ms.");

        foreach(string stop in new[]{"pause","exit","stale","hold","invalid","late","jump"}){
            var f=Pilot();var g=new Gate();g.StartAuto(0);
            for(int i=0;i<=1900;i++){
                double t=i*.01;
                var a=Demo.Climb(Math.Min(t,15));
                if(i==1500)Require(g.Mode==Mode.Active&&g.Pitch>11,"no hold before stop");
                if(i>=1500){
                    if(stop=="pause")a.Sensors.Paused=true;
                    if(stop=="exit")a.Sensors.Ended=true;
                    if(stop=="hold"&&i==1500)g.Hold();
                    if(stop=="invalid")a.NormalG=float.NaN;
                    if(stop=="late" && i<1520)continue;
                    if(stop=="jump")a.Pitch=-1.5;
                }
                f.Update(a,t);g.Step(f,t,false,false);
                if(t>15.9)Require(g.Mode==Mode.Neutral && g.Output.Zero && g.SpeedMps==0 && g.Pitch==0 && g.Roll==0,"stuck climb after "+stop);
            }
        }
        var inhibited=Pilot();var closed=new Gate();closed.StartAuto(0);
        for(int i=0;i<600;i++){
            double t=i*.01;
            inhibited.Update(Scenario(t,45,40,700,.71),t);closed.Step(inhibited,t,false,false);
            Require(closed.Mode==Mode.Neutral&&closed.Pitch==0&&closed.Output.Zero,"auto-start during steep climb");
        }
        Pass("No automatic start in a 45 deg climb. Full neutral after stale frames, pause, flight exit, hold, invalid sample, late read or attitude jump.");
        TransitionChecks();
    }
    static void TransitionChecks(){
        var k=Tuning.H3Previous;
        var edit=Pilot();
        for(int i=0;i<1150;i++){
            if(i==100)edit.Set(Config(Allocation.Legacy));
            if(i==200)edit.Set(k);
            if(i==300||i==850)edit.Set(Config(new Allocation(1,70,45,2,170,16,10,110)));
            double path=i<400?0:Math.Min(40,(i-400)*.2);
            edit.Update(Scenario(.01*i,9+.90*path,path,500,1),.01*i);
            if(i>=200&&i<400)Require(edit.Extra.Packet.Surge==0,"legacy surge after switching");
            if(i>=840)Require(edit.Pitch>11.1&&edit.Extra.Packet.Surge==0,"preview edit dropped the climb");
        }
        var air=Pilot();
        double last=0;
        for(int i=0;i<3200;i++){
            double t=.01*i;
            var a=Scenario(t,0,0,32.174*.4*Math.Max(0,t-1),1);
            a.Sensors.Ground=t<22;a.Sensors.Gear=(float)Math.Min(1,Math.Max(0,26-t));a.Sensors.Rpm=97;
            air.Update(a,t);
            double outG=air.Extra.Packet.Surge;
            if(t<1)Require(outG==0,"throttle alone");
            if(t>25.85&&t<27.5)Require(outG>.37&&outG<.72&&Math.Abs(outG-last)<.012,"launch handoff "+t+" "+outG);
            last=outG;
        }
        foreach(double sign in new[]{-1.0,1.0}){
            var f=Pilot();
            for(int i=0;i<=1300;i++){
                double t=.01*i;
                var a=Scenario(t,32,28,720,1,sign*180*Math.Min(2,Math.Max(0,t-4)));
                if(i==500)Require(f.AnglePart<.001,"hidden inverted angle");
                if(i==900)a.Sensors.North=float.NaN;
                if(i==1000)a.Sensors.East=float.PositiveInfinity;
                if(i==1100)a.Sensors.Down=4500;
                double oldR=f.Roll,oldP=f.Pitch;
                f.Update(a,t);Limit(f,oldR,oldP,.01);
                Require(f.Extra.Packet.Valid&&Math.Abs(f.Extra.Packet.Surge)<.001,"spurious acceleration from orientation or velocity fault at "+t+" "+f.Extra.Packet.Surge);
                if(i>=415&&i<595)Require(sign*f.Roll>=0,"climbing inversion");
                if(i>1220)Require(f.AnglePart>9,"lost climb after inversion or bad velocity");
            }
        }
        // Alternating speed, load and pitch. Exercise both signs at the limits,
        // and vary poll cadence independently of the sensor sample interval.
        var random=new Random(530);var pilot=Pilot();
        double time=0;
        for(int i=0;i<40000;i++){
            time+=.0035+.015*random.NextDouble();
            var a=Scenario(time,42*Math.Sin(.62*time),35*Math.Sin(.62*time),660+55*Math.Sin(time),1+2.2*Math.Sin(1.7*time),87*Math.Sin(.9*time));
            pilot.Update(a,time);
            Require(pilot.Extra.Packet.Valid && k.Norm(pilot.Roll,pilot.Pitch)<1.00001,"jitter bounds");
            if(pilot.Flight.AirMix==1 && pilot.Ready)
                Require(Math.Abs(pilot.Extra.Packet.Surge)+Math.Min(1,Math.Abs(pilot.Pitch)/16)<1.00001,"shared signed cue budget");
            if(i%3==0){time+=.001;pilot.Update(a,time);}
        }
        var e=Pilot();
        for(int i=0;i<=800;i++){
            var a=Scenario(.01*i,45,40,750,Math.Sqrt(.5));
            a.Sensors.Vibe=true;a.Sensors.Hit=i<600?0u:2u;
            e.Update(a,.01*i);
            if(i==600)Require(e.Pitch>11.2&&e.Adaptive.Tap>0&&e.Extra.Packet.Heave>0,"impact during hold");
            if(i>700)Require(Math.Abs(e.Pitch-11.2)<.01&&e.Extra.Packet.Surge==0,"residual tap");
        }
        Pass("Preview retuning, gear retraction with power, both climbing inversions, corrupt velocities, 40,000 mixed samples with jitter, signed pitch budget, immediate hit during climb and recovery.");
    }
    static void CheckPitchUI(Window form,Bitmap bmp){
        form.Page(3);Require(form.adaptive.Checked&&form.plan[1].Visible&&!form.mix[1].Visible,"pitch controls");
        form.adaptive.Checked=false;form.RefreshUI();
        Require(!form.r.Filter.Tune.Plan.Enabled&&!form.plan[1].Visible&&form.mix[1].Visible&&!form.plan[4].Enabled,"legacy controls");
        form.adaptive.Checked=true;form.RefreshUI();
        int[] values={1,55,40,3,145,15,12,95};
        for(int i=1;i<values.Length;i++)form.plan[i].Value=values[i];
        Require(form.r.Filter.Tune.Plan.ToString()==String.Join(",",values),"new controls");
        foreach(Control item in form.Controls)if(item.Text=="Save tuning")((Button)item).PerformClick();
        Require(Tuning.Load("BmsRateBridge-v5.4.ini").Plan.ToString()==String.Join(",",values),"new control save");
        var cfg=Array.ConvertAll(Allocation.Flight.ToString().Split(','),int.Parse);
        for(int i=1;i<cfg.Length;i++)form.plan[i].Value=cfg[i];
        Button start=null;
        foreach(Control item in form.adaptive.Parent.Controls)if(item.Text=="Run pitch demo")start=(Button)item;
        Require(start!=null,"missing pitch demo");start.PerformClick();
        lock(form.r){form.r.Start();Require(form.r.PitchOn&&form.r.Gate.Mode==Mode.Preview,"demo attempted output");}
        for(int i=0;i<=3;i++){
            double phase=new[]{1.8,5.7,12.6,16.0}[i];
            while(form.r.DemoTime<phase){Application.DoEvents();Thread.Sleep(10);}
            form.RefreshUI();var f=form.r.Filter;
            Require(form.r.Gate.Mode==Mode.Preview&&f.Ready,"preview only");
            if(i==0)Require(Math.Abs(f.Pitch)<.01&&f.Extra.Packet.Surge==0,"demo level");
            if(i==1)Require(f.Extra.Packet.Surge>.35,"demo acceleration");
            if(i==3)Require(Math.Abs(f.Pitch-11.2/.9)<.02&&f.Extra.Packet.Surge==0,"demo plateau");
            form.DrawToBitmap(bmp,new Rectangle(Point.Empty,form.Size));bmp.Save("climb-"+i+".png");
        }
        start.PerformClick();
        Require(!form.r.DemoOn&&form.r.Gate.Mode==Mode.Preview,"end demo");
        form.Page(0);form.RefreshUI();form.DrawToBitmap(bmp,new Rectangle(Point.Empty,form.Size));bmp.Save("handling.png");
        Pass("New controls, per-version save and visible legacy fallback. Pitch demo confirmed UDP off during acceleration, handoff and steady climb.");
    }
}
#endif
