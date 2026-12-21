#if OFFLINE
using System;
using System.IO;
using System.Drawing;
using System.Threading;
using System.Windows.Forms;
using FalconRates;

partial class Check {
    const string Reference53="BMSRateBridge-v5.3\n30,100,0,80\n18,20,0,80\n42,0,55,220,150,60,50\n00\n1,1,1,0,65,80,70,60,65,45,55\n4,700,45,18,80,1500,20\n1,70,45,2,165,16,10,105\nAUTO";
    static double Estimate(Tuning t,double p,double s){
        return t.Strength.PitchTerm(p,t.Plan.Scale)+t.Strength.SurgeTerm(s);
    }
    static void CheckClose(double x,double want,double eps,string why){
        Require(Math.Abs(x-want)<=eps,why+" actual "+x+" expected "+want);
    }
    static Tuning Matched(int pitch=18,int push=15,int brake=5,int target=100,int pull10=40,int push100=28,bool share=false){
        return Tuning.H3(new MotionMix(1,pitch,push,brake,pull10,push100,target,share?1:0));
    }
    static Filter Flat(Tuning t,int hz,double nose,double path,double accel,double g,double bank=0){
        var f=Pilot(t);
        for(int i=0;i<=hz*10;i++){
            double sec=i/(double)hz;
            var a=Scenario(sec,nose,path,750+32.174*accel*sec,g,bank);
            double r=f.Roll,p=f.Pitch;
            f.Update(a,sec);
            Limit(f,r,p,1.0/hz);
            if(!f.Ready)continue;
            double s=f.Extra.Packet.Surge;
            Require(f.Extra.Packet.Valid&&Math.Abs(s)<=1.00001,"surge limit");
            Require(Math.Abs(t.Strength.PitchTerm(f.Pitch,t.Plan.Scale))+Math.Abs(t.Strength.SurgeTerm(s))<=t.Strength.Ceiling+.00001,"weighted budget");
        }
        Require(f.Ready&&f.Flight.AirMix==1,"steady matched state");
        return f;
    }
    static void StrengthChecks(){
        var t=Tuning.H3Flight;var m=t.Strength;
        Require(m.Enabled&&!m.Share&&m.ToString()=="1,18,15,5,40,28,100,0"&&t.Plan.Scale==16,"saved SRS defaults");
        CheckClose(Estimate(t,11.2,.13),.7275,1e-8,"known example");
        CheckClose(Estimate(t,11.2,-.13),.5975,1e-8,"signed braking");
        File.WriteAllText("legacy53.ini",Reference53);bool auto;
        var legacy=Tuning.Load("legacy53.ini",out auto);
        Require(!auto && !legacy.Strength.Enabled && legacy.ToString()==Tuning.H3Previous.ToString(),"no inherited auto");
        var custom=Matched(14,11,8,55,43,32,true);
        custom.Save("matched.ini");var read=Tuning.Load("matched.ini",out auto);
        Require(read.ToString()==custom.ToString()&&!auto,"preference round trip");
        for(int j=0;j<MotionMix.Min.Length;j++)foreach(int bad in new[]{MotionMix.Min[j]-1,MotionMix.Max[j]+1}){
            int[] n=Array.ConvertAll(m.ToString().Split(','),int.Parse);n[j]=bad;
            bool failed=false;try{new MotionMix(n);}catch(ArgumentOutOfRangeException){failed=true;}
            Require(failed,"effect range "+j);
        }
        foreach(string value in new[]{"","1,18,15,5,40,28,100","1,18,15,5,40,28,100,1,0","1,18,15,x,40,28,100,1","1,18,21,5,40,28,100,1"}){
            File.WriteAllText("broken.ini",t.ToString().Replace(m.ToString(),value)+"\nAUTO");
            bool failed=false;auto=true;
            try{Tuning.Load("broken.ini",out auto);}catch(FormatException){failed=true;}catch(ArgumentOutOfRangeException){failed=true;}
            Require(failed&&!auto,"corrupt file armed");
        }
        foreach(int hz in new[]{20,30,60,90,100,144}){
            foreach(bool sharing in new[]{false,true}){
                var k=Matched(share:sharing);
                var idle=Flat(k,hz,9,0,0,Math.Cos(9*Attitude.D));
                Require(idle.Pitch==0&&idle.Extra.Packet.Surge==0,"AoA produced false motion");
                var hold=Flat(k,hz,45,40,0,Math.Sqrt(.5));
                CheckClose(hold.Pitch,11.2/.9,.0002,"strength matched climb");
                Require(hold.Extra.Packet.Surge==0&&hold.Adaptive.PitchAssist==0,"false thrust in climb");
                var pull=Flat(k,hz,0,0,0,4);
                CheckClose(pull.Pitch,16,.0001,"full pull");
                CheckClose(pull.Extra.Packet.Surge,sharing?.10/.75:0,.0001,"pull borrowing");
                CheckClose(pull.Adaptive.SurgeAssist,pull.Extra.Packet.Surge,.0001,"pull indicator");
                var fast=Flat(k,hz,0,0,.32,1);
                CheckClose(fast.Extra.Packet.Surge,1,.0001,"flat surge");
                CheckClose(fast.Pitch,sharing?4/.9:0,.0001,"accel borrowing");
                CheckClose(fast.Adaptive.PitchAssist,fast.Pitch,.0001,"accel indicator");
                var both=Flat(k,hz,45,40,.32,Math.Sqrt(.5));
                CheckClose(both.Extra.Packet.Surge,.4,.0001,"remaining 30 percent");
                CheckClose(Estimate(k,both.Pitch,both.Extra.Packet.Surge),1,.0001,"combined peak");
                var brake=Flat(k,hz,0,0,-.30,1);
                Require(brake.Pitch==0&&brake.Adaptive.PitchAssist==0&&brake.Adaptive.SurgeAssist==0,"braking crossfeed");
                CheckClose(brake.Extra.Packet.Surge,-.24,.001,"braking strength");
                var dive=Flat(k,hz,-25,-25,.32,Math.Cos(25*Attitude.D));
                Require(dive.Pitch<0&&dive.Extra.Packet.Surge==0,"free fall counted as thrust");
                var inv=Flat(k,hz,40,35,.30,1,180);
                Require(inv.Pitch==0&&inv.Extra.Packet.Surge==0,"inverted hold or crossfeed");
                var blank=Flat(k,hz,45,40,.30,0);
                Require(blank.Pitch<0&&blank.Extra.Packet.Surge==0&&blank.AnglePart==0,"unloaded false hold");
            }
        }
        var weak=Flat(Matched(12,10,5),100,45,40,0,.7071);
        CheckClose(weak.Pitch,16,.0002,"limited by weaker pitch");
        var strong=Flat(Matched(20,20,10),100,45,40,.35,.7071);
        CheckClose(strong.Pitch,11.2,.0002,"20 pitch");
        CheckClose(strong.Extra.Packet.Surge,.30,.0002,"20 surge");
        CheckClose(Flat(Matched(brake:10),100,0,0,-.30,1).Extra.Packet.Surge,-.12,.001,"brake adjustment");
        CheckClose(Flat(Matched(brake:0),100,0,0,-.30,1).Extra.Packet.Surge,0,1e-9,"brake disabled");
        CheckClose(Flat(Matched(0,15,5,share:true),100,0,0,0,6).Pitch,0,1e-9,"pitch disabled");
        var disabled=Flat(Matched(push:0,share:true),100,0,0,.4,1);
        Require(disabled.Extra.Packet.Surge==0&&disabled.Pitch==0,"disabled surge borrowed");
        var low=Flat(Matched(target:25,share:true),100,45,40,.4,.7071);
        CheckClose(Estimate(low.Tune,low.Pitch,low.Extra.Packet.Surge),.25,.0001,"25% ceiling");
        var alternate=Flat(Matched(pull10:60),100,0,0,0,4);
        Require(alternate.Pitch>6 && alternate.Pitch<15.9,"full pull setting");
        Require(Flat(Matched(push100:60),100,0,0,.25,1).Extra.Packet.Surge<.8,"push onset setting");
        var invert=new Tuning(t.R,t.P,t.Mix,false,true,t.Aux,t.Air,t.Plan,Matched(share:true).Strength);
        Require(!invert.Strength.CanShare(invert)&&Flat(invert,60,0,0,0,5).Extra.Packet.Surge==0,"pitch inversion shared");
        Pass("V5.4 defaults, separate gains, manual target, zero effects, no inherited Auto, rejected bad preferences, 20-144 Hz. Steady 45 deg = 12.444 cue, zero surge. Full mixed demand, clean and shared peaks.");
        StrengthSweep();
        PeakGate();
        HandoffStress();
    }
    static void StrengthSweep(){
        int cases=0;
        foreach(bool sharing in new[]{false,true})for(int p=0;p<=20;p++)for(int s=0;s<=20;s++)for(int b=0;b<=20;b++){
            var t=Matched(p,s,b,10+(p*13+s*7+b*3)%91,25+(p+b+s)%46,20+(s*3+b*5)%71,sharing);
            var m=t.Strength;
            foreach(double raw in new[]{-.55,0,.04,.3,.75,1.0})foreach(double load in new[]{-5.0,0,6.0,12.0}){
                var q=m.Demand(t,0,load,0,raw,load<=0?1:5,1);
                double pitch=q.Angle+q.Load+q.Rate+q.PitchExtra,extra;
                double surge=m.Allocate(q,pitch,t,out extra);
                double used=Math.Abs(m.PitchTerm(pitch,16))+Math.Abs(m.SurgeTerm(surge));
                Require(Math.Abs(surge)<=1.000001 && Math.Abs(pitch)<=16.000001 && used<=m.Ceiling+.000001,"sweep bounds");
                Require((p!=0||pitch==0)&&(s!=0||surge<=0)&&(b!=0||surge>=0),"muted channel leak");
                Require((sharing&&p>0&&s>0&&raw>=0)||(extra==0&&q.PitchExtra==0),"unrequested crossfeed");
                cases++;
            }
        }
        foreach(int value in new[]{20,28,50,90}){
            var t=Matched(push100:value);
            double last=0;
            for(int i=0;i<=10000;i++){
                double v=t.Strength.PushDemand(i/10000.0);Require(v>=last-1e-9&&v<=1.0000001,"response reversal");last=v;
            }
        }
        Pass(cases+" strength combinations and stimuli, all 0-20 values, separate signed limits and monotonic acceleration curves.");
    }
    static void PeakGate(){
        foreach(bool share in new[]{false,true}){
            var tune=Matched(share:share);var f=Pilot(tune);var gate=new Gate();gate.StartAuto(0);
            for(int i=0;i<=7000;i++){
                double t=i*.01;
                f.Update(Demo.Peaks(t),t);if(i%2!=0)continue;
                double r=gate.Roll,p=gate.Pitch,s=gate.Output.Surge;
                gate.Step(f,t,false,false);
                var data=Protocol.Packet(gate.Roll,gate.Pitch,tune,gate.SpeedMps,gate.Output);
                double v=BitConverter.ToSingle(data,176),z=BitConverter.ToSingle(data,200);
                Require(tune.Norm(gate.Roll-r,gate.Pitch-p)<=.048001&&Math.Abs(gate.Output.Surge-s)<=.14001,"peak packet slew");
                Require(Math.Abs(tune.Strength.PitchTerm(v,16))+Math.Abs(tune.Strength.SurgeTerm(z))<=1.00001,"peak packet budget");
                if(t<1.99)Require(v==0&&z==0&&gate.SpeedMps==0,"early demo output");
                if(t>=3)Require(gate.Mode==Mode.Active,"lost gated peak demo");
                if(i%3400==500)CheckClose(Estimate(tune,v,z),share?1:.9,.0001,"peak wire pull");
                if(i%3400==1200)CheckClose(Estimate(tune,v,z),share?1:.75,.0001,"peak wire acceleration");
                if(i%3400==2300)CheckClose(Estimate(tune,v,z),1,.0001,"peak wire combined");
                if(i%3400==3200)Require(v==0&&z<-.22,"peak wire brake");
            }
        }
        foreach(string stop in new[]{"paused","hold","late","exit","stale","invalid"}){
            var t=Matched(share:true);var f=Pilot(t);var gate=new Gate();gate.StartAuto(0);
            for(int i=0;i<800;i++){
                double sec=i*.01;var a=Demo.Peaks(Math.Min(sec,5));
                if(i==500)Require(gate.Pitch>15.9&&gate.Output.Surge>.12,"no shared pull before stop");
                if(i>=500){
                    if(stop=="late"&&i<520)continue;
                    if(stop=="paused")a.Sensors.Paused=true;
                    if(stop=="exit")a.Sensors.Ended=true;
                    if(stop=="invalid")a.NormalG=float.NaN;
                    if(stop=="hold"&&i==500)gate.Hold();
                }
                f.Update(a,sec);gate.Step(f,sec,false,false);
                if(sec>=5.9)Require(gate.Mode==Mode.Neutral&&gate.Output.Zero&&gate.Pitch==0&&gate.Roll==0&&gate.SpeedMps==0,"shared peak stuck "+stop);
            }
        }
        Pass("Two peak demo cycles per mode with gate, slew, packet decoding, clean brake and six neutral paths from a shared full pull.");
    }
    static void HandoffStress(){
      var core=Tuning.H3Flight;
      int all=0;
      foreach(int scale in new[]{16,8,1,60})
      foreach(int target in new[]{100,35,10})
      foreach(int surge in new[]{15,5,20})
      foreach(int pg in new[]{18,20})
      foreach(int share in new[]{0,1}){
        var mix=new MotionMix(1,pg,surge,5,40,28,target,share);
        var tune=new Tuning(core.R,core.P,core.Mix,false,false,core.Aux,core.Air,new Allocation(1,70,45,2,165,scale,10,105),mix);
        var f=new Filter();f.Set(tune);var gate=new Gate();gate.StartAuto(0);
        var random=new Random(54);
        double time=0,due=0,prior=0,speed=550,roll=0,pitch=0,r=0,p=0,s=0;
        for(int i=0;i<13000;i++){
          double dt=.006+random.NextDouble()*.024;time+=dt;
          double phase=Math.Max(0,time-4),z=phase%6;
          double accel=z<1.6?.46:z<2?.11:z<3?-.70:z<4.2?.54:-.39;
          if(time<4)accel=0;
          speed+=dt*accel*32.174;
          roll=60*Math.Sin(phase*.4)*Math.Sin(phase*1.6);
          pitch=11*Math.Sin(phase*1.4);
          var a=new Attitude(roll*Attitude.D,pitch*Attitude.D,0);
          a.X=(float)(time*580);a.TrueFps=(float)speed;a.Sensors.North=(float)speed;
          a.NormalG=time<4?1f:z<1?1f:z<1.7?5f:z<2.1?-1f:z<3?1.1f:z<4?1f:z<4.4?7f:1f;
          f.Update(a,time);
          if(time<due)continue;
          due=Math.Max(time+.012,due+.020);
          gate.Step(f,time,false,false);
          if(!gate.Output.Valid||tune.Norm(gate.Roll,gate.Pitch)>1.00001)throw new Exception("gate range");
          if(tune.Norm(gate.Roll-r,gate.Pitch-p)>2.40001*(time-prior)+1e-6||Math.Abs(gate.Output.Surge-s)>7.00001*(time-prior)+1e-6)throw new Exception("slew");
          r=gate.Roll;p=gate.Pitch;s=gate.Output.Surge;prior=time;
          double mag=Math.Abs(mix.PitchTerm(p,scale))+Math.Abs(mix.SurgeTerm(s));
          Require(mag<=mix.Ceiling+.00001,"packet during handoff exceeded the weighted budget");
          all++;
          if(time>4)Require(gate.Mode==Mode.Active,"stress dropped out of active flight");
        }
        }
        Pass(all+" gated packets under load reversals, different maximum telemetry settings, target levels, gains, sharing modes and irregular sample timing.");
    }
    static void CheckStrengthUI(Window form,Bitmap bmp){
        form.Page(4);form.RefreshUI();
        Require(form.matching.Checked&&!form.share.Checked&&form.strength[2].Visible,"initial SRS page");
        form.matching.Checked=false;form.RefreshUI();
        Require(!form.strength[2].Enabled&&!form.share.Enabled&&!form.r.Filter.Tune.Strength.Enabled,"comparison controls");
        form.matching.Checked=true;form.RefreshUI();
        decimal[] nums={0,14,11,7,3.8m,.31m,60};
        for(int i=1;i<=6;i++)form.strength[i].Value=nums[i];
        form.share.Checked=true;form.RefreshUI();
        Require(form.r.Filter.Tune.Strength.ToString()=="1,14,11,7,38,31,60,1","custom SRS controls");
        foreach(Control item in form.Controls)if(item.Text=="Save tuning")((Button)item).PerformClick();
        bool auto;var k=Tuning.Load("BmsRateBridge-v5.4.ini",out auto);
        Require(k.Strength.ToString()=="1,14,11,7,38,31,60,1"&&!auto,"saved SRS match");
        decimal[] standard={0,18,15,5,4,.28m,100};
        for(int i=1;i<=6;i++)form.strength[i].Value=standard[i];
        form.peakDemo.PerformClick();
        lock(form.r){form.r.Start();Require(form.r.PeakOn && form.r.DemoOn && form.r.Gate.Mode==Mode.Preview,"peak demo output");}
        foreach(int when in new[]{5,11,23}){
            while(form.r.DemoTime<when){Application.DoEvents();Thread.Sleep(10);}
            form.RefreshUI();
            lock(form.r){
                var f=form.r.Filter;
                Require(form.r.Gate.Mode==Mode.Preview&&f.Ready,"preview peak unexpectedly sending");
                CheckClose(Estimate(f.Tune,f.Pitch,f.Extra.Packet.Surge),1,.002,"peak demo UI "+when);
                if(when==5)Require(form.assistInfo.Text.StartsWith("Pull requests"),"pull assist label");
                if(when==11)Require(form.assistInfo.Text.StartsWith("Acceleration requests"),"acceleration assist label");
                if(when==23)Require(form.assistInfo.Text.StartsWith("Sharing enabled"),"no sharing necessary");
            }
            form.DrawToBitmap(bmp,new Rectangle(Point.Empty,form.Size));bmp.Save("peak-"+when+".png");
        }
        form.peakDemo.PerformClick();form.share.Checked=false;form.RefreshUI();
        Require(!form.r.DemoOn&&!form.r.PeakOn&&form.r.Gate.Mode==Mode.Preview&&form.r.Filter.Tune.ToString()==Tuning.H3Flight.ToString(),"leave peak demo");
        Pass("SRS page, decimal controls, persisted match, comparison mode and offline 100% pull, acceleration and climb. Sharing indicators verified.");
    }
}
#endif
