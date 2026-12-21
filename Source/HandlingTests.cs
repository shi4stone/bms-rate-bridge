using System;
using System.IO;
using System.Windows.Forms;
using FalconRates;

partial class Check {
    static Filter Pilot(Tuning tune=null){var f=new Filter();f.Set(tune??Tuning.H3Previous);return f;}
    static void CheckHandlingUI(Window form){
        form.Page(0);
        bool test1=false,test2=false;
        foreach(Control item in form.air[0].Parent.Controls){
            if(item.Text=="V5.2 handling"){((Button)item).PerformClick();test1=!form.adaptive.Checked&&form.r.Filter.Tune.Air.ToString()==Handling.Previous.ToString();}
            if(item.Text=="V5.3 handling"){((Button)item).PerformClick();test2=form.adaptive.Checked&&form.r.Filter.Tune.Air.ToString()==Handling.Flight.ToString();}
        }
        Require(test1&&test2,"handling buttons");
        int[] custom={3,675,60,19,70,1100,10};
        for(int i=0;i<custom.Length;i++)form.air[i].Value=custom[i];
        Require(form.r.Filter.Tune.Air.ToString()==String.Join(",",custom),"handling control values");
    }
    static void HandlingChecks(){
        var k=Tuning.H3Flight;
        Require(k.Mix.Rate==42&&k.Mix.Angle==0&&k.Mix.Load==55&&k.Mix.Ms==60&&k.Aux.Surge==80,"actual flight tune");
        bool auto;
        k.Save("handling.ini");Require(Tuning.Load("handling.ini",out auto).ToString()==k.ToString()&&!auto,"handling file");
        File.WriteAllText("old.ini","BMSRateBridge-v5\n30,100,0,80\n18,20,0,80\n42,0,55,220,150,60,50\n00\n1,1,1,0,65,80,70,60,65,45,55\nAUTO");
        var old=Tuning.Load("old.ini",out auto);
        Require(!auto&&old.Air.ToString()==Handling.Classic.ToString(),"no implicit legacy auto");
        for(int j=0;j<7;j++){
            var invalid=new int[7];invalid[j]=Handling.Limits[j]+1;
            bool failed=false;
            try{new Handling(invalid);}catch(ArgumentOutOfRangeException){failed=true;}
            Require(failed,"handling limits");
        }
        foreach(int cap in new int[]{1,8,18,30,60})foreach(int scale in new int[]{0,1,3,18,60}){
            Axis axis=new Axis(cap,100,0,80);
            var cfg=new Handling(4,550,45,scale,80,1500,20);
            double prev=0;
            for(int i=0;i<=5000;i++){
                double x=cap*i/5000.0,v=cfg.Compress(axis,x);
                Require(v>=prev-1e-8 && v<=cfg.Limit(axis)+1e-8 && v<=x+1e-8 && Math.Abs(cfg.Compress(axis,-x)+v)<1e-8,"air range monotonicity");
                prev=v;
            }
        }
        Pass("Preview defaults match tested pitch and auxiliary tuning. Versioned format, range validation and 125,025 compression points.");
        foreach(int hz in new int[]{20,30,60,90,144}){
            foreach(int sign in new int[]{-1,1}){
                foreach(int speed in new int[]{10,45,120,240,360}){
                    var f=Pilot();
                    double duration=360.0/speed;
                    for(int i=0;i<=(duration+5)*hz;i++){
                        double t=i/(double)hz,x=f.Roll,y=f.Pitch;
                        var a=A(sign*speed*Math.Min(duration,Math.Max(0,t-1)),0,0,t);
                        f.Update(a,t);Limit(f,x,y,1.0/hz);
                        Require(f.Roll*sign>=-.005&&Math.Abs(f.Roll)<=18.0001,"inverted wrap at "+speed+" / "+hz+" t="+t+" roll="+f.Roll);
                        if(t>1.8&&t<1+duration)Require(f.Ready&&f.Roll*sign>0,"lost track in continuous roll");
                    }
                    Require(Math.Abs(f.Roll)<.01,"rollout centre");
                }
                var z=Pilot();var original=Pilot(old);
                double hold=0,after=0,prior=0;
                for(int i=0;i<=10*hz;i++){
                    double t=i/(double)hz;
                    double bank=sign*60*(Math.Min(1,Math.Max(0,t-1))-Math.Min(1,Math.Max(0,t-6)));
                    var a=A(bank,0,0,t);
                    original.Update(a,t);z.Update(a,t);
                    if(i==2*hz)prior=z.Roll*sign;
                    if(i==(int)(2.55*hz))after=z.Roll*sign;
                    // Measure the settled lean 3.8 s after roll arrest to allow
                    // the longer V5.3 release. Check the early release separately.
                    if(i==(int)(5.8*hz)){
                        hold=z.Roll*sign;
                        Require(original.Roll==0&&Math.Abs(hold-3.464)<.15,"steady bank lean "+hold);
                        Require(prior>15&&after>8&&after<14,"slow return "+after);
                    }
                    if(i==(int)(6.4*hz))Require(z.Roll*sign<0,"deliberate opposite response");
                }
                Require(Math.Abs(z.Roll)<.04,"level release");
                var fLoop=Pilot();
                for(int i=0;i<=hz*8;i++){
                    double t=i/(double)hz;
                    var a=Demo.At(t+6);
                    fLoop.Update(a,t);Require(Math.Abs(fLoop.Roll)<.001,"vertical false roll");
                }
            }
        }
        Pass("Both directions at 10, 45, 120, 240 and 360 deg/s from 20 to 144 Hz. Inverted, loop, 60 degree bank hold, slower release, deliberate reversal and level return.");
        foreach(int gear in new int[]{0,1}){
            var n=Pilot();var o=Pilot(old);
            double maxGear=0;
            for(int i=0;i<=1500;i++){
                double t=.01*i;
                var a=A(8*Math.Sin(t*4),8,12*Math.Cos(t),t);
                a.Sensors.Gear=gear;
                a.Sensors.Ground=gear==1&&((i>=420&&i<460)||i>623);
                a.TrueFps=230;a.Sensors.Down=5;
                a.NormalG=(float)(1+.35*Math.Sin(t*7));a.Sensors.North=(float)(t*8);
                a.Sensors.Rpm=74;a.Sensors.Vibe=true;a.Sensors.Hit=i<750?0u:2u;
                n.Update(a,t);o.Update(a,t);
                Require(n.Extra.Packet.Valid&&n.Extra.EventLevel==o.Extra.EventLevel&&n.Extra.Tap==o.Extra.Tap,"event pulse mismatch");
                if(gear==1)maxGear=Math.Max(maxGear,Math.Abs(n.Roll-o.Roll)+Math.Abs(n.Pitch-o.Pitch)+Math.Abs(n.Extra.Packet.Surge-o.Extra.Packet.Surge)+Math.Abs(n.Extra.Packet.Heave-o.Extra.Packet.Heave)+Math.Abs(n.Extra.Packet.Yaw-o.Extra.Packet.Yaw));
            }
            Require(maxGear==0,"gear-down path changed "+maxGear);
        }
        File.WriteAllText("v52.ini",Reference52);var v52=Tuning.Load("v52.ini",out auto);Require(!auto&&!v52.Plan.Enabled,"no inherited V5.2 auto");foreach(double level in new double[]{-.8,-.4,0,.25,.6,1.25,2.4}){
            var f=Pilot(v52);for(int i=0;i<=800;i++){
                var a=A(0,0,0,.01*i);a.TrueFps=800;
                a.Sensors.North=(float)(level*.32174*i);
                f.Update(a,.01*i);
            }
            double baseValue=level*.8;
            double target=baseValue+(baseValue>0&&baseValue<1?.8*baseValue*(1-baseValue)*(1-baseValue):0);
            Require(Math.Abs(f.Extra.Packet.Surge-target)<.002,"surge shaping at "+level);
        }
        foreach(double sign in new double[]{-1,1})foreach(double yaw in new double[]{1,4,25,120}){
            var f=Pilot();
            for(int i=0;i<=500;i++)f.Update(A(0,0,sign*i*.01*yaw,i*.01),i*.01);
            double before=Math.Min(10,yaw*.4);
            Require(Math.Abs(f.Extra.Packet.Yaw-sign*before*(1+.2*(1-before/10)))<.001,"yaw gain");
        }
        Pass("Gear-down roll, pitch, heave, surge and yaw unchanged in a landing with two contacts and a hit. Legacy surge shaping and braking, yaw signs and endpoints.");
        var departure=Pilot(v52);
        for(int i=0;i<1100;i++){
            double t=.01*i;
            var a=A(0,0,0,t);
            a.Sensors.Ground=t<5;a.Sensors.Gear=(float)Math.Min(1,Math.Max(0,7-t));
            a.Sensors.Rpm=97;
            a.TrueFps=a.Sensors.North=(float)(Math.Max(0,t-1)*32.174*.6);
            departure.Update(a,t);
            if(t<1)Require(departure.Extra.Packet.Surge==0,"throttle alone");
            if(t>5.5)Require(departure.Extra.Packet.Surge>.57 && departure.Extra.Packet.Surge<.59,"drop during gear retraction at "+t);
        }
        Pass("V5.2 comparison. No launch cue from RPM alone. Sustained acceleration remains continuous through liftoff and gear retraction.");
        foreach(string stop in new string[]{"pause","exit","stale","hold","invalid","late","jump"}){
            var f=Pilot();var g=new Gate();g.StartAuto(0);
            for(int i=0;i<=650;i++){
                double t=i*.01;
                var a=A(60*Math.Min(1,Math.Max(0,t-3)),0,0,t);a.TrueFps=700;a.Sensors.Rpm=90;
                if(i==500)Require(g.Roll>4&&g.Mode==Mode.Active,"active bank before "+stop);
                if(i>=500){
                    if(stop=="pause")a.Sensors.Paused=true;
                    if(stop=="exit")a.Sensors.Ended=true;
                    if(stop=="stale")a.X=2495;
                    if(stop=="hold"&&i==500)g.Hold();
                    if(stop=="invalid")a.NormalG=float.NaN;
                    if(stop=="late" && i<520)continue;
                    if(stop=="jump")a.Roll=-1.5;
                }
                f.Update(a,t);g.Step(f,t,false,false);
                if(i>570)Require(g.Mode==Mode.Neutral&&g.Roll==0&&g.Pitch==0&&g.Output.Zero&&g.SpeedMps==0,"safety bypass "+stop);
            }
            if(stop=="hold")Require(!g.Automatic&&g.Interruptions==0,"hold counted as fault");
            else Require(g.Interruptions==1&&g.LastInterruption!=null,"missing diagnostic "+stop);
        }
        Pass("Bank hold cannot override a pause, exit, frozen frame, manual hold, invalid sample, late tick or attitude jump.");
    }
}

