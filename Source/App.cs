using System;
using System.Diagnostics;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.IO;
using System.Net.Sockets;
using System.Threading;
using System.Windows.Forms;
using System.Runtime.InteropServices;

namespace FalconRates {
    sealed class Runner {
        public readonly Filter Filter=new Filter();
        public Gate Gate=new Gate();
        public bool DemoOn,PitchOn,PeakOn,FlipR,FlipP;
        public string Error="";
        public volatile bool Quit;
        public readonly Stopwatch Clock=Stopwatch.StartNew();
        public double Now {get{return Clock.Elapsed.TotalSeconds;}}
        double demoStart;
        public double DemoTime {get{return Now-demoStart;}}
#if OFFLINE
        public readonly string Mapping="BMS_TEST_"+Guid.NewGuid().ToString("N");
        public int Port;
#else
        const string Mapping=BmsReader.Name;
        const int Port=Protocol.Port;
#endif
        public void Toggle(bool pitch=false,bool peak=false) {
            if(Gate.Mode!=Mode.Preview)return;
            DemoOn=!DemoOn;PitchOn=DemoOn && pitch;PeakOn=DemoOn && peak;demoStart=Now;Filter.Reset("Switching source");
        }
        public bool Editable {get{return Gate.Mode==Mode.Preview || (Gate.Mode==Mode.Neutral && !Gate.Automatic && Gate.Roll==0 && Gate.Pitch==0 && Gate.Output.Zero);}}
        public void Start() {
            if(DemoOn || !Editable)return;
            Error=""; Gate.StartAuto(Now);
        }
        public bool SetTune(Tuning next){
            lock(this){
                if(!Editable)return false;
                Filter.Set(next);FlipR=next.FlipR;FlipP=next.FlipP;return true;
            }
        }
        public void Run() {
            var bms=new BmsReader(Mapping);
            UdpClient socket=null;
            double nextRead=0,nextSend=0;
            using(var tick=new WorkerTimer())
            try {
                while(!Quit) {
                    bool sending;
                    lock(this) {
                        double t=Now;
                        if(t>=nextRead || DemoOn) {
                            try {
                                Attitude a=DemoOn ? (PeakOn?Demo.Peaks(DemoTime):PitchOn?Demo.Climb(DemoTime):Demo.Flight(DemoTime)) : bms.Read();
                                Filter.Update(a,t);
                                nextRead=t;
                            } catch(Exception e) {
                                Filter.Update(new Attitude(),t);
                                Filter.Reset(e is FileNotFoundException ? "Waiting for BMS" : "Cannot read BMS memory");
                                nextRead=t+.25;
                            }
                        } else Filter.Update(new Attitude(),t);
                        if(t<nextRead && !DemoOn)Filter.State="Waiting for BMS memory";
                        if(Gate.Mode!=Mode.Preview && !DemoOn && t>=nextSend) {
                            Gate.Step(Filter,t,FlipR,FlipP);
                            try {
                                if(socket==null)socket=new UdpClient(AddressFamily.InterNetwork);
                                Protocol.Send(socket,Port,Gate.Roll,Gate.Pitch,Filter.Tune,Gate.SpeedMps,Gate.Output);
                                nextSend=nextSend<t-.020 ? t+.020 : Math.Max(t+.012,nextSend+.020);
                            } catch(Exception) {
                                Error="UDP send failed. Check SRS before retrying.";
                                Gate=new Gate();
                            }
                        }
                        if(Gate.Mode==Mode.Preview && socket!=null) {socket.Close();socket=null;}
                        sending=socket!=null;
                    }
                    tick.Delay(sending?nextSend-Now:.006);
                }
            } finally { if(socket!=null)socket.Close(); }
        }
    }

    sealed class Meter : Control {
        public double Value,Cap=1;
        public Color Ink;
        public Meter() { DoubleBuffered=true; }
        protected override void OnPaint(PaintEventArgs e) {
            var g=e.Graphics; int mid=Width/2;
            using(var basePen=new SolidBrush(Color.FromArgb(52,68,85)))
            using(var fill=new SolidBrush(Ink)) {
                g.FillRectangle(basePen,0,6,Width,8);
                int span=(int)Math.Round(mid*Math.Max(-1,Math.Min(1,Value/Cap)));
                g.FillRectangle(fill,Math.Min(mid,mid+span),6,Math.Abs(span),8);
                g.DrawLine(Pens.White,mid,2,mid,17);
            }
        }
    }

    sealed class Curves : Control {
        public Tuning Tune=Tuning.F16;
        public Curves(){DoubleBuffered=true;}
        void Draw(Graphics g, Axis a, Color ink, bool dashed){
            PointF[] points=new PointF[101];
            for(int i=0;i<=100;i++)points[i]=new PointF(3+(Width-6)*i/100f,Height-3-(Height-6)*(float)a.Shape(i/100.0));
            using(Pen pen=new Pen(ink,dashed?2:3)){
                if(dashed)pen.DashStyle=DashStyle.Dash;
                g.DrawLines(pen,points);
            }
        }
        protected override void OnPaint(PaintEventArgs e){
            Graphics g=e.Graphics;g.SmoothingMode=SmoothingMode.AntiAlias;
            using(Pen grid=new Pen(Color.FromArgb(49,67,86))){
                for(int i=0;i<=4;i++){
                    int x=3+(Width-6)*i/4,y=3+(Height-6)*i/4;
                    g.DrawLine(grid,x,3,x,Height-3);g.DrawLine(grid,3,y,Width-3,y);
                }
            }
            g.DrawLine(Pens.SlateGray,3,Height-3,Width-3,3);
            Draw(g,Tune.R,Window.mint,false);Draw(g,Tune.P,Window.amber,true);
        }
    }

    sealed class Window : Form {
        [DllImport("user32.dll")] static extern bool RegisterHotKey(IntPtr h,int id,uint modifiers,uint key);
        [DllImport("user32.dll")] static extern bool UnregisterHotKey(IntPtr h,int id);
        internal static Color bg=Color.FromArgb(15,24,36), panel=Color.FromArgb(25,39,55),
            white=Color.FromArgb(239,245,251), sub=Color.FromArgb(179,197,214),
            mint=Color.FromArgb(89,224,193), amber=Color.FromArgb(255,194,106), red=Color.FromArgb(255,137,123);
        internal readonly Runner r=new Runner();
        internal readonly NumericUpDown[] edits=new NumericUpDown[8];
        readonly string file=Path.Combine(AppDomain.CurrentDomain.BaseDirectory,"BmsRateBridge-v5.4.ini");
        Curves graph;
        Label preset,saveState;
        Button reset,save;
        bool setting;
        internal NumericUpDown[] fx=new NumericUpDown[11];
        readonly System.Collections.Generic.List<Control> rateWidgets=new System.Collections.Generic.List<Control>();
        Panel effects,handling,allocation,strengths;
        internal CheckBox matching,share;
        internal NumericUpDown[] strength=new NumericUpDown[7];
        internal Button peakDemo;
        internal Label assistInfo,mixInfo;
        Label mixState;
        Meter mixMeter;
        internal CheckBox adaptive;
        internal NumericUpDown[] plan=new NumericUpDown[8];
        Label geometry,accelInfo,sourceTitle,angleTitle,angleValue,fastValue,pushValue;
        Meter angleMeter,fastMeter,pushMeter;
        Button climbDemo;
        Button[] pages;
        Button classic,restore;
        Label liveChannels,gearInfo,eventInfo,liveBank,liveAssist,interruptions;
        internal NumericUpDown[] air=new NumericUpDown[7];
        readonly ToolTip help=new ToolTip{AutoPopDelay=16000,InitialDelay=380,ReshowDelay=100};
        internal Handling AirValues(){return new Handling(Array.ConvertAll(air,b=>(int)b.Value));}
        internal void Page(int index){
            for(int j=0;j<pages.Length;j++){
                pages[j].BackColor=j==index?mint:panel;
                pages[j].ForeColor=j==index?bg:white;
            }
            foreach(var c in rateWidgets)c.Visible=index==1;
            handling.Visible=index==0;effects.Visible=index==2;allocation.Visible=index==3;strengths.Visible=index==4;
        }
        Label AirLabel(string text,int y,int h,Color ink,bool bold=false){
            var title=new Label{Text=text,ForeColor=ink,BackColor=bg,Font=new Font("Segoe UI",bold?14:13,bold?FontStyle.Bold:FontStyle.Regular,GraphicsUnit.Pixel),TextAlign=ContentAlignment.MiddleLeft};
            title.SetBounds(4,y,367,h);handling.Controls.Add(title);return title;
        }
        void SetAir(Handling motion,Allocation cfg){
            if(!r.Editable)return;
            var t=r.Filter.Tune;
            LoadValues(new Tuning(t.R,t.P,t.Mix,t.FlipR,t.FlipP,t.Aux,motion,cfg,
                new MotionMix(0,t.Strength.Pitch,t.Strength.Acceleration,t.Strength.Braking,t.Strength.Pull10,t.Strength.Push100,t.Strength.Target,0)));
        }
        void AddHandling(){
            handling=Add(new Panel{BackColor=bg},658,62,377,421);
            string[] names={"Bank lean (°)","Return time (ms)","Roll filter (ms)","SRS roll scale (°)","Acceleration boost (%)","Build time (ms)","Yaw boost (%)"};
            string[] tips={
                "Peak steady lean in SRS cue degrees. Fades beyond a 90° bank. Set to 0 for no held lean.",
                "Higher values ease the roll back more slowly. At the selected time about 63% of a full-bank return is complete. A deliberate opposite roll takes priority.",
                "Extra filtering on airborne roll only. Larger values reduce noise but add delay.",
                "Match Roll Max Telemetry in SRS. Rounds off fast rolls near this value. Zero uses the original roll range. This field never edits SRS.",
                "Adds to positive forward force, chiefly at medium acceleration. Braking and landing pulses keep their original response.",
                "Time for about 63% of the extra sustained push to build. The initial surge stays immediate. Zero removes the ramp.",
                "Adds sensitivity mainly at low body yaw rates. Preserves the yaw limit. Rear traction stays separate."};
            AirLabel("ROLL WITH GEAR UP",0,23,mint,true);
            AirLabel("ACCELERATION AND YAW",187,23,mint,true);
            for(int i=0;i<air.Length;i++){
                int y=i<4?25+32*i:210+30*(i-4);
                var name=AirLabel(names[i],y,28,white);name.Width=260;
                name.Font=new Font("Segoe UI",15,GraphicsUnit.Pixel);
                var box=new NumericUpDown{Minimum=0,Maximum=Handling.Limits[i],Increment=i==1?25:i==2?5:i==5?100:1,ForeColor=mint,BackColor=panel,BorderStyle=BorderStyle.FixedSingle,Font=new Font("Segoe UI",15,FontStyle.Bold,GraphicsUnit.Pixel),AccessibleName=names[i],AccessibleDescription=tips[i],TextAlign=HorizontalAlignment.Center};
                box.SetBounds(285,y+1,82,27);handling.Controls.Add(box);air[i]=box;
                help.SetToolTip(name,tips[i]);help.SetToolTip(box,tips[i]);
                box.ValueChanged+=delegate{ChangeTune();};
            }
            liveBank=AirLabel("",299,22,white);
            liveAssist=AirLabel("",321,22,sub);
            interruptions=AirLabel("",343,23,sub);
            help.SetToolTip(interruptions,"Automatic returns to neutral in this session, including pauses and flight exits. The most recent reason and recovery time stay visible.");
            classic=B("V5.2 handling",662,438,174,panel);
            restore=B("V5.3 handling",852,438,174,panel);
            handling.Controls.Add(classic);handling.Controls.Add(restore);
            classic.Location=new Point(4,376);restore.Location=new Point(194,376);
            classic.Click+=delegate{SetAir(Handling.Previous,Allocation.Legacy);};
            restore.Click+=delegate{SetAir(Handling.Flight,Allocation.Flight);};
            help.SetToolTip(classic,"Compare with V5.2. Restore the 550 ms return, turn off peak easing and use forward force for surge.");
            help.SetToolTip(restore,"Restore V5.3 handling and adaptive pitch settings. Preserve the rate and G settings.");
        }
        Label PitchLabel(string text,int x,int y,int w,Color color,int size=13,bool bold=false){
            var title=new Label{Text=text,ForeColor=color,BackColor=bg,Font=new Font("Segoe UI",size,bold?FontStyle.Bold:FontStyle.Regular,GraphicsUnit.Pixel),TextAlign=ContentAlignment.MiddleLeft,AutoEllipsis=true};
            title.SetBounds(x,y,w,24);allocation.Controls.Add(title);return title;
        }
        void PitchRow(string title,int y,Color ink,out Label value,out Meter meter){
            PitchLabel(title,4,y,114,ink,14,true);
            meter=new Meter{Ink=ink};meter.SetBounds(121,y+2,166,20);allocation.Controls.Add(meter);
            value=PitchLabel("",289,y,78,white,14,true);value.TextAlign=ContentAlignment.MiddleRight;
        }
        void AddAllocation(){
            allocation=Add(new Panel{BackColor=bg},658,62,377,421);
            adaptive=new CheckBox{Text="Adaptive pitch with gear up",ForeColor=mint,Font=new Font("Segoe UI",16,FontStyle.Bold,GraphicsUnit.Pixel)};
            adaptive.SetBounds(4,0,362,28);allocation.Controls.Add(adaptive);
            adaptive.EnabledChanged+=delegate{adaptive.BackColor=adaptive.Enabled?bg:Color.FromArgb(155,174,191);};
            adaptive.CheckedChanged+=delegate{ChangeTune();};
            string[] names={"","Climb hold (%)","Full hold at (°)","Level flight band (±°)","Air acceleration (%)","SRS pitch scale (°)","Descent hold (%)","Peak easing (ms)"};
            string[] tips={"Use pitch for sustained climbs and surge for speed changes. Off restores conventional angle weighting and forward force.",
                "Share of the gear-up target for a steady, supported climb. With SRS matching off, this uses the raw pitch range. Rate and G have priority.",
                "Aircraft nose angle for peak hold. A climb must also be confirmed by the vertical flight path. A higher angle makes the response gentler.",
                "No sustained tilt for flight paths inside this range. The nose can still be high due to angle of attack.",
                "Scales positive changes in speed before the boost curve with gear up. Zero turns off positive airborne surge.",
                "Match Pitch Max Telemetry in SRS. This does not edit your profile or set the physical seat angle.",
                "Smaller downward tilt for a confirmed descent. Fades while pulling out of a dive. Zero disables it.",
                "Softens the final approach to peak roll. A larger value makes the stop gentler. Zero removes peak easing."};
            help.SetToolTip(adaptive,tips[0]);
            for(int i=1;i<plan.Length;i++){
                int y=i==7?153:33+32*(i-2);
                var name=i==1?angleTitle:i==7?AirLabel(names[i],y,28,white):PitchLabel(names[i],4,y+1,275,white,15);
                if(i==7){name.Width=260;name.Font=new Font("Segoe UI",15,GraphicsUnit.Pixel);}
                var box=new NumericUpDown{Minimum=Allocation.Min[i],Maximum=Allocation.Max[i],Increment=i==7||i==4?5:1,ForeColor=i==7?mint:amber,BackColor=panel,BorderStyle=BorderStyle.FixedSingle,Font=new Font("Segoe UI",i==1?16:15,FontStyle.Bold,GraphicsUnit.Pixel),AccessibleName=names[i],AccessibleDescription=tips[i],TextAlign=HorizontalAlignment.Center};
                if(i==1){box.Bounds=mix[1].Bounds;Controls.Add(box);box.BringToFront();}
                else{box.SetBounds(285,y+1,82,27);(i==7?handling:allocation).Controls.Add(box);}
                plan[i]=box;box.ValueChanged+=delegate{ChangeTune();};
                help.SetToolTip(name,tips[i]);help.SetToolTip(box,tips[i]);
            }
            sourceTitle=PitchLabel("REQUESTS BEFORE LIMITS",4,199,365,mint,13,true);
            geometry=PitchLabel("",4,223,368,white,14);
            PitchRow("Angle",249,amber,out angleValue,out angleMeter);
            PitchRow("Rate + G",275,white,out fastValue,out fastMeter);
            PitchRow("Surge",301,mint,out pushValue,out pushMeter);
            accelInfo=PitchLabel("",4,329,369,sub,13);
            help.SetToolTip(angleMeter,"Requested pitch from a confirmed climb or descent, in cue degrees. The centre is zero.");
            help.SetToolTip(fastMeter,"Pitch-rate and normal-G contributions together, before limits and event taps.");
            help.SetToolTip(pushMeter,"Surge after reserving room for pitch. The runway and approach use the original forward force.");
            climbDemo=B("Run pitch demo",662,438,364,panel);
            allocation.Controls.Add(climbDemo);climbDemo.Location=new Point(4,376);
            climbDemo.Click+=delegate{lock(r)r.Toggle(true);RefreshUI();};
        }
        static decimal Unit(int i){return i==4?10m:i==5?100m:1m;}
        MotionMix StrengthValues(){
            int[] n=new int[8];n[0]=matching.Checked?1:0;n[7]=share.Checked?1:0;
            for(int i=1;i<strength.Length;i++)n[i]=decimal.ToInt32(Math.Round(strength[i].Value*Unit(i)));
            return new MotionMix(n);
        }
        Label StrengthLabel(string text,int y,Color ink,int size=13,bool bold=false){
            var label=new Label{Text=text,ForeColor=ink,BackColor=bg,Font=new Font("Segoe UI",size,bold?FontStyle.Bold:FontStyle.Regular,GraphicsUnit.Pixel),TextAlign=ContentAlignment.MiddleLeft,AutoEllipsis=true};
            label.SetBounds(4,y,366,24);strengths.Controls.Add(label);return label;
        }
        CheckBox StrengthOption(string text,int y,string tip){
            var box=new CheckBox{Text=text,ForeColor=mint,Font=new Font("Segoe UI",15,FontStyle.Bold,GraphicsUnit.Pixel),AccessibleDescription=tip};
            box.SetBounds(4,y,364,27);strengths.Controls.Add(box);
            box.EnabledChanged+=delegate{box.BackColor=box.Enabled?bg:Color.FromArgb(155,174,191);};
            box.CheckedChanged+=delegate{ChangeTune();};help.SetToolTip(box,tip);return box;
        }
        void AddStrengths(){
            strengths=Add(new Panel{BackColor=bg},658,62,377,421);
            matching=StrengthOption("Match SRS strengths with gear up",0,
                "Enter the three effect strengths from the BMS Rate Bridge profile. Turn off to compare with the V5.3 allocation. This app never writes SRS settings.");
            var note=StrengthLabel("Manual inputs  ·  Surge Max Telemetry 1.0 both ways",26,sub);
            help.SetToolTip(note,"Enter Pitch Max Telemetry on the Pitch tab. The estimate assumes 1.0 for both Surge directions and a linear 0 to 20 effect scale.");
            string[] name={"","Pitch effect  /  20","Surge acceleration  /  20","Surge braking  /  20","Full pull at (G)","Full acceleration at (G)","Airborne target (%)"};
            string[] tip={"",
                "Match the Pitch effect in SRS. A smaller value asks for a larger cue to obtain the same estimate, up to Pitch Max Telemetry. Zero mutes airborne pitch.",
                "Match Surge Acceleration in SRS. The bridge reserves space for the actual pitch cue. Zero mutes positive airborne surge.",
                "Match Surge Deceleration in SRS. Braking stays gentle and has a separate gain. Zero mutes airborne braking.",
                "Positive normal load for full demand with the H3 defaults. Lower values reach full demand earlier. Angle and rate can also contribute.",
                "Sustained increase in speed for full demand with the H3 defaults. The initial surge comes immediately, followed by the configured boost.",
                "Target for the estimated pitch and surge mix with gear up. Start low. Other effects, events and gear-down motion are independent. This cannot limit physical travel."};
            for(int i=1;i<strength.Length;i++){
                int y=50+29*(i-1)+(i>3?6:0);
                var label=StrengthLabel(name[i],y,i>3?white:sub,15);label.Width=272;
                var box=new NumericUpDown{Minimum=MotionMix.Min[i]/Unit(i),Maximum=MotionMix.Max[i]/Unit(i),
                    DecimalPlaces=i==4?1:i==5?2:0,Increment=i==6?5m:1m/Unit(i),
                    ForeColor=i<4?mint:amber,BackColor=panel,BorderStyle=BorderStyle.FixedSingle,
                    Font=new Font("Segoe UI",15,FontStyle.Bold,GraphicsUnit.Pixel),
                    AccessibleName=name[i],AccessibleDescription=tip[i],TextAlign=HorizontalAlignment.Center};
                box.SetBounds(285,y,82,27);strengths.Controls.Add(box);strength[i]=box;
                help.SetToolTip(label,tip[i]);help.SetToolTip(box,tip[i]);box.ValueChanged+=delegate{ChangeTune();};
            }
            share=StrengthOption("Share peaks between pitch and surge",232,
                "Optional. A strong pull can add up to 10 estimated percentage points via Surge. Strong acceleration can borrow up to 25 via Pitch. No borrowing for braking. Requires both effects and normal pitch direction.");
            mixState=StrengthLabel("",260,sub,13,true);
            mixInfo=StrengthLabel("",284,white,15,true);
            mixMeter=new Meter{Ink=mint,Cap=1};mixMeter.SetBounds(4,310,363,20);strengths.Controls.Add(mixMeter);
            assistInfo=StrengthLabel("",334,sub,13);
            help.SetToolTip(mixMeter,"Centre is zero. This sums signed, strength-weighted cue fractions before SRS processing. Seat angle requires independent measurement.");
            help.SetToolTip(assistInfo,"Extra pitch or surge requested by Share peaks before the final rate and combined motion limits. Speed change and climb can be inspected on the Pitch tab.");
            peakDemo=B("Run peak demo",662,438,364,panel);
            strengths.Controls.Add(peakDemo);peakDemo.Location=new Point(4,376);
            peakDemo.Click+=delegate{lock(r)r.Toggle(false,true);RefreshUI();};
        }
        void ShowStrengths(Filter f,bool edit,bool preview,double p,double s){
            var t=f.Tune;var m=t.Strength;var a=f.Adaptive;
            bool use=t.Plan.Enabled&&m.Enabled;
            matching.Enabled=edit&&t.Plan.Enabled;
            for(int i=1;i<strength.Length;i++)strength[i].Enabled=edit&&use;
            share.Enabled=edit&&use;
            peakDemo.Enabled=preview&&!closing&&(!r.DemoOn||r.PeakOn);
            peakDemo.Text=r.PeakOn?"End peak demo":"Run peak demo";
            double pitch=m.PitchTerm(p,t.Plan.Scale),surge=m.SurgeTerm(s),total=pitch+surge;
            mixMeter.Value=total;mixMeter.Ink=Math.Abs(total)>1.0001?red:mint;mixMeter.Invalidate();
            mixState.Text=!t.Plan.Enabled?"ENABLE ADAPTIVE PITCH ON THE PITCH TAB":
                !m.Enabled?"V5.3 ALLOCATION    /    ESTIMATE ONLY":
                f.Ready&&f.Flight.AirMix<.999?"GEAR BLEND    /    ESTIMATE ONLY":
                "ESTIMATED MIX    /    NO SEAT ANGLE FEEDBACK";
            mixInfo.Text=String.Format("Pitch {0:+0.#;-0.#;0}%   Surge {1:+0.#;-0.#;0}%   =   {2:+0.#;-0.#;0}%",100*pitch,100*surge,100*total);
            assistInfo.Text=!use?"Strength compensation is off.":!m.Share?"Separate cues. Peak sharing is off.":
                !m.CanShare(t)?"Sharing inactive. Check effects and pitch direction.":
                !f.Ready?"Sharing enabled. Waiting for data.":a.PitchAssist>.0005?String.Format("Acceleration requests +{0:0.00}° of extra pitch.",a.PitchAssist):
                a.SurgeAssist>.0005?String.Format("Pull requests +{0:0.000} extra surge.",a.SurgeAssist):
                "Sharing enabled. No extra cue requested.";
            assistInfo.ForeColor=use&&m.Share&&(a.PitchAssist>.0005||a.SurgeAssist>.0005)?amber:sub;
        }
        internal Channels FxValues(){
            int[] n=Array.ConvertAll(fx,b=>(int)b.Value);
            return new Channels(n);
        }
        void AddEffects(){
            effects=Add(new Panel{BackColor=bg},658,62,377,421);
            effects.Visible=false;
            string[] names={"Engine RPM   ·   0 off / 1 on","Heave   ·   0 off / 1 changes / 2 raw G","Yaw rate cue   ·   0 off / 1 on","Rear yaw via traction loss (%)","Sway from lateral G (%)","Surge gain (%)","Gear && touchdown (%)","Gun, stores && countermeasures (%)","Hits && collision (%)","Runway bumps (%)","Event taps in pitch (%)"};
            for(int i=0;i<fx.Length;i++){
                var title=new Label{Text=names[i],ForeColor=white,BackColor=bg,Font=new Font("Segoe UI",14,GraphicsUnit.Pixel),TextAlign=ContentAlignment.MiddleLeft};
                title.SetBounds(4,30*i,282,27);effects.Controls.Add(title);
                var b=new NumericUpDown{Minimum=0,Maximum=i==1?2:i==0||i==2?1:100,ForeColor=mint,BackColor=panel,BorderStyle=BorderStyle.FixedSingle,Font=new Font("Segoe UI",15,FontStyle.Bold,GraphicsUnit.Pixel),AccessibleName=names[i],TextAlign=HorizontalAlignment.Center};
                b.SetBounds(285,30*i,82,27);effects.Controls.Add(b);fx[i]=b;
                b.ValueChanged+=delegate{ChangeTune();};
            }
            liveChannels=FxLabel(334,mint);
            gearInfo=FxLabel(359,sub);
            eventInfo=FxLabel(384,amber);
        }
        Label FxLabel(int y){
            return FxLabel(y,sub);
        }
        Label FxLabel(int y, Color color){
            var x=new Label{ForeColor=color,BackColor=bg,TextAlign=ContentAlignment.MiddleLeft,Font=new Font("Segoe UI",13,GraphicsUnit.Pixel)};
            x.SetBounds(3,y,372,24);effects.Controls.Add(x);return x;
        }
        string saved="";
        void AddTuning(){
            Add(new Panel{BackColor=panel},634,20,2,630);
            pages=new Button[]{B("Handling",781,16,78,panel),B("Response",864,16,89,panel),B("Effects",958,16,68,panel),B("Pitch",718,16,58,panel),B("SRS",662,16,51,panel)};
            for(int i=0;i<pages.Length;i++){int j=i;pages[i].Click+=delegate{Page(j);};}
            var prior=new System.Collections.Generic.HashSet<Control>();
            foreach(Control c in Controls)prior.Add(c);
            preset=L("",810,585,215,25,13,mint,true);
            preset.TextAlign=ContentAlignment.MiddleRight;
            L("TELEMETRY",662,66,156,20,12,sub,true);
            L("ROLL",844,66,80,20,12,mint,true);
            L("PITCH",943,66,80,20,12,amber,true);
            string[] names={"Max cue  (°)","Full cue at  (°/s)","Smoothing  (ms)","Curve  (%)"};
            int[] mins={1,5,0,-80},maxs={60,480,400,80};
            for(int i=0;i<4;i++){
                L(names[i],662,92+39*i,175,29,15,white);
                for(int j=0;j<2;j++){
                    var box=Add(new NumericUpDown{Minimum=mins[i],Maximum=maxs[i],ForeColor=j==0?mint:amber,BackColor=panel,
                        BorderStyle=BorderStyle.FixedSingle,Font=new Font("Segoe UI",16,FontStyle.Bold,GraphicsUnit.Pixel),
                        AccessibleName=(j==0?"Roll ":"Pitch ")+names[i],TextAlign=HorizontalAlignment.Center},
                        844+j*99,94+39*i,83,29);
                    edits[i+4*j]=box;box.ValueChanged+=delegate{ChangeTune();};
                }
            }
            L("Positive boosts gentle inputs. Zero is linear.",662,244,369,24,14,sub);
            L("Negative softens gentle inputs.",662,264,369,22,14,sub);
            graph=Add(new Curves(),662,300,363,96);
            L("0",661,396,30,24,12,sub);
            L("Rate as % of full cue",733,396,218,24,13,sub).TextAlign=ContentAlignment.MiddleCenter;
            L("100%",976,396,50,24,12,sub).TextAlign=ContentAlignment.MiddleRight;
            blendReset=B("V3 rate only",662,438,174,panel);
            reset=B("H3 flight",852,438,174,panel);
            foreach(Control c in Controls)if(!prior.Contains(c)&&c!=preset)rateWidgets.Add(c);
            AddEffects();AddHandling();AddAllocation();AddStrengths();Page(4);
            save=B("Save tuning",662,490,364,mint);
            saveState=L("",662,535,368,51,14,sub);
            L("SRS API  ·  33001",662,585,145,25,13,sub);
            L("Test at low intensity. Hold before leaving.",662,621,369,24,14,amber,true);
            reset.Click+=delegate{var t=Tuning.H3Flight;LoadValues(new Tuning(t.R,t.P,t.Mix,flipR.Checked,flipP.Checked,t.Aux,t.Air,t.Plan,t.Strength));};
            blendReset.Click+=delegate{var t=r.Filter.Tune;LoadValues(new Tuning(t.R,t.P,PitchMix.RateOnly,t.FlipR,t.FlipP,Channels.Off,Handling.Classic));};
            help.SetToolTip(reset,"Restore the full V5.4 H3 setup, including 18 / 15 / 5. Preserve the two invert switches.");
            help.SetToolTip(blendReset,"Rate-only pitch and roll. Disables the extra effects, acceleration and bank hold.");
            save.Click+=delegate{SaveValues(remember.Checked);};
            Tuning initial=Tuning.H3Flight;
            bool invalid=false,auto=false;
            try{
                if(File.Exists(file))initial=Tuning.Load(file,out auto);
            }catch(Exception){invalid=true;auto=false;}
            saved=initial.ToString();LoadValues(initial);
            remember.Checked=auto;
            if(invalid)saveState.Text="Invalid tuning file. Preview only. Check the settings.";
        }
        bool SaveValues(bool auto){
            try{
                var t=r.Filter.Tune;t.Save(file,auto);saved=t.ToString();
                saveState.Text=auto?"Saved. Auto-start on the next launch.":"Saved. Next launch starts in preview.";return true;
            }catch(Exception){
                MessageBox.Show(this,"Could not save v5.4 settings. The previous startup preference is still on disk.","Save failed");
                return false;
            }
        }
        void LoadValues(Tuning tune){
            setting=true;
            int[] numbers={tune.R.Cap,tune.R.Full,tune.R.Ms,tune.R.Bend,tune.P.Cap,tune.P.Full,tune.P.Ms,tune.P.Bend};
            for(int i=0;i<8;i++)edits[i].Value=numbers[i];
            var m=tune.Mix;
            int[] nums={m.Rate,m.Angle,m.Load,m.Positive,m.Negative,m.Ms,m.Curve};
            for(int i=0;i<7;i++)mix[i].Value=nums[i];
            var array=Array.ConvertAll(tune.Aux.ToString().Split(','),int.Parse);
            for(int i=0;i<fx.Length;i++)fx[i].Value=array[i];
            var motion=Array.ConvertAll(tune.Air.ToString().Split(','),int.Parse);
            for(int i=0;i<air.Length;i++)air[i].Value=motion[i];
            var cfg=Array.ConvertAll(tune.Plan.ToString().Split(','),int.Parse);
            for(int i=1;i<plan.Length;i++)plan[i].Value=cfg[i];
            adaptive.Checked=tune.Plan.Enabled;
            var gains=Array.ConvertAll(tune.Strength.ToString().Split(','),int.Parse);
            matching.Checked=tune.Strength.Enabled;share.Checked=tune.Strength.Share;
            for(int i=1;i<strength.Length;i++)strength[i].Value=gains[i]/Unit(i);
            flipR.Checked=tune.FlipR;flipP.Checked=tune.FlipP;
            setting=false;ChangeTune();
        }
        internal readonly NumericUpDown[] mix=new NumericUpDown[7];
        internal CheckBox remember;
        Button blendReset;
        Label parts,weights;
        void AddMix(){
            L("Pitch blend",26,295,165,32,20,white,true);
            weights=L("",178,296,429,32,14,amber,true);
            weights.TextAlign=ContentAlignment.MiddleRight;
            string[] labels={"Pitch rate weight","Pitch angle","Normal G weight","Above 1 G (%)","Below 1 G (%)","G filter (ms)","G curve (%)"};
            for(int i=0;i<7;i++){
                int x=i<3?26+198*i:26+148*(i-3),y=i<3?329:399,w=i<3?184:134;
                var name=L(labels[i],x,y,w,22,14,sub);
                if(i==1)angleTitle=name;
                var b=Add(new NumericUpDown{Minimum=i==6?-80:0,Maximum=i<3?100:i==3?300:i==4?200:i==5?1000:80,
                   ForeColor=i<3?amber:white,BackColor=panel,BorderStyle=BorderStyle.FixedSingle,
                   Font=new Font("Segoe UI",16,FontStyle.Bold,GraphicsUnit.Pixel),
                   AccessibleName=labels[i],TextAlign=HorizontalAlignment.Center},x,y+23,w,29);
                mix[i]=b;b.ValueChanged+=delegate{ChangeTune();};
            }
            parts=L("",26,381,584,20,13,sub);
        }
        Axis GetAxis(int i){
            return new Axis((int)edits[i].Value,(int)edits[i+1].Value,(int)edits[i+2].Value,(int)edits[i+3].Value);
        }
        void ChangeTune(){
            if(setting)return;
            var m=new PitchMix((int)mix[0].Value,(int)mix[1].Value,(int)mix[2].Value,(int)mix[3].Value,(int)mix[4].Value,(int)mix[5].Value,(int)mix[6].Value);
            var values=new int[plan.Length];values[0]=adaptive.Checked?1:0;
            for(int i=1;i<values.Length;i++)values[i]=(int)plan[i].Value;
            var next=new Tuning(GetAxis(0),GetAxis(4),m,flipR.Checked,flipP.Checked,FxValues(),AirValues(),new Allocation(values),StrengthValues());
            if(!r.SetTune(next))return;
            bool smart=next.Plan.Enabled;
            angleTitle.Text=smart?"Climb hold (%)":"Pitch angle";
            plan[1].Visible=smart;mix[1].Visible=!smart;
            graph.Tune=next;graph.Invalidate();
            weights.Text=m.Sum==0?"Pitch disabled":String.Format("Rate {0:0.#}%   ·   Angle {1:0.#}%   ·   G {2:0.#}%",100*m.Fraction(m.Rate),100*m.Fraction(m.Angle),100*m.Fraction(m.Load));
            if(smart){
                double pct=m.Rate+m.Load==0?0:100.0/(m.Rate+m.Load);
                double hold=next.Plan.Hold*.01;
                double climb=next.Strength.Enabled?next.Strength.Demand(next,0,0,hold,0,1,1).Angle:hold*next.Plan.Limit(next.P);
                weights.Text=String.Format("Rate {0:0}%    ·    G {1:0}%    ·    Climb up to {2:0.#}°",m.Rate*pct,m.Load*pct,climb);
            }
            help.SetToolTip(angleTitle,smart?plan[1].AccessibleDescription:"Manual weight of the raw aircraft pitch angle in the legacy blend.");
            preset.Text=next.ToString()==Tuning.H3Flight.ToString()?"H3 FLIGHT":!smart&&m.Rate>0&&m.Angle+m.Load==0?"RATE ONLY":"CUSTOM";
            saveState.Text=next.ToString()==saved?"Tune in preview or while holding neutral.":"Preview updated. Save to use on the next launch.";
        }
        readonly System.Windows.Forms.Timer timer=new System.Windows.Forms.Timer();
        readonly NotifyIcon tray=new NotifyIcon();
        readonly Thread worker;
        Label state,source,details,badge,hint,rr,pp,rc,pc,foot;
        Button demo,connect,arm,stop;
        CheckBox flipR,flipP;
        Meter rm,pm;
        bool closing,hot;
        T Add<T>(T c,int x,int y,int w,int h) where T:Control {
            c.SetBounds(x,y,w,h); Controls.Add(c); c.BringToFront();return c;
        }
        Label L(string text,int x,int y,int w,int h,float size,Color color,bool bold=false) {
            return Add(new Label{Text=text,TextAlign=ContentAlignment.MiddleLeft,Font=new Font("Segoe UI",size,bold?FontStyle.Bold:FontStyle.Regular,GraphicsUnit.Pixel),ForeColor=color,BackColor=bg,AutoEllipsis=true},x,y,w,h);
        }
        Button B(string text,int x,int y,int w,Color color) {
            var b=Add(new Button{Text=text,BackColor=color,ForeColor=color==panel?white:bg,Font=new Font("Segoe UI",14,FontStyle.Bold,GraphicsUnit.Pixel),FlatStyle=FlatStyle.Flat,Cursor=Cursors.Hand},x,y,w,40);
            b.FlatAppearance.BorderSize=0;
            b.EnabledChanged+=delegate{b.BackColor=b.Enabled?color:Color.FromArgb(130,148,166);};
            return b;
        }
        CheckBox Check(string text,int x) {
            return Add(new CheckBox{Text=text,ForeColor=sub,FlatStyle=FlatStyle.Standard,Font=new Font("Segoe UI",14,GraphicsUnit.Pixel)},x,461,119,28);
        }
        void Row(int y,string name,Color color,out Label rate,out Label cue,out Meter m) {
            L(name,26,y,80,40,18,color,true);
            rate=L("",117,y,126,40,19,white,true);
            m=Add(new Meter{Ink=color},254,y+10,236,20);
            cue=L("",510,y,98,40,18,white,true);cue.TextAlign=ContentAlignment.MiddleRight;
        }
        public Window(bool forcePreview=false) {
            Text=Protocol.Game+"  /  v5.4  ·  H3";BackColor=bg;ForeColor=white;
            FormBorderStyle=FormBorderStyle.FixedSingle;MaximizeBox=false;
            AutoScaleMode=AutoScaleMode.None;ClientSize=new Size(1052,670);
            StartPosition=FormStartPosition.CenterScreen;
            Icon=SystemIcons.Application;
            L("BMS Rate Bridge",24,15,365,45,29,white,true);
            badge=L("",384,20,225,36,14,mint,true);badge.TextAlign=ContentAlignment.MiddleRight;
            source=L("",26,65,338,24,14,sub,true);
            state=L("",26,90,405,31,20,white,true);
            demo=B("Run offline demo",437,74,173,panel);
            L("AXIS",26,150,80,20,12,sub,true);
            L("BODY RATE",117,150,125,20,12,sub,true);
            L("SHARE OF CUE RANGE",254,150,220,20,12,sub,true);
            L("CUE",510,150,98,20,12,sub,true).TextAlign=ContentAlignment.MiddleRight;
            Row(178,"Roll",mint,out rr,out rc,out rm);
            Row(228,"Pitch",amber,out pp,out pc,out pm);
            details=L("",26,261,586,26,14,sub);
            flipR=Check("Invert roll",26);flipP=Check("Invert pitch",160);
            AddMix();
            remember=Add(new CheckBox{Text="Auto-start on launch",ForeColor=mint,Font=new Font("Segoe UI",14,FontStyle.Bold,GraphicsUnit.Pixel)},402,461,211,28);
            remember.EnabledChanged+=delegate{remember.BackColor=remember.Enabled?bg:Color.FromArgb(130,148,166);};
            flipR.EnabledChanged+=delegate{flipR.BackColor=flipR.Enabled?bg:Color.FromArgb(130,148,166);};
            flipP.EnabledChanged+=delegate{flipP.BackColor=flipP.Enabled?bg:Color.FromArgb(130,148,166);};
            hint=L("",26,493,584,58,15,white);
            connect=B("Start bridge",26,562,182,mint);
            arm=B("Hold neutral",224,562,182,red);
            stop=B("Disconnect",422,562,188,panel);
            foot=L("Minimise to tray. Close to quit.",26,613,584,39,13,sub);
            AddTuning();
            foreach(var group in new[]{edits,mix,air,plan,fx,strength})foreach(var entry in group){
                if(entry==null)continue;
                var input=entry;
                EventHandler contrast=delegate{input.BackColor=input.Enabled?panel:Color.FromArgb(224,231,237);};
                input.EnabledChanged+=contrast;contrast(input,EventArgs.Empty);
            }
            demo.Click+=delegate {lock(r)r.Toggle();RefreshUI();};
            flipR.CheckedChanged+=delegate{ChangeTune();};
            flipP.CheckedChanged+=delegate{ChangeTune();};
            remember.CheckedChanged+=delegate{
                if(setting)return;
                bool on=remember.Checked;
                if(!on)HoldOutput();
                if((on&&!Confirm("Remember automatic motion?","Save the current tuning and start now and on future launches? Neutral packets start immediately. Motion and fans start automatically after steady flight, including after pauses. Keep hardware off for first checks. Ctrl + Alt + F10 holds neutral."))
                   || !SaveValues(on)){
                    setting=true;remember.Checked=!on;setting=false;
                }else if(on){lock(r)r.Start();}
                RefreshUI();
            };
            connect.Click+=delegate {
                if(Confirm("Start automatic flight cues?","The bridge will send neutral now, then start motion and fans automatically in steady flight and after pauses. Check the SRS profile first. Strong pitch, rear yaw, wind and haptics may activate. Keep hardware off for initial checks."))lock(r)r.Start();
                RefreshUI();
            };
            arm.Click+=delegate{HoldOutput();};
            stop.Click+=delegate{
                if(Confirm("Disconnect from SRS?","SRS may switch to the native Falcon profile and move the seat. Power off motion and fans first. Disconnect now?"))StopOutput();
            };
            tray.Icon=Icon;tray.Text=Text;tray.DoubleClick+=delegate{Restore();};
            var menu=new ContextMenuStrip();
            menu.Items.Add("Show bridge",null,delegate{Restore();});
            menu.Items.Add("Hold neutral",null,delegate{HoldOutput();});
            menu.Items.Add("Quit",null,delegate{Close();});
            tray.ContextMenuStrip=menu;
            worker=new Thread(r.Run){IsBackground=true};
            timer.Interval=65;timer.Tick+=delegate{RefreshUI();};
            Shown+=delegate {
#if !OFFLINE
                hot=RegisterHotKey(Handle,1,0x4003,0x79);
#else
                hot=false;
#endif
                foot.Text=(hot?"Ctrl + Alt + F10 holds neutral.":"Stop shortcut unavailable. Use the tray menu.")+"   Minimise to tray. Close to quit.";
                if(remember.Checked && !forcePreview)r.Start();
                if(remember.Checked && forcePreview)saveState.Text="Preview override. Auto-start remains saved.";
                worker.Start(); timer.Start();
            };
            Resize+=delegate{if(WindowState==FormWindowState.Minimized){tray.Visible=true;Hide();}};
            FormClosing+=delegate(object sender,FormClosingEventArgs e){
                if(!closing && e.CloseReason==CloseReason.UserClosing && r.Gate.Mode!=Mode.Preview && r.Filter.Ready){
                    HoldOutput();
                    if(!Confirm("Exit during flight?","Cues are on hold. Closing the bridge may restore native Falcon movement. Switch motion and fans off first. Exit now?")){
                        e.Cancel=true;return;
                    }
                }
                lock(r) {if(r.Gate.Mode!=Mode.Preview){closing=true;r.Gate.End();e.Cancel=true;return;}}
                timer.Stop();r.Quit=true;if(worker.IsAlive)worker.Join(400);
                if(hot)UnregisterHotKey(Handle,1);tray.Visible=false;tray.Dispose();help.Dispose();
            };
            RefreshUI();
        }
        bool Confirm(string title,string body) {
            return MessageBox.Show(this,body,title,MessageBoxButtons.YesNo,MessageBoxIcon.Warning,MessageBoxDefaultButton.Button2)==DialogResult.Yes;
        }
        protected override void WndProc(ref Message m) {
            if(m.Msg==0x312 && m.WParam.ToInt32()==1){HoldOutput();return;}base.WndProc(ref m);
        }
        internal void HoldOutput(){lock(r)r.Gate.Hold();RefreshUI();}
        void StopOutput(){lock(r)r.Gate.End();RefreshUI();}
        void Restore(){Show();WindowState=FormWindowState.Normal;Activate();tray.Visible=false;}
        static string Num(double n){return n.ToString("+0.0;-0.0;0.0");}
        internal void RefreshUI() {
            if(closing && r.Gate.Mode==Mode.Preview){Close();return;}
            lock(r) {
                Mode mode=r.Gate.Mode; bool preview=mode==Mode.Preview, sim=r.DemoOn;
                var f=r.Filter;
                source.Text=sim ? "OFFLINE DEMO" : "FALCON BMS   /   READ ONLY";
                double phase=r.DemoTime%26;
                state.Text=sim ? (phase<2?"Roll right to 60°":phase<6?"Hold 60° bank":phase<10?"Return to level":phase<16?"Left roll through inverted":phase<24?"Inside loop with positive G":"Push below 1 G") : f.State;
                if(r.PitchOn)state.Text=Demo.ClimbPhase(r.DemoTime);
                if(r.PeakOn)state.Text=Demo.PeakPhase(r.DemoTime);
                badge.Text=preview?"PREVIEW   /   UDP OFF":mode==Mode.Active?"SENDING CUES":mode==Mode.Neutral?(r.Gate.Automatic?"AUTO   /   NEUTRAL":"HELD   /   NEUTRAL"):"STOPPING";
                if(mode==Mode.Neutral && (r.Gate.Roll!=0 || r.Gate.Pitch!=0 || !r.Gate.Output.Zero))badge.Text="RETURNING TO ZERO";
                tray.Text="BMS Rate Bridge  |  "+badge.Text;
                badge.ForeColor=preview?mint:mode==Mode.Active?red:amber;
                double x=preview ? f.Roll*(r.FlipR?-1:1):r.Gate.Roll;
                double y=preview ? f.Pitch*(r.FlipP?-1:1):r.Gate.Pitch;
                rr.Text=Num(f.RollRate)+"°/s";pp.Text=Num(f.PitchRate)+"°/s";
                rc.Text=Num(x)+"°";pc.Text=Num(y)+"°";
                rm.Cap=f.Tune.R.Cap+(f.Tune.Air.Limit(f.Tune.R)-f.Tune.R.Cap)*f.Flight.AirMix;
                pm.Cap=f.Tune.Plan.Enabled?f.Tune.Plan.Limit(f.Tune.P):f.Tune.P.Cap;
                rm.Value=x;pm.Value=y;rm.Invalidate();pm.Invalidate();
                string tas=f.Ready?(f.SpeedMps*3.6/1.852).ToString("0.0")+" kt":"—";
                string apiSpeed=preview?"off":r.Gate.SpeedMps.ToString("0.0")+" m/s";
                details.Text="TAS  "+tas+"     /     API speed  "+apiSpeed+"     /     Normal G  "+(f.Ready?f.G.ToString("0.00"):"—")+"     /     Filtered  "+(f.Ready?f.FilteredG.ToString("0.00"):"—");
                double tap=f.Tune.Plan.Enabled?f.Adaptive.Tap:f.Tune.Mix.Sum==0?0:f.Extra.Tap;
                double extraPitch=f.Ready&&f.Tune.Strength.CanShare(f.Tune)?f.Adaptive.PitchAssist:0;
                parts.Text="Requests    ·    Rate "+Num(f.RatePart)+"°    Angle "+Num(f.AnglePart)+"°    G "+Num(f.GPart)+"°    Tap "+Num(tap)+"°"+
                    (extraPitch>.0005?"    Accel "+Num(extraPitch)+"°":"");
                bool edit=r.Editable && !closing;
                foreach(var field in edits)field.Enabled=edit;
                foreach(var field in mix)field.Enabled=edit;
                foreach(var field in fx)field.Enabled=edit;
                foreach(var field in air)field.Enabled=edit;
                adaptive.Enabled=edit;
                for(int i=1;i<plan.Length;i++)plan[i].Enabled=edit&&(i==7||f.Tune.Plan.Enabled);
                classic.Enabled=restore.Enabled=edit;
                var e=f.Extra;var input=e.Source;
                var packet=preview?e.Packet:r.Gate.Output;
                ShowStrengths(f,edit,preview,y,packet.Surge);
                var h=f.Flight;
                var a=f.Adaptive;bool smart=f.Tune.Plan.Enabled;
                sourceTitle.Text=!smart?"LEGACY FORWARD FORCE":!f.Ready?"REQUESTS BEFORE LIMITS":h.AirMix>.999?"AIRBORNE    /    BEFORE LIMITS":h.AirMix>0?"GEAR TRANSITION    /    BEFORE LIMITS":"GEAR DOWN    /    FORWARD FORCE";
                geometry.Text=!f.Ready?"Nose —      ·      Flight path —":String.Format("Nose {0}°     ·     Flight path {1}",Num(f.AngleDeg),a.PathValid?Num(a.Path)+"°":"—");
                angleMeter.Cap=fastMeter.Cap=smart?f.Tune.Plan.Limit(f.Tune.P):f.Tune.P.Cap;
                angleMeter.Value=f.AnglePart;fastMeter.Value=f.RatePart+f.GPart;pushMeter.Value=e.Packet.Surge;
                angleValue.Text=Num(f.AnglePart)+"°";fastValue.Text=Num(f.RatePart+f.GPart)+"°";pushValue.Text=e.Packet.Surge.ToString("+0.00;-0.00;0.00");
                angleMeter.Invalidate();fastMeter.Invalidate();pushMeter.Invalidate();
                accelInfo.Text=!f.Ready?"Values are SRS inputs, not seat angles.":smart&&h.AirMix>.999?
                    String.Format("Speed change {0:+0.00;-0.00;0.00} G    ·    Surge output {1:F2}",a.SpeedG,packet.Surge):
                    String.Format("Forward force {0:+0.00;-0.00;0.00} G    ·    Surge output {1:F2}",e.Forward,packet.Surge);
                climbDemo.Enabled=preview&&!closing&&(!sim||r.PitchOn);
                climbDemo.Text=r.PitchOn?"End pitch demo":"Run pitch demo";
                liveBank.Text=f.Ready?String.Format("Aircraft bank {0:+0.0;-0.0;0.0}°   ·   Lean target {1:+0.0;-0.0;0.0}°",h.BankDeg,h.BankTerm):"Bank lean fades through inverted flight.";
                liveAssist.Text=f.Ready?String.Format("{0}   ·   Surge {1:F2}   ·   Extra +{2:F2}",h.AirMix>.99?"Airborne":h.AirMix>0?"Blending":"Gear / ground",packet.Surge,h.SurgeAdd):"Point to a control for tuning help.";
                interruptions.Text=r.Gate.Interruptions==0?"Automatic returns to neutral   0":String.Format("Neutral ×{0}   ·   {1}   {2}",r.Gate.Interruptions,r.Gate.LastInterruption,r.Gate.LastRecovery>0?r.Gate.LastRecovery.ToString("0.0")+" s":"");
                liveChannels.Text=String.Format("RPM {0:0}   Rear {1:F1}   Sway {2:F2}   Surge {3:F2}   Heave {4:F2}",packet.Rpm,packet.Rear,packet.Sway,packet.Surge,packet.Heave);
                gearInfo.Text=String.Format("Yaw {0:F1}°/s    Gear L/N/R {1:F2} / {2:F2} / {3:F2}",e.YawRate,input.Left,input.Nose,input.Right);
                eventInfo.Text=(input.Vibe?"IVibe on":"IVibe —")+(input.FD2?"   FD2 on":"   FD2 —")+"    "+(input.Ground?"Ground  ":"")+e.LastEvent;
                save.Enabled=reset.Enabled=blendReset.Enabled=edit;
                demo.Text=sim?"End demo":"Run offline demo";
                demo.Enabled=preview && !closing;flipR.Enabled=flipP.Enabled=edit;
                remember.Enabled=!sim&&!closing&&(edit||remember.Checked);
                connect.Enabled=edit&&!sim;
                connect.Text=preview?"Start bridge":"Resume auto";
                arm.Enabled=!preview && r.Gate.Automatic && !closing;
                stop.Enabled=!preview && edit;
                hint.Text=r.PeakOn?"Offline peak demo. Try Share peaks during the pull and level acceleration. The combined estimate is a model of SRS inputs. UDP is off.":
                    r.PitchOn?"Offline pitch demo. Watch the nose and flight path. Speed rises first, then the climb leads on the second pass. UDP is off.":
                    sim?"Offline demo. No packets can be sent. The bank, roll and loop sequence repeats every 26 seconds.":
                    preview?(r.Error!=""?r.Error:"Try Run peak demo on the SRS tab. Test with hardware off. Start the bridge before Falcon. Auto can resume after pauses."):
                    mode==Mode.Neutral?(r.Gate.Automatic?"Waiting for steady flight. Cues and wind will start automatically. Check API → BMS Rate Bridge in SRS.":"Automatic output is held. Resume auto restarts the flight checks. Disconnect may restore native Falcon motion."):
                    mode==Mode.Active?"Automatic output is live. Hold neutral before leaving the seat. UDP cannot confirm the selected SRS profile.":
                    "Returning all cues to zero before disconnecting.";
            }
        }
    }
    static class Program {
        [STAThread] public static void Main(string[] args) {
            bool first;
            using(var single=new Mutex(true,@"Local\BmsRateBridge_1",out first)) {
                if(!first){MessageBox.Show("A bridge is already open. Power off motion and wind hardware before switching versions. Exit the old bridge from the tray before starting v5.4.");return;}
                Application.EnableVisualStyles();Application.SetCompatibleTextRenderingDefault(false);
                Application.Run(new Window(Array.IndexOf(args,"--preview")>=0 || (Control.ModifierKeys & Keys.Shift)!=0));
            }
        }
    }
}
