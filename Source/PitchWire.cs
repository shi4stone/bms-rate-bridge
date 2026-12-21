#if OFFLINE
using System;
using System.IO;
using System.IO.MemoryMappedFiles;
using System.Net;
using System.Net.Sockets;
using System.Threading;
using System.Globalization;
using FalconRates;

// Exercise the complete shared-memory reader, timer, gate and packet sender.
// Both endpoints are private. The OFFLINE build rejects the live SRS port.
class PitchWire {
    static void Check(bool ok,string reason){if(!ok)throw new Exception(reason);}
    static void Main(string[] args){
        Thread.CurrentThread.CurrentCulture=CultureInfo.InvariantCulture;
        string folder=args[0];
        bool peaks=args.Length>1&&args[1]=="peaks";
        string name=peaks?"shared":"pitch";
        var r=new Runner();
        Check(r.Mapping.StartsWith("BMS_TEST_")&&r.Mapping!=BmsReader.Name,"isolated mapping");
        r.SetTune(peaks?Tuning.H3(new MotionMix(1,18,15,5,40,28,100,1)):Tuning.H3Flight);
        using(var file=new StreamWriter(Path.Combine(folder,name+"-cadence.csv")))
        using(var raw=new BinaryWriter(File.Create(Path.Combine(folder,name+"-packets.bin"))))
        using(var rx=new UdpClient(AddressFamily.InterNetwork))
        using(var main=MemoryMappedFile.CreateNew(r.Mapping,1024))
        using(var m=main.CreateViewAccessor())
        using(var iv=MemoryMappedFile.CreateNew(r.Mapping+"-Vibe",52))
        using(var status=iv.CreateViewAccessor()){
            rx.ExclusiveAddressUse=true;
            rx.Client.Bind(new IPEndPoint(IPAddress.Loopback,0));
            r.Port=((IPEndPoint)rx.Client.LocalEndPoint).Port;
            Check(r.Port>=49152,"local capture only");
            var ep=new IPEndPoint(IPAddress.Loopback,0);
            rx.Client.ReceiveTimeout=1800;
            m.Write(232,0x80000000u);m.Write(60,1f);m.Write(84,84f);
            status.Write(15,(byte)1);
            double start=r.Now;
            var worker=new Thread(r.Run){IsBackground=true};
            var input=new Thread(delegate(){
                int n=-1;
                while(!r.Quit){
                    int j=(int)((r.Now-start)*60);
                    if(n!=j){
                        n=j;
                        // Extend level flight so that a full second of unaccelerated
                        // flight can be inspected with the gate already active.
                        double t=n/60.0;
                        var a=peaks?Demo.Peaks(t):Demo.Climb(Math.Max(0,t-1.6));
                        lock(r){
                            m.Write(0,(float)(520*t));m.Write(36,(float)a.Pitch);m.Write(56,a.TrueFps);
                            m.Write(12,a.Sensors.North);m.Write(16,a.Sensors.East);m.Write(20,a.Sensors.Down);
                            m.Write(60,a.NormalG);status.Write(16,(byte)(t>=(peaks?24.0:17.8)?1:0));
                        }
                    }
                    Thread.Sleep(1);
                }
            }){IsBackground=true};
            file.WriteLine("local_s,interval_ms,speed_m_s,pitch_cue,surge,roll_cue,heave");
            int count=0,level=0,acc=0,together=0,climb=0,zero=0;
            double prior=0;
            r.Start();worker.Start();input.Start();
            try{
                while(r.Now-start<(peaks?25.15:18.95)){
                    var data=rx.Receive(ref ep);
                    double t=r.Now-start;
                    Check(data.Length==236&&ep.Address.Equals(IPAddress.Loopback),"wrong packet");
                    Func<int,float> get=i=>BitConverter.ToSingle(data,i);
                    double v=get(160),p=get(176),s=get(200),delta=prior<=0?0:1000*(t-prior);
                    file.WriteLine("{0:F6},{1:F3},{2:F6},{3:F6},{4:F6},{5:F6},{6:F6}",t,delta,v,p,s,get(180),get(196));
                    raw.Write(data);count++;prior=t;
                    if(t<1.95)Check(v==0&&p==0&&s==0,"early movement");
                    Check(.9*Math.Min(1,Math.Abs(p)/16)+Math.Abs(s)*(s<0?.25:.75)<=1.00001,"weighted packet budget "+t);
                    if(peaks){
                        if(t>3.4&&t<23.9)Check(v>150&&get(180)==0,"unexpected idle or bank "+t);
                        if(t>4.5&&t<5.9){Check(Math.Abs(p-16)<.005&&Math.Abs(s-.1/.75)<.002,"shared pull "+t);level++;}
                        if(t>11.1&&t<12.85){Check(Math.Abs(p-4/.9)<.02&&Math.Abs(s-1)<.002,"shared acceleration "+t+" "+p+" "+s);acc++;}
                        if(t>19.3&&t<19.95){Check(Math.Abs(p-11.2/.9)<.04&&Math.Abs(s)<.001,"climb "+t);climb++;}
                        if(t>22.3&&t<23.85){Check(Math.Abs(p-11.2/.9)<.02&&Math.Abs(s-.4)<.004,"mixed "+t);together++;}
                        if(t>=24.7){for(int k=160;k<=200;k+=4)if(k!=168)Check(get(k)==0,"non-neutral shared tail");zero++;}
                        continue;
                    }
                    if(t>3.5&&t<17.7)Check(v>150&&get(180)==0,"unexpected idle or bank "+t);
                    if(t>3.5&&t<4.4){Check(Math.Abs(p)<.005&&Math.Abs(s)<.001,"false AoA cue "+t);level++;}
                    if(t>6.3&&t<7.5){Check(Math.Abs(p)<.005&&s>.93&&s<=1.00001,"level push "+t);acc++;}
                    if(t>=7.6&&t<17.7)Check(.9*p/16+.75*s>.55,"handoff gap "+t);
                    if(t>13.6&&t<14.5){Check(Math.Abs(p-11.2/.9)<.08&&s>.30&&s<.40,"mixed push "+t);together++;}
                    if(t>16.2&&t<17.65){Check(Math.Abs(p-11.2/.9)<.01&&Math.Abs(s)<.001,"steady hold "+t);climb++;}
                    if(t>=18.5){for(int k=160;k<=200;k+=4)if(k!=168)Check(get(k)==0,"non-neutral paused packet");zero++;}
                }
            }finally{r.Quit=true;worker.Join(1000);input.Join(1000);}
            if(peaks){
                Check(level>55&&acc>60&&together>55&&climb>20&&zero>12,"insufficient shared plateaus");
                Console.WriteLine("PASS  "+count+" private sharing packets. Pull "+level+", level acceleration "+acc+", climb plus acceleration "+together+", steady climb "+climb+", paused neutral tail "+zero+".");
                return;
            }
            Check(level>25&&acc>40&&together>25&&climb>55&&zero>12,"insufficient plateaus");
            Console.WriteLine("PASS  "+count+" private pitch packets. Level nose-up neutral "+level+", level acceleration "+acc+", climb plus acceleration "+together+", steady climb "+climb+", paused neutral tail "+zero+".");
        }
    }
}
#endif
