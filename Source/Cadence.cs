#if OFFLINE
using System;
using System.IO;
using System.Threading;
using System.Net;
using System.Net.Sockets;
using System.IO.MemoryMappedFiles;
using System.Globalization;
using FalconRates;
// Compiled only with the private mapping and port guard. This probe cannot use SRS.
class Cadence {
    static void Check(bool test,string msg){if(!test)throw new Exception(msg);}
    static int Main(string[] args){
        Thread.CurrentThread.CurrentCulture=CultureInfo.InvariantCulture;
        string folder=args[0];
        var r=new Runner();
        Check(r.Mapping.StartsWith("BMS_TEST_")&&r.Mapping!=BmsReader.Name,"not isolated");
#if V51
        r.SetTune(Tuning.Load(args[1]));
#else
        r.SetTune(Tuning.H3Flight);
#endif
        using(var file=new StreamWriter(Path.Combine(folder,"packet-cadence.csv")))
        using(var rx=new UdpClient(AddressFamily.InterNetwork))
        using(var mm=MemoryMappedFile.CreateNew(r.Mapping,1024))
        using(var view=mm.CreateViewAccessor())
        using(var iv=MemoryMappedFile.CreateNew(r.Mapping+"-Vibe",52))
        using(var status=iv.CreateViewAccessor()){
            rx.ExclusiveAddressUse=true;
            rx.Client.Bind(new IPEndPoint(IPAddress.Loopback,0));
            r.Port=((IPEndPoint)rx.Client.LocalEndPoint).Port;
            Check(r.Port>=49152,"local capture only");
            var ep=new IPEndPoint(IPAddress.Loopback,0);
            rx.Client.ReceiveTimeout=1500;
            view.Write(232,0x80000000u);view.Write(60,1f);view.Write(84,91f);
            view.Write(56,900f);view.Write(12,900f);
            status.Write(15,(byte)1);
            var worker=new Thread(r.Run){IsBackground=true};
            double start=r.Now;
            var input=new Thread(delegate(){
                int n=-1;
                while(!r.Quit){
                    double t=r.Now-start;
                    int j=(int)(t*60);
                    if(j!=n){
                        n=j;
                        double z=n/60.0;
                        double bank=60*(Math.Min(1,Math.Max(0,z-3.5))-Math.Min(1,Math.Max(0,z-7.9)));
                        double accel=Math.Min(3,Math.Max(0,z-3.6));
                        lock(r){
                            view.Write(0,(float)(900*z));view.Write(40,(float)(bank*Attitude.D));
                            view.Write(12,(float)(900+accel*32.174*.25));
                            status.Write(16,(byte)(z>=9.6?1:0));
                        }
                    }
                    Thread.Sleep(1);
                }
            }){IsBackground=true};
            file.WriteLine("local_s,interval_ms,roll_cue,pitch_cue,yaw_cue,surge,speed_m_s");
            int count=0,held=0,zero=0;double last=0,peak=0,maxSurge=0,steady=0;
            r.Start();worker.Start();input.Start();
            try{
                while(r.Now-start<10.55){
                    var data=rx.Receive(ref ep);
                    double t=r.Now-start;
                    Check(data.Length==236&&ep.Address.Equals(IPAddress.Loopback),"wrong packet");
                    Func<int,float> get=i=>BitConverter.ToSingle(data,i);
                    double roll=get(180),s=get(200),p=get(176),v=get(160);
                    double dt=last<=0?0:1000*(t-last);last=t;
                    file.WriteLine("{0:F6},{1:F3},{2:F6},{3:F6},{4:F6},{5:F6},{6:F3}",t,dt,roll,p,get(184),s,v);
                    count++;
                    if(t<1.95)Check(v==0&&p==0&&roll==0&&s==0,"early movement");
                    if(t>=3.3&&t<9.5)Check(v>270,"drop in active flight");
                    if(t>=3.5&&t<7.7)peak=Math.Max(roll,peak);
                    if(t>=7.0&&t<7.8){steady+=roll;held++;if(held==10)File.WriteAllBytes(Path.Combine(folder,"bank.bin"),data);}
                    if(t>=5.6&&t<6.55){maxSurge=Math.Max(s,maxSurge);if(t<5.64)File.WriteAllBytes(Path.Combine(folder,"acceleration.bin"),data);}
                    if(t>=10.3){for(int k=160;k<=200;k+=4)if(k!=168)Check(get(k)==0,"neutral after explicit pause");zero++;}
                }
            }finally{r.Quit=true;worker.Join(1000);input.Join(1000);}
            Check(held>=20&&count>=390&&zero>6&&peak>15,"missing samples");
#if V51
            Check(Math.Abs(steady/held)<.08 && maxSurge>.18 && maxSurge<.23,"v5.1 hold");
#else
            Check(steady/held>3.25 && steady/held<4.2 && maxSurge>.97 && maxSurge<=1.00001 && peak<=18.001,"v5.4 hold");
#endif
            Console.WriteLine("PASS  "+count+" local packets. 60 degree bank hold mean "+(steady/held).ToString("F3")+", max surge during acceleration "+maxSurge.ToString("F3")+", peak roll "+peak.ToString("F3")+", full neutral tail "+zero+".");
        }
        return 0;
    }
}
#endif

