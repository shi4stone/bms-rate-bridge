using System;
using System.IO;
using System.IO.MemoryMappedFiles;
namespace FalconRates {
    // All settings are local to the bridge. No controller or SRS configuration access.
    public sealed class Channels {
        // RPM, heave mode (0 off/1 dynamic/2 raw), yaw angle cue, yaw via rear TL,
        // lateral and longitudinal G gain, gear/touchdown, stores, hits, bumps, pitch taps.
        public readonly int Rpm,Heave,Yaw,Rear,Sway,Surge,Landing,Weapons,Damage,Bumps,Taps;
        public static readonly Channels H3=new Channels(1,1,1,0,65,45,70,60,65,45,55);
        public static readonly Channels Off=new Channels(0,0,0,0,0,0,0,0,0,0,0);
        public Channels(params int[] n){
            if(n.Length!=11)throw new FormatException();
            for(int i=0;i<n.Length;i++)if(n[i]<0||n[i]>(i==1?2:i==0||i==2?1:100))throw new FormatException();
            Rpm=n[0];Heave=n[1];Yaw=n[2];Rear=n[3];Sway=n[4];Surge=n[5];Landing=n[6];Weapons=n[7];Damage=n[8];Bumps=n[9];Taps=n[10];
        }
        public override string ToString(){return String.Join(",",Rpm,Heave,Yaw,Rear,Sway,Surge,Landing,Weapons,Damage,Bumps,Taps);}
        public static Channels Parse(string line){return new Channels(Array.ConvertAll(line.Split(','),int.Parse));}
    }
    public struct Sensors {
        public float North,East,Down,Rpm,Nose,Left,Right,Gear,Bump,DamageForce;
        public bool Ground,Vibe,Fire,Paused,Ended,FD2;
        public byte AA,AG,Bomb,Flare,Chaff,Bullets;
        public int Collision;
        public uint Hit;
        public static Sensors FromPrimary(MemoryMappedViewAccessor m){
            var s=new Sensors();
            s.North=m.ReadSingle(12);s.East=m.ReadSingle(16);s.Down=m.ReadSingle(20);
            s.Rpm=m.ReadSingle(84);s.Gear=m.ReadSingle(92);
            s.Ground=(m.ReadUInt32(108)&0x10)!=0 || (m.ReadUInt32(128)&0x4001000)!=0;
            s.Nose=m.ReadSingle(140);s.Left=m.ReadSingle(144);s.Right=m.ReadSingle(148);
            return s;
        }
    }
    public sealed class OptionalMaps {
        readonly string vibe,second;
        double nextV,next2;
        public OptionalMaps(string main){
            bool real=main==BmsReader.Name;
            vibe=real?"FalconIntellivibeSharedMemoryArea":main+"-Vibe";
            second=real?"FalconSharedMemoryArea2":main+"-FD2";
        }
        public void Read(ref Sensors s,double t){
            if(t>=nextV)try{
                using(var f=MemoryMappedFile.OpenExisting(vibe,MemoryMappedFileRights.Read))
                using(var m=f.CreateViewAccessor(0,52,MemoryMappedFileAccess.Read)){
                    // IVibeData.h, default C++ alignment. Reject inactive or malformed data.
                    if(m.ReadByte(15)==1 && m.ReadByte(12)<=1 && m.ReadByte(16)<=1 && m.ReadByte(17)<=1){
                        s.AA=m.ReadByte(0);s.AG=m.ReadByte(1);s.Bomb=m.ReadByte(2);
                        s.Flare=m.ReadByte(3);s.Chaff=m.ReadByte(4);s.Bullets=m.ReadByte(5);
                        s.Collision=m.ReadInt32(8);s.Fire=m.ReadByte(12)==1;
                        s.Ended=m.ReadByte(13)==1||m.ReadByte(14)==1||m.ReadByte(20)==1;
                        s.Paused=m.ReadByte(16)==1||m.ReadByte(17)==1;
                        s.Ground|=m.ReadByte(19)==1;
                        s.DamageForce=m.ReadSingle(44);s.Hit=m.ReadUInt32(48);s.Vibe=true;
                    }
                }
            }catch(Exception){nextV=t+1;}
            if(t>=next2)try{
                using(var f=MemoryMappedFile.OpenExisting(second,MemoryMappedFileRights.Read))
                using(var m=f.CreateViewAccessor(0,1032,MemoryMappedFileAccess.Read)){
                    int version=m.ReadInt32(76);float bump=m.ReadSingle(1028);
                    if(version>=10 && version<=24 && bump>=0 && bump<=1){s.Bump=bump;s.FD2=true;}
                }
            }catch(Exception){next2=t+1;}
        }
    }
    public struct Extra {
        public float Rpm,Yaw,Rear,Sway,Heave,Surge;
        public bool Valid {get{return Rpm>=0 && Rpm<=12000 && Math.Abs(Yaw)<=10.001 && Math.Abs(Rear)<=2.0 && Math.Abs(Sway)<=3.001 && Math.Abs(Heave)<=10.001 && Math.Abs(Surge)<=3.001;}}
        public void Pack(byte[] data){
            if(!Valid)throw new ArgumentOutOfRangeException("extra");
            BitConverter.GetBytes(Rpm).CopyTo(data,164);
            BitConverter.GetBytes(10300f).CopyTo(data,168);
            BitConverter.GetBytes(Yaw).CopyTo(data,184);
            BitConverter.GetBytes(Rear).CopyTo(data,188);
            BitConverter.GetBytes(Sway).CopyTo(data,192);
            BitConverter.GetBytes(Heave).CopyTo(data,196);
            BitConverter.GetBytes(Surge).CopyTo(data,200);
        }
        static float Follow(float a,float b,double step){return (float)(a+Math.Max(-step,Math.Min(step,b-a)));}
        public void Move(Extra target,double gain,double dt){
            double d=Math.Max(0,Math.Min(.05,dt));float g=(float)gain;
            Rpm=target.Rpm*g;
            Yaw=Follow(Yaw,target.Yaw*g,d*22);Rear=Follow(Rear,target.Rear*g,d*22);
            Sway=Follow(Sway,target.Sway*g,d*7);Surge=Follow(Surge,target.Surge*g,d*7);
            Heave=Follow(Heave,target.Heave*g,d*24);
        }
        public bool Zero {get{return Rpm==0&&Yaw==0&&Rear==0&&Sway==0&&Heave==0&&Surge==0;}}
    }
    public sealed class Effects {
        public Extra Packet;
        public Sensors Source;
        public double YawRate,Side,Forward,Tap,EventLevel;
        double slowG=1,quickG=1,onset=-10,strength,until,previousGround=-10,gunTime=-10;
        bool quickImpact;
        public string LastEvent="";
        public bool Busy(double t){return t-onset<.30;}
        static double Clamp(double x,double m){return double.IsNaN(x)||double.IsInfinity(x)?0:Math.Min(m,Math.Max(-m,x));}
        static bool Increment(byte a,byte b){int k=(a-b+256)%256;return k>0&&k<=64;}
        void Pulse(string kind,double size,double t,bool quick=false){
            if(size<=0)return;
            LastEvent=kind;until=t+1.5;
            if(t-onset<.15 && size<strength)return;
            onset=t;strength=Math.Min(1,size);quickImpact=quick;
        }
        public void Reset(){
            Source=new Sensors();Packet=new Extra();Tap=EventLevel=YawRate=Side=Forward=0;
            onset=gunTime=previousGround=-10;until=strength=0;slowG=quickG=1;LastEvent="";quickImpact=false;
        }
        public void Begin(Attitude a){Reset();Source=a.Sensors;slowG=quickG=a.NormalG;}
        public void Update(Attitude a,Attitude prev,double dt,double yaw,double t,Channels c,bool ready){
            Sensors s=a.Sensors,old=prev.Sensors; Source=s;
            if(t>until)LastEvent="";
            double alpha=1-Math.Exp(-dt/.13);
            YawRate+=alpha*(Clamp(yaw,120)-YawRate);
            // NED acceleration minus gravity, rotated into forward/right aircraft axes.
            double n=(s.North-old.North)/(dt*32.174),e=(s.East-old.East)/(dt*32.174);
            double down=(s.Down-old.Down)/(dt*32.174)-1;
            double u=n*Math.Cos(a.Yaw)+e*Math.Sin(a.Yaw),v=e*Math.Cos(a.Yaw)-n*Math.Sin(a.Yaw);
            double forward=u*Math.Cos(a.Pitch)-down*Math.Sin(a.Pitch);
            double side=v*Math.Cos(a.Roll)+(u*Math.Sin(a.Pitch)+down*Math.Cos(a.Pitch))*Math.Sin(a.Roll);
            if(!(n*n+e*e+down*down<400))forward=side=0;
            Forward+=alpha*(Clamp(forward,3)-Forward);
            Side+=alpha*(Clamp(side,3)-Side);
            slowG+=(1-Math.Exp(-dt/.32))*(a.NormalG-slowG);
            quickG+=(1-Math.Exp(-dt/.032))*(a.NormalG-quickG);
            if(ready){
                if(s.Ground&&!old.Ground && t-previousGround>1){
                    double fall=old.Down>=0&&old.Down<200?old.Down:0;
                    Pulse("Touchdown",(.42+Math.Min(.58,fall/20))*c.Landing/100,t,true);previousGround=t;
                }
                if((s.Gear>.98&&old.Gear<=.98)||(s.Gear<.02&&old.Gear>=.02))Pulse("Gear lock",c.Landing*.004,t);
                if(s.Ground && s.FD2 && old.FD2 && s.Bump>.05 && old.Bump<=.05)Pulse("Runway",s.Bump*c.Bumps*.01,t);
                if(s.Vibe && old.Vibe){
                    if((s.Fire||Increment(s.Bullets,old.Bullets)) && t-gunTime>.14){Pulse("Gun",c.Weapons*.004,t);gunTime=t;}
                    if(Increment(s.Flare,old.Flare)||Increment(s.Chaff,old.Chaff))Pulse("Countermeasures",c.Weapons*.002,t);
                    if(Increment(s.Bomb,old.Bomb))Pulse("Bomb release",c.Weapons*.006,t);
                    if(Increment(s.AA,old.AA)||Increment(s.AG,old.AG))Pulse("Missile / rocket",c.Weapons*.009,t);
                    if(s.Collision>old.Collision)Pulse("Collision",c.Damage*.01,t,true);
                    if(s.Hit!=0&&s.Hit!=old.Hit)Pulse("Damage",c.Damage*.01,t,true);
                }
            }
            double age=t-onset;
            // Do not wait for a second flight sample to begin an impact.
            // Start the rising edge at a modest non-zero value. Preserve the
            // original envelope from 12 ms onward, including peak and decay.
            if(quickImpact && age>=0 && age<.012)age=.012;
            EventLevel=age>=0&&age<.30?strength*Math.Sin(age*2*Math.PI*6)*Math.Exp(-age*10):0;
            Tap=c.Taps*.025*EventLevel;
            double turn=Clamp(YawRate/25,1);
            double vertical=c.Heave==2?a.NormalG:c.Heave==1?Clamp(quickG-slowG,1.3):0;
            Packet=new Extra{
                Rpm=c.Rpm>0 && s.Rpm>=0 && s.Rpm<=120?s.Rpm*100:0,
                Yaw=(float)(turn*c.Yaw*10),Rear=(float)(turn*c.Rear*.02),
                Sway=(float)(Side*c.Sway*.01),Surge=(float)(Forward*c.Surge*.01),
                Heave=(float)Clamp(vertical+EventLevel,c.Heave==2?10:1.75)
            };
        }
    }
}

