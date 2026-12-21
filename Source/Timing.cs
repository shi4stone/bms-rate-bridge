using System;
using System.Runtime.InteropServices;
using System.Threading;
namespace FalconRates {
    // Per-worker, unnamed one-shot timer. Never change the system timer resolution
    // or elevate thread priority. Keep the 50 Hz packet schedule on older Windows too.
    internal sealed class WorkerTimer : IDisposable {
        [DllImport("kernel32.dll",CharSet=CharSet.Unicode,ExactSpelling=true)]
        static extern IntPtr CreateWaitableTimerExW(IntPtr attributes,string name,uint flags,uint access);
        [DllImport("kernel32.dll")]
        static extern bool SetWaitableTimer(IntPtr h,ref long due,int period,IntPtr callback,IntPtr state,bool resume);
        [DllImport("kernel32.dll")] static extern uint WaitForSingleObject(IntPtr h,uint timeout);
        [DllImport("kernel32.dll")] static extern bool CloseHandle(IntPtr h);
        IntPtr timer;
        public WorkerTimer(){
            try {timer=CreateWaitableTimerExW(IntPtr.Zero,null,2,0x00100002);}
            catch(EntryPointNotFoundException){timer=IntPtr.Zero;}
        }
        public void Delay(double untilNextSend){
            if(timer!=IntPtr.Zero){
                long due=-(long)(Math.Min(.006,Math.Max(.0008,untilNextSend))*10000000);
                if(SetWaitableTimer(timer,ref due,0,IntPtr.Zero,IntPtr.Zero,false)&&WaitForSingleObject(timer,20)==0)return;
                Dispose();
            }
            Thread.Sleep(6);
        }
        public void Dispose(){
            if(timer!=IntPtr.Zero){CloseHandle(timer);timer=IntPtr.Zero;}
        }
    }
}
