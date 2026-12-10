/** @file ReceiverChecks.cs @brief 接收端模拟校验，所有事务仅在内存中执行，不构造串口对象。 */
using System;
using System.IO;
using System.Linq;

namespace Eastway.Radio
{
    /** @brief 只接受 7 字节配置区访问，任何密钥访问、非预期读写或应答顺序均失败。 */
    internal sealed class FakeReceiver : IExchange
    {
        internal byte[] Data={0x12,0x34,8,0x82,0xFC,32,0xFD};
        internal string Type="DEVTYPE=E22-400T22U";
        internal string Fault;
        internal int Reads, Writes;
        public string QueryDeviceType() { return Type; }

        public byte[] Exchange(byte[] request)
        {
            if(request.SequenceEqual(new byte[]{0xC1,0x80,7}))
                return new byte[]{0xC1,0x80,7,0,0x22,1,22,4,0,0};
            if(request[1]!=0 || request[2]!=7) throw new Exception("unexpected register range");
            if(request[0]==0xC1 && request.Length==3) {
                Reads++;
                if(Reads==2 && Fault=="stale") Data[5]=29;
            } else if(request[0]==0xC0 && request.Length==10 && Reads==2 && Writes==0) {
                Writes++; Data=request.Skip(3).ToArray();
            } else throw new Exception("unexpected transaction");
            byte[] reply=new byte[]{0xC1,0,7}.Concat(Data).ToArray();
            if((Fault=="ack" && request[0]==0xC0) || (Fault=="verify" && Reads==3)) reply[4]^=1;
            return reply;
        }
    }

    /** @brief 验证参数约束、设备识别、写前复查和写后回读。 */
    internal static class ReceiverChecks
    {
        private static int count;
        private static void Check(bool ok,string name)
        {
            if(!ok) throw new Exception(name);
            count++;
        }

        private static void Reject<T>(Action action,string name) where T:Exception
        {
            try { action(); }
            catch(T) { Check(true,name); return; }
            throw new Exception("accepted "+name);
        }

        private static ReceiverOptions Options(string arguments)
        {
            return ReceiverOptions.Parse(arguments.Split(new[]{' '},StringSplitOptions.RemoveEmptyEntries));
        }

        internal static void Main()
        {
            const string normal="--port COM5 --receiver A --channel 23";
            foreach(string invalid in new[]{"",normal+" --channel 26",normal+" --apply --apply",
                normal+" --air 19.2",normal+" --key 1",normal+" --applY",normal.Replace("COM5","auto"),
                normal.Replace(" A "," C "),normal.Replace("23","24"),normal+" --air"}) {
                Reject<ArgumentException>(()=>Options(invalid),"invalid options");
            }
            foreach(string receiver in new[]{"A","B"}) {
                foreach(int channel in new[]{23,26,29,32}) {
                    foreach(string air in new[]{""," --air 4.8"," --air 9.6"}) {
                        var fake=new FakeReceiver();
                        string command="--port com7 --receiver "+receiver+" --channel "+channel+air;
                        var options=Options(command);
                        var old=(byte[])fake.Data.Clone();
                        var expected=new byte[]{0,(byte)(receiver=="A"?1:2),0,(byte)(air==" --air 4.8"?0x63:0x64),0x19,(byte)channel,0x0D};
                        var preview=new StringWriter();
                        ReceiverSetup.Run(fake,options,preview);
                        Check(fake.Reads==1 && fake.Writes==0 && fake.Data.SequenceEqual(old),"preview is read only");
                        Check(preview.ToString().Contains(BitConverter.ToString(expected)) && preview.ToString().Contains("--apply"),"preview target");
                        Check(!options.Apply && options.Port=="COM7","explicit port");
                    }
                }
            }
            var apply=Options(normal+" --apply");
            var sim=new FakeReceiver();
            var report=new StringWriter();
            ReceiverSetup.Run(sim,apply,report);
            Check(sim.Reads==3 && sim.Writes==1 && sim.Data.SequenceEqual(new byte[]{0,1,0,0x64,0x19,23,0x0D}),
                  "persistent write, preserved bits, key outside written range, independent verification");
            Check(report.ToString().Contains("持久化"),"explicit write notice");
            sim.Reads=0; sim.Writes=0;
            ReceiverSetup.Run(sim,apply,TextWriter.Null);
            Check(sim.Reads==2 && sim.Writes==0,"unchanged does not rewrite");
            foreach(string model in new[]{"DEVTYPE=E22-400T30D","DEVTYPE=unsupported",""}) {
                var other=new FakeReceiver {Type=model};
                Reject<InvalidDataException>(()=>ReceiverSetup.Run(other,apply,TextWriter.Null),"unconfirmed receiver model");
                Check(other.Writes==0,"unconfirmed model never written");
            }
            foreach(string fault in new[]{"stale","ack","verify"}) {
                var broken=new FakeReceiver {Fault=fault};
                Reject<InvalidDataException>(()=>ReceiverSetup.Run(broken,apply,TextWriter.Null),fault);
                Check(broken.Writes==(fault=="stale"?0:1),"no write on changed baseline, no repeat after mismatch");
            }
            Console.WriteLine("Receiver simulation PASS ({0} checks, no serial access)",count);
        }
    }
}
