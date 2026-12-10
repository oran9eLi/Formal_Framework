/** @file ReceiverSetup.cs @brief 课堂 E22-400T22U 接收端配置。复用现有协议，只在明确指定 --apply 时写入。 */
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text;
using System.Text.RegularExpressions;

namespace Eastway.Radio
{
    /** @brief 单次配置请求。串口、接收端及分组信道都必须显式指定。 */
    internal sealed class ReceiverOptions
    {
        internal string Port;
        internal int Address;
        internal int Channel;
        internal int Air = 4;  /**< 4 为 9.6 kbps，3 为 4.8 kbps。 */
        internal bool Apply;

        /** @brief 在打开端口之前拒绝重复、缺失和越界参数。 */
        internal static ReceiverOptions Parse(string[] args)
        {
            var result = new ReceiverOptions();
            var seen = new HashSet<string>();
            for(int i=0; i<args.Length; i++) {
                string flag = args[i];
                if(!seen.Add(flag)) throw new ArgumentException("参数重复 " + flag);
                if(flag=="--apply") { result.Apply=true; continue; }
                if(++i>=args.Length) throw new ArgumentException("缺少参数值 " + flag);
                string value = args[i].ToUpperInvariant();
                switch(flag) {
                    case "--port":
                        if(!Regex.IsMatch(value, @"\ACOM[1-9][0-9]{0,3}\z"))
                            throw new ArgumentException("请指定 Windows 串口名，例如 COM5。");
                        result.Port=value; break;
                    case "--receiver":
                        if(value!="A" && value!="B") throw new ArgumentException("接收端只能选择 A 或 B。");
                        result.Address=value=="A" ? 1 : 2; break;
                    case "--channel":
                        if(value!="23" && value!="26" && value!="29" && value!="32")
                            throw new ArgumentException("信道只能选择 23、26、29 或 32。");
                        result.Channel=Int32.Parse(value); break;
                    case "--air":
                        if(value!="9.6" && value!="4.8") throw new ArgumentException("空速只能选择 9.6 或 4.8 kbps。");
                        result.Air=value=="9.6" ? 4 : 3; break;
                    default: throw new ArgumentException("未知参数 " + flag);
                }
            }
            if(result.Port==null || result.Address==0 || result.Channel==0)
                throw new ArgumentException("必须指定 --port、--receiver 和 --channel。");
            return result;
        }
    }

    /** @brief 在独占的配置会话中预览或持久化接收端参数。 */
    internal static class ReceiverSetup
    {
        private const string Usage =
            "ReceiverSetup.exe --port COM5 --receiver A|B --channel 23|26|29|32 [--air 9.6|4.8] [--apply]\n" +
            "请先将 E22-400T22U 切换到配置模式。默认只读预览，空速默认 9.6 kbps。\n" +
            "--apply 会持久化写入模块并独立回读，保留原通信密钥。完成后请切回正常工作模式。";

        /** @brief 只对确认为 USB 22U 的设备编码，保留专属保留位及原密钥。 */
        internal static byte[] Target(DeviceSnapshot device, ReceiverOptions options)
        {
            if(device.Model!=Model.Usb22)
                throw new InvalidDataException("未能确认 E22-400T22U 型号，已停止配置。");
            var settings=Settings.Decode(device.Data,device.Model);
            settings.Address=options.Address;
            settings.Network=0;
            settings.Channel=options.Channel;
            settings.Baud=3; settings.Parity=0; settings.Air=options.Air;
            settings.Packet=0; settings.Power=1;  // 22U 的 240 B 分包和 17 dBm 档。
            settings.Fixed=false; settings.Relay=false; settings.Lbt=false;
            settings.AppendRssi=false; settings.Noise=false; settings.SoftwareMode=false;
            return settings.Encode(device.Data,device.Model);
        }

        /** @brief 使用与产品工具相同的写前复读、应答核对和独立读回校验。 */
        internal static void Run(IExchange link, ReceiverOptions options, TextWriter output)
        {
            DeviceSnapshot initial=Radio.Inspect(link);
            byte[] target=Target(initial,options);
            output.WriteLine("E22-400T22U 当前寄存器  " + BitConverter.ToString(initial.Data));
            output.WriteLine("接收端 {0}  地址 {1}  信道 {2}  NETID 0  空速 {3} kbps",
                options.Address==1 ? "A" : "B", options.Address, options.Channel, options.Air==4 ? "9.6" : "4.8");
            output.WriteLine("目标寄存器  " + BitConverter.ToString(target));
            output.WriteLine("UART 9600 8N1，透明传输，240 B 分包，17 dBm。关闭中继、LBT、附加 RSSI、噪声读取及软件切换模式。");
            output.WriteLine("通信密钥只写，本工具保留原值，无法核验两端密钥是否相同。");
            bool unchanged=initial.Data.SequenceEqual(target);
            if(!options.Apply) {
                output.WriteLine(unchanged ? "只读核对通过，当前参数与目标一致。" : "只读预览，尚未写入。指定 --apply 才会持久化写入模块。");
                return;
            }
            if(!unchanged) output.WriteLine("已指定 --apply，即将持久化写入接收端参数并独立回读。");
            output.Flush();
            byte[] actual=Radio.WriteVerified(link,initial.Model,initial.Data,target,null);
            output.WriteLine(unchanged ? "复读一致，无需重复写入。" : "持久化写入及独立回读校验通过。");
            output.WriteLine("已核验寄存器  " + BitConverter.ToString(actual));
        }

        /** @brief 命令行入口，不扫描端口、不自动选择设备。 */
        internal static int Main(string[] args)
        {
            Console.OutputEncoding=new UTF8Encoding(false);
            if(args.Length==0 || (args.Length==1 && (args[0]=="--help" || args[0]=="-h"))) {
                Console.WriteLine(Usage); return 0;
            }
            ReceiverOptions options;
            try { options=ReceiverOptions.Parse(args); }
            catch(ArgumentException e) { Console.Error.WriteLine(e.Message); Console.Error.WriteLine(Usage); return 2; }
            try {
                using(var link=new SerialLink(options.Port)) { Run(link,options,Console.Out); }
                Console.WriteLine("请将接收端切回正常工作模式。");
                return 0;
            } catch(Exception e) {
                Console.Error.WriteLine("配置未通过核验。"+e.Message);
                if(options.Apply) Console.Error.WriteLine("请重新只读检查设备，写入失败时不能假定原参数仍有效。");
                return 1;
            }
        }
    }
}
