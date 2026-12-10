/**
 * @file ReceiverStream.cs
 * @brief Windows 接收器的只读串口后端。标准输出只承载字节流，所有错误写入标准错误。
 */
using System;
using System.IO;
using System.IO.Ports;
using System.Text.RegularExpressions;

namespace Eastway.Radio
{
    internal static class ReceiverStream
    {
        /** @brief 不枚举设备，不写串口，不操作接收端配置。父进程结束后管道随之关闭。 */
        private static int Main(string[] args)
        {
            int baud;
            if (args.Length != 2 || !Regex.IsMatch(args[0], @"\ACOM[1-9][0-9]{0,3}\z", RegexOptions.IgnoreCase)
                || !Int32.TryParse(args[1], out baud) || baud < 1200 || baud > 115200)
            {
                Console.Error.WriteLine("Usage: ReceiverStream.exe COM7 9600");
                return 2;
            }
            try
            {
                using (var serial = new SerialPort(args[0].ToUpperInvariant(), baud, Parity.None, 8, StopBits.One))
                using (Stream output = Console.OpenStandardOutput())
                {
                    serial.Handshake = Handshake.None;
                    serial.DtrEnable = false;
                    serial.RtsEnable = false;
                    serial.ReadTimeout = 250;
                    serial.Open();
                    byte[] buffer = new byte[512];
                    while (true)
                    {
                        int received;
                        try { received = serial.Read(buffer, 0, buffer.Length); }
                        catch (TimeoutException) { continue; }
                        if (received == 0) { continue; }
                        output.Write(buffer, 0, received);
                        output.Flush();
                    }
                }
            }
            catch (Exception error)
            {
                Console.Error.WriteLine(error.Message);
                return 1;
            }
        }
    }
}
