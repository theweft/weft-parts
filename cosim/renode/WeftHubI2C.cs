// SPDX-FileCopyrightText: 2026 The weft authors
// SPDX-License-Identifier: MIT
//
// Renode peripheral that forwards an emulated I2C controller's transfers to weft-parts' event
// scheduler (weft-design docs/23 §9), where the chip models live. Register one per I2C address
// the board's chips answer on; all of them share one connection to the hub:
//
//   adc: Weft.WeftHubI2C @ i2c1 0x48
//       port: 7600
//       address: 0x48
//
// Load with `include @WeftHubI2C.cs` before the platform description.
//
// Time: every request carries the CPU's exact virtual time (the CPU is synchronised first), and
// after a transfer the CPU skips the bus time the hub reports, so firmware delays and polling see
// real I2C durations. Limits: Renode's II2CPeripheral cannot refuse a byte, so a NACK from the hub
// is logged and reads return 0xff (an idle, pulled-up bus); write/read boundaries are those of
// the controller model (the STM32 "v2" controller passes whole transfers).

using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Net.Sockets;
using System.Text;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.CPU;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Weft
{
    public class WeftHubI2C : II2CPeripheral, IDisposable
    {
        public WeftHubI2C(IMachine machine, int port, int address, string host = "127.0.0.1", string bus = "SDA", string name = "renode")
        {
            this.machine = machine;
            this.address = address;
            this.bus = bus;
            link = HubLink.Get(host, port, name, this);
        }

        public void Write(byte[] data)
        {
            writes.Add(data.ToArray());
        }

        public byte[] Read(int count = 1)
        {
            var ops = writes.Select(w => "w" + Hex(w)).Append("r" + count).ToList();
            writes.Clear();
            var reply = Transfer(ops);
            if(reply == null || reply.Length < 3 || reply[0] != "ok")
            {
                return Enumerable.Repeat((byte)0xff, count).ToArray();
            }
            return FromHex(reply[2]);
        }

        public void FinishTransmission()
        {
            if(writes.Count > 0)
            {
                var ops = writes.Select(w => "w" + Hex(w)).ToList();
                writes.Clear();
                Transfer(ops);
            }
        }

        public void Reset()
        {
            writes.Clear();
        }

        public void Dispose()
        {
            link.Bye(this);
        }

        private string[] Transfer(IEnumerable<string> ops)
        {
            var start = link.Time(Now());
            var reply = link.Request($"i2c {start} {bus} 0x{address:x} {string.Join(" ", ops)}")?.Split(' ');
            if(reply == null)
            {
                return null;
            }
            if(reply[0] == "nack")
            {
                this.Log(LogLevel.Warning, "weft hub: address 0x{0:x} did not acknowledge", address);
            }
            if((reply[0] == "ok" || reply[0] == "nack") && reply.Length >= 2 && ulong.TryParse(reply[1], out var end))
            {
                link.Ended(end);
                // The transfer took bus time on the hub: the CPU waits for it as polled firmware would.
                if(end > start && machine.SystemBus.TryGetCurrentCPU(out var cpu) && cpu is BaseCPU baseCpu)
                {
                    baseCpu.SkipTime(TimeInterval.FromNanoseconds(end - start));
                }
            }
            return reply;
        }

        /// The CPU's exact virtual time in nanoseconds.
        private ulong Now()
        {
            if(machine.SystemBus.TryGetCurrentCPU(out var cpu))
            {
                cpu.SyncTime();
            }
            return machine.ElapsedVirtualTime.TimeElapsed.TotalNanoseconds;
        }

        internal ulong NowForBye()
        {
            return machine.ElapsedVirtualTime.TimeElapsed.TotalNanoseconds;
        }

        private static string Hex(byte[] data)
        {
            return string.Concat(data.Select(b => b.ToString("x2")));
        }

        private static byte[] FromHex(string text)
        {
            var bytes = new byte[text.Length / 2];
            for(var i = 0; i < bytes.Length; i++)
            {
                bytes[i] = Convert.ToByte(text.Substring(2 * i, 2), 16);
            }
            return bytes;
        }

        private readonly IMachine machine;
        private readonly int address;
        private readonly string bus;
        private readonly HubLink link;
        private readonly List<byte[]> writes = new List<byte[]>();
    }

    /// One connection to the hub, shared by every WeftHubI2C with the same host and port.
    internal class HubLink
    {
        public static HubLink Get(string host, int port, string name, WeftHubI2C user)
        {
            lock(links)
            {
                var key = $"{host}:{port}";
                if(!links.TryGetValue(key, out var link))
                {
                    link = new HubLink(host, port, name);
                    links[key] = link;
                }
                link.users.Add(user);
                return link;
            }
        }

        private HubLink(string host, int port, string name)
        {
            client = new TcpClient(host, port) { NoDelay = true };
            var stream = client.GetStream();
            reader = new StreamReader(stream, new UTF8Encoding(false));
            writer = new StreamWriter(stream, new UTF8Encoding(false)) { NewLine = "\n", AutoFlush = true };
            var hello = Request($"hello 1 {name}");
            if(hello == null || !hello.StartsWith("hello 1 "))
            {
                throw new InvalidOperationException($"weft hub refused the connection: {hello}");
            }
            last = ulong.Parse(hello.Split(' ')[2]);
        }

        /// The time for a request: never before the end of the previous transfer, whose bus time
        /// the CPU may not have skipped yet.
        public ulong Time(ulong now)
        {
            lock(this)
            {
                last = Math.Max(last, now);
                return last;
            }
        }

        public void Ended(ulong end)
        {
            lock(this)
            {
                last = Math.Max(last, end);
            }
        }

        /// Sends one request; returns the reply, after logging any events before it.
        public string Request(string line)
        {
            lock(this)
            {
                if(closed)
                {
                    return null;
                }
                writer.WriteLine(line);
                while(true)
                {
                    var reply = reader.ReadLine();
                    if(reply == null)
                    {
                        Logger.Log(LogLevel.Error, "weft hub closed the connection");
                        closed = true;
                        return null;
                    }
                    if(reply.StartsWith("event "))
                    {
                        Logger.Log(LogLevel.Debug, "weft hub: {0}", reply);
                        continue;
                    }
                    if(reply.StartsWith("err "))
                    {
                        Logger.Log(LogLevel.Error, "weft hub: {0} (request: {1})", reply, line);
                    }
                    return reply;
                }
            }
        }

        /// Ends the session when the last peripheral on this link is disposed.
        public void Bye(WeftHubI2C user)
        {
            lock(links)
            {
                users.Remove(user);
                if(users.Count > 0 || closed)
                {
                    return;
                }
                Request($"bye {Time(user.NowForBye())}");
                closed = true;
                client.Close();
                links.Remove(links.First(kv => kv.Value == this).Key);
            }
        }

        private static readonly Dictionary<string, HubLink> links = new Dictionary<string, HubLink>();

        private readonly TcpClient client;
        private readonly StreamReader reader;
        private readonly StreamWriter writer;
        private readonly List<WeftHubI2C> users = new List<WeftHubI2C>();
        private ulong last;
        private bool closed;
    }
}
