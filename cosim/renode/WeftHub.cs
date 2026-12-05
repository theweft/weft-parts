// SPDX-FileCopyrightText: 2026 The weft authors
// SPDX-License-Identifier: MIT
//
// Renode peripherals that join an emulated machine to weft-parts' event scheduler (weft-design
// docs/23 §9), where the board's chip models and nets live. All of them share one connection to
// the hub per host and port. Load with `include @WeftHub.cs` before the platform description.
//
// WeftHubI2C forwards an I2C controller's transfers; register one per address the board's chips
// answer on:
//
//   adc: Weft.WeftHubI2C @ i2c1 0x48
//       port: 7600
//       address: 0x48
//
// WeftHubNet joins one MCU pin to a board net. As an input (the default) the net's level drives
// the pin, so firmware can take an edge as an EXTI interrupt; as an output the pin drives the net:
//
//   alert: Weft.WeftHubNet @ none
//       port: 7600
//       net: "ALERT"
//       -> gpioPortA@0
//
//   wp: Weft.WeftHubNet @ none
//       port: 7600
//       net: "EEPROM_WP"
//       mode: "pushpull"
//   gpioPortB:
//       0 -> wp@0
//
// WeftHubSPI forwards an SPI controller's bytes to the chip selected by one net. Renode's STM32
// SPI model never ends a frame, so the chip select comes from the firmware's GPIO pin, which also
// keeps the PA4 route to SYSCFG:
//
//   eeprom25: Weft.WeftHubSPI @ spi1
//       port: 7600
//       cs: "CS0"
//   gpioPortA:
//       4 -> eeprom25@0 | syscfg#0@4
//
// Time: every request carries the CPU's exact virtual time (the CPU is synchronised first). After
// a transfer the CPU skips the bus time the hub reports, so firmware delays and polling see real
// I2C durations. With input nets, a timer syncs with the hub at the next change the hub names: a
// model changing state on its own (an ADC conversion ending) or another initiator resuming. So
// every edge reaches the pin at its own time. syncPeriod (100 µs) is the longest wait between
// syncs; it matters only when the hub runs with a quantum.
//
// Limits: Renode's II2CPeripheral cannot refuse a byte, so a NACK from the hub is logged and reads
// return 0xff (an idle, pulled-up bus); write/read boundaries are those of the controller model
// (the STM32 "v2" controller passes whole transfers). A GPIO line carries a level, not the pin's
// mode: an output net follows the pin from reset, while the MCU still has it as an input.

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
using Antmicro.Renode.Peripherals.SPI;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Weft
{
    public class WeftHubI2C : II2CPeripheral
    {
        public WeftHubI2C(IMachine machine, int port, int address, string host = "127.0.0.1", string bus = "SDA", string name = "renode")
        {
            this.address = address;
            this.bus = bus;
            link = HubLink.Get(machine, host, port, name);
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

        private string[] Transfer(IEnumerable<string> ops)
        {
            var start = link.Time(link.Now());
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
                link.Ended(start, end);
            }
            return reply;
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

        private readonly int address;
        private readonly string bus;
        private readonly HubLink link;
        private readonly List<byte[]> writes = new List<byte[]>();
    }

    public class WeftHubSPI : ISPIPeripheral, IGPIOReceiver
    {
        public WeftHubSPI(IMachine machine, int port, string cs, string host = "127.0.0.1", string bus = "SCK", string name = "renode")
        {
            this.cs = cs;
            this.bus = bus;
            link = HubLink.Get(machine, host, port, name);
        }

        /// One byte each way. The chip stays selected on the hub until the chip select pin rises.
        public byte Transmit(byte data)
        {
            if(!selected)
            {
                this.Log(LogLevel.Warning, "weft hub: byte 0x{0:x2} with {1} not selected", data, cs);
                return 0xff;
            }
            var start = link.Time(link.Now());
            var reply = link.Request($"spi {start} {bus} {cs} x{data:x2} +")?.Split(' ');
            if(reply == null || reply.Length < 3 || reply[0] != "ok" || !ulong.TryParse(reply[1], out var end))
            {
                return 0xff;
            }
            open = true;
            link.Ended(start, end);
            return Convert.ToByte(reply[2], 16);
        }

        public void FinishTransmission()
        {
            Release();
        }

        /// The chip select pin (active low).
        public void OnGPIO(int number, bool value)
        {
            selected = !value;
            if(value)
            {
                Release();
            }
        }

        public void Reset()
        {
            selected = false;
            open = false;
        }

        private void Release()
        {
            if(!open)
            {
                return;
            }
            open = false;
            var now = link.Now();
            link.Request($"spi {link.Time(now)} {bus} {cs}");
            link.Changed(now);
        }

        private readonly string cs;
        private readonly string bus;
        private readonly HubLink link;
        private bool selected;
        private bool open;
    }

    public class WeftHubNet : IGPIOReceiver
    {
        /// mode: "input" (the net drives IRQ), "pushpull" (input 0 drives the net high or low) or
        /// "opendrain" (input 0 low pulls the net low, high releases it).
        public WeftHubNet(IMachine machine, int port, string net, string mode = "input", string host = "127.0.0.1", string name = "renode", long syncPeriod = 100000)
        {
            if(mode != "input" && mode != "pushpull" && mode != "opendrain")
            {
                throw new ArgumentException($"unknown mode {mode}");
            }
            this.net = net;
            this.mode = mode;
            IRQ = new GPIO();
            link = HubLink.Get(machine, host, port, name);
            if(mode == "input")
            {
                var reply = link.Request($"watch {link.Time(link.Now())} {net}")?.Split(' ');
                if(reply == null || reply.Length < 4 || reply[0] != "ok")
                {
                    throw new InvalidOperationException($"weft hub: cannot watch {net}");
                }
                link.AddInput(reply[2], this, (ulong)syncPeriod);
                level = reply[3];
                // Not now: the machine's reset at start clears the port's lines behind this GPIO,
                // and the first change would then be no edge for the MCU.
                this.machine = machine;
                ApplyAfterReset();
            }
        }

        public GPIO IRQ { get; }

        /// The MCU pin changed (outputs only).
        public void OnGPIO(int number, bool value)
        {
            if(mode == "input" || driven == value)
            {
                return;
            }
            driven = value;
            var level = value ? (mode == "pushpull" ? "high" : "released") : "low";
            var now = link.Now();
            link.Request($"drive {link.Time(now)} {net} {level}");
            // Another initiator may react at this very time.
            link.Changed(now);
        }

        /// A level from the hub: high, low, floating or contention. An undefined level keeps the pin.
        internal void Apply(string state)
        {
            level = state;
            if(state == "high" || state == "low")
            {
                IRQ.Set(state == "high");
            }
            else
            {
                this.Log(LogLevel.Warning, "weft hub: net {0} is {1}; the pin keeps its level", net, state);
            }
        }

        /// The pins were reset: drive the net's level into the MCU again once the machine runs.
        public void Reset()
        {
            if(mode == "input")
            {
                ApplyAfterReset();
            }
        }

        private void ApplyAfterReset()
        {
            IRQ.Unset();
            machine?.LocalTimeSource.ExecuteInNearestSyncedState(_ => Apply(level));
        }

        private IMachine machine;
        private string level;
        private readonly string net;
        private readonly string mode;
        private readonly HubLink link;
        private bool? driven;
    }

    /// One connection to the hub, shared by every peripheral with the same host and port.
    internal class HubLink
    {
        public static HubLink Get(IMachine machine, string host, int port, string name)
        {
            lock(links)
            {
                var key = $"{host}:{port}";
                if(!links.TryGetValue(key, out var link))
                {
                    link = new HubLink(machine, host, port, name);
                    links[key] = link;
                }
                return link;
            }
        }

        private HubLink(IMachine machine, string host, int port, string name)
        {
            this.machine = machine;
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
            // Renode does not dispose peripherals registered at `none`: end with the machine.
            machine.StateChanged += (_, e) =>
            {
                if(e.CurrentState == MachineStateChangedEventArgs.State.Disposed)
                {
                    Bye();
                }
            };
        }

        /// The CPU's exact virtual time in nanoseconds.
        public ulong Now()
        {
            if(machine.SystemBus.TryGetCurrentCPU(out var cpu))
            {
                cpu.SyncTime();
            }
            return machine.ElapsedVirtualTime.TimeElapsed.TotalNanoseconds;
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

        /// A transfer from `start` took the bus until `end` on the hub: the CPU waits for it as
        /// polled firmware would, and the next model event may have moved.
        public void Ended(ulong start, ulong end)
        {
            lock(this)
            {
                last = Math.Max(last, end);
            }
            if(end > start && machine.SystemBus.TryGetCurrentCPU(out var cpu) && cpu is BaseCPU baseCpu)
            {
                baseCpu.SkipTime(TimeInterval.FromNanoseconds(end - start));
            }
            Changed(start);
        }

        /// This simulator changed the board at Renode's time `now`: with input nets, sync at once,
        /// so reactions at the same time and the new next change are known.
        public void Changed(ulong now)
        {
            if(timer != null)
            {
                Sync(now);
            }
        }

        /// Starts delivering `fullName`'s changes to `net`, with syncs at least every `period` ns.
        public void AddInput(string fullName, WeftHubNet net, ulong period)
        {
            inputs[fullName] = net;
            syncPeriod = Math.Min(syncPeriod, Math.Max(1, period));
            if(timer == null)
            {
                fireAt = syncPeriod;
                timer = new LimitTimer(machine.ClockSource, 1000000000, net, "weft-hub-sync", syncPeriod,
                    Direction.Ascending, enabled: true, workMode: WorkMode.Periodic, eventEnabled: true, autoUpdate: true);
                // The timer fires at the time it was set for; asking the CPU instead (SyncTime) from
                // inside the clock source's handler stalls the emulation.
                timer.LimitReached += () => Sync(fireAt);
            }
        }

        /// Syncs with the hub at `now` (Renode's time, which the timer counts from) and sets the
        /// timer for the next sync: the next model event or the sync period, whichever comes first.
        private void Sync(ulong now)
        {
            var reply = Request($"sync {Time(now)}")?.Split(' ');
            if(reply == null || reply.Length < 3 || reply[0] != "ok")
            {
                return;
            }
            var at = ulong.Parse(reply[1]);
            var wait = syncPeriod;
            // At `next` something else can change a net: a model or another initiator. Before
            // `at` only with a hub quantum, which makes this simulator hear of changes late anyway.
            if(ulong.TryParse(reply[2], out var next) && next >= at)
            {
                wait = Math.Min(wait, Math.Max(1, next - at));
            }
            // The hub is at `at`, which can lie ahead of Renode by the bus time the CPU still skips.
            var limit = Math.Max(1, at + wait - now);
            fireAt = now + limit;
            timer.Limit = limit;
        }

        /// Sends one request; returns the reply, then applies the events before it to the pins.
        public string Request(string line)
        {
            var events = new List<string[]>();
            string reply;
            lock(this)
            {
                if(closed)
                {
                    return null;
                }
                writer.WriteLine(line);
                while(true)
                {
                    reply = reader.ReadLine();
                    if(reply == null)
                    {
                        Logger.Log(LogLevel.Error, "weft hub closed the connection");
                        closed = true;
                        return null;
                    }
                    if(reply.StartsWith("event "))
                    {
                        Logger.Log(LogLevel.Debug, "weft hub: {0}", reply);
                        events.Add(reply.Split(' '));
                        continue;
                    }
                    if(reply.StartsWith("err "))
                    {
                        Logger.Log(LogLevel.Error, "weft hub: {0} (request: {1})", reply, line);
                    }
                    break;
                }
            }
            // After the reply: a pin change can make the MCU drive a net, which is a new request.
            foreach(var e in events)
            {
                if(e.Length >= 4 && inputs.TryGetValue(e[2], out var net))
                {
                    net.Apply(e[3]);
                }
            }
            return reply;
        }

        /// Ends the session when the machine is disposed.
        private void Bye()
        {
            lock(links)
            {
                if(closed)
                {
                    return;
                }
                // The machine and its timers are disposed already; only its time is left.
                Request($"bye {Time(machine.ElapsedVirtualTime.TimeElapsed.TotalNanoseconds)}");
                closed = true;
                client.Close();
                links.Remove(links.First(kv => kv.Value == this).Key);
            }
        }

        private static readonly Dictionary<string, HubLink> links = new Dictionary<string, HubLink>();

        private readonly IMachine machine;
        private readonly TcpClient client;
        private readonly StreamReader reader;
        private readonly StreamWriter writer;
        private readonly Dictionary<string, WeftHubNet> inputs = new Dictionary<string, WeftHubNet>();
        private LimitTimer timer;
        private ulong syncPeriod = ulong.MaxValue;
        private ulong fireAt;
        private ulong last;
        private bool closed;
    }
}
