using RJCP.IO.Ports;
using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.IO.Ports;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;

namespace CameraApp.Hardware
{
    public class RangefinderController : IDisposable
    {
        // Команды
        public enum rf_message_cmd : byte
        {
            Standby = 0x00,
            Single = 0x01,
            Continuous = 0x02,

            MinDistSet = 0x04,
            MaxDistSet = 0x0B,
            TargetModeSet = 0x22,
            ContTimeoutSet = 0x20,

            APD_On = 0x11,
            APD_Off = 0x12,
            PulseTest = 0x1B,
            HVRefValueSet = 0x07,
            TPG_Set = 0x23,
            FW_Update = 0x1C,

            PulseCountGet = 0x06,
            PulseCountReset = 0x1A,

            SelfCheck = 0x03,
            RangingParamGet = 0x28,
            SN_Get = 0xEB,

            Command_Word = 0xEC,
            Work_Timeout = 0xED,
            Validation_Error = 0xEE,
            Comm_Timeout = 0xEF,
        }

        // Модель пакета
        public class RfPacket
        {
            public byte Command { get; set; }
            public byte[] Payload { get; set; } = Array.Empty<byte>();
            public byte RawCrc { get; set; }
            public bool IsValid { get; set; }

            public override string ToString()
            {
                var data = string.Join(" ", Payload.Select(x => x.ToString("X2")));
                return $"CMD=0x{Command:X2}, DATA=[{data}], CRC=0x{RawCrc:X2}, OK={IsValid}";
            }
        }

        // Поля
        private readonly SerialPortStream _port;
        private readonly List<byte> _buffer = new();
        private readonly object _sync = new();

        private readonly ConcurrentDictionary<byte, TaskCompletionSource<RfPacket>> _pending = new();

        private bool _disposed;

        // Константы
        private const byte STX = 0x55;
        private const int BAUD = 115200;
        private const int CMD_LEN = 6;
        private const int RESP_MIN_LEN = 6;

        // --- ДОБАВЛЕНО: событие, чтобы основной проект мог подписаться и фокусировать линзу ---
        // distanceMeters = дистанция 3 (в метрах)
        public event Action<double>? Distance3Measured;

        // Конструктор
        public RangefinderController(string portName)
        {
            _port = new SerialPortStream
            {
                PortName = portName,
                BaudRate = BAUD,
                DataBits = 8,
                Parity = Parity.None,
                StopBits = StopBits.One,
                Handshake = Handshake.None
            };

            _port.DataReceived += OnData;
            _port.Open();

            ushort minDist = 20, maxDist = 60000;

            // отправляем команды (ответ не нужен)
            _ = SetMinimumDist(minDist);
            _ = SetMaimumxDist(maxDist);
        }

        // Построение команды
        private byte[] BuildCommand(byte cmd, ushort data = 0)
        {
            byte[] p = new byte[CMD_LEN];
            p[0] = STX;
            p[1] = cmd;
            p[2] = 0x02;
            p[3] = (byte)(data >> 8);
            p[4] = (byte)(data & 0xFF);

            byte crc = 0;
            for (int i = 0; i < 5; i++)
                crc ^= p[i];

            p[5] = crc;
            return p;
        }

        private void SendRaw(byte[] data) =>
            _port.Write(data, 0, data.Length);

        // Универсальная отправка
        private Task<RfPacket?> SendCommandAsync(rf_message_cmd cmd, ushort data = 0, int timeoutMs = 2000)
        {
            bool expectsResponse =
                cmd == rf_message_cmd.Single ||
                cmd == rf_message_cmd.Continuous ||
                cmd == rf_message_cmd.SelfCheck ||
                cmd == rf_message_cmd.RangingParamGet ||
                cmd == rf_message_cmd.SN_Get ||
                cmd == rf_message_cmd.PulseCountGet;

            if (!expectsResponse)
            {
                var raw = BuildCommand((byte)cmd, data);
                SendRaw(raw);
                return Task.FromResult<RfPacket?>(null);
            }

            var tcs = new TaskCompletionSource<RfPacket>(
                TaskCreationOptions.RunContinuationsAsynchronously);

            _pending[(byte)cmd] = tcs;

            var packet = BuildCommand((byte)cmd, data);
            SendRaw(packet);

            var cts = new CancellationTokenSource(timeoutMs);
            cts.Token.Register(() =>
            {
                if (_pending.TryRemove((byte)cmd, out var x))
                    x.TrySetCanceled();
            });

            return tcs.Task.ContinueWith(t =>
            {
                if (t.IsCanceled) return null;
                return t.Result;
            });
        }

        // Приём
        private void OnData(object? sender, SerialDataReceivedEventArgs e)
        {
            if (_disposed) return;

            byte[] tmp = new byte[_port.BytesToRead];
            _port.Read(tmp, 0, tmp.Length);

            lock (_sync)
            {
                _buffer.AddRange(tmp);
                ProcessBuffer();
            }
        }

        private void ProcessBuffer()
        {
            while (_buffer.Count >= RESP_MIN_LEN)
            {
                int stx = _buffer.IndexOf(STX);
                if (stx < 0)
                {
                    _buffer.Clear();
                    return;
                }

                if (stx > 0)
                    _buffer.RemoveRange(0, stx);

                if (_buffer.Count < RESP_MIN_LEN)
                    return;

                int len = _buffer[2];
                int totalLen = 3 + len + 1;

                if (_buffer.Count < totalLen)
                    return;

                var raw = _buffer.Take(totalLen).ToArray();
                _buffer.RemoveRange(0, totalLen);

                var packet = Decode(raw);
                if (!packet.IsValid)
                    continue;

                // --- ДОБАВЛЕНО: дергаем событие по 3-й дистанции ---
                TryRaiseDistance3(packet);

                if (_pending.TryRemove(packet.Command, out var tcsExact))
                {
                    tcsExact.TrySetResult(packet);
                    continue;
                }

                if (packet.Command == (byte)rf_message_cmd.Continuous)
                {
                    if (_pending.TryRemove((byte)rf_message_cmd.Single, out var tcsSingle))
                    {
                        tcsSingle.TrySetResult(packet);
                    }
                }
            }
        }

        private void TryRaiseDistance3(RfPacket packet)
        {
            if (!packet.IsValid) return;

            if (packet.Command != (byte)rf_message_cmd.Single &&
                packet.Command != (byte)rf_message_cmd.Continuous)
                return;

            if (packet.Payload == null || packet.Payload.Length < 10)
                return;
            int d3 = (packet.Payload[7] << 16) | (packet.Payload[8] << 8) | packet.Payload[9];
            double m3 = d3 / 10.0;

            try
            {
                Distance3Measured?.Invoke(m3);
            }
            catch
            {
                // не валим поток приёма, если подписчик кинул исключение
            }
        }

        // Декодирование
        private RfPacket Decode(byte[] raw)
        {
            var p = new RfPacket { IsValid = false };

            if (raw.Length < RESP_MIN_LEN) return p;
            if (raw[0] != STX) return p;

            byte cmd = raw[1];
            byte len = raw[2];
            byte crc = raw[^1];

            byte calc = 0;
            for (int i = 0; i < raw.Length - 1; i++)
                calc ^= raw[i];

            if (calc != crc) return p;

            p.Command = cmd;
            p.RawCrc = crc;
            p.Payload = raw.Skip(3).Take(len).ToArray();
            p.IsValid = true;

            return p;
        }

        // Понятный вывод
        public string ExplainPacket(RfPacket p)
        {
            if (!p.IsValid)
                return "Пакет повреждён";

            string cmdName = Enum.IsDefined(typeof(rf_message_cmd), p.Command)
                ? ((rf_message_cmd)p.Command).ToString()
                : $"Unknown (0x{p.Command:X2})";

            if (p.Command == (byte)rf_message_cmd.Single ||
                p.Command == (byte)rf_message_cmd.Continuous)
            {
                if (p.Payload.Length < 10)
                    return "Недостаточно данных для измерений";

                byte status = p.Payload[0];

                int d1 = (p.Payload[1] << 16) | (p.Payload[2] << 8) | p.Payload[3];
                int d2 = (p.Payload[4] << 16) | (p.Payload[5] << 8) | p.Payload[6];
                int d3 = (p.Payload[7] << 16) | (p.Payload[8] << 8) | p.Payload[9];

                double m1 = d1 / 10.0;
                double m2 = d2 / 10.0;
                double m3 = d3 / 10.0;

                return
$@"Тип пакета : {cmdName}
Статус      : 0x{status:X2}
Дистанция 1 : {m1:F3} м
Дистанция 2 : {m2:F3} м
Дистанция 3 : {m3:F3} м";
            }

            return
$@"Тип пакета : {cmdName}
Данные      : {string.Join(" ", p.Payload.Select(x => x.ToString("X2")))}";
        }

        public Task<RfPacket?> SingleMeasurement() => SendCommandAsync(rf_message_cmd.Single);
        public Task<RfPacket?> ContinuousMeasurement(ushort timems) => SendCommandAsync(rf_message_cmd.Continuous, timems);
        public Task<RfPacket?> SetMinimumDist(ushort distance) => SendCommandAsync(rf_message_cmd.MinDistSet, distance);
        public Task<RfPacket?> SetMaimumxDist(ushort distance) => SendCommandAsync(rf_message_cmd.MaxDistSet, distance);

        public void Dispose()
        {
            _disposed = true;
            _port.DataReceived -= OnData;
            _port.Close();
            _port.Dispose();
        }
    }
}
