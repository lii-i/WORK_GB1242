using RJCP.IO.Ports;
using System.Runtime.CompilerServices;
using System.Text.RegularExpressions;

namespace LaserCOMport
{
    public class LaserController
    {
        static AutoResetEvent rcvEvent = new AutoResetEvent(false);
        public static SerialPortStream SCPort = null;
        public static string StrReceiver = ""; // Буфер приёма
        private static volatile bool BlnBusy; // Контроллер занят
        private static volatile bool BlnReadCom; // Команда завершена
        private static volatile bool BlnStopCommand;
        private static bool BlnConnect = false;
        private static bool BlnSet; // Команда типа set/inquiry
        private static readonly object LockObj = new object();

        public LaserController(string portName)
        {
            SCPort = new SerialPortStream();

            if (string.IsNullOrEmpty(portName)) throw new InvalidOperationException($"Наименование порта пусто {portName}");

            ConnectPort(portName);

            if (!BlnConnect) throw new InvalidOperationException($"Не удалось подключиться к порту {portName}");
        }

        private void ConnectPort(string portName)
        {
            try
            {
                if (SCPort.IsOpen) SCPort.Close();

                SCPort.PortName = portName; //если порт будет известен зарнее, то можно будет вынести в JSON
                SCPort.BaudRate = 57600; //можно вынести в JSON
                SCPort.DataBits = 8; //можно вынести в JSON
                SCPort.Parity = Parity.None; //можно вынести в JSON
                SCPort.StopBits = StopBits.One; //можно вынести в JSON
                SCPort.ReadBufferSize = 2048; //можно вынести в JSON
                SCPort.WriteBufferSize = 1024; //можно вынести в JSON
                SCPort.DtrEnable = true; //можно вынести в JSON
                SCPort.Handshake = Handshake.None; //можно вынести в JSON
                SCPort.ReceivedBytesThreshold = 1; //можно вынести в JSON?
                SCPort.RtsEnable = false; //можно вынести в JSON
                SCPort.DataReceived += SCPort_DataReceived;

                SCPort.Open();

                if (SCPort.IsOpen)
                {
                    Console.WriteLine("Порт успешно открыт. Поиск...");
                    lock (LockObj)
                    {
                        StrReceiver = "";
                        BlnBusy = true;
                        BlnSet = false;
                    }

                    SendCommand("STA\r");

                    if (WaitForResponse(2000))
                    {
                        string response;
                        lock (LockObj) { response = StrReceiver ?? ""; }

                        Console.WriteLine("Data Received: {0}", response);

                        if (Regex.IsMatch(response, "STA", RegexOptions.IgnoreCase))
                        {
                            BlnConnect = true;
                            Console.WriteLine("Connected successfully");
                        }
                        else
                        {
                            BlnConnect = false;
                            Console.WriteLine("Unexpected response: " + response);
                        }
                    }
                    else
                    {
                        Console.WriteLine("No response from device");
                        BlnConnect = false;
                    }

                    BlnBusy = false;
                }
            }
            catch (Exception ex)
            {
                BlnConnect = false;
                Console.WriteLine($"Connection error: {ex.Message}");
            }
        }

        private void SCPort_DataReceived(object sender, SerialDataReceivedEventArgs e)
        {
            try
            {
                string data = SCPort.ReadExisting();
                if (string.IsNullOrEmpty(data)) return;

                lock (LockObj)
                {
                    StrReceiver = data;
                    if (data.EndsWith("\r") || data.Contains("OK") || data.Contains("ERR"))
                    {
                        BlnReadCom = true;
                        rcvEvent.Set();
                    }
                }
            }
            catch (Exception ex)
            {
                Console.WriteLine($"Receive error: {ex.Message}");
            }
        }

        private void SendCommand(string command)
        {
            if (!SCPort.IsOpen) return;
            SCPort.Write(command);
        }

        private bool WaitForResponse(int timeoutMs)
        {
            int waited = 0;
            const int step = 10;
            while (waited < timeoutMs)
            {
                if (BlnReadCom)
                {
                    BlnReadCom = false;
                    return true;
                }
                Thread.Sleep(step);
                waited += step;
            }
            return false;
        }

        public void SetPower(double power)
        {
            Console.Write("Enter power percentage (0–100): ");
            if (power < 0 || power > 100)
            {
                Console.WriteLine("Invalid power value.");
                return;
            }

            if (BlnBusy)
            {
                Console.WriteLine("Device busy, try again later.");
                return;
            }

            lock (LockObj)
            {
                StrReceiver = "";
                BlnBusy = true;
                BlnSet = true;
                SendCommand($"SDC {power}\r");
            }

            if (WaitForResponse(1000) && Regex.IsMatch(StrReceiver, @"SDC", RegexOptions.IgnoreCase))
                Console.WriteLine($"Power set to {power:F1}%");
            else
                Console.WriteLine($"Failed to set power. Response: {StrReceiver}");

            BlnBusy = false;
        }
        public void TurnOnEmission()
        {
            ExecuteSimpleCommand("EMON", "Emission turned ON", "Failed to turn ON emission");
        }

        public void TurnOffEmission()
        {
            ExecuteSimpleCommand("EMOFF", "Emission turned OFF", "Failed to turn OFF emission");
        }

        public void GetStatus()
        {
            if (BlnBusy)
            {
                Console.WriteLine("Device busy, try again later.");
                return;
            }

            lock (LockObj)
            {
                StrReceiver = "";
                BlnBusy = true;
                BlnSet = false;
                SendCommand("STA\r");
            }

            if (WaitForResponse(1000) && Regex.IsMatch(StrReceiver, @"STA", RegexOptions.IgnoreCase))
            {
                Console.WriteLine("Status: " + StrReceiver.Trim());
                if (StrReceiver.Contains("4100"))
                    Console.WriteLine("Emission is ON");
                else
                    Console.WriteLine("Emission is OFF");
            }
            else
            {
                Console.WriteLine("Failed to get status. Response: " + StrReceiver);
            }

            BlnBusy = false;
        }

        public void ResetErrors()
        {
            ExecuteSimpleCommand("RERR", "Errors reset", "Failed to reset errors");
        }

        private void ExecuteSimpleCommand(string command, string successMsg, string failMsg)
        {
            if (BlnBusy)
            {
                Console.WriteLine("Device busy, try again later.");
                return;
            }

            lock (LockObj)
            {
                StrReceiver = "";
                BlnBusy = true;
                BlnSet = true;
                SendCommand(command + "\r");
            }

            if (WaitForResponse(1000) && Regex.IsMatch(StrReceiver, command, RegexOptions.IgnoreCase))
                Console.WriteLine(successMsg);
            else
                Console.WriteLine(failMsg + ": " + StrReceiver);

            BlnBusy = false;
        }



    }
}
