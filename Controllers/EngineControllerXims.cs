using System;
using System.Collections.Generic;
using System.IO;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Threading;
using System.Threading.Tasks;
using CameraApp.ViewModels;
using ximc;
using static ximc.API;
using Vlsu.Gb1242;


public interface Command
{
    public void Execute();
}

public class Move : Command
{
    private Position Shift;
    private Action<Position> execute;

    public Move(Position s, Action<Position> e)
    {
        Shift = s;
        execute = e;
    }

    public void Execute()
    {
        execute(Shift);
    }
}

public class MoveTo : Command
{
    private Position Position;
    private Action<Position> execute;

    public MoveTo(Position d, Action<Position> e)
    {
        Position = d;
        execute = e;
    }

    public void Execute()
    {
        execute(Position);
    }
}

public class SetZero : Command
{
    private Action execute;

    public SetZero(Action e)
    {
        execute = e;
    }

    public void Execute()
    {
        execute();
    }
}

public class PowerOff : Command
{
    private Action execute;

    public PowerOff(Action e)
    {
        execute = e;
    }

    public void Execute()
    {
        execute();
    }
}


public sealed class EngineControllerXims : IDisposable
{
    private int _device = -1;
    private bool _disposed;

    private int d_serial;
    private readonly ILogger _logger;

    private Command _command = null;
    private Position curPosition;
    private long curEncPosition = 0;
    private long encPositionShift = 0;

    private Queue<Position> _previosPositions = new Queue<Position>();

    private Thread? controllerThread;

    private SemaphoreSlim _commandSlot = new SemaphoreSlim(1, 1);

    [ModuleInitializer]
    public static void InitializeNativeLibs()
    {
        var path = AppDomain.CurrentDomain.BaseDirectory;
        if (OperatingSystem.IsLinux())
        {
            try
            {
                NativeLibrary.Load(Path.Combine(path, "runtimes/linux-x64/native/libbindy.so"));
                NativeLibrary.Load(Path.Combine(path, "runtimes/linux-x64/native/libxiwrapper.so"));
                NativeLibrary.Load(Path.Combine(path, "runtimes/linux-x64/native/libximc.so"));
            }
            catch (Exception ex)
            {
                throw new InvalidOperationException("Can't preload XIMC native libraries.", ex);
            }
        }
        else if (OperatingSystem.IsWindows())
        {
            try
            {
                NativeLibrary.Load(Path.Combine(path, "runtimes/win-x64/native/bindy.dll"));
                NativeLibrary.Load(Path.Combine(path, "runtimes/win-x64/native/xiwrapper.dll"));
                NativeLibrary.Load(Path.Combine(path, "runtimes/win-x64/native/libximc.dll"));
            }
            catch (Exception ex)
            {
                throw new InvalidOperationException("Can't preload XIMC native libraries.", ex);
            }
        }
        else throw new NotSupportedException("XIMC is not supported for current OS.");
    }

    public EngineControllerXims(
        int DeviceSerialNumber = 0, ILogger logger = null)
    {
        d_serial = DeviceSerialNumber;
        _logger = logger;

        IntPtr enumPtr = enumerate_devices((int)Flags.ENUMERATE_PROBE, null);
        try
        {
            int count = get_device_count(enumPtr);
            _logger.Log($"Найдено устройств: {count}.");

            if (count <= 0)
                throw new InvalidOperationException("XIMC: устройства не найдены.");

            string? devName = null;

            for (int i = 0; i < count; i++)
            {
                get_enumerate_device_serial(enumPtr, i, out uint serial);

                _logger.Log($"Серийный номер: {serial}.");

                if (serial == DeviceSerialNumber)
                {
                    devName = get_device_name(enumPtr, i);
                    break;
                }
            }

            if (devName == null)
            {
                _logger.Log($"Неверный серийный номер: {DeviceSerialNumber}.");
                throw new InvalidOperationException($"Cant connect to XIMC device with sn: {DeviceSerialNumber}");
            }

            _device = open_device(devName!);

            if (_device <= 0)
                throw new InvalidOperationException($"XIMC: ошибка открытия устройства: {devName}");

            if (get_device_information(_device, out device_information_t di) == Result.ok)
                _logger.Log($"Устройство подключено device={_device}, {di.Manufacturer} {di.ProductDescription}.");

            set_logging_callback(LoggingCallback, IntPtr.Zero);

            engine_settings_t settings;

            get_engine_settings(_device, out settings);

            settings.MicrostepMode = 9;

            Result res = set_engine_settings(_device, ref settings);

            if (res != Result.ok)
            {
                _logger.Log($"Ошибка set_engine_settings: {res}.");
            }

            get_engine_settings(_device, out settings);

            _logger.Log($"Установлен MicrostepMode={settings.MicrostepMode}.");

            controllerThread = new Thread(controllerMethod);
            controllerThread.IsBackground = true;
            controllerThread.Start();
        }
        catch (Exception ex)
        {
            _logger.LogError($"Ошибка инициализации: {ex.Message}.");
            throw;
        }
        finally
        {
            free_enumerate_devices(enumPtr);
        }
    }

    private void controllerMethod()
    {
        while (!_disposed)
        {
            var cmd = Interlocked.Exchange(ref _command, null);
            if (cmd != null)
            {
                cmd.Execute();
                _commandSlot.Release();
            }
            else
            {
                curPosition = _getPosition(out curEncPosition);

                if (_previosPositions.Count > 250)
                {
                    _previosPositions.Dequeue();
                }

                _previosPositions.Enqueue(curPosition);
            }
        }
    }

    private void EnsureConnected()
    {
        if (_device <= 0)
            throw new InvalidOperationException("XIMC: устройство не открыто.");
    }

    private Position _getPosition(out long encPosition)
    {
        EnsureConnected();
        var res = get_status(_device, out status_t status);
        if (res != Result.ok)
            throw new InvalidOperationException($"XIMC: get_status: {res}");
        Position position = new Position(status.CurPosition, status.uCurPosition);
        encPosition = status.EncPosition;
        if (status.CurSpeed == 0 && status.uCurSpeed == 0)
        {
            var curPosInEncSteps = status.CurPosition * 256/8 + status.uCurPosition/8;
            var newEncPositionShift = curPosInEncSteps - encPosition;
            if (encPositionShift != newEncPositionShift)
            {
                encPositionShift = newEncPositionShift;
                _logger.Log($"encPositionShift={newEncPositionShift}");
            }
        }
        else if (encPositionShift > 0)
        {
            var curPosInEncSteps = status.EncPosition + encPositionShift;
            var positionSteps = curPosInEncSteps * 8 / 256;
            var uPositionSteps = curPosInEncSteps * 8 % 256;
            position = new Position((int)positionSteps, (int)uPositionSteps);
        }
        return position;
    }

    public Position GetPosition()
    {
        return curPosition;
    }

    public Position GetPosition(out long encPosition)
    {
        encPosition = curEncPosition;
        return curPosition;
    }

    public Position GetPreviosPosition()
    {
        return _previosPositions.Dequeue();
    }

    private void _setZero()
    {
        EnsureConnected();
        var res = command_zero(_device);
        if (res != Result.ok)
            throw new InvalidOperationException($"XIMC: command_zero: {res}");
        _logger.Log("Установлена нулевая позиция.");
    }

    public void SetZero()
    {
        _commandSlot.Wait();
        Interlocked.Exchange(ref _command, new SetZero(this._setZero));
    }

    public async Task SetZeroAsync()
    {
        await _commandSlot.WaitAsync();
        Interlocked.Exchange(ref _command, new SetZero(this._setZero));
    }

    private void _move(Position shift)
    {
        EnsureConnected();
        _logger.Log($"Move shift={shift.position}, {shift.uposition}.");
        var res = command_movr(_device, shift.position, shift.uposition);
        if (res != Result.ok)
            throw new InvalidOperationException($"XIMC: command_move: {res}");
    }

    public void Move(Position shift)
    {
        _commandSlot.Wait();
        Interlocked.Exchange(ref _command, new Move(shift, this._move));
    }

    public async Task MoveAsync(Position shift)
    {
        await _commandSlot.WaitAsync();
        Interlocked.Exchange(ref _command, new Move(shift, this._move));
    }

    private void _moveTo(Position position)
    {
        EnsureConnected();
        _logger.Log($"MoveTo pos={position.position}, upos={position.uposition}.");
        position.Perevod();
        var res = command_move(_device, position.position, position.uposition);
        if (res != Result.ok)
            throw new InvalidOperationException($"XIMC: command_move: {res}");
    }

    public void MoveTo(Position position)
    {
        _commandSlot.Wait();
        Interlocked.Exchange(ref _command, new Move(position, this._moveTo));
    }

    public async Task MoveToAsync(Position position)
    {
        await _commandSlot.WaitAsync();
        Interlocked.Exchange(ref _command, new Move(position, this._moveTo));
    }

    public void MoveToZero()
    {
        Position position = new Position(0, 0);
        MoveTo(position);
    }

    private void _powerOff()
    {
        EnsureConnected();
        var res = command_power_off(_device);
        if (res != Result.ok)
            throw new InvalidOperationException($"XIMC: power_off: {res}");
        _logger.Log("Питание выключено");
    }

    public void PowerOff()
    {
        _commandSlot.Wait();
        Interlocked.Exchange(ref _command, new PowerOff(this._powerOff));
    }

    public async Task PowerOffAsync()
    {
        await _commandSlot.WaitAsync();
        Interlocked.Exchange(ref _command, new PowerOff(this._powerOff));
    }

    private void WaitStop(int timeout = 5000)
    {
        EnsureConnected();
        var res = command_wait_for_stop(_device, timeout);
        if (res != Result.ok)
            throw new InvalidOperationException($"XIMC: wait_for_stop: {res}");
        _logger.Log("Достигнут останов.");
    }

    private static void LoggingCallback(LogLevel level, string message, IntPtr data)
    {
        // Можно оставить пустым, или при желании прокинуть наружу через GCHandle.
        // В большинстве случаев своих _log хватает.
    }

    public void Dispose()
    {
        if (_disposed) return;

        if (controllerThread?.IsAlive == true)
        {
            _disposed = true;
            controllerThread.Join();
        }


        try
        {
            // Если устройство так и не открылось — вообще не трогаем ximc API
            if (_device > 0)
            {
                set_logging_callback(null, IntPtr.Zero);
                close_device(ref _device);
                _device = -1;
                _logger.Log("Устройство закрыто.");
            }
        }
        catch (Exception ex)
        {
            _logger.LogError($"Ошибка dispose: {ex.Message}");
        }
        finally
        {
            _disposed = true;
            GC.SuppressFinalize(this);
        }
    }

    ~EngineControllerXims() => Dispose();
}