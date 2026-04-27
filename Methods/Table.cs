using System.Collections.Generic;
using CameraProcessingLib.Interfaces;
using OpenCvSharp;

namespace Vlsu.Gb1242
{
public struct Position
{
    public int position;
    public int uposition;

    public Position(int p, int up)
    {
        position = p;
        uposition = up;
    }

    // Чтобы перевести в нормальную позицию, если указано большое значение(например, мы смещение по position и uposition
    // указали больше, чем возможно. В перегрузке + мы сложем текущую и нужную для смещения позицию, а затем используем
    // этот метод для перевода в правильную позицию, куда сместиться ось)
    public void Perevod()
    {
        int overflow = uposition / 256;
        position = position + overflow;
        uposition = uposition % 256;
        if (uposition < 0)
        {
            uposition += 256;
            position -= 1;
        }
    }

    public static Position operator +(Position a, Position b)
    {
        Position
            p = new Position(a.position + b.position,
                a.uposition +
                b.uposition); //Получаем позицию , которая получиться при смещении, которая может быть больше возможного. В методе ниже мы как раз переводим это переполнение в правильную позицию
        p.Perevod();

        return p;
    }

    public override string ToString() // вроде используется для вывода. Переопределю на всякий случай для логов
    {
        return $"Position: {position} + uPosition: {uposition} ";
    }
}
}

namespace Vlsu.Gb1242.CameraProcessingLib.Methods
{
public static class Table
{
    private static Position[] _historyPositionH = new Position[15];
    private static Position[] _historyPositionV = new Position[15];
    private const int MaxHistorySize = 15;       // Размер буфера (скользящее окно)
    private static int _historyIndex;           // Текущий индекс в буфере
    private static int _historyCount;            // Количество заполненных элементов
    private static readonly double[] _timeHistory = new double[15];

    public static IReadOnlyList<Position> PositionHistoryH => _historyPositionH.AsReadOnly();
    public static IReadOnlyList<Position> PositionHistoryV => _historyPositionV.AsReadOnly();

    public static void AddHistoryPositions(Position positionH, Position positionV, double time)
        {
            _historyPositionH[_historyIndex] = positionH;
            _historyPositionV[_historyIndex] = positionV;
            _timeHistory[_historyIndex] = time;
            _historyIndex = (_historyIndex + 1) % MaxHistorySize;
            _historyCount = System.Math.Min(_historyCount + 1, MaxHistorySize);
        }
    
        public static(Position[], Position[])? GetHistory()
        {

            if (_historyCount == 0)
                return null; // История пуста

            var positionsH = new Position[_historyCount];
            var positionsV = new Position[_historyCount];

            for (int i = 0; i < _historyCount; i++)
            {
                int index = (_historyIndex - _historyCount + i + MaxHistorySize) % MaxHistorySize;
                positionsH[i] = _historyPositionH[index];
                positionsV[i] = _historyPositionV[index];
            }

            return (positionsH, positionsV);
        }

         public static Position[] GetHistoryH()
        {

            if (_historyCount == 0)
                return null; // История пуста

            var positionsH = new Position[_historyCount];


            for (int i = 0; i < _historyCount; i++)
            {
                int index = (_historyIndex - _historyCount + i + MaxHistorySize) % MaxHistorySize;
                positionsH[i] = _historyPositionH[index];
            }

            return positionsH;
        }

        public static Position[] GetHistoryV()
        {

            if (_historyCount == 0)
                return null; // История пуста

            var positionsV = new Position[_historyCount];

            for (int i = 0; i < _historyCount; i++)
            {
                int index = (_historyIndex - _historyCount + i + MaxHistorySize) % MaxHistorySize;
                positionsV[i] = _historyPositionV[index];
            }

            return positionsV;
        }

        public static Position? GetLastHistoryPositionH()
        {
            if (_historyCount == 0)
                return null; // История пуста

            int lastIndex = (_historyIndex - 1 + MaxHistorySize) % MaxHistorySize;
            return _historyPositionH[lastIndex];
        }
        public static Position? GetLastHistoryPositionV()
        {
            if (_historyCount == 0)
                return null; // История пуста

            int lastIndex = (_historyIndex - 1 + MaxHistorySize) % MaxHistorySize;
            return _historyPositionV[lastIndex];
        }

        public static Position? GetFirstHistoryPositionH()
        {
            
            if (_historyCount == 0)
                    return null; // История пуста

            int firstIndex = (_historyIndex - _historyCount + 0 + MaxHistorySize) % MaxHistorySize;

            return _historyPositionH[firstIndex];
        }

        public static Position? GetFirstHistoryPositionV()
        {
            
            if (_historyCount == 0)
                    return null; // История пуста

            int firstIndex = (_historyIndex - _historyCount + 0 + MaxHistorySize) % MaxHistorySize;

            return _historyPositionV[firstIndex];
        }
         public static double[] GetHistoryTime()
        {
            var times = new double[_historyCount];

            for (int i = 0; i < _historyCount; i++)
            {
                int index = (_historyIndex - _historyCount + i + MaxHistorySize) % MaxHistorySize;
                times[i] = _timeHistory[index];
            }

            return times;

        }

        public static int GetHistoryCount() => _historyCount;
        
}
}