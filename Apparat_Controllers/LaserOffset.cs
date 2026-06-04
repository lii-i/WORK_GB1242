using System;


    public class LaserOffset 
    {
        // Чтобы не забыть: Если лазер справа, то LaserOffsetOfCamera положительный, если слева - отрицательный
        public double LaserOffsetOfCamera { get; }
        public double CenterX { get; }
        public double CalibrationFrameWidth => CenterX * 2.0;
        public double Fx { get; private set; }

        public  LaserOffset (double[] distancesMeters, double[] measuredPixels, double laserOffsetOfCamera, double centerX)
        {
            LaserOffsetOfCamera = laserOffsetOfCamera;
            CenterX = centerX;
            CalibrateFx(distancesMeters, measuredPixels);
        }

        // Чтобы не забыть: distancesMeters - дистанция замеров в метрах; measuredPixels - координата по х расположения лазерного излучения
        public void CalibrateFx(double[] distancesMeters, double[] measuredPixels)
        {
            if (distancesMeters == null)
                throw new ArgumentNullException(nameof(distancesMeters), "Массив дистанций калибровки не должен быть null");
            
            if (measuredPixels == null)
                throw new ArgumentNullException(nameof(measuredPixels), "Массив измеренных пикселей не должен быть null");

            if (distancesMeters.Length == 0 || distancesMeters.Length != measuredPixels.Length)
                throw new ArgumentException("Массивы дистанций и пикселей должны быть непустыми и одинаковой длины");

            if (LaserOffsetOfCamera == 0)
                throw new ArgumentException("LaserOffsetOfCamera не должен быть равен 0");

            double sumNumerator = 0;   // Сумма для числителя МНК
            double sumDenominator = 0; // Сумма для знаменателя МНК
            int validCount = 0;

            for (int i = 0; i < distancesMeters.Length; i++)
            {
                double z = distancesMeters[i];
                double xPixel = measuredPixels[i];

                if (z <= 0 || double.IsNaN(z) || double.IsInfinity(z) || double.IsNaN(xPixel) || double.IsInfinity(xPixel))
                    continue;

                // Математическая модель: (xPixel - CenterX) = Fx * (-LaserOffsetOfCamera / z)
                // Представим в виде линейной зависимости: y = Fx * k
                double y = xPixel;
                double k = LaserOffsetOfCamera / z;

                // Формула МНК для линии, проходящей через ноль (y = Fx * k): Fx = sum(k * y) / sum(k^2)
                sumNumerator += k * y;
                sumDenominator += k * k;
                validCount++;
            }

            if (validCount == 0 || sumDenominator == 0)
                throw new ArgumentException("Не удалось вычислить Fx: нет корректных калибровочных точек для смещения лазера");

            Fx = sumNumerator / sumDenominator;
        }

        public double CalculateLaserOffset(double distanceMeters)
        {
            if (distanceMeters <= 0 || double.IsNaN(distanceMeters) || double.IsInfinity(distanceMeters))
                return CenterX;

            return Fx * (LaserOffsetOfCamera / distanceMeters);
        }
    }
