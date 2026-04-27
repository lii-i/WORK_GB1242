namespace CameraApp.Hardware
{
    public static class LensOffset
    {
        public static int[] intervals = { 50, 100, 200, 300, 500, 700, 1000 };

        public static double[,] coef =
        {
            {-10.0, 0.12419472554431156, 0.0, -6.0778902177246242E-06},
            {-4.55, 0.078610548911376879, -0.00091168353265869367, 3.5557804354492487E-06},
            {-2.25, 0.0029472554431156095, 0.00015505059797608095, -7.4523152407237047E-07},
            {-1.15, 0.011600429316160687, -6.8518859245630183E-05, 1.3383356332413374E-07},
            {-0.5, 0.00025291321680466082, 1.178127874885005E-05, -2.7729224164366768E-08},
            {-0.2, 0.0016379178166206687, -4.8562557497700096E-06, 5.3958397219666772E-09}
        };

        // distance — в метрах (int)
        public static double? CalculateLensOffset(int distance)
        {
            double? offset = null;

            if (distance <= intervals[0]) return -10.0;
            if (distance >= intervals[6]) return 0.0;

            for (int i = 0; i < intervals.Length - 1; i++)
            {
                if (distance >= intervals[i] && distance <= intervals[i + 1])
                {
                    double dx = distance - intervals[i];
                    offset = coef[i, 0]
                           + coef[i, 1] * dx
                           + coef[i, 2] * dx * dx
                           + coef[i, 3] * dx * dx * dx;
                    break;
                }
            }

            return offset;
        }
    }
}
