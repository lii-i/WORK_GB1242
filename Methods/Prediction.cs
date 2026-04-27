using CameraProcessingLib.Interfaces;
using CameraProcessingLib.Models;
using CameraProcessingLib.Methods;
using OpenCvSharp;
using Vlsu.Gb1242;
using CameraProcessingLib.Utils;
using System.ComponentModel.DataAnnotations.Schema;
using System.Diagnostics;

namespace Vlsu.Gb1242.CameraProcessingLib.Methods;
public class Prediction
{
    private readonly IAppConfig _config;
    private int WindowSize;
    private ILogger _logger;
    private double? NominalVideoFps { get; set; }
    private double _predictionTimeOffset;
    private Stopwatch stopwatch = null;

    public Prediction(ILogger logger, IAppConfig config)
    {
        _config = config;
        _logger = logger;
        WindowSize = config.Tracker.WindowSize;
        _predictionTimeOffset = _config.Tracker.PredictionTimeOffset;
    }

    public void Predict(TrackedObject tracker, int frameCount, double? NominalVideoFps) 
    {
         double FrameProcessingDelay = 0.05;

        if(stopwatch == null)
        {
            stopwatch = Stopwatch.StartNew();
        }
        else
        {
            FrameProcessingDelay = stopwatch.Elapsed.TotalSeconds;
            stopwatch.Restart();
        }

        if (tracker.GetHistoryCount() >= WindowSize)
        {

            Point[] historyPoints = tracker.GetHistoryPoints();
            Point[]? offsetPoints = OffsetSubtraction(historyPoints);

            if(offsetPoints == null) return;
           
            double SpeedX = GetSpeed(tracker.GetHistoryTime(), offsetPoints, (Point[]? points, int i_prev, int i) => {
                return points[i].X - points[i_prev].X;     
            });
            
            double SpeedY = GetSpeed(tracker.GetHistoryTime(), offsetPoints, (Point[]? points, int i_prev, int i) => {
                return points[i].Y - points[i_prev].Y;     
            });
            
            double SpeedH = GetSpeed(Table.GetHistoryTime(), Table.GetHistoryH(), (Position[] positionsH, int i_prev, int i) => {
                const int MicroSteps = 256;
                return (positionsH[i].position * MicroSteps + positionsH[i].uposition) - (positionsH[i_prev].position * MicroSteps + positionsH[i_prev].uposition);    
            }) / 0.153846 / 256;
    
            double SpeedV = GetSpeed(Table.GetHistoryTime(), Table.GetHistoryV(), (Position[] positionsV, int i_prev, int i) => {
                const int MicroSteps = 256;
                return (positionsV[i].position * MicroSteps + positionsV[i].uposition) - (positionsV[i_prev].position * MicroSteps + positionsV[i_prev].uposition);    
            }) / -0.153846 / 256;

        
            const double captureDelay = 0.01;

            SpeedH = Math.Abs(SpeedH);
            SpeedV = Math.Abs(SpeedV);
            SpeedX = Math.Abs(SpeedX);
            SpeedY = Math.Abs(SpeedY);

            double Eps = 40;
            const float k = 1.2f;

            double PredictionTimeOffsetX = _predictionTimeOffset;
            double PredictionTimeOffsetY = _predictionTimeOffset;

            if(SpeedH > SpeedX)
            {
                double timeX = k * (((FrameProcessingDelay + captureDelay) * SpeedH) / (SpeedH - SpeedX));
                if(timeX < PredictionTimeOffsetX) PredictionTimeOffsetX = timeX;
            }

            if(SpeedV > SpeedY)
            {
                double timeY = k * (((FrameProcessingDelay + captureDelay) * SpeedV) / (SpeedV - SpeedY));
                if(timeY < PredictionTimeOffsetY) PredictionTimeOffsetY = timeY;
            }

            _logger.LogError($"Speeds: SpeedH: {SpeedH} SpeedV: {SpeedV} SpeedX: {SpeedX} SpeedY:{SpeedY}  PredTime: {PredictionTimeOffsetX}, {PredictionTimeOffsetY}");

            var pred = PredictionPolynomialRegression(tracker, frameCount, NominalVideoFps, PredictionTimeOffsetX, PredictionTimeOffsetY);
            
            Point? lastPoint = tracker.GetLastHistoryPoint();
            Point? offsetLastPoint = OffsetSubtractionLastPoint(lastPoint);
            
            tracker.PredictedPoint = lastPoint != null && offsetLastPoint != null && pred !=null ? new Point(lastPoint.Value.X + (pred.Value.X - offsetLastPoint.Value.X), lastPoint.Value.Y + (pred.Value.Y - offsetLastPoint.Value.Y)) : null;
        }
        else
        {
            tracker.PredictedPoint = null;
        }
    }

    public double GetSpeed<T>(double[] time, T[] data, Func<T[], int, int, double> GetSpeedData)
    {
        if (data.Length < 2 || data == null) 
            return 0.0;

        double[] Speeds = new double[data.Length - 1];

        if(typeof(T) == typeof(Position)){
            _logger.LogError("///////////////////////////");
            }
        
        for (int i = 1; i < data.Length; i++)
        {
            double timeD = time[i] - time[i - 1];

            if (timeD <= 0) continue;

            double D = GetSpeedData(data, i - 1, i);

            Speeds[i-1] = D / timeD;

            if(typeof(T) == typeof(Position)){
                _logger.LogError($"{Speeds[i - 1]}");
            }
        }

        double medianSpeed = Speeds.Median();

        if(typeof(T) == typeof(Position)){
                _logger.LogError($"{medianSpeed}");
            _logger.LogError("///////////////////////////");
            }

       
        return medianSpeed; 
    }

    public Point[]? OffsetSubtraction(Point[] coordinateHistory)
        {
            const double PixelsPerStepH = 0.153846;
            const double PixelsPerStepV = -0.153846;
            const int MicroStepsPerStep = 256;

            Point[] result = new Point[coordinateHistory.Length];
            result[0] = coordinateHistory[0];

           var history = Table.GetHistory();
            if (!history.HasValue)
            {
                return null;
            }

            var (positionH, positionV) = history.Value;

            long baseH = positionH[0].position * MicroStepsPerStep + positionH[0].uposition;
            long baseV = positionV[0].position * MicroStepsPerStep + positionV[0].uposition;

            for (int i = 1; i < coordinateHistory.Length; i++)
            {

                long curH = positionH[i].position * MicroStepsPerStep + positionH[i].uposition;
                long curV = positionV[i].position * MicroStepsPerStep + positionV[i].uposition;

                double offsetX = (curH - baseH) / (PixelsPerStepH * MicroStepsPerStep);
                double offsetY = (curV - baseV) / (PixelsPerStepV * MicroStepsPerStep);

                result[i] = new Point(
                    coordinateHistory[i].X + offsetX,
                    coordinateHistory[i].Y + offsetY
                );
            }

            return result;
        }
        private Point? OffsetSubtractionLastPoint(Point? lastPoint)
        {

            const double PixelsPerStepH = 0.153846;
            const double PixelsPerStepV = -0.153846;
            const int MicroStepsPerStep = 256;

            Position? lastPositionH = Table.GetLastHistoryPositionH(); 
            Position? lastPositionV = Table.GetLastHistoryPositionV();

            Position? firstPositionH = Table.GetFirstHistoryPositionH();
            Position? firstPositionV = Table.GetFirstHistoryPositionV();

            if(lastPositionH == null || lastPoint == null) return null;

            long lastPositionHmicroStep = lastPositionH.Value.position * MicroStepsPerStep + lastPositionH.Value.uposition;
            long lastPositionVmicroStep = lastPositionV.Value.position * MicroStepsPerStep + lastPositionV.Value.uposition;
            
            long firstPositionHmicroStep = firstPositionH.Value.position * MicroStepsPerStep + firstPositionH.Value.uposition;
            long firstPositionVmicroStep = firstPositionV.Value.position * MicroStepsPerStep + firstPositionV.Value.uposition;
            
            double offsetX = (lastPositionHmicroStep - firstPositionHmicroStep) / (PixelsPerStepH * MicroStepsPerStep);
            double offsetY = (lastPositionVmicroStep - firstPositionVmicroStep) / (PixelsPerStepV * MicroStepsPerStep);

            return new Point(
                    lastPoint.Value.X + offsetX,
                    lastPoint.Value.Y + offsetY
                );
        }


        private Point? PredictionPolynomialRegression(TrackedObject tracker, int frameCount, double? NominalVideoFps, double PredictionTimeOffsetX, double PredictionTimeOffsetY)
        {
            try
            {
                double predX;
                double predY;

               var (pointsNoOffset, times) = tracker.GetHistory();

                Point[]? points = OffsetSubtraction(tracker.GetHistoryPoints());

                if(points == null)
                {
                    throw new Exception("points - null");
                }


                double predTimeX = times[^1] + PredictionTimeOffsetX;
                double predTimeY = times[^1] + PredictionTimeOffsetY;

                // double frameDt;
                // if (NominalVideoFps.HasValue && NominalVideoFps.Value > 0)
                // {
                //     frameDt = 1.0 / NominalVideoFps.Value;
                // }
                // else
                // {
                //     double[] _fps = new double[WindowSize - 1];
                //     for (int i = 0; i < times.Length - 1; i++)
                //         _fps[i] = times[i + 1] - times[i];

                //     Array.Sort(_fps);
                //     frameDt = _fps.Median();
                // }

                // double predictFrame = //на какой кадр предсказываем

                if (tracker.PolynomialRegression == null)
                {
                    tracker.PolynomialRegression = new PolynomialRegression(times, new List<Point>(points), WindowSize);

                    var xs = new double[points.Length];
                    var ys = new double[points.Length];
                    for (int i = 0; i < points.Length; i++)
                    {
                        xs[i] = points[i].X;
                        ys[i] = points[i].Y;
                    }

                    predX = tracker.PolynomialRegression.Evaluate(times, xs, new double[] { predTimeX })[0];
                    predY = tracker.PolynomialRegression.Evaluate(times, ys, new double[] { predTimeY })[0];

                    //tracker.PolynomialRegression.PredictedCoordinate = new Point((int)predX, (int)predY);
                    //tracker.PolynomialRegression.CheckPredicted = frameCount + PredictionTimeOffset;

                    return new Point((int)predX, (int)predY);
                }

                // if (frameCount == tracker.PolynomialRegression.CheckPredicted)
                // {
                //     double error = Math.Sqrt(
                //         Math.Pow(tracker.PolynomialRegression.PredictedCoordinate.X - points[^1].X, 2) +
                //         Math.Pow(tracker.PolynomialRegression.PredictedCoordinate.Y - points[^1].Y, 2));

                //     if (error > 20)
                //     {
                //         tracker.PolynomialRegression.CountError += 1;
                //         if (tracker.PolynomialRegression.CountError == 3)
                //         {
                //             tracker.PolynomialRegression.SelectBestDegree(times, new List<Point>(points));
                //             tracker.PolynomialRegression.CountError = 0;
                //         }
                //     }
                //     else
                //     {
                //         tracker.PolynomialRegression.CountError = 0;
                //     }
                // }

                {
                    var xs = new double[points.Length];
                    var ys = new double[points.Length];
                    for (int i = 0; i < points.Length; i++)
                    {
                        xs[i] = points[i].X;
                        ys[i] = points[i].Y;
                    }

                    predX = tracker.PolynomialRegression.Evaluate(times, xs, new double[] { predTimeX })[0];
                    predY = tracker.PolynomialRegression.Evaluate(times, ys, new double[] { predTimeY })[0];
                
                }

                // if (frameCount == tracker.PolynomialRegression.CheckPredicted)
                // {
                //     tracker.PolynomialRegression.PredictedCoordinate = new Point((int)predX, (int)predY);
                //     tracker.PolynomialRegression.CheckPredicted = frameCount + PredictionTimeOffset;
                // }
                
                return new Point((int)predX, (int)predY);
            }
            catch (Exception ex)
            {
                _logger.LogError($"Prediction error for ID {tracker.Id}: {ex.Message}");
                return null;
            }
        }
}