using MathNet.Numerics.LinearAlgebra;
using OpenCvSharp;
using System;
using System.Collections.Generic;
using System.Linq;
using CameraProcessingLib.Interfaces;

namespace CameraProcessingLib.Methods
{
    public class PolynomialRegression
    {
        private int WindowSize;
        private int _degree;
        public int CheckPredicted { set; get; }
        public int CountError = 0;

        public Point PredictedCoordinate { set; get; }

        public PolynomialRegression(double[] time, List<Point> coordinateHistory, int Window, int max_degree = 4)
        {
            WindowSize = Window;
            if (time.Length < WindowSize || coordinateHistory.Count < WindowSize)
            {
                throw new ArgumentException("short history of movement");
            }

            SelectBestDegree(time, coordinateHistory, max_degree);
        }

        public double[] Evaluate(double[] time, double[] axis, double[] timePrediction, int? degree = null)
        {
            int usedDegree = degree ?? _degree;

            if (time.Length < usedDegree + 1 || axis.Length < usedDegree + 1 || timePrediction.Length < 1)
                throw new ArgumentException("Invalid input data for evaluation");

            int n = time.Length;

            double meanTime = time.Average();
            double stdTime = Math.Sqrt(time.Select(t => Math.Pow(t - meanTime, 2)).Sum() / n);
            double[] normTime = time.Select(t => (t - meanTime) / stdTime).ToArray();

            double meanAxis = axis.Average();
            double[] centeredAxis = axis.Select(a => a - meanAxis).ToArray();

            var design = Matrix<double>.Build.Dense(n, usedDegree + 1, (i, j) => Math.Pow(normTime[i], j));

            var y = Vector<double>.Build.Dense(centeredAxis);
            var coef = design.QR().Solve(y);

            double[] predictions = new double[timePrediction.Length];
            for (int i = 0; i < timePrediction.Length; i++)
            {
                double tNorm = (timePrediction[i] - meanTime) / stdTime;

                double sum = 0;
                for (int j = 0; j <= usedDegree; j++)
                {
                    sum += coef[j] * Math.Pow(tNorm, j);
                }

                predictions[i] = sum + meanAxis;
            }

            return predictions;
        }



        public int SelectBestDegree(double[] time, List<Point> coordinateHistory, int max_degree = 4)
        {
            if (time.Length != coordinateHistory.Count || time.Length < WindowSize)
            {
                throw new ArgumentException("Time and coordinate history must have the same length and at least 15 points");
            }

            double minError = double.PositiveInfinity;
            int bestDegree = 2;

            for (int iDegree = 2; iDegree <= max_degree; iDegree++)
            {
                double error = 0;

                for (int j = 6; j < time.Length - 1; j++)
                {
                    var predX = Evaluate(time.Take(j).ToArray(), coordinateHistory.Take(j).Select(p => (double)p.X).ToArray(), new double[] { time[j + 1] }, iDegree)[0];
                    var predY = Evaluate(time.Take(j).ToArray(), coordinateHistory.Take(j).Select(p => (double)p.Y).ToArray(), new double[] { time[j + 1] }, iDegree)[0];

                    error += Math.Sqrt(Math.Pow(predX - coordinateHistory[j + 1].X, 2) + Math.Pow(predY - coordinateHistory[j + 1].Y, 2));
                }

                error /= time.Length - 6;

                if (error < minError)
                {
                    minError = error;
                    bestDegree = iDegree;
                }
            }

            _degree = bestDegree;
            return bestDegree;
        }
    }
}