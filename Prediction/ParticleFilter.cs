using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;

namespace CameraProcessingLib.Methods
{
    public class Particle
    {
        public double X, Y, VX, VY, AX, AY, Angle;
        public double Weight;

        public Particle Clone() => new Particle
        {
            X = this.X,
            Y = this.Y,
            VX = this.VX,
            VY = this.VY,
            AX = this.AX,
            AY = this.AY,
            Angle = this.Angle,
            Weight = this.Weight
        };
    }

    public delegate void MotionModel(Particle particle, double dt, Func<double, double> gaussian);
    public class ParticleFilter
    {
        private Particle[] particles;
        private readonly int numParticles;
        private readonly Dictionary<string, MotionModel> motionModels;
        private readonly double[,] processNoiseCovariance;
        private readonly Random globalRandom = new Random();

        private double processNoiseStd = 1.0;
        private double measurementNoiseStd = 1.0;
        private string currentModel;
        private double? prevAngle = null;

        public ParticleFilter(int numParticles, double[] initialPosition, string initialModel = "linear", double initNoise = 1.0)
        {
            if (numParticles <= 0) throw new ArgumentException("Number of particles must be positive.");
            if (initialPosition == null || initialPosition.Length != 2) throw new ArgumentException("Initial position must be 2D.");

            this.numParticles = numParticles;
            this.currentModel = initialModel;
            this.processNoiseCovariance = new double[2, 2] { { 1.0, 0.0 }, { 0.0, 1.0 } };

            particles = Enumerable.Range(0, numParticles)
                .Select(_ => new Particle
                {
                    X = initialPosition[0] + Gaussian(0, initNoise),
                    Y = initialPosition[1] + Gaussian(0, initNoise),
                    VX = Gaussian(0, initNoise * 0.5),
                    VY = Gaussian(0, initNoise * 0.5),
                    AX = 0,
                    AY = 0,
                    Angle = 0,
                    Weight = 1.0 / numParticles
                })
                .ToArray();

            motionModels = new Dictionary<string, MotionModel>
        {
            { "linear", LinearMotion },
            { "acceleration", AccelerationMotion },
            { "curvilinear", CurvilinearMotion }
        };
        }

        public void UpdateNoiseStdAndModel(double[] measurement, double[] prevMeasurement, double dt, double confidence)
        {
            if (!IsValidMeasurement(measurement) || !IsValidMeasurement(prevMeasurement) || dt <= 0)
                return;

            confidence = Math.Clamp(confidence, 0, 1);

            double dx = measurement[0] - prevMeasurement[0];
            double dy = measurement[1] - prevMeasurement[1];
            double delta = Math.Sqrt(dx * dx + dy * dy) / dt;

            double angle = Math.Atan2(dy, dx);
            double angleChange = 0;

            if (prevAngle.HasValue)
            {
                angleChange = Math.Abs(angle - prevAngle.Value);
                angleChange = Math.Min(angleChange, 2 * Math.PI - angleChange);
            }
            prevAngle = angle;


            if (angleChange > 0.4)
                currentModel = "curvilinear";
            else if (delta > 30)
                currentModel = "acceleration";
            else
                currentModel = "linear";


            processNoiseStd = delta switch
            {
                < 10 => 0.5,
                < 30 => 1.5,
                < 60 => 3.0,
                _ => 5.0
            };
            if (angleChange > 0.5 && delta > 20) processNoiseStd += 1.0;


            processNoiseCovariance[0, 0] = processNoiseStd * processNoiseStd;
            processNoiseCovariance[1, 1] = processNoiseStd * processNoiseStd;
            processNoiseCovariance[0, 1] = processNoiseStd * processNoiseStd * 0.2;
            processNoiseCovariance[1, 0] = processNoiseCovariance[0, 1];


            measurementNoiseStd = confidence switch
            {
                > 0.9 => 5.0,
                > 0.7 => 10.0,
                _ => 15.0
            };
        }


        public void Predict(double dt)
        {
            if (dt <= 0) return;
            if (!motionModels.ContainsKey(currentModel)) currentModel = "linear";

            Parallel.For(0, particles.Length, i =>
            {
                motionModels[currentModel](particles[i], dt, std => Gaussian(0, std));
                EnsureFinite(particles[i]);
            });
        }


        public void Update(double[] measurement)
        {
            if (!IsValidMeasurement(measurement)) return;

            double sumWeights = 0;
            foreach (var p in particles)
            {
                double dx = p.X - measurement[0];
                double dy = p.Y - measurement[1];
                double distSquared = dx * dx + dy * dy;
                double likelihood = Math.Exp(-distSquared / (2 * measurementNoiseStd * measurementNoiseStd));
                likelihood /= (2 * Math.PI * measurementNoiseStd * measurementNoiseStd); // normalization
                p.Weight = likelihood;
                sumWeights += p.Weight;
            }

            if (sumWeights < 1e-10)
            {
                foreach (var p in particles) p.Weight = 1.0 / numParticles;
            }
            else
            {
                foreach (var p in particles) p.Weight /= sumWeights;
            }

            double neff = 1.0 / particles.Sum(p => p.Weight * p.Weight);
            if (neff < numParticles / 3.0) Resample();
        }


        public void Resample()
        {
            var newParticles = new Particle[numParticles];
            double step = 1.0 / numParticles;
            double r = globalRandom.NextDouble() * step;
            double c = particles[0].Weight;
            int i = 0;

            for (int m = 0; m < numParticles; m++)
            {
                double U = r + m * step;
                while (U > c && i < particles.Length - 1)
                {
                    i++;
                    c += particles[i].Weight;
                }
                newParticles[m] = particles[i].Clone();
                newParticles[m].Weight = 1.0 / numParticles;
            }
            particles = newParticles;
        }


        public double[] Estimate()
        {
            double x = 0, y = 0;
            foreach (var p in particles)
            {
                x += p.X * p.Weight;
                y += p.Y * p.Weight;
            }
            return new[] { x, y };
        }

        public Particle[] GetParticles() => particles;

        public string ExportParticlesToCsv()
        {
            var csv = new System.Text.StringBuilder();
            csv.AppendLine("X,Y,VX,VY,AX,AY,Angle,Weight");
            foreach (var p in particles)
                csv.AppendLine($"{p.X},{p.Y},{p.VX},{p.VY},{p.AX},{p.AY},{p.Angle},{p.Weight}");
            return csv.ToString();
        }


        private void LinearMotion(Particle p, double dt, Func<double, double> gaussian)
        {
            var noise = MultivariateGaussian(gaussian);
            p.X += p.VX * dt + noise[0];
            p.Y += p.VY * dt + noise[1];
            p.VX += gaussian(processNoiseStd);
            p.VY += gaussian(processNoiseStd);
        }

        private void AccelerationMotion(Particle p, double dt, Func<double, double> gaussian)
        {
            var noise = MultivariateGaussian(gaussian);
            p.X += p.VX * dt + 0.5 * p.AX * dt * dt + noise[0];
            p.Y += p.VY * dt + 0.5 * p.AY * dt * dt + noise[1];
            p.VX += p.AX * dt + gaussian(processNoiseStd);
            p.VY += p.AY * dt + gaussian(processNoiseStd);
            p.AX += gaussian(processNoiseStd);
            p.AY += gaussian(processNoiseStd);
        }

        private void CurvilinearMotion(Particle p, double dt, Func<double, double> gaussian)
        {
            var noise = MultivariateGaussian(gaussian);
            double speed = Math.Sqrt(p.VX * p.VX + p.VY * p.VY);
            double angleChange = gaussian(processNoiseStd * 0.1);
            p.Angle += angleChange;
            p.X += speed * Math.Cos(p.Angle) * dt + noise[0];
            p.Y += speed * Math.Sin(p.Angle) * dt + noise[1];
            p.VX = speed * Math.Cos(p.Angle) + gaussian(processNoiseStd * 0.1);
            p.VY = speed * Math.Sin(p.Angle) + gaussian(processNoiseStd * 0.1);
        }


        private double[] MultivariateGaussian(Func<double, double> gaussian)
        {
            double L00 = Math.Sqrt(Math.Max(processNoiseCovariance[0, 0], 1e-6));
            double L10 = processNoiseCovariance[1, 0] / L00;
            double L11 = Math.Sqrt(Math.Max(processNoiseCovariance[1, 1] - L10 * L10, 1e-6));

            double z1 = gaussian(1.0);
            double z2 = gaussian(1.0);

            return new[] { L00 * z1, L10 * z1 + L11 * z2 };
        }

        private double Gaussian(double mean, double stdDev)
        {
            double u1 = 1.0 - globalRandom.NextDouble();
            double u2 = 1.0 - globalRandom.NextDouble();
            double randStdNormal = Math.Sqrt(-2.0 * Math.Log(u1)) * Math.Sin(2.0 * Math.PI * u2);
            return mean + stdDev * randStdNormal;
        }

        private static bool IsValidMeasurement(double[] m) =>
            m != null && m.Length == 2 &&
            !double.IsNaN(m[0]) && !double.IsNaN(m[1]) &&
            !double.IsInfinity(m[0]) && !double.IsInfinity(m[1]);

        private static void EnsureFinite(Particle p)
        {
            if (!double.IsFinite(p.X)) p.X = 0;
            if (!double.IsFinite(p.Y)) p.Y = 0;
            if (!double.IsFinite(p.VX)) p.VX = 0;
            if (!double.IsFinite(p.VY)) p.VY = 0;
            if (!double.IsFinite(p.AX)) p.AX = 0;
            if (!double.IsFinite(p.AY)) p.AY = 0;
            if (!double.IsFinite(p.Angle)) p.Angle = 0;
        }

        public ParticleFilter Clone()
        {
            var clone = (ParticleFilter)this.MemberwiseClone();
            clone.particles = this.particles.Select(p => p.Clone()).ToArray();
            return clone;
        }

    }
}