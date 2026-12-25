using System;

namespace TransferWindowMarkers
{
    internal static class EjectionPlanner
    {
        private struct Escape
        {
            internal double BurnTime;
            internal double ExitTime;
            internal Vector3d BurnVelocity;
            internal Vector3d ExitPosition;
        }

        internal static TransferPlan FindWindow(Orbit parking, CelestialBody targetBody, double earliest, TransferKind kind)
        {
            bool immediate = kind == TransferKind.ImmediateInterplanetary;
            Orbit target = targetBody.orbit;
            Orbit origin = parking.referenceBody.orbit;
            CelestialBody primary = origin.referenceBody;
            double mu = primary.gravParameter;
            double duration = TransferPlanner.HohmannTime(origin, target);
            double wait = immediate ? parking.period :
                Math.Min(TransferPlanner.SynodicPeriod(origin, target), 8 * Math.Max(origin.period, target.period));
            double bestScore = double.PositiveInfinity;
            double bestExit = double.NaN;
            double bestFlight = double.NaN;
            const int departureSlots = 8;
            const int flightSlots = 6;
            var alternatives = new (double exit, double flight, double score)[departureSlots * flightSlots];
            double minFlight = duration * (immediate ? 0.25 : 0.7);
            double maxFlight = duration * (immediate ? 2.75 : 1.45);

            void Evaluate(double exitTime, double flight)
            {
                Vector3d r = origin.getRelativePositionAtUT(exitTime);
                Vector3d v = origin.getOrbitalVelocityAtUT(exitTime);
                double arrival = exitTime + flight;
                if (!TransferPlanner.TryLambert(mu, r, v, target.getRelativePositionAtUT(arrival), flight,
                    out var departure, out var incoming) ||
                    TransferPlanner.Periapsis(mu, r, departure) <= TransferPlanner.MinimumRadius(primary) ||
                    !TryEscape(parking, exitTime, departure - v, out Escape escape) || (!immediate && escape.BurnTime < earliest))
                    return;

                double delay = escape.BurnTime - earliest;
                if (immediate)
                    delay -= parking.period * Math.Floor(delay / parking.period);
                double score = (escape.BurnVelocity - parking.getOrbitalVelocityAtUT(escape.BurnTime)).magnitude +
                    0.45 * (incoming - target.getOrbitalVelocityAtUT(arrival)).magnitude +
                    25 * delay / wait;
                int departureSlot = Math.Min(departureSlots - 1, (int)((exitTime - earliest) / wait * departureSlots));
                int flightSlot = Math.Min(flightSlots - 1, (int)((flight - minFlight) / (maxFlight - minFlight) * flightSlots));
                int slot = departureSlot * flightSlots + flightSlot;
                if (alternatives[slot].flight == 0 || score < alternatives[slot].score)
                    alternatives[slot] = (exitTime, flight, score);
                if (score < bestScore)
                {
                    bestScore = score;
                    bestExit = exitTime;
                    bestFlight = flight;
                }
            }

            TransferPlanner.Search(earliest, wait, minFlight, maxFlight, immediate ? 12 : 56, immediate ? 24 : 12,
                Evaluate, () => (bestExit, bestFlight));
            if (!TransferPlanner.Finite(bestExit))
                return null;

            TransferPlan plan = RefineWindow(parking, targetBody, earliest, kind, bestExit, bestFlight);
            if (plan != null)
                return plan;

            Array.Sort(alternatives, (first, second) => first.score.CompareTo(second.score));
            foreach (var alternative in alternatives)
            {
                if (alternative.flight == 0 || (alternative.exit == bestExit && alternative.flight == bestFlight))
                    continue;
                plan = RefineWindow(parking, targetBody, earliest, kind, alternative.exit, alternative.flight);
                if (plan != null)
                    return plan;
            }
            return null;
        }

        private static TransferPlan RefineWindow(Orbit parking, CelestialBody targetBody, double earliest,
            TransferKind kind, double bestExit, double bestFlight)
        {
            bool immediate = kind == TransferKind.ImmediateInterplanetary;
            Orbit target = targetBody.orbit;
            Orbit origin = parking.referenceBody.orbit;
            CelestialBody primary = origin.referenceBody;
            double mu = primary.gravParameter;

            // Refit using the actual time and offset at the edge of the departing body's SOI.
            double exit = bestExit;
            double arrivalTime = bestExit + bestFlight;
            Vector3d offset = Vector3d.zero;
            Escape refined = default;
            for (int pass = 0; pass < 12; pass++)
            {
                Vector3d r = origin.getRelativePositionAtUT(exit) + offset;
                Vector3d v = origin.getOrbitalVelocityAtUT(exit);
                Vector3d targetPosition = target.getRelativePositionAtUT(arrivalTime);
                if (!TransferPlanner.TryLambert(mu, r, v, targetPosition, arrivalTime - exit, out _, out var incoming))
                    return null;

                Vector3d aim = TransferPrediction.CaptureAim(targetBody, targetPosition,
                    incoming - target.getOrbitalVelocityAtUT(arrivalTime));
                if (!TransferPlanner.TryLambert(mu, r, v, aim, arrivalTime - exit, out var departure, out _) ||
                    (immediate && TransferPlanner.Periapsis(mu, r, departure) <= TransferPlanner.MinimumRadius(primary)) ||
                    !TryEscape(parking, exit, departure - v, out refined))
                    return null;

                if (immediate)
                {
                    // Put the burn on the next pass through the ejection point and refit at the resulting SOI exit.
                    double shift = parking.period * Math.Floor((refined.BurnTime - earliest) / parking.period);
                    exit = refined.ExitTime - shift;
                    arrivalTime -= shift;
                    offset = refined.ExitPosition;
                }
                else if (refined.BurnTime < earliest)
                {
                    exit += parking.period;
                    arrivalTime += parking.period;
                }
                else
                {
                    exit = refined.ExitTime;
                    offset = refined.ExitPosition;
                }

                if (pass >= 5 && refined.BurnTime >= earliest &&
                    (!immediate || refined.BurnTime < earliest + parking.period) &&
                    PredictCapture(parking, refined, primary, targetBody))
                    return CreatePlan(kind, refined, arrivalTime);
            }

            return null;
        }

        private static bool PredictCapture(Orbit parking, Escape escape, CelestialBody primary, CelestialBody target)
        {
            Orbit escapeOrbit = TransferPrediction.FromBurn(parking, escape.BurnTime, escape.BurnVelocity);
            return TransferPrediction.TryNextPatch(escapeOrbit, escape.BurnTime, primary, out Orbit cruise) &&
                TransferPrediction.TryNextPatch(cruise, escapeOrbit.EndUT, target, out Orbit encounter) &&
                TransferPrediction.CanCapture(encounter);
        }

        internal static TransferPlan ReturnToParent(Orbit parking, double earliest)
        {
            Orbit origin = parking.referenceBody.orbit;
            CelestialBody parent = origin.referenceBody;
            double mu = parent.gravParameter;
            double safe = TransferPrediction.SafeRadius(parent);
            double radius = safe + Math.Min(30000, (origin.PeR - safe) / 4);
            double exit = earliest + parking.period;
            Vector3d offset = Vector3d.zero;
            for (int pass = 0; pass < 12; pass++)
            {
                Vector3d position = origin.getRelativePositionAtUT(exit) + offset;
                Vector3d velocity = origin.getOrbitalVelocityAtUT(exit);
                double apocenter = position.magnitude;
                double axis = (apocenter + radius) / 2;
                Vector3d tangent = Vector3d.Exclude(position.normalized, velocity).normalized;
                Vector3d required = tangent * Math.Sqrt(mu * (2 / apocenter - 1 / axis));
                if (!TryEscape(parking, exit, required - velocity, out Escape escape))
                    return null;

                exit = escape.ExitTime;
                offset = escape.ExitPosition;
                if (escape.BurnTime < earliest)
                {
                    exit += parking.period * Math.Ceiling((earliest - escape.BurnTime) / parking.period);
                    continue;
                }

                Orbit escapeOrbit = TransferPrediction.FromBurn(parking, escape.BurnTime, escape.BurnVelocity);
                if (TransferPrediction.TryNextPatch(escapeOrbit, escape.BurnTime, parent, out Orbit arrival) &&
                    TransferPrediction.CanCapture(arrival))
                    return CreatePlan(TransferKind.ReturnToParent, escape, arrival.TimeOfTrueAnomaly(0, escapeOrbit.EndUT));
            }

            return null;
        }

        private static TransferPlan CreatePlan(TransferKind kind, Escape escape, double arrivalTime)
        {
            return new TransferPlan { Kind = kind, BurnTime = escape.BurnTime, ArrivalTime = arrivalTime, BurnVelocity = escape.BurnVelocity };
        }

        private static bool TryEscape(Orbit parking, double desiredExitTime, Vector3d exitVelocity, out Escape escape)
        {
            escape = default;
            double soi = parking.referenceBody.sphereOfInfluence;
            double mu = parking.referenceBody.gravParameter;
            double radius = parking.semiMajorAxis;
            Vector3d normal = Vector3d.Cross(parking.getRelativePositionAtUT(desiredExitTime),
                parking.getOrbitalVelocityAtUT(desiredExitTime)).normalized;
            Vector3d exitDirection = exitVelocity.normalized;
            Vector3d projected = Vector3d.Exclude(normal, exitDirection);
            double projection = projected.magnitude;
            if (projection < 1e-6)
                return false;

            Vector3d forward = projected / projection;
            for (int pass = 0; pass < (parking.eccentricity > 0.2 ? 12 : 4); pass++)
            {
                double speedSquared = exitVelocity.sqrMagnitude + 2 * mu * (1 / radius - 1 / soi);
                double eccentricity = radius * speedSquared / mu - 1;
                if (eccentricity <= 0)
                    return false;

                double cosAnomaly = (radius * (1 + eccentricity) / soi - 1) / eccentricity;
                if (cosAnomaly <= -1 || cosAnomaly >= 1)
                    return false;

                double sinAnomaly = Math.Sqrt(1 - cosAnomaly * cosAnomaly);
                double transverse = eccentricity + cosAnomaly;
                double alongRadial = -sinAnomaly / Math.Sqrt(sinAnomaly * sinAnomaly + transverse * transverse);
                double cosBearing = alongRadial / projection;
                if (Math.Abs(cosBearing) >= 1)
                    return false;

                Vector3d radial = forward * cosBearing - Vector3d.Cross(normal, forward) * Math.Sqrt(1 - cosBearing * cosBearing);
                Vector3d tangent = ((exitDirection - radial * alongRadial) * Math.Sign(transverse)).normalized;
                double coast = CoastTime(mu, radius, eccentricity, Math.Acos(cosAnomaly));
                double idealBurn = desiredExitTime - coast;
                double anomaly = parking.GetTrueAnomalyOfZupVector(radial);
                double burn = parking.TimeOfTrueAnomaly(anomaly, idealBurn - parking.period / 2);
                if (!TransferPlanner.Finite(burn))
                    return false;

                escape = new Escape
                {
                    BurnTime = burn,
                    ExitTime = burn + coast,
                    BurnVelocity = tangent * Math.Sqrt(speedSquared),
                    ExitPosition = soi * (radial * cosAnomaly + tangent * sinAnomaly)
                };
                radius = parking.GetRadiusAtUT(burn);
            }
            return true;
        }

        private static double CoastTime(double mu, double periapsis, double eccentricity, double anomaly)
        {
            double t = Math.Tan(anomaly / 2);
            double difference = eccentricity - 1;
            if (Math.Abs(difference) < 1e-5)
                return Math.Sqrt(2 * periapsis * periapsis * periapsis / mu) * (t + t * t * t / 3);

            double axis = periapsis / Math.Abs(difference);
            double scale = Math.Sqrt(axis * axis * axis / mu);
            double q = Math.Sqrt(Math.Abs(difference) / (eccentricity + 1)) * t;
            if (difference > 0)
            {
                double h = Math.Log((1 + q) / (1 - q));
                return scale * (eccentricity * Math.Sinh(h) - h);
            }

            double e = 2 * Math.Atan(q);
            return scale * (e - eccentricity * Math.Sin(e));
        }
    }
}
