using System;

namespace TransferWindowMarkers
{
    internal enum TransferKind
    {
        Local,
        Rendezvous,
        BetweenBodies,
        ImmediateInterplanetary,
        ReturnToParent
    }

    internal sealed class TransferPlan
    {
        internal TransferKind Kind;
        internal double BurnTime;
        internal double ArrivalTime;
        internal Vector3d BurnVelocity;

        internal Orbit MarkerOrbit(Orbit vesselOrbit, double now)
        {
            // On the last parking orbit, the dot identifies this pass of the burn point.
            return Kind == TransferKind.BetweenBodies && BurnTime - now > vesselOrbit.period
                ? vesselOrbit.referenceBody.orbit
                : vesselOrbit;
        }
    }

    internal static class TransferPlanner
    {
        internal static int TrackingLevel(Game.Modes mode)
        {
            if (mode != Game.Modes.CAREER)
                return 3;

            float level = ScenarioUpgradeableFacilities.GetFacilityLevel(SpaceCenterFacility.TrackingStation);
            return Math.Max(1, Math.Min(3, (int)Math.Round(level * 2) + 1));
        }

        internal static bool IsParkingOrbit(Orbit orbit)
        {
            return IsBound(orbit) && orbit.PeR > MinimumRadius(orbit.referenceBody) &&
                orbit.ApR < orbit.referenceBody.sphereOfInfluence;
        }

        internal static bool TryRoute(Orbit parking, ITargetable target, int level,
            out Orbit destination, out TransferKind kind)
        {
            destination = null;
            kind = TransferKind.Local;
            if (level < 2 || target == null || !IsParkingOrbit(parking))
                return false;

            CelestialBody primary = parking.referenceBody;
            Vessel vessel = target.GetVessel();
            if (vessel != null && vessel.situation == Vessel.Situations.ORBITING &&
                IsBound(vessel.orbit) && vessel.orbit.referenceBody == primary && vessel.orbit != parking)
            {
                destination = vessel.orbit;
                kind = TransferKind.Rendezvous;
                return true;
            }

            CelestialBody body = target as CelestialBody;
            // A star's children are planets, so these routes need the interplanetary unlock.
            if (body != null && body != primary && body.referenceBody == primary && IsBound(body.orbit) &&
                (level >= 3 || !primary.isStar))
            {
                destination = body.orbit;
                return true;
            }

            if (body == null || body == primary || !IsBound(primary.orbit))
                return false;

            if (body == primary.referenceBody)
            {
                destination = primary.orbit;
                kind = TransferKind.ReturnToParent;
                return level >= 3;
            }

            // If the target is a moon of another planet, the first leg reaches that planet.
            while (body.referenceBody != null && body.referenceBody != body &&
                body.referenceBody != primary && body.referenceBody != primary.referenceBody)
                body = body.referenceBody;

            if (body == primary || !IsBound(body.orbit))
                return false;

            destination = body.orbit;
            if (body.referenceBody == primary)
                return true;

            kind = level >= 3 ? TransferKind.BetweenBodies : TransferKind.ImmediateInterplanetary;
            return body.referenceBody == primary.referenceBody;
        }

        internal static TransferPlan Find(Orbit source, Orbit destination, TransferKind kind, double now)
        {
            double earliest = now + 12;
            CelestialBody targetBody = kind == TransferKind.Rendezvous || kind == TransferKind.ReturnToParent
                ? null : destination.referenceBody.orbitingBodies.Find(body => body.orbit == destination);
            if (kind == TransferKind.BetweenBodies || kind == TransferKind.ImmediateInterplanetary)
                return targetBody == null ? null : EjectionPlanner.FindWindow(source, targetBody, earliest, kind);
            if (kind == TransferKind.ReturnToParent)
                return EjectionPlanner.ReturnToParent(source, earliest);

            bool rendezvous = kind == TransferKind.Rendezvous;
            if (!rendezvous && targetBody == null)
                return null;
            double duration = HohmannTime(source, destination);
            double wait = rendezvous
                ? Math.Max(source.period, Math.Min(SynodicPeriod(source, destination), 12 * source.period))
                : 1.25 * source.period;
            double minFlight = duration * (rendezvous ? 0.30 : 0.72);
            double maxFlight = duration * (rendezvous ? 2.5 : 1.35);
            double minimumRadius = MinimumRadius(source.referenceBody);
            double mu = source.referenceBody.gravParameter;
            double bestScore = double.PositiveInfinity;
            TransferPlan best = null;

            void Evaluate(double burn, double flight)
            {
                Vector3d r = source.getRelativePositionAtUT(burn);
                Vector3d v = source.getOrbitalVelocityAtUT(burn);
                double arrival = burn + flight;
                Vector3d targetPosition = destination.getRelativePositionAtUT(arrival);
                if (!TryLambert(mu, r, v, targetPosition, flight, out var departure, out var incoming) ||
                    Periapsis(mu, r, departure) <= minimumRadius)
                    return;

                double deltaV = (departure - v).magnitude;
                if (rendezvous)
                    deltaV += (destination.getOrbitalVelocityAtUT(arrival) - incoming).magnitude;

                double score = deltaV + (burn - earliest) / source.period * 3;
                if (score >= bestScore)
                    return;

                if (!rendezvous)
                {
                    Vector3d aim = TransferPrediction.CaptureAim(targetBody, targetPosition,
                        incoming - destination.getOrbitalVelocityAtUT(arrival));
                    if (!TryLambert(mu, r, v, aim, flight, out departure, out _) ||
                        Periapsis(mu, r, departure) <= minimumRadius)
                        return;

                    Orbit transfer = TransferPrediction.FromBurn(source, burn, departure);
                    if (!TransferPrediction.TryNextPatch(transfer, burn, targetBody, out Orbit encounter) ||
                        !TransferPrediction.CanCapture(encounter))
                        return;
                }

                var candidate = new TransferPlan { Kind = kind, BurnTime = burn, ArrivalTime = arrival, BurnVelocity = departure };
                if (rendezvous && !PredictRendezvous(source, destination, candidate))
                    return;

                bestScore = score;
                best = candidate;
            }

            Search(earliest, wait, minFlight, maxFlight, rendezvous ? 84 : 40, 12,
                Evaluate, () => best == null ? (double.NaN, double.NaN) : (best.BurnTime, best.ArrivalTime - best.BurnTime));

            if (rendezvous)
            {
                // A same-radius phasing orbit supplies the full-revolution solutions that Lambert omits.
                TransferPlan phasing = FindCircularPhasing(source, destination, earliest, minimumRadius, out double phasingCost);
                if (phasing != null && phasingCost < bestScore && PredictRendezvous(source, destination, phasing))
                    best = phasing;
            }
            return best;
        }

        private static bool PredictRendezvous(Orbit source, Orbit target, TransferPlan plan)
        {
            Orbit transfer = TransferPrediction.FromBurn(source, plan.BurnTime, plan.BurnVelocity);
            TransferPrediction.PredictNextPatch(transfer, plan.BurnTime, null);
            if (transfer.patchEndTransition != Orbit.PatchTransitionType.FINAL && transfer.EndUT < plan.ArrivalTime)
                return false;

            Vector3d miss = transfer.getRelativePositionAtUT(plan.ArrivalTime) - target.getRelativePositionAtUT(plan.ArrivalTime);
            return miss.sqrMagnitude <= 500 * 500;
        }

        private static TransferPlan FindCircularPhasing(Orbit source, Orbit target, double burn,
            double minimumRadius, out double cost)
        {
            cost = double.PositiveInfinity;
            if (source.eccentricity > 0.0001 || target.eccentricity > 0.0001 ||
                Math.Abs(source.semiMajorAxis - target.semiMajorAxis) > 10)
                return null;

            Vector3d r = source.getRelativePositionAtUT(burn);
            Vector3d v = source.getOrbitalVelocityAtUT(burn);
            Vector3d targetR = target.getRelativePositionAtUT(burn);
            Vector3d normal = Vector3d.Cross(r, v).normalized;
            Vector3d targetNormal = Vector3d.Cross(targetR, target.getOrbitalVelocityAtUT(burn)).normalized;
            if (Vector3d.Dot(normal, targetNormal) < 0.999999)
                return null;

            double phase = Math.Atan2(Vector3d.Dot(normal, Vector3d.Cross(r, targetR)), Vector3d.Dot(r, targetR));
            double mu = source.referenceBody.gravParameter;
            TransferPlan best = null;
            for (int revolutions = 1; revolutions <= 3; revolutions++)
            {
                double flight = (revolutions - phase / (2 * Math.PI)) * target.period;
                double meanMotion = 2 * Math.PI * revolutions / flight;
                double axis = Math.Pow(mu / (meanMotion * meanMotion), 1.0 / 3.0);
                double otherApsis = 2 * axis - r.magnitude;
                if (otherApsis <= minimumRadius || otherApsis >= source.referenceBody.sphereOfInfluence)
                    continue;

                Vector3d departure = Vector3d.Cross(normal, r).normalized * Math.Sqrt(mu * (2 / r.magnitude - 1 / axis));
                double score = 2 * (departure - v).magnitude;
                if (score < cost)
                {
                    cost = score;
                    best = new TransferPlan { Kind = TransferKind.Rendezvous, BurnTime = burn, ArrivalTime = burn + flight, BurnVelocity = departure };
                }
            }
            return best;
        }

        internal static void Search(double start, double wait, double minFlight, double maxFlight,
            int departureSteps, int flightSteps, Action<double, double> evaluate, Func<(double burn, double flight)> best)
        {
            double departureStep = wait / departureSteps;
            double flightStep = (maxFlight - minFlight) / flightSteps;
            for (int i = 0; i <= departureSteps; i++)
                for (int j = 0; j <= flightSteps; j++)
                    evaluate(start + i * departureStep, minFlight + j * flightStep);

            for (int pass = 0; pass < 4; pass++)
            {
                var centre = best();
                if (!Finite(centre.burn))
                    return;

                departureStep /= 3;
                flightStep /= 3;
                for (int i = -3; i <= 3; i++)
                    for (int j = -3; j <= 3; j++)
                    {
                        double departure = centre.burn + i * departureStep;
                        double flight = centre.flight + j * flightStep;
                        if (departure >= start && departure <= start + wait && flight >= minFlight && flight <= maxFlight)
                            evaluate(departure, flight);
                    }
            }
        }

        internal static bool TryLambert(double mu, Vector3d from, Vector3d currentVelocity, Vector3d to,
            double flight, out Vector3d departure, out Vector3d arrival)
        {
            departure = arrival = Vector3d.zero;
            Vector3d transferNormal = Vector3d.Cross(from, to);
            if (transferNormal.sqrMagnitude <= from.sqrMagnitude * to.sqrMagnitude * 1e-14)
                return false;

            bool longWay = Vector3d.Dot(transferNormal, Vector3d.Cross(from, currentVelocity)) < 0;
            departure = LambertSolver.Solve(mu, from, to, flight, longWay, out arrival);
            return Finite(departure.sqrMagnitude) && Finite(arrival.sqrMagnitude);
        }

        internal static double HohmannTime(Orbit first, Orbit second)
        {
            double axis = (first.semiMajorAxis + second.semiMajorAxis) / 2;
            return Math.PI * Math.Sqrt(axis * axis * axis / first.referenceBody.gravParameter);
        }

        internal static double SynodicPeriod(Orbit first, Orbit second)
        {
            return 1 / Math.Abs(1 / first.period - 1 / second.period);
        }

        internal static bool IsBound(Orbit orbit)
        {
            return orbit?.referenceBody != null && orbit.eccentricity >= 0 && orbit.eccentricity < 1 &&
                orbit.period > 0 && Finite(orbit.period);
        }

        internal static double MinimumRadius(CelestialBody body) => body.Radius + body.atmosphereDepth;

        internal static double Periapsis(double mu, Vector3d position, Vector3d velocity)
        {
            Vector3d angularMomentum = Vector3d.Cross(position, velocity);
            double eccentricity = (Vector3d.Cross(velocity, angularMomentum) / mu - position.normalized).magnitude;
            return angularMomentum.sqrMagnitude / (mu * (1 + eccentricity));
        }

        internal static bool Finite(double number) => !double.IsNaN(number) && !double.IsInfinity(number);
    }
}
