using System;

namespace TransferWindowMarkers
{
    internal static class TransferPrediction
    {
        private static readonly PatchedConics.SolverParameters SolverParameters = new PatchedConics.SolverParameters();

        internal static Orbit FromBurn(Orbit source, double time, Vector3d velocity)
        {
            var transfer = new Orbit();
            transfer.UpdateFromStateVectors(source.getRelativePositionAtUT(time), velocity, source.referenceBody, time);
            return transfer;
        }

        internal static bool TryNextPatch(Orbit transfer, double start, CelestialBody target, out Orbit next)
        {
            next = PredictNextPatch(transfer, start, target);
            return (transfer.patchEndTransition == Orbit.PatchTransitionType.ENCOUNTER ||
                    transfer.patchEndTransition == Orbit.PatchTransitionType.ESCAPE) &&
                next.referenceBody == target && TransferPlanner.Finite(transfer.EndUT) && transfer.EndUT > start;
        }

        internal static Orbit PredictNextPatch(Orbit transfer, double start, CelestialBody target)
        {
            // The encounter check reads the patch bounds before CalculatePatch updates them.
            transfer.StartUT = start;
            transfer.EndUT = start + transfer.period;
            if (transfer.ApR > transfer.referenceBody.sphereOfInfluence || transfer.eccentricity >= 1)
                transfer.EndUT = double.IsPositiveInfinity(transfer.referenceBody.sphereOfInfluence)
                    ? double.PositiveInfinity : transfer.GetNextTimeOfRadius(start, transfer.referenceBody.sphereOfInfluence);

            var next = new Orbit();
            PatchedConics.CalculatePatch(transfer, next, start, SolverParameters, target);
            return next;
        }

        internal static double SafeRadius(CelestialBody body) =>
            Math.Max(TransferPlanner.MinimumRadius(body), body.pqsController == null ? body.Radius : body.pqsController.radiusMax);

        internal static bool CanCapture(Orbit arrival)
        {
            // At a safe periapsis inside the SOI, a tangential burn to circular speed leaves a bound orbit.
            return arrival.PeR > SafeRadius(arrival.referenceBody) && arrival.PeR < arrival.referenceBody.sphereOfInfluence;
        }

        internal static Vector3d CaptureAim(CelestialBody target, Vector3d position, Vector3d relativeVelocity)
        {
            double soi = target.sphereOfInfluence;
            double safe = SafeRadius(target);
            double periapsis = safe + Math.Min(Math.Max(10000, target.Radius * 0.15), (soi - safe) / 4);
            double speedSquared = Math.Max(1, relativeVelocity.sqrMagnitude);
            double impact = periapsis * Math.Sqrt(1 + 2 * target.gravParameter * (1 / periapsis - 1 / soi) / speedSquared);
            Vector3d side = Vector3d.Exclude(relativeVelocity.normalized, position.normalized);
            if (side.sqrMagnitude < 1e-6)
                side = Vector3d.Cross(relativeVelocity, Vector3d.forward);
            return position + side.normalized * Math.Min(impact, soi * 0.75);
        }
    }
}
