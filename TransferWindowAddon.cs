using System;
using UnityEngine;

namespace TransferWindowMarkers
{
    [KSPAddon(KSPAddon.Startup.Flight, false)]
    public sealed class TransferWindowAddon : MonoBehaviour
    {
        private Vessel vessel;
        private ITargetable target;
        private Orbit destination;
        private TransferKind kind;
        private TransferPlan plan;
        private OrbitSample sourceSample;
        private OrbitSample destinationSample;
        private float nextCheck;
        private float retryAt;
        private bool uiHidden;
        private Texture2D markerTexture;
        private Texture2D tintedMarkerTexture;
        private GUIStyle tooltipStyle;
        private static readonly GUIContent WindowTooltip = new GUIContent("转移窗口");

        private void Awake()
        {
            GameEvents.onHideUI.Add(HideUI);
            GameEvents.onShowUI.Add(ShowUI);
            Debug.Log("[TransferWindowMarkers] Flight map marker ready");
        }

        private void OnDestroy()
        {
            GameEvents.onHideUI.Remove(HideUI);
            GameEvents.onShowUI.Remove(ShowUI);
            if (markerTexture != null)
                Destroy(markerTexture);
            if (tintedMarkerTexture != null)
                Destroy(tintedMarkerTexture);
        }

        private void HideUI() => uiHidden = true;
        private void ShowUI() => uiHidden = false;

        private void LateUpdate()
        {
            if (!MapView.MapIsEnabled || FlightGlobals.fetch == null || HighLogic.CurrentGame == null)
                return;

            Vessel active = FlightGlobals.ActiveVessel;
            ITargetable selected = FlightGlobals.fetch.VesselTarget;
            if (active == null || active.situation != Vessel.Situations.ORBITING || selected == null || uiHidden)
            {
                plan = null;
                return;
            }

            bool changed = vessel != active || !ReferenceEquals(selected, target);
            float realtime = Time.realtimeSinceStartup;
            if (!changed && realtime < nextCheck)
                return;

            nextCheck = realtime + 0.1f;
            vessel = active;
            target = selected;
            int level = TransferPlanner.TrackingLevel(HighLogic.CurrentGame.Mode);
            Orbit parking = active.orbit;
            if (!TransferPlanner.TryRoute(parking, selected, level, out Orbit nextDestination, out TransferKind nextKind))
            {
                plan = null;
                destination = null;
                return;
            }

            double now = Planetarium.GetUniversalTime();
            changed = changed || destination != nextDestination || kind != nextKind ||
                sourceSample.Changed(parking) || destinationSample.Changed(nextDestination);
            if (!changed && (plan != null ? now <= plan.BurnTime + 3 : realtime < retryAt))
                return;

            destination = nextDestination;
            kind = nextKind;
            sourceSample = new OrbitSample(parking, now);
            destinationSample = new OrbitSample(destination, now);
            plan = TransferPlanner.Find(parking, destination, kind, now);
            retryAt = realtime + 2;
        }

        private void OnGUI()
        {
            if (Event.current.type != EventType.Repaint ||
                !TryGetScreenPosition(out Vector3 point, out bool laterWindowPass, out bool onPlanetOrbit))
                return;

            float size = onPlanetOrbit ? 14 : 12;
            var centre = new Vector2(point.x, Screen.height - point.y);
            var bounds = new Rect(centre.x - size / 2, centre.y - size / 2, size, size);
            if (onPlanetOrbit && !laterWindowPass)
            {
                if (markerTexture == null)
                    markerTexture = CreateMarkerTexture(new Color32(156, 175, 190, 255));
                DrawMarker(bounds, markerTexture, GUI.color);
            }
            else
            {
                if (tintedMarkerTexture == null)
                    tintedMarkerTexture = CreateMarkerTexture(new Color32(235, 235, 235, 255));
                bool whiteBurn = plan.Kind == TransferKind.BetweenBodies || plan.Kind == TransferKind.ImmediateInterplanetary ||
                    (plan.Kind == TransferKind.Local && vessel.orbit.referenceBody.isStar);
                Color tint = Color.white;
                if (onPlanetOrbit)
                    tint = GetOrbitLineColor(vessel.orbit.referenceBody.orbitDriver) * 0.82f;
                else if (laterWindowPass)
                    tint = GetVesselOrbitColor() * 0.68f;
                else if (!whiteBurn)
                    tint = Color.Lerp(GetVesselOrbitColor(), Color.white, 0.38f);
                tint.a = 1;
                DrawMarker(bounds, tintedMarkerTexture, tint);
            }

            if (ShouldShowWindowTooltip(centre, Event.current.mousePosition))
                DrawWindowTooltip(centre);
        }

        private static void DrawMarker(Rect bounds, Texture2D texture, Color tint)
        {
            var pixels = new Rect(Mathf.Round(bounds.x), Mathf.Round(bounds.y), bounds.width, bounds.height);
            // IMGUI snaps the quad to device pixels. Move the texture samples by the remaining fraction.
            var uv = new Rect((pixels.x - bounds.x) / bounds.width,
                (bounds.y - pixels.y) / bounds.height, 1, 1);
            Color previous = GUI.color;
            GUI.color = tint;
            GUI.DrawTextureWithTexCoords(pixels, texture, uv);
            GUI.color = previous;
        }

        private Color GetVesselOrbitColor()
        {
            var patches = vessel.patchedConicRenderer?.patchRenders;
            return patches != null && patches.Count > 0 && patches[0].enabled
                ? patches[0].patchColor : GetOrbitLineColor(vessel.orbitDriver);
        }

        private static Color GetOrbitLineColor(OrbitDriver driver)
        {
            OrbitRendererBase renderer = driver.Renderer;
            if (renderer?.OrbitLine != null && renderer.OrbitLine.active)
                return renderer.OrbitLine.color;
            return renderer != null ? renderer.orbitColor : driver.orbitColor;
        }

        internal static bool ShouldShowWindowTooltip(Vector2 marker, Vector2 mouse)
        {
            const float hoverRadius = 14;
            return (mouse - marker).sqrMagnitude <= hoverRadius * hoverRadius;
        }

        private void DrawWindowTooltip(Vector2 marker)
        {
            if (tooltipStyle == null)
            {
                tooltipStyle = new GUIStyle(HighLogic.Skin.box)
                {
                    alignment = TextAnchor.MiddleCenter,
                    fontSize = 14,
                    margin = new RectOffset(),
                    padding = new RectOffset(8, 8, 4, 4),
                    stretchWidth = false
                };
            }

            Vector2 size = tooltipStyle.CalcSize(WindowTooltip);
            float x = Mathf.Clamp(marker.x + 10, 0, Screen.width - size.x);
            float y = marker.y - size.y - 10;
            if (y < 0)
                y = marker.y + 10;
            tooltipStyle.Draw(new Rect(x, y, size.x, size.y), WindowTooltip, false, false, false, false);
        }

        private bool TryGetScreenPosition(out Vector3 point, out bool laterWindowPass, out bool onPlanetOrbit)
        {
            point = default;
            laterWindowPass = false;
            onPlanetOrbit = false;
            if (plan == null || !MapView.MapIsEnabled || uiHidden || FlightGlobals.fetch == null ||
                FlightGlobals.ActiveVessel != vessel || vessel.situation != Vessel.Situations.ORBITING ||
                !ReferenceEquals(FlightGlobals.fetch.VesselTarget, target))
                return false;

            Camera camera = PlanetariumCamera.Camera;
            if (camera == null)
                return false;

            Orbit parking = vessel.orbit;
            double now = Planetarium.GetUniversalTime();
            Orbit marked = plan.MarkerOrbit(parking, now);
            onPlanetOrbit = marked != parking;
            laterWindowPass = plan.BurnTime - now >= marked.period &&
                (onPlanetOrbit || plan.Kind == TransferKind.Rendezvous ||
                    (plan.Kind == TransferKind.Local && !parking.referenceBody.isStar));
            Vector3 world = ScaledSpace.LocalToScaledSpace(marked.getPositionAtUT(plan.BurnTime));
            point = camera.WorldToScreenPoint(world);
            return point.z > 0 && point.x >= 0 && point.x < Screen.width && point.y >= 0 && point.y < Screen.height;
        }

        private static Texture2D CreateMarkerTexture(Color32 shadedWhite)
        {
            const int width = 24;
            var colors = new Color32[width * width];
            for (int y = 0; y < width; y++)
                for (int x = 0; x < width; x++)
                {
                    var offset = new Vector2(x - 11.5f, y - 11.5f);
                    float light = Mathf.Clamp01((offset.y - 0.45f * offset.x + 4.5f) / 9f);
                    Color face = Color.Lerp(shadedWhite, Color.white, light);
                    face.a = Mathf.Clamp01(8.5f - offset.magnitude);
                    colors[y * width + x] = face;
                }

            var texture = new Texture2D(width, width, TextureFormat.RGBA32, false);
            texture.hideFlags = HideFlags.HideAndDontSave;
            texture.wrapMode = TextureWrapMode.Clamp;
            texture.filterMode = FilterMode.Bilinear;
            texture.SetPixels32(colors);
            texture.Apply(false, true);
            return texture;
        }

        private readonly struct OrbitSample
        {
            private readonly CelestialBody primary;
            private readonly double time;
            private readonly Vector3d position;
            private readonly Vector3d velocity;

            internal OrbitSample(Orbit orbit, double ut)
            {
                primary = orbit.referenceBody;
                time = ut;
                // Compare in the inertial frame so the game's rotating physics frame cannot invalidate the plan.
                position = Planetarium.Zup.LocalToWorld(orbit.getRelativePositionAtUT(ut));
                velocity = Planetarium.Zup.LocalToWorld(orbit.getOrbitalVelocityAtUT(ut));
            }

            internal bool Changed(Orbit orbit)
            {
                return primary != orbit.referenceBody ||
                    (Planetarium.Zup.LocalToWorld(orbit.getRelativePositionAtUT(time)) - position).magnitude > Math.Max(10, position.magnitude * 0.001) ||
                    (Planetarium.Zup.LocalToWorld(orbit.getOrbitalVelocityAtUT(time)) - velocity).magnitude > Math.Max(0.5, velocity.magnitude * 0.001);
            }
        }
    }
}
