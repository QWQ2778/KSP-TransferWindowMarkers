using System;
using System.Collections;
using System.IO;
using System.Linq;
using System.Reflection;
using UnityEngine;

namespace TransferWindowMarkers.Tests
{
    [KSPAddon(KSPAddon.Startup.EveryScene, false)]
    public sealed class KspTest : MonoBehaviour
    {
        private const string Save = "TransferWindowMarkersTest";
        private const string Prefix = "[TransferWindowMarkers.Tests] ";
        private static int passed;
        private static int failed;
        private TransferWindowAddon hoverAddon;
        private static readonly BindingFlags PrivateInstance = BindingFlags.Instance | BindingFlags.NonPublic;

        private IEnumerator Start()
        {
            if (Environment.GetEnvironmentVariable("KSP_TRANSFER_MARKERS_TEST") != "1")
                yield break;

            if (HighLogic.LoadedScene == GameScenes.MAINMENU)
            {
                yield return new WaitForSecondsRealtime(2);
                MakeSave();
            }
            if (HighLogic.LoadedScene == GameScenes.SPACECENTER && HighLogic.SaveFolder == Save)
            {
                yield return new WaitForSecondsRealtime(2);
                FlightDriver.StartAndFocusVessel(HighLogic.CurrentGame, 0);
            }
            if (HighLogic.LoadedScene == GameScenes.FLIGHT && HighLogic.SaveFolder == Save)
            {
                while (!FlightGlobals.ready || FlightGlobals.ActiveVessel == null)
                    yield return null;
                yield return Run();
                Debug.Log(Prefix + $"RESULT {passed} passed, {failed} failed");
                Application.Quit();
            }
        }

        private static void MakeSave()
        {
            ConfigNode root = GamePersistence.LoadSFSFile("persistent", "ExuisaGPressureThrottle");
            ConfigNode game = root.GetNode("GAME");
            game.SetValue("Title", Save);
            game.SetValue("Mode", "CAREER");
            ConfigNode flight = game.GetNode("FLIGHTSTATE");
            ConfigNode template = flight.GetNodes("VESSEL").First(v => v.GetValue("type") == "Ship" &&
                v.GetNodes("PART").Any(part => part.GetValue("name") == "mk1-3pod"));
            flight.RemoveNodes("VESSEL");

            AddTestShip(flight, template, Body("Kerbin"), "Kerbin Chaser", 100000, 0, 1, "Jebediah Kerman");
            AddTestShip(flight, template, Body("Kerbin"), "Kerbin Target", 130000, 0.55, 2, null);
            AddTestShip(flight, template, Body("Duna"), "Duna Chaser", 100000, 0, 3, "Bill Kerman");
            AddTestShip(flight, template, Body("Duna"), "Duna Target", 130000, 0.8, 4, null);

            ConfigNode scenario = game.AddNode("SCENARIO");
            scenario.AddValue("name", "ScenarioUpgradeableFacilities");
            scenario.AddValue("scene", "5, 6, 7, 8");
            ConfigNode station = scenario.AddNode("SpaceCenter/TrackingStation");
            station.AddValue("lvl", 1.0);

            string folder = Path.Combine(KSPUtil.ApplicationRootPath, "saves", Save);
            Directory.CreateDirectory(folder);
            for (int level = 1; level <= 3; level++)
            {
                station.SetValue("lvl", (level - 1) / 2.0);
                root.Save(Path.Combine(folder, "TrackingStation-L" + level + ".sfs"));
            }
            root.Save(Path.Combine(folder, "persistent.sfs"));
            HighLogic.CurrentGame = GamePersistence.LoadGameCfg(root, Save, true, false);
            GamePersistence.UpdateScenarioModules(HighLogic.CurrentGame);
            HighLogic.SaveFolder = Save;
            HighLogic.CurrentGame.startScene = GameScenes.SPACECENTER;
            HighLogic.CurrentGame.Start();
        }

        private static void AddTestShip(ConfigNode flight, ConfigNode template, CelestialBody body, string name,
            double altitude, double anomaly, uint id, string crew)
        {
            ConfigNode ship = template.CreateCopy();
            ship.SetValue("pid", Guid.NewGuid().ToString("N"));
            ship.SetValue("persistentId", 200000 + id);
            ship.SetValue("name", name);
            ship.SetValue("sit", "ORBITING");
            ship.SetValue("landed", false);
            ship.SetValue("vesselSpawning", false);
            ship.SetValue("landedAt", "");
            ship.SetValue("alt", altitude);
            ConfigNode orbit = ship.GetNode("ORBIT");
            orbit.SetValue("SMA", body.Radius + altitude);
            orbit.SetValue("ECC", 0.0);
            orbit.SetValue("INC", 0.0);
            orbit.SetValue("LPE", 0.0);
            orbit.SetValue("LAN", 0.0);
            orbit.SetValue("MNA", anomaly);
            orbit.SetValue("REF", body.flightGlobalsIndex);

            uint uid = 2000000 + id * 100;
            ship.SetValue("ref", uid);
            foreach (ConfigNode part in ship.GetNodes("PART"))
            {
                part.SetValue("uid", uid);
                part.SetValue("persistentId", uid++);
                part.RemoveValues("crew");
                if (crew != null && part.GetValue("name") == "mk1-3pod")
                    part.AddValue("crew", crew);
            }
            flight.AddNode(ship);
        }

        private IEnumerator Run()
        {
            Vessel player = FlightGlobals.ActiveVessel;
            Vessel peer = FlightGlobals.Vessels.Single(v => v.vesselName == "Kerbin Target");
            Vessel dunaPlayer = FlightGlobals.Vessels.Single(v => v.vesselName == "Duna Chaser");
            Vessel dunaPeer = FlightGlobals.Vessels.Single(v => v.vesselName == "Duna Target");
            CelestialBody mun = Body("Mun"), minmus = Body("Minmus"), duna = Body("Duna"), ike = Body("Ike"), eve = Body("Eve");
            double now = Planetarium.GetUniversalTime();

            for (int level = 1; level <= 3; level++)
            {
                SetLevel(level);
                int actual = TransferPlanner.TrackingLevel(HighLogic.CurrentGame.Mode);
                Check(actual == level, "Career Tracking Station level " + level);
                Route(player.orbit, mun, actual, level >= 2, "Kerbin → Mun");
                Route(player.orbit, peer, actual, level >= 2, "Kerbin vessel rendezvous");
                Route(dunaPlayer.orbit, ike, actual, level >= 2, "Duna → Ike");
                Route(dunaPlayer.orbit, dunaPeer, actual, level >= 2, "Duna vessel rendezvous");
                Route(player.orbit, duna, actual, level >= 2, "Kerbin → Duna");
            }
            Check(TransferPlanner.TrackingLevel(Game.Modes.SANDBOX) == 3 &&
                TransferPlanner.TrackingLevel(Game.Modes.SCIENCE_SANDBOX) == 3, "Sandbox and science fully open");
            Route(dunaPlayer.orbit, mun, 2, true, "Duna → the planet of another planet's moon");
            Check(TransferPlanner.TryRoute(player.orbit, ike, 3, out Orbit firstLeg, out _) && firstLeg == duna.orbit,
                "Kerbin → Ike first targets Duna for capture");
            Route(player.orbit, dunaPeer, 2, false, "Vessel across spheres of influence");
            Route(duna.orbit, eve, 2, false, "Solar orbit → planet is not a moon transfer");
            Route(duna.orbit, eve, 3, true, "Solar orbit → planet");
            ValidateTransfer(player.orbit, mun.orbit, TransferKind.Local, now, mun.sphereOfInfluence, "Mun intercept");
            ValidateTransfer(player.orbit, minmus.orbit, TransferKind.Local, now, minmus.sphereOfInfluence, "Inclined Minmus intercept");
            ValidateTransfer(dunaPlayer.orbit, ike.orbit, TransferKind.Local, now, ike.sphereOfInfluence, "Ike intercept");
            var sameOrbit = new Orbit(0, 0, player.orbit.semiMajorAxis, 0, 0, 0.55, now, player.mainBody);
            ValidateTransfer(player.orbit, sameOrbit, TransferKind.Rendezvous, now, 500, "Same-altitude rendezvous");
            ValidateTransfer(dunaPlayer.orbit, dunaPeer.orbit, TransferKind.Rendezvous, now, 500, "Different-altitude rendezvous");
            var eccentric = new Orbit(8, 0.35, player.mainBody.Radius + 620000, 20, 15, 0.3, now, player.mainBody);
            Route(eccentric, mun, 2, true, "Eccentric orbit → Mun");
            Route(eccentric, peer, 2, true, "Eccentric orbit → vessel");
            ValidateTransfer(eccentric, peer.orbit, TransferKind.Rendezvous, now, 500, "Eccentric inclined rendezvous");
            ValidateTransfer(eccentric, mun.orbit, TransferKind.Local, now, mun.sphereOfInfluence, "Eccentric orbit → Mun capture");
            ValidateTransfer(eccentric, duna.orbit, TransferKind.BetweenBodies, now, duna.sphereOfInfluence, "Eccentric orbit → Duna capture");
            var lowMun = new Orbit(0, 0, mun.Radius + 30000, 0, 0, 0.3, now, mun);
            Route(lowMun, player.mainBody, 2, false, "Mun → Kerbin return waits for Level 3");
            Route(lowMun, player.mainBody, 3, true, "Mun → Kerbin return");
            ValidateTransfer(lowMun, mun.orbit, TransferKind.ReturnToParent, now, player.mainBody.sphereOfInfluence, "Mun → Kerbin capture");
            ValidateTransfer(player.orbit, duna.orbit, TransferKind.BetweenBodies, now, duna.sphereOfInfluence, "Outbound Duna encounter");
            ValidateTransfer(player.orbit, eve.orbit, TransferKind.BetweenBodies, now, eve.sphereOfInfluence, "Inbound Eve encounter");
            foreach (CelestialBody body in new[] { duna, eve })
            {
                double cycle = TransferPlanner.SynodicPeriod(player.mainBody.orbit, body.orbit);
                for (int phase = 0; phase < 6; phase++)
                    ValidateTransfer(player.orbit, body.orbit, TransferKind.ImmediateInterplanetary, now + cycle * phase / 6,
                        body.sphereOfInfluence, $"Level 2 {body.bodyName} encounter at phase {phase + 1}/6");
            }

            var addon = FindObjectOfType<TransferWindowAddon>();
            var planField = typeof(TransferWindowAddon).GetField("plan", BindingFlags.Instance | BindingFlags.NonPublic);
            var textureField = typeof(TransferWindowAddon).GetField("tintedMarkerTexture", BindingFlags.Instance | BindingFlags.NonPublic);
            SetLevel(2);
            // FlightGlobals.ready precedes the stock camera's final flight setup.
            yield return new WaitForSecondsRealtime(5);
            MapView.EnterMapView();
            yield return new WaitForSecondsRealtime(1.5f);
            PlanetariumCamera.fetch.SetTarget(player.mainBody);
            PlanetariumCamera.fetch.SetDistance(420);
            FlightGlobals.fetch.SetVesselTarget(mun, true);
            yield return new WaitForSecondsRealtime(1.5f);
            Check(MapView.MapIsEnabled && planField.GetValue(addon) is TransferPlan local && local.Kind == TransferKind.Local,
                "Flight map selects Mun via stock target");
            Check(textureField.GetValue(addon) is Texture2D, "Flight map rendered the marker texture");
            ScreenCapture.CaptureScreenshot(Path.Combine(KSPUtil.ApplicationRootPath, "saves", Save, "mun-map.png"));
            string[] withMarker = null;
            yield return SampleOrbitColors(player, peer, mun, colors => withMarker = colors);
            addon.enabled = false;
            string[] withoutMarker = null;
            yield return SampleOrbitColors(player, peer, mun, colors => withoutMarker = colors);
            Check(withMarker.Length == 1 && withoutMarker.Length == 1 && withMarker[0] == withoutMarker[0],
                "Fixed target stock orbit colors stay identical with marker enabled or disabled: " +
                string.Join("; ", withMarker) + " / " + string.Join("; ", withoutMarker));
            addon.enabled = true;
            yield return new WaitForEndOfFrame();
            FlightGlobals.fetch.SetVesselTarget(duna, true);
            yield return new WaitForSecondsRealtime(0.7f);
            var immediate = planField.GetValue(addon) as TransferPlan;
            Check(immediate != null && immediate.Kind == TransferKind.ImmediateInterplanetary &&
                immediate.MarkerOrbit(player.orbit, immediate.BurnTime - 2 * player.orbit.period) == player.orbit,
                "Level 2 flight map marks the parking orbit for Duna");

            SetLevel(3);
            yield return new WaitForSecondsRealtime(0.7f);
            var interplanetary = planField.GetValue(addon) as TransferPlan;
            Check(interplanetary != null && interplanetary.Kind == TransferKind.BetweenBodies &&
                interplanetary.MarkerOrbit(player.orbit, interplanetary.BurnTime - 1.1 * player.orbit.period) == player.mainBody.orbit &&
                interplanetary.MarkerOrbit(player.orbit, interplanetary.BurnTime - 0.9 * player.orbit.period) == player.orbit,
                "Level 3 flight map switches to the parking orbit one orbit before the burn");

            Vector2 marker = new Vector2(150, 200);
            Check(TransferWindowAddon.ShouldShowWindowTooltip(marker, marker + Vector2.right * 14),
                "Marker shows label inside hover radius");
            Check(!TransferWindowAddon.ShouldShowWindowTooltip(marker, marker + Vector2.right * 15),
                "Marker hides label outside hover radius");

            if (interplanetary != null)
            {
                double burn = interplanetary.BurnTime;
                double checkTime = Planetarium.GetUniversalTime();
                double planetPeriod = player.mainBody.orbit.period;
                var projectMarker = typeof(TransferWindowAddon).GetMethod("TryGetScreenPosition", PrivateInstance);
                object[] position = { Vector3.zero, false, false };
                interplanetary.BurnTime = checkTime + 1.5 * planetPeriod;
                projectMarker.Invoke(addon, position);
                bool laterPass = (bool)position[1];
                interplanetary.BurnTime = checkTime + 0.5 * planetPeriod;
                projectMarker.Invoke(addon, position);
                Check(laterPass && !(bool)position[1], "The window changes color when the next planetary pass is the planned one");

                foreach (TransferKind localKind in new[] { TransferKind.Local, TransferKind.Rendezvous })
                {
                    interplanetary.Kind = localKind;
                    interplanetary.BurnTime = checkTime + 1.1 * player.orbit.period;
                    projectMarker.Invoke(addon, position);
                    bool laterParkingPass = (bool)position[1] && !(bool)position[2];
                    interplanetary.BurnTime = checkTime + 0.5 * player.orbit.period;
                    projectMarker.Invoke(addon, position);
                    Check(laterParkingPass && !(bool)position[1] && !(bool)position[2],
                        $"{localKind} burn point changes color for the planned parking orbit pass");
                }
                interplanetary.Kind = TransferKind.BetweenBodies;

                // Put the interplanetary burn point in the current camera view without moving the desktop pointer.
                interplanetary.BurnTime = Planetarium.GetUniversalTime() + player.orbit.period * 0.32;
                hoverAddon = addon;
                yield return new WaitForSecondsRealtime(0.6f);
                var tooltip = typeof(TransferWindowAddon).GetField("tooltipStyle", PrivateInstance);
                Check(tooltip.GetValue(addon) is GUIStyle, "Game map drew the hovered interplanetary label");
                ScreenCapture.CaptureScreenshot(Path.Combine(KSPUtil.ApplicationRootPath, "saves", Save, "window-hover.png"));
                yield return new WaitForEndOfFrame();
                hoverAddon = null;
                interplanetary.BurnTime = burn;
            }
            FlightGlobals.fetch.SetVesselTarget(null, true);
            yield return new WaitForSecondsRealtime(0.5f);
            Check(planField.GetValue(addon) == null, "Flight map clears when stock target is unset");
        }

        private void OnGUI()
        {
            if (hoverAddon == null || Event.current.type != EventType.Repaint)
                return;

            var type = typeof(TransferWindowAddon);
            object[] position = { Vector3.zero, false, false };
            if (!(bool)type.GetMethod("TryGetScreenPosition", PrivateInstance).Invoke(hoverAddon, position))
                return;

            var point = (Vector3)position[0];
            Vector2 previous = Event.current.mousePosition;
            try
            {
                Event.current.mousePosition = new Vector2(point.x, Screen.height - point.y);
                type.GetMethod("OnGUI", PrivateInstance).Invoke(hoverAddon, null);
            }
            finally
            {
                Event.current.mousePosition = previous;
            }
        }

        private static IEnumerator SampleOrbitColors(Vessel source, Vessel peer, CelestialBody target, Action<string[]> finish)
        {
            var colors = new System.Collections.Generic.HashSet<string>();
            float end = Time.realtimeSinceStartup + 1.5f;
            while (Time.realtimeSinceStartup < end)
            {
                yield return new WaitForEndOfFrame();
                string ColorOf(OrbitDriver driver) => driver?.Renderer?.OrbitLine == null
                    ? "missing"
                    : (driver.Renderer.OrbitLine.active ? "visible " : "hidden ") +
                        ColorUtility.ToHtmlStringRGBA(driver.Renderer.OrbitLine.color);
                var patches = source.patchedConicRenderer?.patchRenders;
                string patchedColors = patches == null ? "no patches" : string.Join(", ", patches.Where(patch => patch.enabled)
                    .Select(patch => ColorUtility.ToHtmlStringRGBA(patch.patchColor)));
                colors.Add(patchedColors + " | " + ColorOf(peer.orbitDriver) + " | " + ColorOf(target.orbitDriver));
            }
            finish(colors.ToArray());
        }

        private static void Route(Orbit source, ITargetable target, int level, bool expected, string description)
        {
            Check(TransferPlanner.TryRoute(source, target, level, out _, out _) == expected, "L" + level + " " + description);
        }

        private static void ValidateTransfer(Orbit source, Orbit target, TransferKind kind, double now,
            double maximumMiss, string description)
        {
            TransferPlan plan = TransferPlanner.Find(source, target, kind, now);
            if (plan == null)
            {
                Check(false, description + ": no plan");
                return;
            }
            var transfer = new Orbit();
            transfer.UpdateFromStateVectors(source.getRelativePositionAtUT(plan.BurnTime), plan.BurnVelocity,
                source.referenceBody, plan.BurnTime);
            bool departureInTime = plan.BurnTime > now &&
                (kind != TransferKind.ImmediateInterplanetary || plan.BurnTime < now + 12 + source.period);
            if (kind == TransferKind.Rendezvous)
            {
                double miss = (transfer.getRelativePositionAtUT(plan.ArrivalTime) - target.getRelativePositionAtUT(plan.ArrivalTime)).magnitude;
                Check(departureInTime && miss <= maximumMiss, $"{description}: miss {miss:F1} m, limit {maximumMiss:F1} m");
                return;
            }

            double start = plan.BurnTime;
            if (kind == TransferKind.BetweenBodies || kind == TransferKind.ImmediateInterplanetary)
            {
                if (!TransferPrediction.TryNextPatch(transfer, start, source.referenceBody.referenceBody, out Orbit cruise))
                {
                    Check(false, description + ": escape patch not found");
                    return;
                }
                start = transfer.EndUT;
                transfer = cruise;
            }
            CelestialBody body = kind == TransferKind.ReturnToParent ? source.referenceBody.referenceBody :
                target.referenceBody.orbitingBodies.Find(candidate => candidate.orbit == target);
            bool reached = TransferPrediction.TryNextPatch(transfer, start, body, out Orbit arrival);
            double periapsis = reached ? arrival.PeR : double.NaN;
            bool captured = false;
            if (reached)
            {
                double periapsisTime = arrival.TimeOfTrueAnomaly(0, transfer.EndUT);
                Vector3d atPeriapsis = arrival.getRelativePositionAtUT(periapsisTime);
                Vector3d tangent = Vector3d.Exclude(atPeriapsis.normalized, arrival.getOrbitalVelocityAtUT(periapsisTime)).normalized;
                double circularSpeed = Math.Sqrt(body.gravParameter / periapsis);
                var capturedOrbit = new Orbit();
                capturedOrbit.UpdateFromStateVectors(atPeriapsis, tangent * circularSpeed, body, periapsisTime);
                captured = TransferPlanner.IsParkingOrbit(capturedOrbit);
            }
            Check(departureInTime && captured, $"{description}: capture periapsis {periapsis - body.Radius:F0} m");
        }

        private static void SetLevel(int level)
        {
            var node = new ConfigNode("SpaceCenter/TrackingStation");
            node.AddValue("lvl", (level - 1) / 2.0);
            var facilities = ScenarioUpgradeableFacilities.protoUpgradeables;
            if (facilities.TryGetValue(node.name, out var facility))
                facility.Load(node);
            else
                facilities[node.name] = new ScenarioUpgradeableFacilities.ProtoUpgradeable(node);
        }

        private static CelestialBody Body(string name) => FlightGlobals.Bodies.Single(body => body.bodyName == name);

        private static void Check(bool result, string description)
        {
            if (result)
                passed++;
            else
                failed++;
            Debug.Log(Prefix + (result ? "PASS " : "FAIL ") + description);
        }
    }
}
