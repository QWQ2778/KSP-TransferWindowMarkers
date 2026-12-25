# KSP Transfer Window Markers

A mod for Kerbal Space Program 1.12.5 that marks planetary transfer windows, departure burns, and ship rendezvous burns on the flight map. Inspired by Spaceflight Simulator, it leaves time warp, burn direction, and throttle in the player's hands.

## How to use

1. Establish a stable orbit and open the flight map. Both circular and elliptical orbits are supported.
2. Right-click a destination and choose **Set as Target**.
3. Look for a marker on the orbit. Hover near it to see the transfer window label. Clearing the target or losing a valid solution clears the marker.

For example, from Kerbin orbit, selecting the Mun or a station orbiting Kerbin puts the departure marker on your vessel's orbit.

## Tracking Station levels

| Career level | Map behavior |
| --- | --- |
| 1 | Transfer markers are locked. |
| 2 | Shows departure markers on the vessel's orbit for transfers to direct moons, rendezvous with vessels orbiting the same body, and interplanetary transfers based on the current planetary alignment. The latter can require more fuel than waiting for a low-energy window. |
| 3 | Unlocks additional routes, including returns from a moon to its parent body. For interplanetary transfers, the low-energy window first appears on the departure planet's orbit. It moves to the vessel's orbit for the final orbit before the planned burn. |

Sandbox and Science modes use level 3.

## Reading the markers

- **Departure planet's orbit:** A white marker means the planet's next pass through the point is the planned window. A darker marker means the window is on a later revolution.
- **Vessel's orbit:** For transfers to direct moons and for vessel rendezvous, a darker marker means to skip the next pass. A brighter marker means the next pass is the planned departure.

A vessel rendezvous route must predict a pass within **500 m** of a target orbiting the same body. A planetary or lunar transfer must reach the target's sphere of influence with a safe periapsis for a manual capture burn. When the target is a moon of another planet, the first leg goes to the parent planet. The mod computes the next leg once the vessel is in orbit around that planet.

## Build and install

On Windows, with the .NET SDK and KSP 1.12.5 installed, build from the repository root. Substitute your game folder for the example path.

```powershell
dotnet build .\TransferWindowMarkers.csproj -c Release '-p:KspPath=C:\Games\Kerbal Space Program'
```

Copy `bin/Release/net472/TransferWindowMarkers.dll` to `GameData/TransferWindowMarkers/Plugins/` and `Lambert-LICENSE.txt` to `GameData/TransferWindowMarkers/`. Restart KSP to load the plugin.

## Testing

The [in-game test project](Tests) covers rendezvous from eccentric orbits, celestial capture, Tracking Station levels, and flight map markers. The test harness uses the `ExuisaGPressureThrottle` save as a vessel template and creates a separate test save. The v0.1.14 build passed 63 automated checks in KSP 1.12.5.

## License

The project uses the [BSD 3-Clause License](LICENSE). See [Lambert-LICENSE.txt](Lambert-LICENSE.txt) for the Lambert solver's copyright and license.
