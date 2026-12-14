# From GNSS Fix to Robot Map

A [[GNSS]] receiver reports a position relative to a geodetic reference. A robot planner wants meters in a local Cartesian frame. Centimeter-level [[RTK]] fixes still produce a wrong map if the origin, axis order, height reference, antenna location, or timestamp is wrong. Record those conventions alongside the numbers.

---

## Five representations, five different jobs

| Representation | Coordinates | Use | Common mistake |
|---|---|---|---|
| Geodetic fix | Latitude, longitude, ellipsoidal height | Receiver output and interchange | Swapping latitude/longitude or treating degrees as meters |
| ECEF | Earth-centered, Earth-fixed Cartesian XYZ in meters | Subtract positions in one common reference frame | Calling the ECEF Z axis local up |
| ENU | East, north, up about **one fixed origin** | Small outdoor robot map | Re-anchoring at every fix and losing accumulated displacement |
| Projected grid | Easting/northing in a specified projection and zone | Survey/GIS layers | Mixing zones, or assuming grid north always equals true north |
| Robot body | Often x forward, y left, z up in ROS | Wheels, cameras, antenna offsets | Confusing body-forward with east; they coincide only at a particular heading |

---

## Two fixes, one displacement

The following NumPy example uses the WGS 84 ellipsoid and **ellipsoidal heights in meters**. The function signature explicitly takes latitude first. At a fixed longitude, ECEF X/Y lie in the equatorial plane and Z points toward the north pole. Subtract ECEF vectors *before* rotating the difference into ENU at the origin.

```python
import numpy as np

a = 6378137.0
f = 1 / 298.257223563
e2 = f * (2 - f)

def ecef(lat_deg, lon_deg, h):
    lat, lon = np.deg2rad([lat_deg, lon_deg])
    n = a / np.sqrt(1 - e2 * np.sin(lat)**2)
    return np.array([(n+h)*np.cos(lat)*np.cos(lon),
                     (n+h)*np.cos(lat)*np.sin(lon),
                     (n*(1-e2)+h)*np.sin(lat)])

def enu(origin, fix):
    lat, lon = np.deg2rad(origin[:2])
    s, c, S, C = np.sin(lat), np.cos(lat), np.sin(lon), np.cos(lon)
    rotation = np.array([[-S, C, 0], [-s*C, -s*S, c], [c*C, c*S, s]])
    return rotation @ (ecef(*fix) - ecef(*origin))

origin = (45.0, 10.0, 100.0)
print(np.round(enu(origin, (45.0, 10.0001, 100.0)), 3))  # about 7.885 m east
print(np.round(enu(origin, (45.0, 10.0, 102.0)), 3))     # 2 m up
```

These are synthetic coordinates. A useful field check is a measured east–west baseline followed by a north–south one. A single distance check won't reveal an east/north swap or reflection: **check direction as well as length**. In real software, prefer tested geospatial libraries and an explicit CRS/datum over a handwritten transform covering only one ellipsoid.

---

## Height, antenna, and time

- **Height:** ellipsoidal height $h$ and orthometric height $H$ are related by $h=H+N$, where $N$ is the local geoid undulation for the chosen model. If $h=125$ m and $N=30$ m, $H=95$ m. Don't assume a receiver's “altitude,” a DEM, and a [[KML]] altitude field use the same definition. Check KML altitude mode too: relative-to-ground is not an absolute elevation.
- **Antenna offset:** the fix describes the antenna reference location, not necessarily `base_link`. Rotate the body-fixed lever arm by the robot attitude and subtract it from the antenna position to recover the body origin. A 0.5 m forward offset rotates with the robot; subtracting a constant 0.5 m east gives a heading-dependent position error.
- **Time:** at 2 m/s a 0.20 s timestamp mismatch alone looks like 0.40 m of along-track error. Compare at the measurement time, not the callback arrival time. An RTK fixed solution does not correct latency, multipath, or a wrong base station coordinate.
- **ROS frames:** a local ENU map can be aligned with `map`, but `map` is not required to be ENU. In [[ROS2]], preserve a continuous `odom` frame for control and express global localization corrections through `map → odom`. Record the origin, orientation, and transform direction used by the application. Rotate uncertainty consistently when changing frames.

---

## Related notes and references

- [[RTK]], [[Sensor Fusion]], [[Photogrammetry]], [[KML]] — absolute fixes, local tracking, control points, and exported geometry.
- [ESA Navipedia: ECEF and ENU transformations](https://gssc.esa.int/navipedia/index.php/Transformations_between_ECEF_and_ENU_coordinates).
- [ROS REP-103](https://www.ros.org/reps/rep-0103.html) and [REP-105](https://www.ros.org/reps/rep-0105.html) — coordinate conventions and mobile-platform frame semantics.
- [PROJ topocentric conversion](https://proj.org/en/stable/operations/conversions/topocentric.html) — production conversion and geocentric input requirements.
