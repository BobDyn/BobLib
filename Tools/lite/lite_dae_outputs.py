"""The 48-channel compact-vehicle comparison boundary and absolute limits."""

REACTIONS = [
    "transmission.transmissionMount.t[2]",
    "driveline.chassisFrame.t[2]",
    "driveline.leftHalfshaft.mount.t[2]",
    "driveline.rightHalfshaft.mount.t[2]",
]
DIL = (
    [f"chassis.chassisFrame.r_0[{i}]" for i in range(1, 4)]
    + [f"chassis.chassisFrame.R.T[{i},{j}]" for i in (1, 3) for j in range(1, 4)]
    + [f"chassis.core.velocity[{i}]" for i in range(1, 4)]
    + ["yawVel", "handwheelTorque"]
    + [f"chassis.tire{i}.wheelModel.hubAxis.w" for i in range(1, 5)]
    + [f"chassis.tire{i}.cpFrame.R.T[1,{j}]" for i in range(1, 5) for j in range(1, 4)]
    + ["handwheelAngle", "motor.w"]
    + [f"chassis.chassisReferencePosition[{i}]" for i in range(1, 4)]
)


SOURCES = {}
LIMITS = {}
for group, path, count, limit in (
    ("position", "chassis.core.position", 3, 0.02),
    ("velocity", "chassis.bodyVelocity", 3, 0.02),
    ("angularVelocity", "chassis.bodyAngularVelocity", 3, 0.005),
    ("angles", "chassis.core.angles", 3, 0.002),
    ("acceleration", "chassis.bodyAcceleration", 3, 0.05),
    ("springLength", "chassis.springLengths", 4, 0.0002),
    ("rideHeight", "chassis.rideHeights", 4, 0.0002),
):
    for i in range(1, count + 1):
        name = f"{group}[{i}]"
        SOURCES[name] = f"{path}[{i}]"
        LIMITS[name] = limit
SOURCES["steeringTorque"] = "handwheelTorque"
LIMITS["steeringTorque"] = 0.1
for i, corner in enumerate(("FL", "FR", "RL", "RR"), 1):
    SOURCES[f"normalLoad[{i}]"] = f"Fz_{corner}"
    LIMITS[f"normalLoad[{i}]"] = 2
    SOURCES[f"wheelSpeed[{i}]"] = f"chassis.tire{i}.wheelModel.hubAxis.w"
    LIMITS[f"wheelSpeed[{i}]"] = 0.1
    for axis, limit in (("Fx", 2), ("Fy", 2), ("Mz", 0.1)):
        SOURCES[f"tire{axis}[{i}]"] = f"chassis.tire{i}.{axis}"
        LIMITS[f"tire{axis}[{i}]"] = limit
for i in range(1, 5):
    LIMITS[f"wheelTravel[{i}]"] = 0.0002
TRAVEL_SOURCES = [f"chassis.chassisFrame.R.T[3,{j}]" for j in range(1, 4)] + [
    f"chassis.wheelHub_{i}.bearingFrame.r_0[{j}]" for i in range(1, 5) for j in range(1, 4)
]
RAW_NAMES = tuple(dict.fromkeys([*SOURCES.values(), *TRAVEL_SOURCES]))
NAMES = tuple(LIMITS)


def normalize(raw):
    result = {name: raw[path] for name, path in SOURCES.items()}
    for i in range(1, 5):
        result[f"wheelTravel[{i}]"] = sum(
            raw[f"chassis.chassisFrame.R.T[3,{j}]"]
            * (raw[f"chassis.wheelHub_{i}.bearingFrame.r_0[{j}]"] - result[f"position[{j}]"])
            for j in range(1, 4)
        )
    return result


def read(system):
    values = normalize(system.read(RAW_NAMES))
    return [values[name] for name in NAMES]
