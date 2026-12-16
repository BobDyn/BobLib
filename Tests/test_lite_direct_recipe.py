"""Check calibration boundaries before compiling an experimental driver FMU."""

import xml.etree.ElementTree as ET

import pytest
from build_lite_direct_fmu import calibration, inactive_parameters


def test_structural_exclusions():
    def switches(value):
        fields = {
            name: ET.fromstring(f'<ScalarVariable><Boolean start="{value}"/></ScalarVariable>')
            for name in (
                "driveline.useFrontInboardBrakes",
                "brakes.usePedal",
                *(f"chassis.tire{i}.useWheelCompliance" for i in range(1, 5)),
            )
        }
        fields["vcu.enableRegenerativeBraking"] = ET.fromstring(
            '<ScalarVariable><Boolean start="true"/></ScalarVariable>'
        )
        fields["differentialArchitecture"] = ET.fromstring(
            '<ScalarVariable><Integer start="3"/></ScalarVariable>'
        )
        return fields

    assert inactive_parameters(switches("true")) == {}
    missing = inactive_parameters(switches("false"))
    assert len(missing) == 5
    with pytest.raises(ValueError, match="no physical pedal"):
        calibration({"pVehicle": {"brakes": {"pedalDamping": 1}}}, {}, [], missing)
    clutch = switches("false")
    clutch["differentialArchitecture"][0].set("start", "2")
    missing = inactive_parameters(clutch)
    assert len(missing) == 7
    with pytest.raises(ValueError, match="locking fractions"):
        calibration(
            {"pVehicle": {"driveline": {"differential": {"driveTorqueBiasRatio": 4}}}},
            {},
            [],
            missing,
        )
    clutch["vcu.enableRegenerativeBraking"][0].set("start", "false")
    prefix = "pVehicle.chassis.frontAxle.tire.wheel."
    clutch.update(
        dict.fromkeys(
            [
                prefix + "compliance.referenceMass",
                prefix + "vertical.wheelC",
                prefix + "geometry.rimWidth",
                prefix + "geometry.staticAlpha",
                "pVehicle.chassis.rearAxle.steering.cFactor",
                "chassis.tire1.wheelModel.fixedRadius.L",
            ]
        )
    )
    assert prefix + "vertical.wheelC" not in inactive_parameters(clutch)
    clutch["chassis.tire2.wheelModel.fixedRadius.L"] = None
    disabled = inactive_parameters(clutch)
    assert set(disabled) - set(missing) == {
        prefix + "vertical.wheelC",
        prefix + "compliance.referenceMass",
        prefix + "geometry.rimWidth",
        "pVehicle.chassis.rearAxle.steering.cFactor",
        "pVehicle.controller.regenTorqueLimit",
        "pVehicle.controller.regenBrakeBlend",
    }
    force = "pVehicle.chassis.frontAxle.tire.force."
    diagnostics = {
        "pVehicle.battery.I_dis_cell_max_table[1]",
        "pVehicle.battery.V_cell_max",
        "pVehicle.battery.SOE_table[1]",
        "pVehicle.motor.rpm_max_peak",
        "pVehicle.motor.mountOffset[1]",
        "pVehicle.driveline.mountOffset[2]",
        force + "mzCombined.LVYKA",
        force + "setup.FZMAX",
    }
    active = {
        "pVehicle.motor.eta_reg",
        "pVehicle.inverter.V_dc_max",
        "pVehicle.motor.P_mech_peak",
        "pVehicle.battery.tau1_chg_table[1]",
        force + "fyPure.LVYKA",
        force + "setup.FZMIN",
    }
    clutch.update(dict.fromkeys(diagnostics | active))
    assert set(inactive_parameters(clutch)) - set(disabled) == diagnostics


def test_stabilizer_axis_in_complete_endpoint():
    prefix = "pVehicle.chassis.frontAxle.stabilizer.leftBarEnd"
    fields = {
        f"{prefix}[{i}]": ET.fromstring('<ScalarVariable><Real start="0.2"/></ScalarVariable>')
        for i in (1, 2, 3)
    }
    fixed = {prefix + "[2]": "along the stabilizer axis"}
    params = set(fields) - fixed.keys()

    def recipe(point):
        return {"pVehicle": {"chassis": {"frontAxle": {"stabilizer": {"leftBarEnd": point}}}}}

    assert calibration(recipe([0.1, 0.2, 0.3]), fields, params, fixed) == {
        prefix + "[1]": 0.1,
        prefix + "[3]": 0.3,
    }
    with pytest.raises(ValueError, match="along the stabilizer axis"):
        calibration(recipe([0.1, 0.4, 0.3]), fields, params, fixed)
    with pytest.raises(ValueError, match="Incomplete"):
        calibration(recipe([0.1, 0.2]), fields, params, fixed)


@pytest.fixture
def fields():
    return {
        f"pVehicle.axle.table[{i},{j}]": ET.fromstring(
            '<ScalarVariable><Real min="0" max="5"/></ScalarVariable>'
        )
        for i in (1, 2)
        for j in (1, 2)
    }


def test_complete_table(fields):
    result = calibration({"pVehicle": {"axle": {"table": [[1, 2], [3, 4]]}}}, fields, fields, {})
    assert result == dict(zip(fields, [1.0, 2.0, 3.0, 4.0], strict=False))


@pytest.mark.parametrize(
    "value",
    [
        [],
        [[1, 2]],
        [[1], [2, 3]],
        [[1, 2], [3, 4, 5]],
        [[1, 2], [3, 6]],
        [[1, 2], [3, True]],
        [[1, 2], [3, float("nan")]],
        [[1, 2], [3, "4"]],
    ],
)
def test_invalid_table(fields, value):
    with pytest.raises(ValueError):
        calibration({"pVehicle": {"axle": {"table": value}}}, fields, fields, {})


def test_unsupported_initialization():
    with pytest.raises(ValueError, match="initialization"):
        calibration({"pInitialization": {"speed": 0}}, {}, [], {})


def test_alignment_only_specialized_in_export(tmp_path):
    import shutil

    from build_lite_dae_trial import ROOT, specialize_alignment

    package = ROOT / "BobLib"
    staged = tmp_path / "BobLib"
    shutil.copytree(package, staged)
    wheel = "Chassis/Suspension/Tires/Wheels/PartialWheel.mo"
    specialize_alignment(staged)
    assert "WheelAlignment toHub(" in (staged / wheel).read_text()
    assert "WheelAlignment massOrientation(" in (staged / wheel).read_text()
    assert "TunableFixedRotation toHub(" in (package / wheel).read_text()
    with pytest.raises(ValueError, match="Unsupported wheel transform"):
        specialize_alignment(staged)
