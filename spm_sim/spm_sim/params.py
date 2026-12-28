from __future__ import annotations
 
import copy
import math
import os
import warnings
from dataclasses import dataclass, fields
from pathlib import Path
from typing import Any, Mapping
 
import yaml

# access spm/config dir for all of our config.yaml files
_DEFAULT_CONFIG_DIR = Path(__file__).resolve().parents[2] / "config"

def config_dir() -> Path:
    """config dir location; override with the ``SPM_CONFIG_DIR`` environment variable"""
    return Path(os.environ.get("SPM_CONFIG_DIR", _DEFAULT_CONFIG_DIR))

# ------------------> helpers


def _deep_merge(base: dict, override: Mapping | None) -> dict:
    """apply overrides"""
    out = copy.deepcopy(base)
    for k, v in (override or {}).items():
        if isinstance(v, Mapping) and isinstance(out.get(k), dict):
            out[k] = _deep_merge(out[k], v)
        else:
            out[k] = copy.deepcopy(v)
    return out
 
 
def _read_yaml(path: Path) -> dict:
    with open(path) as f:
        data = yaml.safe_load(f) or {}
    if not isinstance(data, dict):
        raise ValueError(f"{path}: top level must be a mapping")
    return data
 
 
def _resolve(kind: str, ref: str | os.PathLike) -> Path:
    """a name ('v2') resolves to config/<kind>/v2.yaml; anything with a path separator or .yaml suffix is used as a path"""
    p = Path(ref)
    if p.suffix in (".yaml", ".yml") or len(p.parts) > 1:
        return p
    path = config_dir() / kind / f"{ref}.yaml"
    if not path.exists():
        available = sorted(q.stem for q in (config_dir() / kind).glob("*.yaml"))
        raise FileNotFoundError(f"no {kind} config '{ref}' (have: {available})")
    return path
 
 
def _build(cls, data: Mapping[str, Any] | None, where: str):
    """construct dataclass ``cls`` from ``data``; convert degree fields to radians and reject unknown or missing keys"""
    data = dict(data or {})
    for k in [k for k in data if k.endswith("_deg")]:
        data[k[:-4]] = math.radians(data.pop(k))
    for k in getattr(cls, "_DEG_FIELDS", ()):
        if k in data and data[k] is not None:
            data[k] = math.radians(data[k])
    unknown = set(data) - {f.name for f in fields(cls)}
    if unknown:
        raise ValueError(f"{where}: unknown keys {sorted(unknown)}")
    try:   # missing required keys surface as TypeError from the constructor
        return cls(**data)
    except TypeError as e:
        raise ValueError(f"{where}: {e}") from None
 
 
def _check_sections(d: Mapping, allowed: set, where: str):
    unknown = set(d) - allowed
    if unknown:
        raise ValueError(f"{where}: unknown sections {sorted(unknown)}")


# ------------> hardware

@dataclass(frozen=True)
class KinematicParams:
    alpha1: float   # rad, proximal link arc angle
    alpha2: float   # rad, distal link arc angle
    beta: float     # rad, platform joint cone half-angle
 
 
@dataclass(frozen=True)
class GeometryParams:
    rho: float                          # m, radius of the sphere the platform joints lie on
    pivot_offset: float | None = None   # m, h; None -> rho*cos(beta)
 
 
@dataclass(frozen=True)
class TransmissionParams:
    teeth_input: int     # motor pulley
    teeth_output: int    # joint pulley
 
    @property
    def ratio(self) -> float:
        """N = motor angle / joint angle (1.5 for 40T -> 60T)."""
        return self.teeth_output / self.teeth_input
 
 
@dataclass(frozen=True)
class ActuatorParams:
    motor: str
    steps_per_rev: int
    microsteps: int
    rated_current: float      # A
    run_current_rms: float    # A
    holding_torque: float     # N·m at rated current, motor side
    max_speed: float          # motor microsteps/s
    max_accel: float          # motor microsteps/s²
    rotor_inertia: float      # kg·m², motor side
    joint_damping: float      # N·m·s/rad, lumped viscous friction reflected to the joint
    pullout_curve: list | None = None   # [[motor_rpm, torque_nm], ...]; None -> flat torque limit
 
    @property
    def microsteps_per_rev(self) -> int:
        return self.steps_per_rev * self.microsteps
 
    @property
    def run_torque(self) -> float:
        """Motor-side torque at run current [N·m] (linear in current, reasonable below rated)."""
        return self.holding_torque * self.run_current_rms / self.rated_current
 
 
@dataclass(frozen=True)
class EncoderParams:
    cpr: int   # counts/rev on the motor shaft

@dataclass(frozen=True)
class HardwareParams:
    name: str
    kinematics: KinematicParams
    geometry: GeometryParams
    transmission: TransmissionParams
    actuator: ActuatorParams
    encoder: EncoderParams
 
    # derived geometry
    @property
    def pivot_offset(self) -> float:
        """h: rotation center -> pendulum pivot [m]."""
        g = self.geometry
        return g.pivot_offset if g.pivot_offset is not None else g.rho * math.cos(self.kinematics.beta)
 
    @property
    def joint_circle_radius(self) -> float:
        """Radius of the circle the platform joints sit on [m]."""
        return self.geometry.rho * math.sin(self.kinematics.beta)
 
    @property
    def home_angles(self):
        """Joint angles at R = I [rad], from IK (not definitionally beta)."""
        from .kinematics import SPMKinematics
        return SPMKinematics(self.kinematics).home_angles
 
    # derived joint-side actuator quantities (N = belt ratio)
    def _usteps_to_joint_rad(self, x: float) -> float:
        return x / self.actuator.microsteps_per_rev * 2 * math.pi / self.transmission.ratio
 
    @property
    def joint_max_speed(self) -> float:
        """[rad/s]"""
        return self._usteps_to_joint_rad(self.actuator.max_speed)
 
    @property
    def joint_max_accel(self) -> float:
        """[rad/s²]"""
        return self._usteps_to_joint_rad(self.actuator.max_accel)
 
    @property
    def joint_run_torque(self) -> float:
        """Motor run torque at the joint, N·τ_m [N·m] (ideal belt)."""
        return self.actuator.run_torque * self.transmission.ratio
 
    @property
    def joint_reflected_rotor_inertia(self) -> float:
        """Rotor inertia seen from the joint, N²·J_m [kg·m²]."""
        return self.actuator.rotor_inertia * self.transmission.ratio ** 2
 
    @property
    def joint_encoder_resolution(self) -> float:
        """[rad/count] at the joint."""
        return 2 * math.pi / (self.encoder.cpr * self.transmission.ratio)
 
 
_HW_SECTIONS = {"kinematics", "geometry", "transmission", "actuator", "encoder"}
 
 
def _hardware_from_dict(name: str, d: Mapping, where: str) -> HardwareParams:
    _check_sections(d, _HW_SECTIONS, where)
    act = dict(d.get("actuator") or {})
    if "model_step_loss" in act:   # a sim choice, not a hardware property
        act.pop("model_step_loss")
        warnings.warn(f"{where}: actuator.model_step_loss is ignored here; "
                      "set it in the setup's sim section", stacklevel=3)
    return HardwareParams(
        name=name,
        kinematics=_build(KinematicParams, d.get("kinematics"), f"{where}:kinematics"),
        geometry=_build(GeometryParams, d.get("geometry"), f"{where}:geometry"),
        transmission=_build(TransmissionParams, d.get("transmission"), f"{where}:transmission"),
        actuator=_build(ActuatorParams, act, f"{where}:actuator"),
        encoder=_build(EncoderParams, d.get("encoder"), f"{where}:encoder"),
    )
 
 
def load_hardware(ref: str | os.PathLike, overrides: Mapping | None = None) -> HardwareParams:
    """Load config/hardware/<ref>.yaml, with optional deep-merged overrides."""
    path = _resolve("hardware", ref)
    d = _deep_merge(_read_yaml(path), overrides)
    return _hardware_from_dict(Path(ref).stem, d, str(path))


# --------------------> pendulum

@dataclass(frozen=True)
class PendulumParams:
    """Solid-cylinder rod from the pivot to ℓ, plus a solid-sphere tip mass centered at ℓ."""
    name: str
    length: float          # m, pivot center -> tip-mass center (ℓ)
    rod_mass: float        # kg
    rod_radius: float      # m
    tip_mass: float        # kg
    tip_radius: float      # m
    pivot_damping: float   # N·m·s/rad
 
    @property
    def mass(self) -> float:
        return self.rod_mass + self.tip_mass
 
    @property
    def mass_moment(self) -> float:
        """m·l_com = Σ m_k·(pivot -> COM_k) [kg·m]."""
        return self.rod_mass * self.length / 2 + self.tip_mass * self.length
 
    @property
    def l_com(self) -> float:
        """Pivot -> system COM [m]."""
        return self.mass_moment / self.mass
 
    @property
    def inertia_pivot(self) -> float:
        """Transverse inertia about the pivot [kg·m²], incl. rod/tip self-terms."""
        l, mr, rr, mt, rt = self.length, self.rod_mass, self.rod_radius, self.tip_mass, self.tip_radius
        rod = mr * (l ** 2 / 3 + rr ** 2 / 4)   # cylinder about its end: m(ℓ²/12 + r²/4) + m(ℓ/2)²
        tip = mt * (l ** 2 + 2 / 5 * rt ** 2)   # sphere about the pivot: 2/5 m r² + m ℓ²
        return rod + tip
 
    @property
    def L_eff(self) -> float:
        """Equivalent simple-pendulum length I_pivot / (m·l_com) [m]."""
        return self.inertia_pivot / self.mass_moment
 
    def omega(self, g: float = 9.81) -> float:
        """Inverted-pendulum divergence rate √(g/L_eff) [rad/s]."""
        return math.sqrt(g / self.L_eff)
 
 
def load_pendulum(ref: str | os.PathLike, overrides: Mapping | None = None) -> PendulumParams:
    """Load config/pendulums/<ref>.yaml, with optional overrides."""
    path = _resolve("pendulums", ref)
    d = _deep_merge(_read_yaml(path), overrides)
    return _build(PendulumParams, {"name": Path(ref).stem, **d}, str(path))


# -----------------------------> setup

COMMAND_MODES = ("joint_velocity", "orientation_setpoint")
 
 
@dataclass(frozen=True)
class ControlParams:
    control_rate: float    # Hz
    command_mode: str
 
    def __post_init__(self):
        if self.command_mode not in COMMAND_MODES:
            raise ValueError(f"control.command_mode: {self.command_mode!r} not in {COMMAND_MODES}")
 
 
@dataclass(frozen=True)
class ImuParams:
    _DEG_FIELDS = ("noise_orientation",)
    enabled: bool
    sample_rate: float          # Hz
    noise_orientation: float    # rad, 1σ (degrees in YAML)
 
 
@dataclass(frozen=True)
class OptitrackParams:
    enabled: bool
    sample_rate: float          # Hz
    noise_position: float       # m, 1σ per axis
    dropout_probability: float  # per sample
 
 
@dataclass(frozen=True)
class SensorParams:
    platform_imu: ImuParams
    optitrack: OptitrackParams
 
 
@dataclass(frozen=True)
class LatencyParams:
    sensor_to_controller: float     # s
    controller_to_actuator: float   # s
    jitter: float                   # s, 1σ
 
 
@dataclass(frozen=True)
class SafetyParams:
    type1_margin_min: float    # min worst-leg (K²-C²)/K² = sin²δ
    inv_condition_min: float   # min 1/κ of the forward Jacobian
 
 
@dataclass(frozen=True)
class SimParams:
    timestep: float          # s
    gravity: float           # m/s²
    solver: str
    model_step_loss: bool = True   # True: steppers can slip; False: lag only, never slip
 
 
@dataclass(frozen=True)
class Setup:
    name: str
    hardware: HardwareParams
    pendulum: PendulumParams
    control: ControlParams
    sensors: SensorParams
    latency: LatencyParams
    safety: SafetyParams
    sim: SimParams
 
    @property
    def omega(self) -> float:
        """Pendulum divergence rate with this setup's gravity [rad/s]."""
        return self.pendulum.omega(self.sim.gravity)
 
 
_SETUP_SECTIONS = {"hardware", "pendulum", "hardware_overrides", "pendulum_overrides",
                   "control", "sensors", "latency", "safety", "sim"}
 
 
def load_setup(ref: str | os.PathLike, overrides: Mapping | None = None) -> Setup:
    """Load a setup and the hardware/pendulum it references.
 
    ``overrides`` is deep-merged onto the setup file itself, so a sweep can do
    ``load_setup("v2-test_40cm", {"pendulum_overrides": {"length": 0.3}})``.
    """
    path = _resolve("setups", ref)
    d = _deep_merge(_read_yaml(path), overrides)
    where = str(path)
    _check_sections(d, _SETUP_SECTIONS, where)
 
    hw_ref, pend_ref = d.get("hardware"), d.get("pendulum")
    if hw_ref is None or pend_ref is None:
        raise ValueError(f"{where}: 'hardware' and 'pendulum' are required")
 
    hardware = load_hardware(hw_ref, d.get("hardware_overrides"))
    if isinstance(pend_ref, Mapping):   # inline pendulum definition
        pendulum = _build(PendulumParams,
                          {"name": "inline", **_deep_merge(dict(pend_ref), d.get("pendulum_overrides"))},
                          f"{where}:pendulum")
    else:
        pendulum = load_pendulum(pend_ref, d.get("pendulum_overrides"))
 
    s = d.get("sensors") or {}
    _check_sections(s, {"platform_imu", "optitrack"}, f"{where}:sensors")
    sensors = SensorParams(
        platform_imu=_build(ImuParams, s.get("platform_imu"), f"{where}:sensors.platform_imu"),
        optitrack=_build(OptitrackParams, s.get("optitrack"), f"{where}:sensors.optitrack"),
    )
    return Setup(
        name=Path(ref).stem,
        hardware=hardware,
        pendulum=pendulum,
        control=_build(ControlParams, d.get("control"), f"{where}:control"),
        sensors=sensors,
        latency=_build(LatencyParams, d.get("latency"), f"{where}:latency"),
        safety=_build(SafetyParams, d.get("safety"), f"{where}:safety"),
        sim=_build(SimParams, d.get("sim"), f"{where}:sim"),
    )