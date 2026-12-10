"""Tekne ikizinin bütün sayısal parametreleri.

Birimler SI'dır; açılar, alan adında ``deg`` yazmıyorsa radyandır.
Kaynak belirtilmeyen ve ölçülmesi gereken değerler ``MEASURE`` ile işaretlidir.
"""

from dataclasses import dataclass, field
import math


@dataclass
class VesselParams:
    """WAM-V gövde modeli; kaynak: VRX ``vehicle.yaml``."""

    mass: float = 180.0  # [kg], VRX WAM-V URDF
    radius_of_gyration: float = 1.574  # [m], sqrt(446 kg m² / 180 kg)
    added_mass: tuple[float, float, float] = (0.0, 0.0, 0.0)  # [kg, kg, kg m²], VRX
    linear_damping: tuple[float, float, float] = (100.0, 100.0, 800.0)  # [N/(m/s), ..., N m/(rad/s)], VRX
    quadratic_damping: tuple[float, float, float] = (150.0, 100.0, 800.0)  # [N/(m/s)², ..., N m/(rad/s)²], VRX


@dataclass
class ThrusterParams:
    """WAM-V H düzenindeki iki azimut motoru; kaynak: VRX deneyi/yapılandırması."""

    left: tuple[float, float] = (-2.374, -1.027)  # [m], gövde FRD (x, y), iskele
    right: tuple[float, float] = (-2.374, 1.027)  # [m], gövde FRD (x, y), sancak
    max_thrust: float = 2353.0  # [N], VRX azami tek motor itkisi
    angle_rate: float = 2.0  # MEASURE [rad/s], azimut açı hızı


@dataclass
class SensorParams:
    """VRX sensör hızları ve ölçülmemiş gürültü tahminleri."""

    gps_hz: float = 19.0  # [Hz], VRX README yaklaşık yayın hızı
    imu_hz: float = 94.0  # [Hz], VRX README yaklaşık yayın hızı
    gps_pos_sigma: float = 0.1  # MEASURE [m], eksen başına standart sapma
    gps_vel_sigma: float = 0.05  # MEASURE [m/s], eksen başına standart sapma
    heading_sigma: float = 0.01  # MEASURE [rad], standart sapma
    gyro_sigma: float = 0.005  # MEASURE [rad/s], standart sapma


@dataclass
class EnvParams:
    """Sabit, NED düzlemindeki akıntı."""

    current_speed: float = 0.0  # [m/s], deney parametresi
    current_dir_deg: float = 90.0  # [deg], akıntının gittiği yön; 0 kuzey, 90 doğu


@dataclass
class ControllerParams:
    """PID ve itki dağıtıcı ayarları; kaynak: ME511 VRX yapılandırması."""

    natural_frequency: tuple[float, float, float] = (0.3, 0.3, 0.5)  # [rad/s], X/Y/N
    damping_ratio: tuple[float, float, float] = (1.0, 1.0, 1.0)  # [-], X/Y/N
    integral_time: tuple[float, float, float] = (30.0, 30.0, 30.0)  # [s], X/Y/N
    force_limits: tuple[float, float, float] = (1500.0, 1000.0, 1500.0)  # [N, N, N m]
    zero_wrench_threshold: float = 1.0  # [N], bunun altında itki sıfır ve açı sabit
    angle_hold_thrust: float = 50.0  # [N], bunun altında motor açısı korunur


@dataclass
class PlannerParams:
    """Yamuk hız profili ve örnekleme ayarları; kaynak: ME511 VRX planlayıcısı."""

    sample_dt: float = 0.05  # [s], yörünge örnekleme aralığı
    min_segment_length: float = 0.05  # [m], daha kısa öteleme atlanır
    min_turn_angle: float = 1e-3  # [rad], daha küçük dönüş atlanır
    max_speed: float = 1.0  # [m/s]
    max_acceleration: float = 0.2  # [m/s²]
    max_yaw_rate: float = 0.3  # [rad/s]
    max_yaw_acceleration: float = 0.15  # [rad/s²]


@dataclass
class MissionParams:
    """VRX waypoint görevi ve kabul eşikleri."""

    waypoints: tuple[tuple[float, float, float | None], ...] = (
        (20.0, 0.0, None),  # [m, m, deg], VRX scenario.yaml
        (20.0, 20.0, 90.0),  # [m, m, deg], VRX scenario.yaml
    )
    start_heading: float = math.pi / 2.0 - 1.0  # [rad], VRX başlangıç yönü (~33°)
    position_tolerance: float = 0.5  # [m], VRX görev kabul eşiği
    heading_tolerance_deg: float = 5.0  # [deg], VRX görev kabul eşiği
    timeout_margin: float = 30.0  # [s], yörünge süresine ek pay
    start_delay: float = 1.0  # [s], planlamadan yörünge başlangıcına kadar
    off_course_m: float = 2.0  # MEASURE [m], rotadan çıkma olay eşiği


@dataclass
class TwinParams:
    """Tekne ikizinin tek kök parametre nesnesi."""

    timestep: float = 0.01  # [s], RK4 fizik zaman adımı
    vessel: VesselParams = field(default_factory=VesselParams)
    thrusters: ThrusterParams = field(default_factory=ThrusterParams)
    sensors: SensorParams = field(default_factory=SensorParams)
    env: EnvParams = field(default_factory=EnvParams)
    controller: ControllerParams = field(default_factory=ControllerParams)
    planner: PlannerParams = field(default_factory=PlannerParams)
    mission: MissionParams = field(default_factory=MissionParams)

