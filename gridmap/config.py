"""
All tunable numbers for GRIDMAP live here, so you can change behaviour
without hunting through the code.

Units everywhere: metres, radians, seconds (timestamps in milliseconds).
"""
from dataclasses import dataclass, field
import math


@dataclass
class GridConfig:
    """The occupancy grid (the map)."""
    width_m: float = 12.0          # map is 12 m x 12 m ...
    height_m: float = 12.0
    resolution: float = 0.05       # ... made of 5 cm x 5 cm cells (240 x 240 cells)
    origin_x: float = -6.0         # world x of the map's bottom-left corner
    origin_y: float = -6.0         # (robot starts at 0,0 = centre of the map)
    # Log-odds increments. Positive = "more likely occupied".
    l_occ: float = 0.9             # added to a cell when sonar says "obstacle here"
    l_free: float = -0.35          # added to a cell when sonar says "nothing here"
    l_min: float = -4.0            # clamp so the map can still change its mind
    l_max: float = 4.0
    occ_threshold: float = 0.65    # probability above which a cell counts as a wall
    free_threshold: float = 0.35   # probability below which a cell counts as free


@dataclass
class SonarConfig:
    """HC-SR04 ultrasonic sensor mounted on an SG90 servo."""
    max_range: float = 3.0              # HC-SR04 is unreliable beyond ~3 m indoors
    min_range: float = 0.03
    half_angle: float = math.radians(10)  # sonar cone is ~20 degrees wide
    obstacle_thickness: float = 0.08    # how "thick" we paint a detected obstacle
    max_free_when_no_echo: float = 1.2  # no echo -> only trust free space this far
    sensor_offset_x: float = 0.12       # robot centre -> sonar (m). MEASURE yours
    # servo sweep (must match firmware)
    sweep_min_deg: int = -90
    sweep_max_deg: int = 90
    sweep_step_deg: int = 15


@dataclass
class ParticleConfig:
    """Monte Carlo Localization (particle filter)."""
    n_particles: int = 300
    # odometry motion-model noise (Thrun, Probabilistic Robotics, ch.5)
    alpha1: float = 0.05   # rotation noise from rotation
    alpha2: float = 0.01   # rotation noise from translation
    alpha3: float = 0.05   # translation noise from translation
    alpha4: float = 0.01   # translation noise from rotation
    # sonar beam measurement model mixture
    sigma_hit: float = 0.10
    z_hit: float = 0.75
    z_short: float = 0.05
    z_max: float = 0.10
    z_rand: float = 0.10
    lambda_short: float = 1.0
    rays_per_beam: int = 5           # rays cast across the sonar cone
    resample_ratio: float = 0.5      # resample when N_eff < ratio * N
    # --- pose correction WHILE mapping (--slam) ---
    # In simulator tests this cut pose error ~2x when the gyro drifted badly
    # (0.23 deg/s), but made things worse with a well-calibrated gyro, so it
    # is OFF by default.
    mapping_power: float = 0.3       # trust each reading less while the map is rough
    min_occupied_cells: int = 300    # don't correct pose until the map has some walls
    # --- localization on a saved map ---
    n_particles_global: int = 1500   # more particles when the start pose is unknown
    localization_power: float = 0.5  # temper sonar readings (they are correlated)
    # Augmented MCL: inject random particles when readings stop matching the map
    # (recovers from wrong convergence and from a "kidnapped" robot)
    alpha_slow: float = 0.002
    alpha_fast: float = 0.05


@dataclass
class RobotConfig:
    """Physical robot parameters (must match firmware)."""
    wheel_base: float = 0.15        # left wheel centre -> right wheel centre (m)
    radius: float = 0.12            # robot body radius for collision checks (m)
    max_wheel_speed: float = 0.30   # m/s at PWM 255


@dataclass
class NetConfig:
    robot_listen_port: int = 4210    # server listens here for ESP32 packets
    robot_cmd_port: int = 4211       # ESP32 listens here for commands
    http_port: int = 8000            # dashboard: http://localhost:8000


@dataclass
class Config:
    grid: GridConfig = field(default_factory=GridConfig)
    sonar: SonarConfig = field(default_factory=SonarConfig)
    pf: ParticleConfig = field(default_factory=ParticleConfig)
    robot: RobotConfig = field(default_factory=RobotConfig)
    net: NetConfig = field(default_factory=NetConfig)
