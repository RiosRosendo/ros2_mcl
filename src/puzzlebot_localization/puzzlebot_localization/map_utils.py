"""
map_utils.py — Map generation, likelihood field, scoring, and motion for MCL

Activity steps implemented here:
  B. Generate the layout of the environment (small_room.world geometry)
  C. Decide the grid dimensions (metres / pixel ratio)
  E. Assign scores to each particle (based on sums of pixel values)
  F. Filter the particles (keep only those with the highest scores)
  G+H. Dead-reckoning motion applied to survivors + Gaussian noise

The map is generated programmatically from the known world geometry —
no external file needed.  The result is a 300 × 300 numpy array at
0.02 m/pixel covering the 6 × 6 m room.

Coordinate conventions
-----------------------
  World frame  : x right, y up  (standard ROS)
  Image frame  : col right, row down  (standard image)
  Conversion   : col = origin_px + x / resolution
                 row = origin_px - y / resolution   ← y is flipped
"""

import math
import numpy as np
from PIL import Image, ImageDraw
from scipy.ndimage import distance_transform_edt


# ── Step C: Grid dimensions ────────────────────────────────────────────────────
MAP_WORLD_SIZE_M = 6.0    # the room is 6 × 6 metres
MAP_RESOLUTION   = 0.02   # metres per pixel  →  2 cm/px resolution
MAP_SIZE_PX      = int(MAP_WORLD_SIZE_M / MAP_RESOLUTION)   # = 300 pixels
MAP_ORIGIN_PX    = MAP_SIZE_PX // 2                         # = 150  (world origin)

LIDAR_OFFSET_M   = 0.05   # LIDAR is 0.05 m forward of base_link (urdf xyz="0.05 0 0.110")


# ── Coordinate helpers ─────────────────────────────────────────────────────────

def world_to_pixel(x, y):
    """World (x, y) in metres → image (col, row) in pixels."""
    col = int(round(MAP_ORIGIN_PX + x / MAP_RESOLUTION))
    row = int(round(MAP_ORIGIN_PX - y / MAP_RESOLUTION))   # flip Y
    return col, row


def pixel_to_world(row, col):
    """Image (row, col) in pixels → world (x, y) in metres."""
    x = (col - MAP_ORIGIN_PX) * MAP_RESOLUTION
    y = (MAP_ORIGIN_PX - row) * MAP_RESOLUTION              # flip Y
    return x, y


def _box_corners_world(cx, cy, width, height, theta):
    """
    Return the 4 world-frame corners of a box.
      cx, cy  : centre in metres
      width   : size along the box's local X axis
      height  : size along the box's local Y axis
      theta   : rotation angle in radians (CCW from world +X)
    """
    hw, hh = width / 2.0, height / 2.0
    # Local corners (before rotation)
    local = [(-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh)]
    cos_t, sin_t = math.cos(theta), math.sin(theta)
    return [
        (cx + dx * cos_t - dy * sin_t,
         cy + dx * sin_t + dy * cos_t)
        for dx, dy in local
    ]


# ── Step B: Generate the environment layout ────────────────────────────────────

def generate_small_room_map():
    """
    Build a binary occupancy map for small_room.world.

    Room layout (from the .world file):
      - 6 × 6 m room centred at the origin
      - 4 walls, 0.2 m thick, at x = ±3 m and y = ±3 m
      - 4 box obstacles at (±1.5, ±1.5) with different orientations

    Returns
    -------
    numpy.ndarray, shape (300, 300), dtype uint8
        0   = obstacle  (wall or box)
        255 = free space
    """
    # Start with a completely free (white) canvas
    img  = Image.new('L', (MAP_SIZE_PX, MAP_SIZE_PX), color=255)
    draw = ImageDraw.Draw(img)

    def draw_box(cx, cy, width, height, theta=0.0):
        """Draw a filled black obstacle onto the map image."""
        corners_world = _box_corners_world(cx, cy, width, height, theta)
        corners_px    = [world_to_pixel(x, y) for x, y in corners_world]
        draw.polygon(corners_px, fill=0)

    # ── Walls ──────────────────────────────────────────────────────────────────
    # Each wall: (centre_x, centre_y, along-wall length, thickness, rotation)
    # Note: east/west walls are drawn as tall boxes (rotated 90° = swap w/h)
    draw_box( 0.0,  3.0, 6.4, 0.2, theta=0.0)    # north wall (extra wide to fill corners)
    draw_box( 0.0, -3.0, 6.4, 0.2, theta=0.0)    # south wall
    draw_box( 3.0,  0.0, 0.2, 6.0, theta=0.0)    # east wall
    draw_box(-3.0,  0.0, 0.2, 6.0, theta=0.0)    # west wall

    # ── Box obstacles (from small_room.world) ──────────────────────────────────
    # box_1: pose=(1.5,  1.5), size=(0.8×0.3), theta=0.0000 rad
    # box_2: pose=(-1.5, 1.5), size=(0.8×0.3), theta=1.5708 rad (90°)
    # box_3: pose=(1.5, -1.5), size=(0.8×0.3), theta=0.7854 rad (45°)
    # box_4: pose=(-1.5,-1.5), size=(0.8×0.3), theta=0.0000 rad
    draw_box( 1.5,  1.5, 0.8, 0.3, theta=0.0000)
    draw_box(-1.5,  1.5, 0.8, 0.3, theta=1.5708)
    draw_box( 1.5, -1.5, 0.8, 0.3, theta=0.7854)
    draw_box(-1.5, -1.5, 0.8, 0.3, theta=0.0000)

    return np.array(img, dtype=np.uint8)


def generate_obstacles_world_map():
    """
    Build a binary occupancy map for obstacles.world (the actual Gazebo world).

    Room layout (from obstacles.world):
      - 10 × 10 m room centred at the origin
      - 4 walls at x = ±5 m and y = ±5 m
      - Multiple obstacles: 2 boxes, 1 cylinder, 1 internal wall

    Returns
    -------
    numpy.ndarray, shape (500, 500), dtype uint8
        0   = obstacle  (wall or obstacle)
        255 = free space
    """
    map_size_m = 10.0
    map_size_px = int(map_size_m / MAP_RESOLUTION)
    origin_px = map_size_px // 2

    img = Image.new('L', (map_size_px, map_size_px), color=255)
    draw = ImageDraw.Draw(img)

    def draw_box_obstacles(cx, cy, width, height, theta=0.0):
        corners_world = _box_corners_world(cx, cy, width, height, theta)
        corners_px = []
        for x, y in corners_world:
            col = int(round(origin_px + x / MAP_RESOLUTION))
            row = int(round(origin_px - y / MAP_RESOLUTION))
            corners_px.append((col, row))
        draw.polygon(corners_px, fill=0)

    def draw_circle_obstacle(cx, cy, radius, n_sides=32):
        """Draw a filled circle as a polygon (matches Gazebo cylinder collisions)."""
        angles = np.linspace(0, 2 * math.pi, n_sides, endpoint=False)
        corners_px = []
        for a in angles:
            col = int(round(origin_px + (cx + radius * math.cos(a)) / MAP_RESOLUTION))
            row = int(round(origin_px - (cy + radius * math.sin(a)) / MAP_RESOLUTION))
            corners_px.append((col, row))
        draw.polygon(corners_px, fill=0)

    # Walls at ±5m (exact sizes from obstacles.world)
    draw_box_obstacles( 0.0,  5.0, 10.0, 0.2, theta=0.0)  # north wall
    draw_box_obstacles( 0.0, -5.0, 10.0, 0.2, theta=0.0)  # south wall
    draw_box_obstacles( 5.0,  0.0, 0.2, 10.4, theta=0.0)  # east wall (covers corners)
    draw_box_obstacles(-5.0,  0.0, 0.2, 10.4, theta=0.0)  # west wall

    # Obstacles — exact sizes and poses from obstacles.world
    draw_box_obstacles(  2.0,  2.0, 0.5, 0.5, theta=0.0)     # box_1
    draw_box_obstacles( -2.0, -1.0, 0.6, 0.6, theta=0.7854)  # box_2 (rotated 45°)
    draw_circle_obstacle(-1.0,  3.0, radius=0.3)              # cylinder_1 (r=0.3 m)
    draw_box_obstacles(  1.0, -2.0, 3.0, 0.15, theta=0.3)    # wall_internal

    return np.array(img, dtype=np.uint8)


# ── Build likelihood field ─────────────────────────────────────────────────────

def build_likelihood_field(occ_map, sigma_m=0.2):
    """
    Convert a binary occupancy map into a likelihood field using an Euclidean
    Distance Transform (EDT).

    For every pixel the field stores the Gaussian probability
        P = exp( -d² / (2 σ²) )
    where d is the exact Euclidean distance (in metres) to the nearest obstacle
    pixel.  This gives a proper gradient that guides particles toward walls
    without the blurring artefacts of a naive Gaussian filter.

    Parameters
    ----------
    occ_map : ndarray (H, W) uint8 — 0 = obstacle, 255 = free
    sigma_m : float — Gaussian spread in metres (default 0.2 m)

    Returns
    -------
    ndarray (H, W) uint8 — likelihood in [0, 255]; 255 = on/near obstacle
    """
    # distance_transform_edt returns, for each non-zero pixel, the distance
    # (in pixels) to the nearest zero (= obstacle) pixel.
    dist_px = distance_transform_edt(occ_map)        # float64, pixels
    dist_m  = dist_px * MAP_RESOLUTION               # convert to metres
    field   = np.exp(-0.5 * (dist_m / sigma_m) ** 2)  # [0, 1]
    return (field * 255.0).astype(np.uint8)


# ── Phase 2: Particle sampling ─────────────────────────────────────────────────

def sample_free_particles(occ_map, n_particles):
    """
    Activity Step D: scatter N particles uniformly across all free space.

    Parameters
    ----------
    occ_map     : ndarray (H, W) uint8  — 0=obstacle, 255=free
    n_particles : int

    Returns
    -------
    ndarray (N, 3) float64  — each row is [x, y, theta]
    """
    free_rows, free_cols = np.where(occ_map > 127)
    if len(free_rows) == 0:
        raise RuntimeError('No free pixels in the occupancy map.')

    map_h, map_w = occ_map.shape
    origin_px = map_w // 2

    # Sample uniformly from all free pixels
    idx = np.random.choice(len(free_rows), size=n_particles, replace=True)
    rows = free_rows[idx]
    cols = free_cols[idx]

    xs = (cols - origin_px) * MAP_RESOLUTION
    ys = (origin_px - rows) * MAP_RESOLUTION
    thetas = np.random.uniform(-np.pi, np.pi, n_particles)

    return np.column_stack([xs, ys, thetas])


# ── Ray marching helper ────────────────────────────────────────────────────────

def _ray_march(particles, world_angles, occ_map, range_max, step_m=0.10,
               lidar_offset_m=0.0):
    """
    Vectorised ray marching for all (particle, ray) pairs simultaneously.

    Steps a sample point outward along each ray in the known map until the
    first occupied cell is found.  Returns the expected range for every pair,
    or range_max when no obstacle is encountered.

    Parameters
    ----------
    particles      : (N, 3) float — [x, y, theta]
    world_angles   : (N, M) float — ray angles in world frame (already θ + sensor_α)
    occ_map        : (H, W) uint8 — 0 = obstacle, 255 = free
    range_max      : float        — maximum scan range in metres
    step_m         : float        — marching step in metres (default 0.10 m)
    lidar_offset_m : float        — forward offset of the LIDAR from base_link (metres)

    Returns
    -------
    z_exp : (N, M) float64 — expected range per (particle, ray) pair
    """
    N = len(particles)
    M = world_angles.shape[1]
    map_h, map_w = occ_map.shape
    origin_px = map_w // 2

    thetas = particles[:, 2, np.newaxis]                              # (N, 1)
    xs = particles[:, 0, np.newaxis] + lidar_offset_m * np.cos(thetas)  # (N, 1)
    ys = particles[:, 1, np.newaxis] + lidar_offset_m * np.sin(thetas)  # (N, 1)
    cos_a = np.cos(world_angles)          # (N, M) — computed once
    sin_a = np.sin(world_angles)          # (N, M)

    z_exp = np.full((N, M), range_max, dtype=np.float64)
    found = np.zeros((N, M), dtype=bool)

    t = step_m
    while t <= range_max + 1e-9:
        sx  = xs + t * cos_a              # (N, M)
        sy  = ys + t * sin_a
        col = np.round(origin_px + sx / MAP_RESOLUTION).astype(np.int32)
        row = np.round(origin_px - sy / MAP_RESOLUTION).astype(np.int32)
        in_b = (row >= 0) & (row < map_h) & (col >= 0) & (col < map_w)
        rc   = np.clip(row, 0, map_h - 1)
        cc   = np.clip(col, 0, map_w - 1)
        hit  = (occ_map[rc, cc] == 0) & in_b & ~found   # first new hits
        z_exp[hit] = t
        found |= hit
        t += step_m

    return z_exp   # (N, M)


# ── Phase 3: Particle scoring ──────────────────────────────────────────────────

def score_particles(particles, ranges, angle_min, angle_increment,
                    likelihood, occ_map,
                    range_min=0.12, range_max=3.5, ray_step=5,
                    sigma_range=0.1):
    """
    Activity Step E: score every particle with a hybrid beam model.

    For each subsampled ray two evidence sources are combined:

    Valid rays (r < range_max * 0.99):
      A) Endpoint lookup — EDT-based likelihood field value at the projected
         hit point.  High when the endpoint is close to a wall in the map.
      B) Range comparison — Gaussian on (r_measured − r_expected), where
         r_expected is obtained by ray marching in the known map.
      Combined probability: geometric mean of A and B.

    Max-range rays (r ≥ range_max * 0.99):
      The sensor hit nothing.  If the known map predicts a wall within
      75 % of range_max in that direction, the particle is inconsistent
      → log-probability of log(0.01) = −4.6 per inconsistent ray.

    Parameters
    ----------
    particles       : (N, 3) float — [x, y, theta]
    ranges          : (M,)   float — LiDAR ranges from /scan
    angle_min       : float        — first ray angle (rad)
    angle_increment : float        — angular step between rays (rad)
    likelihood      : (H, W) uint8 — EDT-based likelihood field
    occ_map         : (H, W) uint8 — binary occupancy map (0=obstacle, 255=free)
    range_min/max   : float        — valid range bounds from LaserScan
    ray_step        : int          — subsample: use every Nth ray
    sigma_range     : float        — std-dev for the range Gaussian (metres)

    Returns
    -------
    scores : (N,) float64 — log-likelihood per particle; higher is better
    """
    indices = np.arange(0, len(ranges), ray_step)
    r_sub   = np.asarray(ranges)[indices]          # (M,)

    N = len(particles)
    M = len(indices)

    # World-frame ray angles for every particle × every subsampled ray
    ray_angles_sensor = angle_min + indices * angle_increment    # (M,)
    thetas       = particles[:, 2, np.newaxis]                    # (N, 1)
    world_angles = thetas + ray_angles_sensor[np.newaxis, :]     # (N, M)

    # LIDAR origin in world frame (0.05 m forward of base_link)
    lidar_xs = particles[:, 0, np.newaxis] + LIDAR_OFFSET_M * np.cos(thetas)  # (N, 1)
    lidar_ys = particles[:, 1, np.newaxis] + LIDAR_OFFSET_M * np.sin(thetas)  # (N, 1)

    # ── Expected ranges via ray marching from LIDAR position ──────────────────
    z_exp = _ray_march(particles, world_angles, occ_map, range_max,
                       lidar_offset_m=LIDAR_OFFSET_M)              # (N, M)

    map_h, map_w = likelihood.shape
    origin_px    = map_w // 2

    log_score = np.zeros((N, M), dtype=np.float64)

    # ── A + B: score rays that returned a valid hit ────────────────────────────
    is_valid = (
        np.isfinite(r_sub) &
        (r_sub >= range_min) &
        (r_sub < range_max * 0.99)
    )

    if is_valid.any():
        # Replace inf/nan ranges with 0 for endpoint maths so inf*sin(0) ≠ nan.
        # Non-valid rays are masked out by is_valid before writing to log_score.
        r_finite = np.where(is_valid, r_sub, 0.0)[np.newaxis, :]   # (1, M)

        # A: projected endpoint in world frame (from LIDAR position) → field lookup
        ex = lidar_xs + r_finite * np.cos(world_angles)   # (N, M), no NaN
        ey = lidar_ys + r_finite * np.sin(world_angles)

        cols = np.round(origin_px + ex / MAP_RESOLUTION).astype(np.int32)
        rows = np.round(origin_px - ey / MAP_RESOLUTION).astype(np.int32)
        in_bounds = (rows >= 0) & (rows < map_h) & (cols >= 0) & (cols < map_w)
        rows_c = np.clip(rows, 0, map_h - 1)
        cols_c = np.clip(cols, 0, map_w - 1)

        field      = likelihood[rows_c, cols_c].astype(np.float64) / 255.0
        p_endpoint = 0.9 * field + 0.05      # z_hit=0.9, z_rand=0.05 floor
        p_endpoint[~in_bounds] = 0.05        # out-of-bounds → uniform noise

        # B: range comparison — Gaussian on (measured − expected)
        diff    = r_finite - z_exp                               # (N, M)
        p_range = np.exp(-0.5 * (diff / sigma_range) ** 2)      # (N, M)

        # Combined: product gives sharper discrimination between good/bad particles
        p_comb = p_endpoint * p_range
        p_comb = np.maximum(p_comb, 0.01)

        # Column indexing avoids the (1,M) vs (N,M) boolean shape mismatch
        log_score[:, is_valid] = np.log(p_comb[:, is_valid])

    # ── C: penalise max-range rays inconsistent with the known map ─────────────
    # Sensor detected nothing, but the map predicts a wall within 75 % of
    # range_max → this particle pose is physically impossible.
    is_maxrange = ~np.isfinite(r_sub) | (r_sub >= range_max * 0.99)
    if is_maxrange.any():
        wall_nearby = z_exp < (range_max * 0.75)              # (N, M)
        # Broadcast is_maxrange (M,) across N rows, then AND with wall_nearby (N,M)
        penalise = wall_nearby & is_maxrange[np.newaxis, :]   # (N, M)
        log_score[penalise] = math.log(0.01)                  # −4.6 per bad ray

    return log_score.sum(axis=1)   # (N,)


# ── Phase 4: Particle filtering ────────────────────────────────────────────────

def filter_particles(particles, scores, keep_fraction=0.5):
    """
    Activity Step F: keep only the top-scoring particles.

    The bottom (1 - keep_fraction) of particles are discarded entirely.
    The survivors will be used to seed the next generation in propagate_particles.

    Parameters
    ----------
    particles     : (N, 3) float — [x, y, theta] per particle
    scores        : (N,)   float — score from score_particles()
    keep_fraction : float in (0, 1] — fraction of particles to keep

    Returns
    -------
    survivors      : (K, 3) float — top-K particles, sorted best-first
    surv_scores    : (K,)   float — their corresponding scores
    """
    k = max(1, int(len(particles) * keep_fraction))
    # argsort ascending → last k entries are the highest scores
    sorted_idx  = np.argsort(scores)
    top_idx     = sorted_idx[-k:][::-1]    # best-first
    return particles[top_idx], scores[top_idx]


# ── Pose estimation ────────────────────────────────────────────────────────────

def estimate_pose(particles, scores):
    """
    Compute a score-weighted pose estimate from a particle set.

    Position is the weighted centroid.  Orientation uses the circular
    mean of angles weighted by score, which avoids wrap-around artefacts.

    Parameters
    ----------
    particles : (N, 3) float — [x, y, theta]
    scores    : (N,)   float — non-negative weights

    Returns
    -------
    (x, y, theta) : weighted mean pose
    """
    w = np.exp(scores - scores.max())   # log-likelihoods → proper probabilities
    total = w.sum()
    if total == 0.0 or not np.isfinite(total):
        # Degenerate case: uniform weights
        w = np.ones(len(particles))
        total = float(len(particles))

    w /= total   # normalise

    x = float(np.dot(w, particles[:, 0]))
    y = float(np.dot(w, particles[:, 1]))

    # Circular mean: average sin and cos separately to handle ±π wrap
    sin_mean = float(np.dot(w, np.sin(particles[:, 2])))
    cos_mean = float(np.dot(w, np.cos(particles[:, 2])))
    theta = float(math.atan2(sin_mean, cos_mean))

    return x, y, theta


# ── Phase 5 + 6: Propagate particles (G + H) ──────────────────────────────────

def propagate_particles(survivors, surv_scores, delta_s, delta_theta,
                        sigma_xy=0.02, sigma_theta=0.05, n_out=None):
    """
    Activity Steps G + H: resample from survivors, apply dead-reckoning motion,
    and add Gaussian noise.

    Algorithm
    ---------
    1. Resample  : draw n_out particles from survivors with replacement,
                   probability ∝ score (importance resampling).
    2. Propagate : advance each particle by the odometry-derived (delta_s,
                   delta_theta) step, using its current heading.
    3. Noise     : add independent Gaussian noise to x, y, and theta so the
                   cloud spreads to cover pose uncertainty.

    The motion model (unicycle):
        theta_new = theta + delta_theta
        x_new     = x + delta_s * cos(theta + delta_theta / 2)
        y_new     = y + delta_s * sin(theta + delta_theta / 2)

    Parameters
    ----------
    survivors    : (K, 3) float  — filtered particles from filter_particles()
    surv_scores  : (K,)   float  — their scores (used as resampling weights)
    delta_s      : float         — forward displacement (metres) since last step
    delta_theta  : float         — change in heading (radians) since last step
    sigma_xy     : float         — std-dev of position noise in metres
    sigma_theta  : float         — std-dev of heading noise in radians
    n_out        : int or None   — output particle count; defaults to len(survivors)

    Returns
    -------
    new_particles : (n_out, 3) float — propagated + noisy particle set
    """
    k = len(survivors)
    if n_out is None:
        n_out = k

    # ── Step 1: Rueda de Resampling (Stochastic Universal Sampling) ───────────
    # Scores are log-likelihoods → convert to probabilities with exp().
    # Subtract the max before exp() to avoid overflow and keep numerical
    # stability: exp(s - max) ∈ (0, 1] for all s ≤ max.
    w = surv_scores.astype(np.float64)
    w = np.exp(w - w.max())    # proper importance weights from log-likelihoods
    total = w.sum()
    if total == 0.0 or not np.isfinite(total):
        w = np.ones(k, dtype=np.float64) / k
    else:
        w /= total            # normalised weights, sum = 1

    # SUS: n_out equally-spaced pointers on the cumulative weight wheel,
    # starting at a single random offset — minimum variance, zero collapse
    cumsum = np.cumsum(w)
    cumsum[-1] = 1.0          # guard against floating-point drift
    step = 1.0 / n_out
    start = np.random.uniform(0.0, step)
    pointers = start + step * np.arange(n_out)   # equally spaced
    idx = np.searchsorted(cumsum, pointers)
    idx = np.clip(idx, 0, k - 1)

    resampled = survivors[idx].copy()      # (n_out, 3)

    # ── Step 2: Apply dead-reckoning motion ────────────────────────────────────
    thetas = resampled[:, 2]
    mid_theta = thetas + delta_theta / 2.0     # heading at midpoint of arc

    resampled[:, 0] += delta_s * np.cos(mid_theta)
    resampled[:, 1] += delta_s * np.sin(mid_theta)
    resampled[:, 2]  = thetas + delta_theta

    # ── Step 3: Add Gaussian noise ─────────────────────────────────────────────
    resampled[:, 0] += np.random.normal(0.0, sigma_xy,    n_out)
    resampled[:, 1] += np.random.normal(0.0, sigma_xy,    n_out)
    resampled[:, 2] += np.random.normal(0.0, sigma_theta, n_out)

    # Wrap theta to [-π, π]
    resampled[:, 2] = (resampled[:, 2] + np.pi) % (2 * np.pi) - np.pi

    return resampled


# ── Load saved maps ────────────────────────────────────────────────────────────

def load_map_from_pgm(pgm_path):
    """
    Load a saved .pgm occupancy map for use with MCL.

    The .pgm format is the standard ROS nav2 map storage format.
    ROS convention: 0=occupied, 254=free, 205=unknown.
    MCL convention: 0=obstacle, 255=free.

    Parameters
    ----------
    pgm_path : str
        Path to the .pgm file

    Returns
    -------
    ndarray (H, W) uint8
        Binary occupancy map: 0=obstacle, 255=free
    """
    img = Image.open(pgm_path).convert('L')
    arr = np.array(img, dtype=np.uint8)

    # Map ROS convention to MCL convention
    # Unknown (205) → obstacle (conservative)
    arr[arr == 205] = 0
    # Free (254) and above → 255
    arr[arr > 127] = 255
    # Occupied and below → 0
    arr[arr <= 127] = 0

    return arr
