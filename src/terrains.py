import os
import numpy as np
import matplotlib.image as mpimg
from scipy.ndimage import gaussian_filter, zoom
from src.config import ARENA_SIZE_M, GRID_SIZE


def get_grid() -> tuple[np.ndarray, np.ndarray]:
    half = ARENA_SIZE_M / 2.0
    coords = np.linspace(-half, half, GRID_SIZE)
    return np.meshgrid(coords, coords)


def _flatten_endpoints(Z: np.ndarray, X: np.ndarray, Y: np.ndarray) -> np.ndarray:
    """Smoothly tapers start (-4.0, -4.0) and goal (3.5, 3.5) pads toward Z=0."""
    pad_start = 1.0 - np.exp(-((X + 4.0) ** 2 + (Y + 4.0) ** 2) / 2.8)
    pad_goal = 1.0 - np.exp(-((X - 3.5) ** 2 + (Y - 3.5) ** 2) / 2.8)
    return Z * pad_start * pad_goal


def terrain_default(X: np.ndarray, Y: np.ndarray) -> np.ndarray:
    steep_hill = 1.35 * np.exp(-((X - 0.0) ** 2 + (Y - 0.0) ** 2) / 2.2)
    side_mound = 0.70 * np.exp(-((X + 2.0) ** 2 + (Y - 2.2) ** 2) / 2.5)
    return steep_hill + side_mound


def terrain_twin_peaks(X: np.ndarray, Y: np.ndarray) -> np.ndarray:
    peak_a = 1.8 * np.exp(-((X + 1.4) ** 2 + (Y + 1.2) ** 2) / 1.7)
    peak_b = 1.8 * np.exp(-((X - 1.4) ** 2 + (Y - 1.2) ** 2) / 1.7)
    return peak_a + peak_b


def terrain_ridge_saddle(X: np.ndarray, Y: np.ndarray) -> np.ndarray:
    ridge = 1.5 * np.exp(-((X + Y) ** 2) / 5.0)
    saddle_cut = 1.35 * np.exp(-((X - 1.6) ** 2 + (Y + 1.6) ** 2) / 3.5)
    return np.maximum(0.0, ridge - saddle_cut)


def terrain_craters(X: np.ndarray, Y: np.ndarray, n_craters: int = 8) -> np.ndarray:
    rng = np.random.default_rng(42)
    Z = np.ones_like(X) * 0.65
    for _ in range(n_craters):
        cx, cy = rng.uniform(-3.5, 3.5, 2)
        r = rng.uniform(0.7, 1.6)
        depth = rng.uniform(0.35, 0.65)
        Z -= depth * np.exp(-((X - cx) ** 2 + (Y - cy) ** 2) / r)
    return _flatten_endpoints(np.clip(Z, 0.0, None), X, Y)


def terrain_ridges(X: np.ndarray, Y: np.ndarray) -> np.ndarray:
    Z = 0.32 * (np.sin(1.2 * X) * np.cos(1.0 * Y) + 1.0)
    return _flatten_endpoints(Z, X, Y)


def terrain_valley(X: np.ndarray, Y: np.ndarray) -> np.ndarray:
    dist_from_centerline = np.abs(X - Y) / np.sqrt(2.0)
    Z = np.clip(0.45 * dist_from_centerline, 0.0, 1.6)
    return _flatten_endpoints(Z, X, Y)


def terrain_plateaus(X: np.ndarray, Y: np.ndarray) -> np.ndarray:
    rng = np.random.default_rng(7)
    raw = gaussian_filter(rng.normal(0.5, 1.0, X.shape), sigma=10.0)
    norm = (raw - raw.min()) / (raw.max() - raw.min() + 1e-8)
    quantized = np.round(norm * 3.0) / 3.0 * 0.75
    Z = gaussian_filter(quantized, sigma=2.2)
    return _flatten_endpoints(Z, X, Y)


TERRAIN_REGISTRY = {
    "default": ("Default Central Hill & Mound", terrain_default),
    "twin_peaks": ("Twin Peaks & Valley", terrain_twin_peaks),
    "ridge_saddle": ("Steep Ridge & Saddle Pass", terrain_ridge_saddle),
    "craters": ("Lunar Crater Field", terrain_craters),
    "ridges": ("Sinusoidal Ridges", terrain_ridges),
    "valley": ("V-Shaped Valley Corridor", terrain_valley),
    "plateaus": ("Stepped Plateaus", terrain_plateaus),
}


def get_terrain(name: str) -> tuple[str, np.ndarray]:
    if name not in TERRAIN_REGISTRY:
        raise ValueError(f"Unknown terrain '{name}'. Choose from: {list(TERRAIN_REGISTRY.keys())}")
    label, fn = TERRAIN_REGISTRY[name]
    X, Y = get_grid()
    return label, fn(X, Y).astype(np.float32)


def load_heightmap(filepath: str, max_height: float = 1.5) -> tuple[str, np.ndarray]:
    """Loads a grayscale PNG/JPG or CSV elevation grid and resamples it to 100x100."""
    ext = os.path.splitext(filepath)[1].lower()
    if ext == ".csv":
        data = np.loadtxt(filepath, delimiter=",")
    else:
        img = mpimg.imread(filepath)
        data = img[..., :3].mean(axis=-1) if img.ndim == 3 else img.astype(np.float32)

    zoom_factors = (GRID_SIZE / data.shape[0], GRID_SIZE / data.shape[1])
    resampled = zoom(data, zoom_factors, order=1)

    d_min, d_max = float(resampled.min()), float(resampled.max())
    if d_max > d_min:
        normalized = (resampled - d_min) / (d_max - d_min) * max_height
    else:
        normalized = np.zeros((GRID_SIZE, GRID_SIZE), dtype=np.float32)

    X, Y = get_grid()
    Z = _flatten_endpoints(normalized, X, Y).astype(np.float32)
    return f"Heightmap: {os.path.basename(filepath)}", Z