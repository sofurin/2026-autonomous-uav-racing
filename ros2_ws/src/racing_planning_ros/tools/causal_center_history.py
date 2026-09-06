"""Bounded causal projection constraints for a static, already-associated center.

An intersection of projected intervals encloses the intersection of the source
balls. It does not prove those balls have a common point or calibrate their
bounds. No independence assumption or averaging-based confidence is used.
"""
import numpy as np


class CenterHistory:
    def __init__(self):
        self.samples = []
        self.last_stamp = -1
        self.last_frame = -1

    def consume_status(self, status):
        # Missing has no new usable geometry, but does not invalidate the
        # existing static-center constraints. Like awaiting joined inputs/VIO,
        # it cannot emit a candidate or refresh source age. observe() requires
        # a new current observation and rechecks identity, age and consistency.
        if status == 1: return True
        if status in (2, 6, 7): return False
        self.samples = []
        if status not in (0, 3, 4, 5, 8, 9): raise ValueError('unknown source status')
        return False

    def observe(self, key, stamp_ns, frame, center, radius, axes):
        center = np.asarray(center, dtype=float); axes = np.asarray(axes, dtype=float)
        if (not isinstance(key, tuple) or len(key) != 3 or type(stamp_ns) is not int or type(frame) is not int or
                stamp_ns <= self.last_stamp or frame <= self.last_frame or stamp_ns < 0 or frame < 0 or
                center.shape != (3,) or not np.all(np.isfinite(center)) or not np.isfinite(radius) or radius <= 0 or
                axes.shape != (3, 3) or not np.all(np.isfinite(axes)) or
                not np.allclose(axes.T @ axes, np.eye(3), atol=1e-9, rtol=0) or abs(np.linalg.det(axes)-1) > 1e-9):
            self.samples = []
            raise ValueError('ordered source identity and finite center bound/rotation required')
        self.last_stamp = stamp_ns; self.last_frame = frame
        self.samples = [s for s in self.samples if s['key'] == key and stamp_ns-s['stamp_ns'] <= 300000000]
        if self.samples and any(np.linalg.norm(s['center']-center) > .3 or s['normal'] @ axes[:, 2] < np.cos(.2) for s in self.samples):
            self.samples = []
        current = dict(key=key, stamp_ns=stamp_ns, frame=frame, center=center.copy(), radius=float(radius), normal=axes[:, 2].copy())
        self.samples.append(current); self.samples = self.samples[-10:]
        scale = max(1., *(np.linalg.norm(s['center']) for s in self.samples))
        if not np.isfinite(scale):
            self.samples = []; raise ValueError('center scale overflow')
        guard = 1e-9*scale
        for i, s in enumerate(self.samples):
            if any(np.linalg.norm(s['center']-t['center']) > s['radius']+t['radius']+guard for t in self.samples[:i]):
                self.samples = []; return None
        projected = np.array([s['center']-center for s in self.samples]) @ axes
        errors = np.array([s['radius'] for s in self.samples])[:, None]
        lower = np.max(projected-errors, axis=0)-guard
        upper = np.min(projected+errors, axis=0)+guard
        if np.any(lower > upper):
            self.samples = []; return None
        return dict(lower=lower, upper=upper, samples=len(self.samples),
                    source_frames=[s['frame'] for s in self.samples], oldest_age_s=(stamp_ns-self.samples[0]['stamp_ns'])*1e-9)
