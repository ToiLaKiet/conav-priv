import numpy as np


class BayesianRouteFilter:
    """Filter over ordered map nodes given one observation likelihood per node."""

    def __init__(self, node_count):
        if node_count < 1:
            raise ValueError("A route filter needs at least one map node.")
        self.uniform = np.full(node_count, 1.0 / node_count)
        self.reset()

    def reset(self):
        self.probabilities = self.uniform.copy()

    def update(self, likelihoods):
        likelihoods = np.asarray(likelihoods, dtype=float)
        if (
            likelihoods.shape != self.probabilities.shape
            or not np.all(np.isfinite(likelihoods))
            or np.any(likelihoods < 0.0)
        ):
            raise ValueError("Expected one finite, nonnegative likelihood per map node.")
        peak = likelihoods.max()
        if peak == 0.0:
            self.reset()
            return None

        # Predict a stay or an adjacent move, retaining outgoing mass at the
        # endpoints. A uniform component allows recovery anywhere on the route.
        prior = 0.6 * self.probabilities
        prior[1:] += 0.2 * self.probabilities[:-1]
        prior[:-1] += 0.2 * self.probabilities[1:]
        prior[0] += 0.2 * self.probabilities[0]
        prior[-1] += 0.2 * self.probabilities[-1]
        prior = 0.8 * prior + 0.2 * self.uniform
        posterior = prior * (likelihoods / peak)
        self.probabilities = posterior / posterior.sum()
        return self.probabilities
