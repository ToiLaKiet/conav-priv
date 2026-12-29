import numpy as np


DEFAULT_W_L = -1
DEFAULT_W_U = 2
DEFAULT_DELTA = 5.0


class BayesianRouteFilter:
    """Filter over ordered map nodes with PlaceNav distance calibration."""

    def __init__(self, node_count, w_l=DEFAULT_W_L, w_u=DEFAULT_W_U, delta=DEFAULT_DELTA):
        if node_count < 1:
            raise ValueError("A route filter needs at least one map node.")
        if not w_l <= 0 <= w_u:
            raise ValueError("Motion window must satisfy w_l <= 0 <= w_u.")
        if not np.isfinite(delta) or delta <= 1.0:
            raise ValueError("Measurement delta must be finite and greater than 1.")
        self.w_l = max(w_l, 1 - node_count)
        self.w_u = min(w_u, node_count - 1)
        indices = np.arange(node_count)
        first = np.maximum(0, indices + self.w_l)
        last = np.minimum(node_count - 1, indices + self.w_u)
        self.transition_counts = last - first + 1
        self.uniform = np.full(node_count, 1.0 / node_count)
        self.delta = delta
        self.lambda1 = None
        self.reset()

    def reset(self):
        """Reset belief while keeping the session's measurement calibration."""
        self.probabilities = self.uniform.copy()
        self.has_observation = False

    def predict(self):
        # Each source node shares its mass equally across reachable nodes.
        # Clip each window to the route before dividing, so no mass is lost.
        mass_per_destination = self.probabilities / self.transition_counts
        prior = np.zeros_like(self.probabilities)
        node_count = len(prior)
        for offset in range(self.w_l, self.w_u + 1):
            first_source = max(0, -offset)
            past_last_source = min(node_count, node_count - offset)
            prior[first_source + offset:past_last_source + offset] += (
                mass_per_destination[first_source:past_last_source]
            )
        return prior

    def update(self, likelihoods):
        likelihoods = self.measurement_vector(likelihoods, "likelihood")
        prior = self.predict() if self.has_observation else self.probabilities
        return self.update_belief(prior, likelihoods)

    def update_distances(self, distances):
        distances = self.measurement_vector(distances, "embedding distance")
        if self.lambda1 is None:
            # Following Xu et al., calibrate lambda1 once per navigation session
            # from the distance quantiles of the first informative observation.
            near, far = np.quantile(distances, [0.025, 0.975])
            spread = far - near
            # A flat first observation cannot establish a measurement scale.
            if spread <= np.finfo(float).eps * max(1.0, far):
                return None
            self.lambda1 = float(np.log(self.delta) / spread)

        prior = self.predict() if self.has_observation else self.probabilities
        reachable = prior > 0.0
        distances = distances[reachable]
        likelihoods = np.zeros_like(prior)
        # Subtract a common distance before exp so the best reachable node
        # retains a nonzero likelihood even when the best global match is outside the window.
        with np.errstate(over="ignore", under="ignore"):
            likelihoods[reachable] = np.exp(-self.lambda1 * (distances - distances.min()))
        return self.update_belief(prior, likelihoods)

    def measurement_vector(self, values, name):
        values = np.asarray(values, dtype=float)
        if (
            values.shape != self.probabilities.shape
            or not np.all(np.isfinite(values))
            or np.any(values < 0.0)
        ):
            raise ValueError(f"Expected one finite, nonnegative {name} per map node.")
        return values

    def update_belief(self, prior, likelihoods):
        reachable_likelihoods = np.where(prior > 0.0, likelihoods, 0.0)
        peak = reachable_likelihoods.max()
        if peak == 0.0:
            self.reset()
            return None

        posterior = prior * (reachable_likelihoods / peak)
        self.probabilities = posterior / posterior.sum()
        self.has_observation = True
        return self.probabilities
