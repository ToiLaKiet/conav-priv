import numpy as np
from feature_extractor import FeatureExtractor

DEFAULT_W_L = -1
DEFAULT_W_U = 2
DEFAULT_DELTA = 5.0


class BayesianRouteFilter:
    """Discrete Bayesian filter over ordered map nodes, adapted from PlaceNav.

    Motion and measurement models follow equations (1) and (2) in
    "PlaceNav: Topological Navigation through Place Recognition."
    https://arxiv.org/abs/2309.17260
    """

    def __init__(self, node_count, w_l=DEFAULT_W_L, w_u=DEFAULT_W_U, delta=DEFAULT_DELTA):
        """Initialize a uniform belief over the nodes of one route.

        w_l and w_u are inclusive offsets for the motion model. delta sets
        the desired likelihood ratio between the near and far distance quantiles.
        """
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
        """Restore a uniform belief and keep the session's calibrated lambda1."""
        self.probabilities = self.uniform.copy()
        self.has_observation = False

    def predict(self):
        """Project the previous posterior through the PlaceNav motion model.

        Each source node divides its probability equally among the nodes in
        its transition window. Clip the window at route boundaries before
        dividing. Return the predicted prior in node order.
        
        Input : The current posterior probabilities over the nodes of the route.
        Output : The predicted weighted prior probabilities over the nodes of the route ( calculated by getting summed from the probabilities of the nodes in the transition window / motion model).
        """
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
        """Fuse one observation likelihood per node with the predicted prior.

        The first observation uses the uniform prior. Later observations
        follow a prediction step. Return the normalized posterior in node
        order, or None if no reachable node has a positive likelihood.
        """
        likelihoods = self.measurement_vector(likelihoods, "likelihood")
        prior = self.predict() if self.has_observation else self.probabilities
        return self.update_belief(prior, likelihoods)

    def update_distances(self, distances):
        """Apply the PlaceNav prediction and measurement steps to distances.

        distances contains one L2 embedding distance per reference node.
        The first informative observation calibrates lambda1 and initializes
        the posterior. Subsequent updates predict the prior and weight it
        by exp(-lambda1 * distance) for each reachable node.

        Return the posterior in node order, or None while the distances
        are too uniform to calibrate lambda1.
        """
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
        """Convert and validate a vector with one finite value per node."""
        values = np.asarray(values, dtype=float)
        if (
            values.shape != self.probabilities.shape
            or not np.all(np.isfinite(values))
            or np.any(values < 0.0)
        ):
            raise ValueError(f"Expected one finite, nonnegative {name} per map node.")
        return values

    def update_belief(self, prior, likelihoods):
        """Apply the measurement update and store the normalized posterior."""
        reachable_likelihoods = np.where(prior > 0.0, likelihoods, 0.0)
        peak = reachable_likelihoods.max()
        if peak == 0.0:
            self.reset()
            return None

        posterior = prior * (reachable_likelihoods / peak)
        self.probabilities = posterior / posterior.sum()
        self.has_observation = True
        return self.probabilities
