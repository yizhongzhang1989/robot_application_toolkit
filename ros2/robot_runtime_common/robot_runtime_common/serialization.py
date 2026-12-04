"""JSON scalar adaptation at transport boundaries, without changing SDK semantics."""


def json_scalar(value):
    if type(value).__module__.startswith("numpy"):
        import numpy as np

        if isinstance(value, np.generic):
            return value.item()
    raise TypeError("Unsupported value in JSON transport")
