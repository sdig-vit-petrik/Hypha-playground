import numpy as np
import pytest

from slung_load.params import DEFAULT, load_params


def test_vehicle_values():
    p = load_params()
    assert p.load_hooks.shape == (4, 3)
    np.testing.assert_allclose(p.load_hooks[1], [0.20, -0.20, 0.05])
    assert (p.thrust_min, p.thrust_max) == (12.0, 100.0)
    assert (p.tension_min_plan, p.tension_min_mpc) == (4.0, 3.0)


def test_unknown_or_missing_key_is_refused(tmp_path):
    text = DEFAULT.read_text()
    assert text.count("\nlength = ") == 1
    path = tmp_path / "vehicle.toml"
    path.write_text(text.replace("\nlength = ", "\nlenght = "))
    with pytest.raises(ValueError, match="cable.lenght"):
        load_params(path)
