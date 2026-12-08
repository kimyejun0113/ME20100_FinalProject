"""The vectorized constraint evaluation must give the same numbers as the
object-by-object reference implementation."""

import numpy as np
import pytest

from linkjump import Body, Model
from linkjump.compiled import CompiledConstraints
from linkjump.jump import simulate_jump
from linkjump.legs import build_leg
from tests.designs import FOURBAR, SINGLE_LINK, SIXBAR, SPRING

EXAMPLES = [("single_link", SINGLE_LINK), ("fourbar", FOURBAR), ("sixbar", SIXBAR)]


@pytest.mark.parametrize("topology, values", EXAMPLES)
def test_fast_and_reference_constraint_equations_agree(topology, values):
    model = build_leg(topology, values).model
    rng = np.random.default_rng(3)
    for _ in range(5):
        q = rng.normal(size=model.n_coords)   # arbitrary state, not only assembled ones
        v = rng.normal(size=model.n_coords)
        model.use_compiled = True
        fast = model.residual(q), model.jacobian(q), model.gamma(q, v)
        assert model._fast() is not None
        model.use_compiled = False
        reference = model.residual(q), model.jacobian(q), model.gamma(q, v)
        assert model._fast() is None
        for fast_part, reference_part in zip(fast, reference):
            assert np.allclose(fast_part, reference_part, rtol=0, atol=1e-13)


def test_jump_result_is_the_same_on_both_paths():
    heights = []
    for use_compiled in (True, False):
        leg = build_leg("fourbar", {**FOURBAR, **SPRING})
        leg.model.use_compiled = use_compiled
        heights.append(simulate_jump(leg).height)
    assert heights[0] == pytest.approx(heights[1], rel=1e-10)


def test_unsupported_constraint_type_falls_back_to_reference_path():
    class WeldToOrigin:
        n_eq = 1

        def residual(self, q):
            return np.array([q[0]])

        def jacobian(self, q):
            jac = np.zeros((1, q.size))
            jac[0, 0] = 1.0
            return jac

        def gamma(self, q, v):
            return np.zeros(1)

    model = Model()
    model.add_body(Body("body", 1.0, 1.0))
    model.add_constraint(WeldToOrigin())
    assert not CompiledConstraints.supports(model.constraints)
    assert model._fast() is None
    assert np.allclose(model.residual(np.array([0.3, 0.0, 0.0])), [0.3])


def test_fast_path_is_rebuilt_when_the_model_changes():
    leg = build_leg("single_link", SINGLE_LINK)
    model = leg.model
    assert model.residual(leg.q0).size == 5
    model.constraints = model.constraints[:-1]   # drop the ground contact
    assert model.residual(leg.q0).size == 4
