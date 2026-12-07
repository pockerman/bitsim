"""bitsim.random: the C++ standard generators draw what they draw in C++."""

from bitsim.random import MT19937, NormalDistribution, UniformRealDistribution


def test_mt19937_gives_the_numbers_of_the_standard():
    # the C++ standard requires the 10000th number of a default-seeded std::mt19937 to be this
    rng = MT19937()
    rng.discard(9999)
    assert rng() == 4123659995


def test_a_normal_distribution_keeps_the_second_number_of_a_pair():
    kept = NormalDistribution(0.0, 1.0)
    rng = MT19937(7)
    first_two = [kept(rng), kept(rng)]
    # a distribution made afresh for each number draws a new pair every time
    rng = MT19937(7)
    afresh = [NormalDistribution(0.0, 1.0)(rng), NormalDistribution(0.0, 1.0)(rng)]
    assert first_two[0] == afresh[0] and first_two[1] != afresh[1]


def test_uniform_numbers_stay_in_their_range():
    rng = MT19937(1)
    u = UniformRealDistribution(2.0, 3.0)
    assert all(2.0 <= u(rng) < 3.0 for _ in range(1000))
