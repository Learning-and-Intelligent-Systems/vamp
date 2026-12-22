#include <catch2/catch_test_macros.hpp>

#include <vamp/collision/validity.hh>
#include <vamp/random/halton.hh>
#include <vamp/robots/sphere.hh>

using vamp::robots::Sphere;

TEST_CASE("Halton sequence stays within the robot's configuration bounds", "[random][halton]")
{
    vamp::rng::Halton<Sphere> halton;

    for (auto i = 0U; i < 100U; ++i)
    {
        const auto config = halton.next();
        for (auto d = 0U; d < Sphere::dimension; ++d)
        {
            // The lab's Sphere coordinates are x, y and heading. Each
            // interval starts at s_a and has width s_m.
            REQUIRE(config.element(d) >= Sphere::s_a[d]);
            REQUIRE(config.element(d) <= Sphere::s_a[d] + Sphere::s_m[d]);
        }
    }
}

TEST_CASE("Halton sequence is deterministic across independent instances", "[random][halton]")
{
    vamp::rng::Halton<Sphere> a;
    vamp::rng::Halton<Sphere> b;

    for (auto i = 0U; i < 20U; ++i)
    {
        const auto ca = a.next();
        const auto cb = b.next();
        for (auto d = 0U; d < Sphere::dimension; ++d)
        {
            REQUIRE(ca.element(d) == cb.element(d));
        }
    }
}

TEST_CASE("Halton reset() restarts the sequence from the beginning", "[random][halton]")
{
    vamp::rng::Halton<Sphere> halton;

    const auto first = halton.next();
    halton.next();
    halton.next();

    halton.reset();
    const auto after_reset = halton.next();

    for (auto d = 0U; d < Sphere::dimension; ++d)
    {
        REQUIRE(first.element(d) == after_reset.element(d));
    }
}
