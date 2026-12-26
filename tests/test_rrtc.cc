#include <catch2/catch_test_macros.hpp>

#include <vamp/planning/rrtc.hh>
#include <vamp/random/halton.hh>
#include <vamp/robots/sphere.hh>

TEST_CASE("RRT-Connect finds a detour around a blocking sphere", "[planning][rrtc]")
{
    using Robot = vamp::robots::Sphere;
    constexpr auto width = vamp::FloatVectorWidth;
    using Planner = vamp::planning::RRTC<Robot, width, Robot::resolution>;

    const Robot::Configuration start(Robot::ConfigurationArray{-1.5F, 0.F, 0.F});
    const Robot::Configuration goal(Robot::ConfigurationArray{1.5F, 0.F, 0.F});
    vamp::collision::Environment<float> world;
    world.spheres.emplace_back(0.F, 0.F, 0.F, 0.5F);
    const vamp::collision::Environment<vamp::FloatVector<width>> env(world);

    // A direct connection would skip the nearest-neighbor queries that grow the trees.
    REQUIRE_FALSE(vamp::planning::validate_motion<Robot, width, Robot::resolution>(start, goal, env));

    vamp::planning::RRTCSettings settings;
    settings.max_iterations = 1000;
    auto result = Planner::solve(start, goal, env, settings, std::make_shared<vamp::rng::Halton<Robot>>());

    REQUIRE(result.path.size() > 2);
    CHECK(result.path.front().distance(start) < 1e-5F);
    CHECK(result.path.back().distance(goal) < 1e-5F);
    CHECK(result.path.validate<width>(env));
}
