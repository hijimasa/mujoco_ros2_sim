// The simulation resources: the configuration file, the filters, and what is found on disk.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>

#include "mujoco_ros2_sim_core/resources.hpp"

using namespace mujoco_sim::resources;
namespace fs = std::filesystem;

namespace
{

void write(const fs::path &path, const std::string &text)
{
  fs::create_directories(path.parent_path());
  std::ofstream(path) << text;
}

fs::path scratch(const std::string &name)
{
  const fs::path dir = fs::temp_directory_path() / ("mujoco_sim_test_resources_" + name);
  fs::remove_all(dir);
  fs::create_directories(dir);
  return dir;
}

Bounds box(const Vec3 &a, const Vec3 &b) { return {Bounds::kBox, {a, b}}; }

}  // namespace

TEST(Resources, ConfigIsRead)
{
  const Config config = parseConfig(R"({
    "spawnable_paths": ["/a", "/b"],
    "world_paths": ["/w"],
    "named_poses": [
      {"name": "spawn", "description": "start", "tags": ["start", "indoor"], "position": [1, 2, 0.5],
       "orientation": [0, 0, 0.7071068, 0.7071068], "bounds": {"type": "box", "min": [-1, -2, 0], "max": [1, 2, 3]}},
      {"name": "goal", "position": [5, 0, 0], "rpy": [0, 0, 1.5707963], "bounds": {"type": "sphere", "center": [5, 0, 0], "radius": 0.5}},
      {"name": "plain"},
      {"name": "goal"},
      {"description": "nameless"},
      {"name": "odd", "bounds": {"type": "cylinder"}}
    ]})");
  EXPECT_EQ(config.spawnable_paths, (std::vector<std::string>{"/a", "/b"}));
  EXPECT_EQ(config.world_paths, (std::vector<std::string>{"/w"}));
  ASSERT_EQ(config.named_poses.size(), 4u);
  EXPECT_EQ(config.warnings.size(), 3u);  // twice, nameless, bounds not known

  const NamedPose &spawn = config.named_poses[0];
  EXPECT_EQ(spawn.description, "start");
  EXPECT_EQ(spawn.tags, (std::vector<std::string>{"start", "indoor"}));
  EXPECT_DOUBLE_EQ(spawn.position[1], 2.0);
  EXPECT_NEAR(spawn.orientation[2], 0.7071068, 1e-9);
  ASSERT_EQ(spawn.bounds.type, Bounds::kBox);
  EXPECT_DOUBLE_EQ(spawn.bounds.points[0][2], 3.0);   // the maximum first
  EXPECT_DOUBLE_EQ(spawn.bounds.points[1][1], -2.0);

  const NamedPose &goal = config.named_poses[1];
  EXPECT_NEAR(goal.orientation[2], std::sin(1.5707963 / 2), 1e-9);  // yaw as a quaternion (x, y, z, w)
  EXPECT_NEAR(goal.orientation[3], std::cos(1.5707963 / 2), 1e-9);
  ASSERT_EQ(goal.bounds.type, Bounds::kSphere);
  EXPECT_DOUBLE_EQ(goal.bounds.points[0][0], 5.0);
  EXPECT_DOUBLE_EQ(goal.bounds.points[1][0], 0.5);    // the radius in x

  EXPECT_EQ(config.named_poses[2].bounds.type, Bounds::kEmpty);
  EXPECT_DOUBLE_EQ(config.named_poses[2].orientation[3], 1.0);
  EXPECT_EQ(config.named_poses[3].bounds.type, Bounds::kEmpty);
  EXPECT_THROW(parseConfig("[1, 2]"), std::exception);
  EXPECT_THROW(parseConfig("{\"named_poses\": ["), std::exception);
}

TEST(Resources, ConfigFromFileAndEnvironment)
{
  const fs::path dir = scratch("config");
  write(dir / "good.json", R"({"world_paths": ["/w"]})");
  write(dir / "bad.json", "{ not json");

  unsetenv("SIMULATION_RESOURCES_CONFIG");
  EXPECT_TRUE(loadConfig("").path.empty());
  EXPECT_TRUE(loadConfig("").error.empty());   // no file is no error

  EXPECT_EQ(loadConfig((dir / "good.json").string()).world_paths.size(), 1u);
  EXPECT_FALSE(loadConfig((dir / "bad.json").string()).error.empty());
  EXPECT_FALSE(loadConfig((dir / "none.json").string()).error.empty());

  setenv("SIMULATION_RESOURCES_CONFIG", (dir / "good.json").c_str(), 1);
  EXPECT_EQ(loadConfig("").world_paths.size(), 1u);
  EXPECT_EQ(loadConfig((dir / "bad.json").string()).world_paths.size(), 0u);  // the path given comes first
  unsetenv("SIMULATION_RESOURCES_CONFIG");
}

TEST(Resources, Tags)
{
  const std::vector<std::string> have{"indoor", "warehouse"};
  EXPECT_TRUE(matchesTags(have, {}, 0));
  EXPECT_TRUE(matchesTags(have, {"outdoor", "indoor"}, 0));
  EXPECT_FALSE(matchesTags(have, {"outdoor", "indoor"}, 1));
  EXPECT_TRUE(matchesTags(have, {"warehouse", "indoor"}, 1));
  EXPECT_FALSE(matchesTags({}, {"indoor"}, 0));
  EXPECT_TRUE(knownTagMode({"a"}, 0));
  EXPECT_TRUE(knownTagMode({"a"}, 1));
  EXPECT_FALSE(knownTagMode({"a"}, 2));
  EXPECT_TRUE(knownTagMode({}, 7));  // without tags the mode says nothing
}

TEST(Resources, BoundsAgainstABox)
{
  const Vec3 low{0, 0, 0}, high{1, 1, 1};
  EXPECT_TRUE(overlaps(box({0.5, 0.5, 0.5}, {2, 2, 2}), low, high));
  EXPECT_TRUE(overlaps(box({2, 2, 2}, {0.5, 0.5, 0.5}), low, high));  // the corners in either order
  EXPECT_FALSE(overlaps(box({1.1, 0, 0}, {2, 1, 1}), low, high));
  EXPECT_TRUE(overlaps(box({-5, -5, -5}, {5, 5, 5}), low, high));     // all of it inside

  const auto sphere = [](const Vec3 &centre, double radius) { return Bounds{Bounds::kSphere, {centre, {radius, 0, 0}}}; };
  EXPECT_TRUE(overlaps(sphere({0.5, 0.5, 0.5}, 0.1), low, high));
  EXPECT_TRUE(overlaps(sphere({1.5, 0.5, 0.5}, 0.6), low, high));
  EXPECT_FALSE(overlaps(sphere({1.5, 0.5, 0.5}, 0.4), low, high));
  EXPECT_FALSE(overlaps(sphere({1.5, 1.5, 1.5}, 0.8), low, high));    // past the corner: 0.866 away
  EXPECT_TRUE(overlaps(sphere({1.5, 1.5, 1.5}, 0.9), low, high));

  const auto hull = [](const std::vector<Vec3> &points) { return Bounds{Bounds::kConvexHull, points}; };
  const std::vector<Vec3> tetra{{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
  const auto moved = [&tetra](double x, double y, double z) {
    std::vector<Vec3> out;
    for (const Vec3 &p : tetra) { out.push_back({p[0] + x, p[1] + y, p[2] + z}); }
    return out;
  };
  EXPECT_TRUE(overlaps(hull(moved(0.2, 0.2, 0.2)), low, high));
  EXPECT_TRUE(overlaps(hull(moved(-0.2, -0.2, -0.2)), low, high));
  EXPECT_FALSE(overlaps(hull(moved(-0.5, -0.5, -0.5)), low, high));  // it ends at x + y + z = -0.5
  EXPECT_FALSE(overlaps(hull(moved(1.2, 0, 0)), low, high));
  EXPECT_FALSE(overlaps(hull(moved(-1.2, -1.2, -1.2)), low, high));
  // Its slanted face looks at the box's corner (0, 0, 0): 0.1 short of it, and 0.1 into it.
  EXPECT_FALSE(overlaps(hull(moved(-0.4, -0.4, -0.4)), low, high));
  EXPECT_TRUE(overlaps(hull(moved(-0.3, -0.3, -0.3)), low, high));
  // A big hull with the box wholly inside, and a flat one (a triangle) through it and past it.
  EXPECT_TRUE(overlaps(hull({{-9, -9, -9}, {30, -9, -9}, {-9, 30, -9}, {-9, -9, 30}}), low, high));
  EXPECT_TRUE(overlaps(hull({{-1, 0.5, 0.5}, {2, 0.5, 0.4}, {2, 0.5, 0.6}}), low, high));
  EXPECT_FALSE(overlaps(hull({{-1, 0.5, 1.5}, {2, 0.5, 1.4}, {2, 0.5, 1.6}}), low, high));

  EXPECT_EQ(pointsNeeded(Bounds::kBox), 2u);
  EXPECT_EQ(pointsNeeded(Bounds::kSphere), 2u);
  EXPECT_EQ(pointsNeeded(Bounds::kConvexHull), 3u);
}

TEST(Resources, SpawnablesAreFound)
{
  const fs::path dir = scratch("spawnables");
  write(dir / "a" / "bot.urdf", "<?xml version=\"1.0\"?>\n<robot name=\"my_bot\"><link name=\"base\"/></robot>");
  write(dir / "a" / "nameless.urdf", "<robot><link name=\"base\"/></robot>");
  write(dir / "a" / "deep" / "Wall.STL", "solid");
  write(dir / "a" / "readme.txt", "no");
  write(dir / "a" / "scan.ply", "no: not read by this simulator");
  write(dir / "b" / "crate.obj", "v 0 0 0");

  std::vector<std::string> problems;
  const auto found = findSpawnables({(dir / "a").string(), "/there/is/no/such/place"},
                                    {"file://" + (dir / "b" / "crate.obj").string(), (dir / "a").string(), "  "}, problems);
  ASSERT_EQ(found.size(), 4u);  // what is under "a" is not told twice
  EXPECT_EQ(found[0].path, (dir / "a" / "bot.urdf").string());
  EXPECT_EQ(found[0].description, "URDF robot 'my_bot': bot.urdf");
  EXPECT_EQ(found[1].description, "URDF: nameless.urdf");
  EXPECT_EQ(found[2].description, "stl mesh: Wall.STL");
  EXPECT_EQ(found[3].description, "obj mesh: crate.obj");
  ASSERT_EQ(problems.size(), 1u);
  EXPECT_EQ(problems[0], "unrecognized spawnable_paths entry '/there/is/no/such/place'");
  EXPECT_EQ(fileUri(found[3].path), "file://" + (dir / "b" / "crate.obj").string());
}

TEST(Resources, TheWalkStops)
{
  const fs::path dir = scratch("many");
  for (int i = 0; i < 2010; ++i) { write(dir / ("m" + std::to_string(10000 + i) + ".stl"), "solid"); }
  std::vector<std::string> problems;
  EXPECT_EQ(findSpawnables({dir.string()}, {}, problems).size(), 2000u);
  ASSERT_EQ(problems.size(), 1u);
  EXPECT_EQ(problems[0], "stopped after scanning 2000 files; narrow spawnable_paths");
}

TEST(Resources, WorldsAreFound)
{
  const fs::path dir = scratch("worlds");
  write(dir / "warehouse.json",
        R"({"name": "Warehouse", "description": "shelves", "tags": ["indoor", "warehouse"], "objects": []})");
  write(dir / "untitled.json", R"({"objects": []})");
  write(dir / "simulation_resources.json", R"({"world_paths": ["/w"], "named_poses": []})");  // JSON, not a world
  write(dir / "broken.json", "{");
  write(dir / "sub" / "yard.sdf",
        "<?xml version=\"1.0\"?><sdf version=\"1.7\"><world name=\"yard\"></world></sdf>");
  write(dir / "sub" / "model.sdf", "<?xml version=\"1.0\"?><sdf version=\"1.7\"><model name=\"m\"/></sdf>");  // no world

  std::vector<std::string> problems;
  const auto found = findWorlds({dir.string()}, {"nowhere"}, problems);
  ASSERT_EQ(found.size(), 3u);
  EXPECT_EQ(found[0].name, "untitled");  // of the file's name
  EXPECT_EQ(found[0].description, "Scene JSON with 0 object(s)");
  EXPECT_EQ(found[1].name, "Warehouse");
  EXPECT_EQ(found[1].description, "shelves");
  EXPECT_EQ(found[1].tags, (std::vector<std::string>{"indoor", "warehouse"}));
  EXPECT_EQ(found[2].name, "yard");
  EXPECT_EQ(found[2].path, (dir / "sub" / "yard.sdf").string());
  ASSERT_EQ(problems.size(), 1u);
  EXPECT_EQ(problems[0], "unrecognized additional_sources entry 'nowhere'");
}
