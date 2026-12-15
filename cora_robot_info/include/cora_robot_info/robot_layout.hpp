#pragma once

#include <cstdlib>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include <yaml-cpp/yaml.h>

namespace cora_robot_info
{

struct Robot
{
  std::string name;
  int dof;
  std::string joint_library;
};

struct Frames
{
  std::string base;
  std::string planning_base;
  std::string end_effector;
  std::vector<std::string> extra;
};

struct RobotJoint
{
  std::string name;
  std::string type;
  std::string parent;
  std::string role;
};

struct PlanningGroup
{
  std::string name;
  std::vector<std::string> joints;
  std::string base;
  std::string tip;
};

struct NamedState
{
  std::string name;
  std::string group;
  std::unordered_map<std::string, double> positions_rad;
};

struct RobotLayout
{
  int schema_version;
  Robot robot;
  Frames frames;
  std::vector<RobotJoint> joints;
  std::vector<PlanningGroup> planning_groups;
  std::vector<NamedState> named_states;

  const PlanningGroup & planning_group(const std::string & name) const
  {
    for (const auto & group : planning_groups) {
      if (group.name == name) return group;
    }
    throw std::out_of_range("Planning group not found: " + name);
  }

  const NamedState & named_state(const std::string & name) const
  {
    for (const auto & state : named_states) {
      if (state.name == name) return state;
    }
    throw std::out_of_range("Named state not found: " + name);
  }

  const PlanningGroup & arm() const { return planning_group("arm"); }
};

inline std::string find_robot_layout(const std::string & path = {})
{
  std::vector<std::string> candidates;
  if (!path.empty()) candidates.push_back(path);

  const char * env_path = std::getenv("CORA_CONFIGURATION_PACKAGE_PATH");
  if (env_path) {
    candidates.emplace_back(env_path);
    candidates.emplace_back(std::string(env_path) + "/config/robot_layout.yaml");
  }

  for (const auto & candidate : candidates) {
    std::filesystem::path p(candidate);
    if (std::filesystem::is_regular_file(p)) return p.string();
  }
  throw std::runtime_error("Could not find robot_layout.yaml");
}

inline RobotLayout load_robot_layout(const std::string & path = {})
{
  const YAML::Node root = YAML::LoadFile(find_robot_layout(path));
  RobotLayout layout;
  layout.schema_version = root["schema_version"].as<int>();
  layout.robot.name = root["robot"]["name"].as<std::string>();
  layout.robot.dof = root["robot"]["dof"].as<int>();
  layout.robot.joint_library = root["robot"]["joint_library"]
    ? root["robot"]["joint_library"].as<std::string>() : std::string{};

  layout.frames.base = root["frames"]["base"].as<std::string>();
  layout.frames.planning_base = root["frames"]["planning_base"].as<std::string>();
  layout.frames.end_effector = root["frames"]["end_effector"].as<std::string>();
  for (const auto & item : root["frames"]["extra"]) {
    layout.frames.extra.push_back(item.as<std::string>());
  }

  for (const auto & item : root["joints"]) {
    layout.joints.push_back({
      item["name"].as<std::string>(), item["type"].as<std::string>(),
      item["parent"].as<std::string>(), item["role"].as<std::string>()});
  }

  for (const auto & entry : root["planning_groups"]) {
    for (const auto & item : entry) {
      PlanningGroup group;
      group.name = item.first.as<std::string>();
      group.base = item.second["base"].as<std::string>();
      group.tip = item.second["tip"].as<std::string>();
      for (const auto & joint : item.second["joints"]) {
        group.joints.push_back(joint.as<std::string>());
      }
      layout.planning_groups.push_back(std::move(group));
    }
  }

  for (const auto & item : root["named_states"]) {
    NamedState state;
    state.name = item.first.as<std::string>();
    state.group = item.second["group"].as<std::string>();
    for (const auto & position : item.second["positions_rad"]) {
      state.positions_rad[position.first.as<std::string>()] = position.second.as<double>();
    }
    layout.named_states.push_back(std::move(state));
  }
  return layout;
}

}  // namespace cora_robot_info
