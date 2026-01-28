#include "robot_state_machine.hpp"
#include <filesystem>
#include <fstream>
#include <sstream>

// ============================================
// 状态管理模块 (SAVE/LOAD STATE mode)
// ============================================

void StateMachine::save_state_to_txt(const std::string &state_name)
{
    if (!latest_joint_states_ || latest_joint_states_->position.empty())
    {
        RCLCPP_WARN(this->get_logger(), "No joint states received yet!");
        return;
    }
    char *workspace_path = getenv("COLCON_PREFIX_PATH");
    if (!workspace_path)
    {
        RCLCPP_ERROR(this->get_logger(), "COLCON_PREFIX_PATH environment variable not set!");
        return;
    }
    std::filesystem::path ws_path(workspace_path);
    ws_path = ws_path.parent_path();
    std::string config_dir = ws_path.string() + "/config";

    if (!std::filesystem::exists(config_dir))
    {
        std::filesystem::create_directory(config_dir);
    }

    // Write a simple text file per saved state: config/<state_name>.txt
    std::string file_path = config_dir + "/" + state_name + ".txt";
    std::ofstream ofs(file_path, std::ios::out | std::ios::trunc);
    if (!ofs.is_open())
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to open file for writing: %s", file_path.c_str());
        return;
    }

    // 把关节角度数组转成字符串并写入文件
    for (size_t i = 0; i < latest_joint_states_->position.size(); ++i)
    {
        ofs << latest_joint_states_->position[i];
        if (i != latest_joint_states_->position.size() - 1)
        {
            ofs << ",";
        }
    }
    ofs << "\n";
    ofs.close();

    RCLCPP_INFO(this->get_logger(), "Saved current joint state as '%s' into '%s'!", state_name.c_str(), file_path.c_str());
}

void StateMachine::delete_state_txt(const std::string &state_name)
{
    char *workspace_path = getenv("COLCON_PREFIX_PATH");
    if (!workspace_path)
    {
        RCLCPP_ERROR(this->get_logger(), "COLCON_PREFIX_PATH environment variable not set!");
        return;
    }
    std::filesystem::path ws_path(workspace_path);
    ws_path = ws_path.parent_path();
    std::string config_dir = ws_path.string() + "/config";
    if (!std::filesystem::exists(config_dir))
    {
        RCLCPP_ERROR(this->get_logger(), "Config directory does not exist!");
        return;
    }

    std::string file_path = config_dir + "/" + state_name + ".txt";
    if (!std::filesystem::exists(file_path))
    {
        RCLCPP_WARN(this->get_logger(), "State file does not exist: %s", file_path.c_str());
        return;
    }

    std::error_code ec;
    if (std::filesystem::remove(file_path, ec))
    {
        RCLCPP_INFO(this->get_logger(), "Deleted state '%s' (file: %s).", state_name.c_str(), file_path.c_str());
    }
    else
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to delete state file '%s': %s", file_path.c_str(), ec.message().c_str());
    }
}

void StateMachine::load_state_from_txt(const std::string &state_name)
{
    char *workspace_path = getenv("COLCON_PREFIX_PATH");
    if (!workspace_path)
    {
        RCLCPP_ERROR(this->get_logger(), "COLCON_PREFIX_PATH environment variable not set! Cannot determine workspace location.");
        return;
    }

    std::filesystem::path ws_path(workspace_path);
    ws_path = ws_path.parent_path();
    std::string config_dir = ws_path.string() + "/config";
    std::string file_path = config_dir + "/" + state_name + ".txt";

    if (!std::filesystem::exists(file_path))
    {
        RCLCPP_WARN(this->get_logger(), "State '%s' not found (file: %s)", state_name.c_str(), file_path.c_str());
        return;
    }

    std::ifstream ifs(file_path);
    if (!ifs.is_open())
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to open state file: %s", file_path.c_str());
        return;
    }

    std::string joints_str;
    std::getline(ifs, joints_str);
    ifs.close();

    std::vector<double> joint_positions;
    std::stringstream ss(joints_str);
    std::string token;
    while (std::getline(ss, token, ','))
    {
        try
        {
            joint_positions.push_back(std::stod(token));
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to parse joint value '%s' in state file %s: %s", token.c_str(), file_path.c_str(), e.what());
            return;
        }
    }

    if (joint_positions.size() != 6)
    {
        RCLCPP_WARN(this->get_logger(), "Loaded joint positions size mismatch! Expected 6, got %zu", joint_positions.size());
        return;
    }

    // 成功加载，可以赋值到 current_joint_positions_
    kinematics_->moveToJointPositions(joint_positions);
    RCLCPP_INFO(this->get_logger(), "Successfully loaded state '%s' from '%s'!", state_name.c_str(), file_path.c_str());
}
