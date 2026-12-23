#pragma once

#include <chrono>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

class DataLogger : public rclcpp::Node
{
public:
  explicit DataLogger(const rclcpp::NodeOptions &options) : DataLogger("", options) {}
  explicit DataLogger(
      const std::string &name_space = "",
      const rclcpp::NodeOptions &options = rclcpp::NodeOptions())
      : rclcpp::Node("data_logger_node", name_space, options)
  {
    RCLCPP_INFO(this->get_logger(), "start data_logger_node");
    log_dir_ = param<std::string>("log_dir", "./log");
    dir_name_ = currentDateTime();
    std::filesystem::path output_dir = std::filesystem::path(log_dir_) / dir_name_;
    std::error_code ec;
    std::filesystem::create_directories(output_dir, ec);
    if (!ec)
    {
      output_csv_path_ = output_dir.string();
      RCLCPP_INFO(this->get_logger(), "log directory: %s", output_csv_path_.c_str());
      start_time_ = this->now();
      log_str_sub_ = this->create_subscription<std_msgs::msg::String>(
          "/data_logger/log", rclcpp::QoS(10).reliable(),
          [this](const std_msgs::msg::String::SharedPtr msg)
          {
            write_log(msg->data);
          });
    }
    else
    {
      RCLCPP_WARN(this->get_logger(), "can not create dir %s: %s",
                  output_dir.string().c_str(), ec.message().c_str());
    }
  }

  const std::string &output_dir() const { return output_csv_path_; }

private:
  std::string log_dir_;
  std::string dir_name_;
  std::string output_csv_path_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr log_str_sub_;
  rclcpp::Time start_time_;
  std::mutex file_mutex_;
  std::unordered_map<std::string, std::ofstream> open_files_;

  template <class T>
  T param(const std::string &name, const T &def)
  {
    T value;
    if (!this->has_parameter(name))
    {
      this->declare_parameter(name, def);
    }
    this->get_parameter(name, value);
    return value;
  }

  static std::vector<std::string> split_fields(const std::string &str, char delim)
  {
    std::vector<std::string> out;
    size_t start = 0;
    while (true)
    {
      size_t pos = str.find(delim, start);
      if (pos == std::string::npos)
      {
        out.push_back(str.substr(start));
        break;
      }
      out.push_back(str.substr(start, pos - start));
      start = pos + 1;
    }
    return out;
  }

  static std::string sanitize_filename(const std::string &raw_name)
  {
    std::string base = std::filesystem::path(raw_name).filename().string();
    if (base.empty() || base == "." || base == "..")
    {
      return "";
    }
    return base;
  }

  static std::string currentDateTime()
  {
    std::time_t t = std::time(nullptr);
    std::tm now_tm{};
    localtime_r(&t, &now_tm);

    char buffer[64];
    std::strftime(buffer, sizeof(buffer), "%Y%m%d_%H%M%S", &now_tm);
    return std::string(buffer);
  }

  /*
  data format : file_name|header1,header2,header3,...|data1,data2,data3,...
  */
  void write_log(const std::string &raw_data)
  {
    std::vector<std::string> parts = split_fields(raw_data, '|');
    if (parts.size() != 3)
    {
      RCLCPP_WARN(this->get_logger(), "invalid log format (expected 3 '|'-separated fields)");
      return;
    }

    std::string safe_name = sanitize_filename(parts[0]);
    if (safe_name.empty())
    {
      RCLCPP_WARN(this->get_logger(), "invalid log file name: %s", parts[0].c_str());
      return;
    }

    const std::string &headers = parts[1];
    const std::string &data = parts[2];
    std::string file_path = (std::filesystem::path(output_csv_path_) / (safe_name + ".csv")).string();

    std::lock_guard<std::mutex> lock(file_mutex_);
    auto it = open_files_.find(file_path);
    if (it == open_files_.end())
    {
      bool existed = std::filesystem::exists(file_path);
      std::ofstream ofs(file_path, std::ios::app);
      if (!ofs)
      {
        RCLCPP_WARN(this->get_logger(), "can not open csv %s", safe_name.c_str());
        return;
      }
      if (!existed)
      {
        ofs << "time_stamp," << headers << '\n';
      }
      it = open_files_.emplace(file_path, std::move(ofs)).first;
    }

    double t = (this->now() - start_time_).seconds();
    it->second << t << ',' << data << std::endl;
  }
};
