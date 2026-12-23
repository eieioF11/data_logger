#pragma once
#include <algorithm>
#include <iostream>
#include <iterator>
#include <sstream>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <vector>
// ros2
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

namespace data_logger
{
  class LogPublisher
  {
  private:
    /*
    data format : file_name|header1,header2,header3,...|data1,data2,data3,...
    */
    struct LogData
    {
      std::string file_name;
      std::string headers; // header1,header2,header3,...
      std::string data;    // data1,data2,data3,...
      std::string make_pub_data() const
      {
        return file_name + "|" + headers + "|" + data;
      }
    };

    rclcpp::Node *node_ = nullptr;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr log_pub_;
    std::unordered_map<std::string, size_t> data_sel_;
    std::vector<std::string> data_strs_;
    LogData log_data_;

    void publish_str(const std::string &str)
    {
      if (!log_pub_)
      {
        if (node_)
        {
          RCLCPP_ERROR(node_->get_logger(), "LogPublisher is not initialized. Call init_data_logger() first.");
        }
        return;
      }
      std_msgs::msg::String msg;
      msg.data = str;
      log_pub_->publish(msg);
    }

  public:
    LogPublisher() = default;
    explicit LogPublisher(rclcpp::Node *node) : node_(node) {}
    LogPublisher(rclcpp::Node *node, const std::string &name) : node_(node) { log_data_.file_name = name; }
    LogPublisher(rclcpp::Node *node, const std::string &name, const std::vector<std::string> &column_names) : node_(node)
    {
      init_data_logger(name, column_names);
    }

    /**
     * @brief ノードのセット
     *
     * @param node
     */
    void set_node(rclcpp::Node *node) { node_ = node; }

    /**
     * @brief ファイル名設定
     *
     * @param name
     */
    void set_name(const std::string &name) { log_data_.file_name = name; }

    /**
     * @brief data_loggerの初期化
     *
     * @param name : file name
     * @param column_names : columnのname list
     */
    void init_data_logger(const std::string &name, const std::vector<std::string> &column_names)
    {
      if (!node_)
      {
        return;
      }
      log_data_.file_name = name;
      log_pub_ = node_->create_publisher<std_msgs::msg::String>("/data_logger/log", rclcpp::QoS(10).reliable());
      data_sel_.clear();
      data_strs_.clear();
      data_strs_.reserve(column_names.size());
      log_data_.headers.clear();
      for (size_t i = 0; i < column_names.size(); ++i)
      {
        data_sel_.emplace(column_names[i], i);
        data_strs_.emplace_back("");
        if (i > 0)
        {
          log_data_.headers += ",";
        }
        log_data_.headers += column_names[i];
      }
    }

    /**
     * @brief data_loggerの初期化
     *
     * @param column_names : columnのname list
     */
    void init_data_logger(const std::vector<std::string> &column_names)
    {
      init_data_logger(log_data_.file_name, column_names);
    }

    /**
     * @brief データのセット
     *
     * @param column_name : dataのcolumn name
     * @param data : 値
     */
    template <class T>
    void set(const std::string &column_name, const T &data)
    {
      auto it = data_sel_.find(column_name);
      if (it == data_sel_.end())
      {
        if (node_)
        {
          RCLCPP_ERROR(node_->get_logger(), "column_name '%s' is not found", column_name.c_str());
        }
        return;
      }
      if constexpr (std::is_same_v<std::decay_t<T>, std::string>)
      {
        data_strs_[it->second] = data;
      }
      else if constexpr (std::is_convertible_v<T, std::string>)
      {
        data_strs_[it->second] = std::string(data);
      }
      else if constexpr (std::is_same_v<std::decay_t<T>, bool>)
      {
        data_strs_[it->second] = data ? "true" : "false";
      }
      else if constexpr (std::is_arithmetic_v<std::decay_t<T>>)
      {
        data_strs_[it->second] = std::to_string(data);
      }
      else
      {
        std::ostringstream oss;
        oss << data;
        data_strs_[it->second] = oss.str();
      }
    }

    /**
     * @brief データの送信 setでセットしたデータを送信
     *
     */
    std::string publish()
    {
      if (!log_pub_)
      {
        if (node_)
        {
          RCLCPP_ERROR(node_->get_logger(), "LogPublisher is not initialized. Call init_data_logger() first.");
        }
        return "";
      }
      log_data_.data.clear();
      for (size_t i = 0; i < data_strs_.size(); ++i)
      {
        if (i > 0)
        {
          log_data_.data += ",";
        }
        log_data_.data += data_strs_[i];
      }
      std::string pub_data = log_data_.make_pub_data();
      publish_str(pub_data);
      return pub_data;
    }
  };
} // namespace data_logger
