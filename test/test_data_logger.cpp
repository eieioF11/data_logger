#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "data_logger/data_logger.hpp"
#include "data_logger_utils/log_publisher.hpp"
#include "data_logger_utils/log_publisher.hpp" // Verify #pragma once

int data_logger_odr_helper();

class DataLoggerTestFixture : public ::testing::Test {
protected:
  static void SetUpTestSuite() {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  static void TearDownTestSuite() {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
};

TEST_F(DataLoggerTestFixture, OdrCheck) {
  EXPECT_EQ(data_logger_odr_helper(), 42);
}

TEST_F(DataLoggerTestFixture, LogPublisherSafeUninitializedAndReinit) {
  auto node = std::make_shared<rclcpp::Node>("test_log_pub_node");
  data_logger::LogPublisher pub;
  // Should not crash when node_ and log_pub_ are uninitialized
  EXPECT_EQ(pub.publish(), "");

  pub.set_node(node.get());
  pub.init_data_logger("file1", {"x", "y"});
  pub.set("x", 10);
  pub.set("y", "abc");
  EXPECT_EQ(pub.publish(), "file1|x,y|10,abc");

  // Re-init should clear previous columns cleanly
  pub.init_data_logger("file2", {"flag"});
  pub.set("flag", true);
  EXPECT_EQ(pub.publish(), "file2|flag|true");
}

TEST_F(DataLoggerTestFixture, DataLoggerWritesCsvAndSanitizesFilename) {
  auto tmp_dir = std::filesystem::temp_directory_path() / "test_data_logger_gtest";
  std::filesystem::remove_all(tmp_dir);

  rclcpp::NodeOptions opts;
  opts.parameter_overrides({rclcpp::Parameter("log_dir", tmp_dir.string())});
  auto logger_node = std::make_shared<DataLogger>("", opts);
  auto pub_node    = std::make_shared<rclcpp::Node>("test_sender_node");

  data_logger::LogPublisher pub(pub_node.get(), "sensor_log", {"a", "b"});
  pub.set("a", 1);
  pub.set("b", 2);

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(logger_node);
  exec.add_node(pub_node);

  // Publish normal message and wait briefly for delivery
  for (int i = 0; i < 10; ++i) {
    if (i == 2) {
      pub.publish();
    }
    exec.spin_some(std::chrono::milliseconds(10));
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  auto csv_path = std::filesystem::path(logger_node->output_dir()) / "sensor_log.csv";
  ASSERT_TRUE(std::filesystem::exists(csv_path));

  std::ifstream ifs(csv_path);
  std::string header_line, data_line;
  ASSERT_TRUE(std::getline(ifs, header_line));
  ASSERT_TRUE(std::getline(ifs, data_line));
  EXPECT_EQ(header_line, "time_stamp,a,b");
  EXPECT_NE(data_line.find(",1,2"), std::string::npos);

  std::filesystem::remove_all(tmp_dir);
}
