#include "data_logger/data_logger.hpp"
#include "data_logger_utils/log_publisher.hpp"

int data_logger_odr_helper() {
  data_logger::LogPublisher pub;
  (void)pub;
  return 42;
}
