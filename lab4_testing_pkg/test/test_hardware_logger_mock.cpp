#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include "lab4_testing_pkg/battery_monitor_node.hpp"

using lab4_testing_pkg::IHardwareLogger;
using lab4_testing_pkg::LedColor;

class MockHardwareLoggerUnit : public IHardwareLogger
{
public:
  MOCK_METHOD(void, logCriticalFault, (const std::string & reason, float voltage), (override));
  MOCK_METHOD(void, setStatusLed, (int color_code), (override));
};

TEST(HardwareLoggerMockTest, VerifiesDirectMockCalls)
{
  MockHardwareLoggerUnit mock_logger;
  EXPECT_CALL(mock_logger, setStatusLed(LedColor::GREEN)).Times(1);
  EXPECT_CALL(mock_logger, logCriticalFault("UNDER_VOLTAGE", 9.8f)).Times(1);

  mock_logger.setStatusLed(LedColor::GREEN);
  mock_logger.logCriticalFault("UNDER_VOLTAGE", 9.8f);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
