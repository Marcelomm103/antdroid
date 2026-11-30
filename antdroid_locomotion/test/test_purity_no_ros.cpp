#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace
{

void checkDirectoryHasNoForbiddenIncludes(const std::filesystem::path & dir_path)
{
  ASSERT_TRUE(std::filesystem::exists(dir_path)) << "Missing directory: " << dir_path.string();

  const std::vector<std::string> forbidden_tokens{
    "Arduino.h",
    "ServoEx.h",
    "avr/pgmspace.h",
    "avr/eeprom.h",
    "rclcpp/",
    "ros/ros.h",
    "linux/i2c-dev.h"
  };

  std::size_t files_checked = 0;
  for (const auto & entry : std::filesystem::recursive_directory_iterator(dir_path)) {
    if (!entry.is_regular_file()) {
      continue;
    }
    const auto ext = entry.path().extension().string();
    if (ext != ".hpp" && ext != ".h" && ext != ".cpp" && ext != ".cc") {
      continue;
    }

    std::ifstream in(entry.path());
    ASSERT_TRUE(in.is_open()) << "Could not open " << entry.path().string();
    std::ostringstream content_stream;
    content_stream << in.rdbuf();
    const std::string content = content_stream.str();

    for (const auto & token : forbidden_tokens) {
      EXPECT_EQ(content.find(token), std::string::npos)
        << "Forbidden dependency token '" << token << "' found in " << entry.path().string();
    }
    ++files_checked;
  }

  EXPECT_GT(files_checked, 0U);
}

TEST(PurityNoRosTest, CoreHeadersAndSourcesHaveZeroRosOrArduinoDependencies)
{
  const std::filesystem::path root(ANTDROID_LOCOMOTION_SOURCE_DIR);
  checkDirectoryHasNoForbiddenIncludes(root / "include");
  checkDirectoryHasNoForbiddenIncludes(root / "src");
}

}  // namespace
