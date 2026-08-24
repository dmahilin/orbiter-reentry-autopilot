#include "TestFramework.h"

namespace deorb_test {

namespace {
int g_failures = 0;
}

std::vector<TestCase> &registry() {
  static std::vector<TestCase> tests;
  return tests;
}

void fail(const char *file, int line, const std::string &message) {
  ++g_failures;
  std::printf("  FAIL %s:%d %s\n", file, line, message.c_str());
}

int runAll() {
  int failedCases = 0;
  for (const TestCase &test : registry()) {
    const int before = g_failures;
    std::printf("[ RUN ] %s\n", test.name);
    test.fn();
    if (g_failures != before) ++failedCases;
  }
  std::printf("%d test cases, %d failed, %d assertions failed\n",
              static_cast<int>(registry().size()), failedCases, g_failures);
  return g_failures == 0 ? 0 : 1;
}

}  // namespace deorb_test

int main() { return deorb_test::runAll(); }
