// Minimal test registry.
//
// Deliberately not GoogleTest or Catch: release principle 1 is zero external
// dependencies, and that is easiest to keep true if the test build does not
// pull anything in either. Roughly sixty lines is enough.

#ifndef DEORB_TESTS_TESTFRAMEWORK_H
#define DEORB_TESTS_TESTFRAMEWORK_H

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace deorb_test {

struct TestCase {
  const char *name;
  void (*fn)();
};

std::vector<TestCase> &registry();
void fail(const char *file, int line, const std::string &message);

int runAll();

struct Registrar {
  Registrar(const char *name, void (*fn)()) { registry().push_back({name, fn}); }
};

inline bool nearlyEqual(double a, double b, double tolerance) {
  if (std::isnan(a) || std::isnan(b)) return false;
  return std::fabs(a - b) <= tolerance;
}

}  // namespace deorb_test

#define TEST(name)                                                        \
  static void name();                                                     \
  static ::deorb_test::Registrar registrar_##name(#name, &name);          \
  static void name()

#define CHECK(cond)                                                       \
  do {                                                                    \
    if (!(cond)) ::deorb_test::fail(__FILE__, __LINE__, "CHECK(" #cond ")"); \
  } while (false)

#define CHECK_NEAR(a, b, tol)                                             \
  do {                                                                    \
    const double a_ = (a);                                                \
    const double b_ = (b);                                                \
    if (!::deorb_test::nearlyEqual(a_, b_, (tol))) {                      \
      ::deorb_test::fail(__FILE__, __LINE__,                              \
                         std::string(#a " == " #b ": got ") +             \
                             std::to_string(a_) + " expected " +          \
                             std::to_string(b_));                         \
    }                                                                     \
  } while (false)

#endif  // DEORB_TESTS_TESTFRAMEWORK_H
