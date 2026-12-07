// Minimal test harness: no external dependency, just enough for this project.
#pragma once

#include <cmath>
#include <iostream>
#include <string>
#include <vector>

namespace testh {

struct Case {
    const char* name;
    void (*fn)();
};

inline std::vector<Case>& registry() {
    static std::vector<Case> cases;
    return cases;
}

struct Registrar {
    Registrar(const char* name, void (*fn)()) { registry().push_back({name, fn}); }
};

inline int& check_count() {
    static int count = 0;
    return count;
}

inline int& failure_count() {
    static int count = 0;
    return count;
}

inline void report(bool ok, const std::string& message, const char* file, int line) {
    ++check_count();
    if (!ok) {
        ++failure_count();
        std::cout << "    " << file << ":" << line << ": " << message << "\n";
    }
}

inline void check_near(double actual, double expected, double epsilon, const char* what,
                       const char* file, int line) {
    const bool ok = std::fabs(actual - expected) <= epsilon;
    if (!ok) {
        std::cout.precision(12);
        report(false,
               std::string(what) + " (actual " + std::to_string(actual) + ", expected " +
                   std::to_string(expected) + ")",
               file, line);
    } else {
        report(true, what, file, line);
    }
}

}  // namespace testh

#define TEST_CASE(name)                                             \
    static void name();                                             \
    static ::testh::Registrar testh_registrar_##name(#name, &name); \
    static void name()

#define CHECK(expr) ::testh::report(static_cast<bool>(expr), "CHECK failed: " #expr, __FILE__, __LINE__)

#define CHECK_NEAR(actual, expected, epsilon) \
    ::testh::check_near((actual), (expected), (epsilon), #actual " near " #expected, __FILE__, __LINE__)

#define REQUIRE(expr)                                                   \
    do {                                                                \
        ::testh::report(static_cast<bool>(expr), "REQUIRE failed: " #expr, __FILE__, __LINE__); \
        if (!(expr)) {                                                  \
            return;                                                     \
        }                                                               \
    } while (false)
