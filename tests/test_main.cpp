#include "test_harness.hpp"

#include <exception>
#include <iostream>

int main() {
    int failed_cases = 0;
    const auto& cases = testh::registry();

    for (const auto& test : cases) {
        const int before = testh::failure_count();
        try {
            test.fn();
        } catch (const std::exception& error) {
            ++testh::failure_count();
            ++testh::check_count();
            std::cout << "    unexpected exception: " << error.what() << "\n";
        } catch (...) {
            ++testh::failure_count();
            ++testh::check_count();
            std::cout << "    unexpected non-standard exception\n";
        }
        if (testh::failure_count() != before) {
            ++failed_cases;
            std::cout << "[FAIL] " << test.name << "\n";
        } else {
            std::cout << "[ ok ] " << test.name << "\n";
        }
    }

    std::cout << "\n" << cases.size() << " test cases (" << failed_cases << " failed), "
              << testh::check_count() << " checks, " << testh::failure_count()
              << " failures\n";
    if (testh::failure_count() == 0) {
        std::cout << "All tests passed.\n";
    }
    return testh::failure_count() == 0 ? 0 : 1;
}
