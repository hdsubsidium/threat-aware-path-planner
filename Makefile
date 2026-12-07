CXX      ?= c++
CXXFLAGS ?= -std=c++20 -O2 -Wall -Wextra -Wpedantic -Wshadow -Werror
CPPFLAGS ?= -Iinclude
LDFLAGS  ?=

BUILD    := build
BIN      := $(BUILD)/tapp_cli
TEST_BIN := $(BUILD)/tapp_tests

LIB_SRCS  := $(filter-out src/main.cpp,$(wildcard src/*.cpp))
TEST_SRCS := $(wildcard tests/*.cpp)
LIB_OBJS  := $(patsubst src/%.cpp,$(BUILD)/%.o,$(LIB_SRCS))
MAIN_OBJ  := $(BUILD)/main.o
TEST_OBJS := $(patsubst tests/%.cpp,$(BUILD)/tests/%.o,$(TEST_SRCS))

.PHONY: all test test-sanitize demo clean

all: $(BIN)

$(BUILD):
	@mkdir -p $(BUILD) $(BUILD)/tests

$(BUILD)/%.o: src/%.cpp | $(BUILD)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -MMD -MP -c $< -o $@

$(BUILD)/tests/%.o: tests/%.cpp | $(BUILD)
	$(CXX) $(CPPFLAGS) -Itests $(CXXFLAGS) -MMD -MP -c $< -o $@

$(BIN): $(LIB_OBJS) $(MAIN_OBJ)
	$(CXX) $(CXXFLAGS) $^ -o $@ $(LDFLAGS)

$(TEST_BIN): $(LIB_OBJS) $(TEST_OBJS)
	$(CXX) $(CXXFLAGS) $^ -o $@ $(LDFLAGS)

test: $(TEST_BIN)
	./$(TEST_BIN)

test-sanitize:
	$(MAKE) clean
	$(MAKE) all test CXXFLAGS="-std=c++20 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -Wall -Wextra -Wpedantic -Wshadow -Werror"

demo: $(BIN)
	./$(BIN) examples/urban_corridor.txt --svg docs/urban_corridor.svg
	./$(BIN) examples/twin_gap.txt --svg docs/twin_gap.svg
	./$(BIN) examples/island_chain.txt --svg docs/island_chain.svg

clean:
	rm -rf $(BUILD)

-include $(LIB_OBJS:.o=.d) $(MAIN_OBJ:.o=.d) $(TEST_OBJS:.o=.d)
