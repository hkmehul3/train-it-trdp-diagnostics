CXX      := clang++
CXXFLAGS := -std=c++17 -Wall -Wextra -Werror -Wpedantic -O2 -Icpp/include
SANFLAGS := -fsanitize=address,undefined -fno-omit-frame-pointer

BUILD_DIR := build

.PHONY: all test clean

all: $(BUILD_DIR)/test_trdp_diagnostics $(BUILD_DIR)/vehicle_sim_cli

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/test_trdp_diagnostics: cpp/src/trdp_protocol.cpp cpp/src/diagnostics_agent.cpp cpp/tests/test_trdp_diagnostics.cpp | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) $(SANFLAGS) $^ -o $@

$(BUILD_DIR)/vehicle_sim_cli: cpp/src/trdp_protocol.cpp cpp/src/diagnostics_agent.cpp cpp/src/vehicle_sim_cli.cpp | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) $(SANFLAGS) $^ -o $@

test: all
	./$(BUILD_DIR)/test_trdp_diagnostics
	python3 python/landside_collector.py

clean:
	rm -rf $(BUILD_DIR) reports/*.sqlite
