CXX := g++
BUILD_DIR := build

ifeq ($(OS),Windows_NT)
SHELL := cmd.exe
CXXFLAGS := -std=c++17 -O2 -Wall -Wextra -Isdk/include
LDFLAGS := -Lsdk/lib -static -Wl,-Bdynamic -lserviceinterface -lwinmm -Wl,-Bstatic
TARGET := $(BUILD_DIR)\aubo_demo.exe
SRCS := src\main.cpp src\aubo_ik.cpp src\joint_controller.cpp src\safety_guard.cpp src\trajectory_gen.cpp src\tcp2can_streamer.cpp src\motion_execution.cpp src\sim_src\scenarios.cpp
DEPS := src\aubo_ik.hpp src\joint_controller.hpp src\safety_guard.hpp src\trajectory_gen.hpp src\tcp2can_streamer.hpp src\motion_execution.hpp src\sim_src\scenarios.hpp

.PHONY: all run test clean

all: $(TARGET)
	copy /Y sdk\bin\*.dll $(BUILD_DIR)\ >nul

$(TARGET): $(SRCS) $(DEPS)
	if not exist $(BUILD_DIR) mkdir $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) $(SRCS) -o $(TARGET) $(LDFLAGS)

run: all
	$(TARGET)

test: all
	$(TARGET) --model i10
	$(TARGET) --model i10s
	$(TARGET) --model i5

clean:
	if exist $(BUILD_DIR) rmdir /S /Q $(BUILD_DIR)

else
SHELL := /bin/bash
SDK_INC_DIR := sdk/linux/include
SDK_LIB_DIR := sdk/linux/lib/x64
SDK_RUNTIME := $(addprefix $(BUILD_DIR)/,$(notdir $(wildcard $(SDK_LIB_DIR)/libauborobotcontroller.so.2*)))
CXXFLAGS := -std=c++17 -O2 -Wall -Wextra -isystem $(SDK_INC_DIR)
LDFLAGS := -L$(SDK_LIB_DIR) -Wl,-rpath,'$$ORIGIN' -lauborobotcontroller -lpthread -ldl
TARGET := $(BUILD_DIR)/aubo_demo
SRCS := src/main.cpp src/aubo_ik.cpp src/joint_controller.cpp src/safety_guard.cpp src/trajectory_gen.cpp src/tcp2can_streamer.cpp src/motion_execution.cpp src/sim_src/scenarios.cpp
DEPS := src/aubo_ik.hpp src/joint_controller.hpp src/safety_guard.hpp src/trajectory_gen.hpp src/tcp2can_streamer.hpp src/motion_execution.hpp src/sim_src/scenarios.hpp
SIM_TARGET := $(BUILD_DIR)/aubo_sim
SIM_DIR := src/sim_src
SIM_SRCS := $(filter-out src/main.cpp,$(SRCS)) $(SIM_DIR)/main.cpp

.PHONY: all run test deploy sim clean

all: $(TARGET) $(SDK_RUNTIME)

$(TARGET): $(SRCS) $(DEPS)
	mkdir -p $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) $(SRCS) -o $(TARGET) $(LDFLAGS)

sim: $(SIM_TARGET) $(SDK_RUNTIME)

# Replace SDK files atomically so an active process keeps its mapped library.
$(SDK_RUNTIME): $(BUILD_DIR)/%: $(SDK_LIB_DIR)/%
	mkdir -p $(BUILD_DIR)
	tmpdir=$$(mktemp -d "$(BUILD_DIR)/.sdk.XXXXXX") && \
		trap 'rm -rf "$$tmpdir"' EXIT && \
		cp -a "$<" "$$tmpdir/" && mv -Tf "$$tmpdir/$(@F)" "$@"

$(SIM_TARGET): $(SIM_SRCS) $(DEPS)
	mkdir -p $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) -Isrc $(SIM_SRCS) -o $(SIM_TARGET) $(LDFLAGS)

run: all
	./$(TARGET)

test: all
	./$(TARGET) --model i10
	./$(TARGET) --model i10s
	./$(TARGET) --model i5

deploy: all
	mkdir -p dist/linux-x64
	cp -a $(TARGET) $(SDK_LIB_DIR)/libauborobotcontroller.so.2 $(SDK_LIB_DIR)/libauborobotcontroller.so.2.0.16 dist/linux-x64/
	@echo "Linux deployment bundle staged in dist/linux-x64/"

clean:
	rm -f $(TARGET) $(SIM_TARGET) $(BUILD_DIR)/libauborobotcontroller.so*
	rm -rf dist/linux-x64

endif
