CXX := g++
BUILD_DIR := build

ifeq ($(OS),Windows_NT)
SHELL := cmd.exe
CXXFLAGS := -std=c++17 -O2 -Wall -Wextra -Isdk/include
LDFLAGS := -Lsdk/lib -static -Wl,-Bdynamic -lserviceinterface -lwinmm -Wl,-Bstatic
TARGET := $(BUILD_DIR)\aubo_demo.exe
SRCS := src\main.cpp src\aubo_ik.cpp src\joint_controller.cpp src\safety_guard.cpp src\trajectory_gen.cpp src\tcp2can_streamer.cpp
DEPS := src\aubo_ik.hpp src\joint_controller.hpp src\safety_guard.hpp src\trajectory_gen.hpp src\tcp2can_streamer.hpp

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
CXXFLAGS := -std=c++17 -O2 -Wall -Wextra -isystem $(SDK_INC_DIR)
LDFLAGS := -L$(SDK_LIB_DIR) -Wl,-rpath,'$$ORIGIN' -lauborobotcontroller -lpthread -ldl
TARGET := $(BUILD_DIR)/aubo_demo
SRCS := src/main.cpp src/aubo_ik.cpp src/joint_controller.cpp src/safety_guard.cpp src/trajectory_gen.cpp src/tcp2can_streamer.cpp
DEPS := src/aubo_ik.hpp src/joint_controller.hpp src/safety_guard.hpp src/trajectory_gen.hpp src/tcp2can_streamer.hpp
SIM_TARGET := $(BUILD_DIR)/aubo_sim
SIM_DIR := simulation/sim_src
SIM_SRCS := $(filter-out src/main.cpp,$(SRCS)) $(SIM_DIR)/main.cpp $(SIM_DIR)/scenarios.cpp

.PHONY: all run test deploy sim clean

all: $(TARGET)
	cp -a $(SDK_LIB_DIR)/libauborobotcontroller.so.2* $(BUILD_DIR)/

$(TARGET): $(SRCS) $(DEPS)
	mkdir -p $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) $(SRCS) -o $(TARGET) $(LDFLAGS)

sim: $(SIM_TARGET)
	cp -a $(SDK_LIB_DIR)/libauborobotcontroller.so.2* $(BUILD_DIR)/

$(SIM_TARGET): $(SIM_SRCS) $(DEPS) $(SIM_DIR)/scenarios.hpp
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
