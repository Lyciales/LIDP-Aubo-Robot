SHELL := cmd.exe

CXX := g++
CXXFLAGS := -std=c++17 -O2 -Wall -Wextra -Isdk/include
LDFLAGS := -Lsdk/lib -static -Wl,-Bdynamic -lserviceinterface -lwinmm -Wl,-Bstatic

BUILD_DIR := build
TARGET := $(BUILD_DIR)\aubo_demo.exe
SRCS := src\main.cpp src\aubo_ik.cpp src\joint_controller.cpp src\safety_guard.cpp src\trajectory_gen.cpp src\tcp2can_streamer.cpp
DEPS := src\aubo_ik.hpp src\joint_controller.hpp src\safety_guard.hpp src\trajectory_gen.hpp src\tcp2can_streamer.hpp

.PHONY: all run clean

all: $(TARGET)
	copy /Y sdk\bin\*.dll $(BUILD_DIR)\ >nul

$(TARGET): $(SRCS) $(DEPS)
	if not exist $(BUILD_DIR) mkdir $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) $(SRCS) -o $(TARGET) $(LDFLAGS)

run: all
	$(TARGET)

clean:
	if exist $(BUILD_DIR) rmdir /S /Q $(BUILD_DIR)
