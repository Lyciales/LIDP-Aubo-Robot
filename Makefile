CXX := g++
BUILD_DIR := build

ifeq ($(OS),Windows_NT)
SHELL := cmd.exe
OBJDUMP := objdump
DLLTOOL := dlltool
# AUBO Force SDK v1.6.0 x64, copied into sdk/windows/ on the first build.
SDK_PKG := AUBO SDK Package\SDK packages\For Windows OS\auboi5-sdk-for-windows-x64\auboi5-sdk-for-windows-x64\dependens\auboi5
SDK_INC_DIR := sdk/windows/include
SDK_LIB_DIR := sdk/windows/lib/x64
SDK_HEADERS := $(addprefix $(SDK_INC_DIR)/,AuboRobotMetaType.h rsdef.h rserrors.h rspidcfg.h rstype.h)
# MSVCR100.DLL (32-bit) and msvcrt.dll (part of Windows) are deliberately left out.
SDK_DLLS := libserviceinterface.dll libgcc_s_seh-1.dll libstdc++-6.dll libwinpthread-1.dll
SDK_IMPLIB := $(SDK_LIB_DIR)/libserviceinterface.dll.a
SDK_RUNTIME := $(addprefix $(BUILD_DIR)/,$(SDK_DLLS))
CXXFLAGS := -std=c++17 -O2 -Wall -Wextra -isystem $(SDK_INC_DIR)
LDFLAGS := -L$(SDK_LIB_DIR) -static -Wl,-Bdynamic -lserviceinterface -lwinmm -Wl,-Bstatic
TARGET := $(BUILD_DIR)/aubo_demo.exe
SRCS := src/main.cpp src/aubo_ik.cpp src/joint_controller.cpp src/safety_guard.cpp src/trajectory_gen.cpp src/tcp2can_streamer.cpp src/motion_execution.cpp src/sim_src/scenarios.cpp
DEPS := src/aubo_ik.hpp src/joint_controller.hpp src/safety_guard.hpp src/trajectory_gen.hpp src/tcp2can_streamer.hpp src/motion_execution.hpp src/sim_src/scenarios.hpp
SIM_TARGET := $(BUILD_DIR)/aubo_sim.exe
SIM_DIR := src/sim_src
SIM_SRCS := $(filter-out src/main.cpp,$(SRCS)) $(SIM_DIR)/main.cpp
DEPLOY_DIR := dist/windows-x64
SERVER_TARGET := $(BUILD_DIR)/aubo_server.exe
SERVER_SRCS := $(filter-out src/main.cpp src/sim_src/scenarios.cpp,$(SRCS)) src/server/main.cpp src/server/server_motion.cpp

# cmd.exe built-ins need backslashes.
winpath = $(subst /,\,$1)
mkdirp = if not exist $(call winpath,$1) mkdir $(call winpath,$1)

.PHONY: all run test deploy sim server clean

all: $(TARGET) $(SDK_RUNTIME)

server: $(SERVER_TARGET) $(SDK_RUNTIME)

$(SERVER_TARGET): $(SERVER_SRCS) $(DEPS) src/server/server_motion.hpp $(SDK_HEADERS) $(SDK_IMPLIB)
	$(call mkdirp,$(BUILD_DIR))
	$(CXX) $(CXXFLAGS) $(SERVER_SRCS) -o $(SERVER_TARGET) $(LDFLAGS) -lws2_32

$(TARGET): $(SRCS) $(DEPS) $(SDK_HEADERS) $(SDK_IMPLIB)
	$(call mkdirp,$(BUILD_DIR))
	$(CXX) $(CXXFLAGS) $(SRCS) -o $(TARGET) $(LDFLAGS)

sim: $(SIM_TARGET) $(SDK_RUNTIME)

# The package path contains spaces, so it cannot be listed as a prerequisite.
$(SDK_HEADERS):
	$(call mkdirp,$(SDK_INC_DIR))
	copy /Y "$(SDK_PKG)\inc\$(@F)" $(call winpath,$(SDK_INC_DIR)) >nul

$(addprefix $(SDK_LIB_DIR)/,$(SDK_DLLS)):
	$(call mkdirp,$(SDK_LIB_DIR))
	copy /Y "$(SDK_PKG)\dll\$(@F)" $(call winpath,$(SDK_LIB_DIR)) >nul

# The vendor import library asks for serviceinterface1.dll, but the shipped file is
# libserviceinterface.dll (also the name src/joint_controller.cpp looks up), so
# generate a matching one from the DLL's export table.
$(SDK_IMPLIB): $(SDK_LIB_DIR)/libserviceinterface.dll
	powershell -NoProfile -Command "$$names = & $(OBJDUMP) -p $< | Select-String '^\s*\[\s*\d+\]\s+(?:\+base\[\s*\d+\]\s+[0-9a-fA-F]{4}\s+)?([A-Za-z_?]\S*)\s*$$' | ForEach-Object { $$_.Matches[0].Groups[1].Value }; if (-not $$names) { exit 1 }; Set-Content -Encoding Ascii $(SDK_LIB_DIR)/libserviceinterface.def (@('LIBRARY libserviceinterface.dll', 'EXPORTS') + $$names)"
	$(DLLTOOL) -d $(SDK_LIB_DIR)/libserviceinterface.def -D libserviceinterface.dll -l $@

$(SDK_RUNTIME): $(BUILD_DIR)/%: $(SDK_LIB_DIR)/%
	$(call mkdirp,$(BUILD_DIR))
	copy /Y "$(call winpath,$<)" "$(call winpath,$@)" >nul

$(SIM_TARGET): $(SIM_SRCS) $(DEPS) $(SDK_HEADERS) $(SDK_IMPLIB)
	$(call mkdirp,$(BUILD_DIR))
	$(CXX) $(CXXFLAGS) -Isrc $(SIM_SRCS) -o $(SIM_TARGET) $(LDFLAGS)

run: all
	$(call winpath,$(TARGET))

test: all
	$(call winpath,$(TARGET)) --model i10
	$(call winpath,$(TARGET)) --model i10s
	$(call winpath,$(TARGET)) --model i5

deploy: all
	$(call mkdirp,$(DEPLOY_DIR))
	$(foreach f,$(TARGET) $(SDK_RUNTIME),copy /Y "$(call winpath,$f)" $(call winpath,$(DEPLOY_DIR)) >nul &&) echo Windows deployment bundle staged in $(DEPLOY_DIR)/

clean:
	if exist $(call winpath,$(BUILD_DIR)) del /Q $(call winpath,$(TARGET) $(SIM_TARGET) $(SERVER_TARGET) $(SDK_RUNTIME)) 2>nul
	if exist $(call winpath,$(DEPLOY_DIR)) rmdir /S /Q $(call winpath,$(DEPLOY_DIR))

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
SERVER_TARGET := $(BUILD_DIR)/aubo_server
SERVER_SRCS := $(filter-out src/main.cpp src/sim_src/scenarios.cpp,$(SRCS)) src/server/main.cpp src/server/server_motion.cpp

.PHONY: all run test deploy sim server clean

all: $(TARGET) $(SDK_RUNTIME)

server: $(SERVER_TARGET) $(SDK_RUNTIME)

$(SERVER_TARGET): $(SERVER_SRCS) $(DEPS) src/server/server_motion.hpp
	mkdir -p $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) $(SERVER_SRCS) -o $(SERVER_TARGET) $(LDFLAGS)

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
	rm -f $(TARGET) $(SIM_TARGET) $(SERVER_TARGET) $(BUILD_DIR)/libauborobotcontroller.so*
	rm -rf dist/linux-x64

endif
