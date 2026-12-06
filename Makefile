# GNU make build for Cygwin (and any POSIX g++ toolchain); mirrors CMakeLists.txt.
#
#   make                 release build (-O3 -march=native -flto)
#   make BUILD=debug     debug build (-O0 -g)
#   make test            build and run the unit tests
#   make run             run the simulator with config.json
#   make clean
#
# From a Windows shell:  C:\cygwin64\bin\bash -lc "cd /cygdrive/c/path/to/sim_project && make"

CXX      ?= g++
BUILD    ?= release
BUILD_DIR := build/$(BUILD)

CXXFLAGS := -std=c++20 -Wall -Wextra -Wpedantic -Werror -Wno-unused-parameter -Iinclude -MMD -MP
LDFLAGS  :=
LDLIBS   :=
ifneq (,$(findstring CYGWIN,$(shell uname -s)))
  LDLIBS += -liphlpapi   # IcmpSendEcho: ping from the user-mode network
endif

ifeq ($(BUILD),release)
  # NDEBUG matches CMake's Release; -flto=auto parallelises LTO across cores
  CXXFLAGS += -O3 -march=native -flto=auto -fomit-frame-pointer -DNDEBUG
  LDFLAGS  += -O3 -march=native -flto=auto
else ifeq ($(BUILD),debug)
  CXXFLAGS += -O0 -g
else
  $(error BUILD must be 'release' or 'debug')
endif

# Same source sets as CMakeLists.txt (src/bsps/bsp_loader.cpp is an unused duplicate of src/sim/bsp_loader.cpp)
LIB_SRCS := \
  $(wildcard src/core/*.cpp) \
  $(wildcard src/arch/aarch64/*.cpp) \
  $(wildcard src/arch/ppc32/*.cpp) \
  $(wildcard src/arch/ppc64/*.cpp) \
  $(wildcard src/arch/x86_64/*.cpp) \
  $(wildcard src/net/*.cpp) \
  $(wildcard src/rtos/*.cpp) \
  $(wildcard src/bsps/generic/*.cpp) \
  $(wildcard src/bsps/qemu/*.cpp) \
  $(wildcard src/qemu/*.cpp) \
  src/sim/cli.cpp src/sim/config_loader.cpp src/sim/bsp_loader.cpp

MAIN_SRCS := src/sim/main.cpp
TEST_SRCS := tests/test_simulator.cpp

LIB_OBJS  := $(LIB_SRCS:%.cpp=$(BUILD_DIR)/obj/%.o)
MAIN_OBJS := $(MAIN_SRCS:%.cpp=$(BUILD_DIR)/obj/%.o)
TEST_OBJS := $(TEST_SRCS:%.cpp=$(BUILD_DIR)/obj/%.o)

SIM_BIN  := $(BUILD_DIR)/rtos_sim
TEST_BIN := $(BUILD_DIR)/test_simulator

.PHONY: all test run clean
all: $(SIM_BIN) $(TEST_BIN)

# Objects are linked directly (no static archives), so LTO needs no gcc-ar and
# there are no archive ordering problems between the mutually dependent libraries.
$(SIM_BIN): $(LIB_OBJS) $(MAIN_OBJS)
	$(CXX) $(LDFLAGS) -o $@ $^ $(LDLIBS)

$(TEST_BIN): $(LIB_OBJS) $(TEST_OBJS)
	$(CXX) $(LDFLAGS) -o $@ $^ $(LDLIBS)

$(BUILD_DIR)/obj/%.o: %.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -c $< -o $@

test: $(TEST_BIN)
	./$(TEST_BIN)

run: $(SIM_BIN)
	./$(SIM_BIN) config.json

clean:
	rm -rf build/release build/debug

-include $(LIB_OBJS:.o=.d) $(MAIN_OBJS:.o=.d) $(TEST_OBJS:.o=.d)
