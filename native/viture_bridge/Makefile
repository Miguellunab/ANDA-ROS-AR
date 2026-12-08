UNAME_M := $(shell uname -m)
ifeq ($(UNAME_M),aarch64)
  DEFAULT_SDK_DIR := $(HOME)/opt/viture-sdk/viture_arm64
  SDK_LIB_SUB     := aarch64
else
  DEFAULT_SDK_DIR := $(HOME)/opt/viture-sdk/viture_x86_64
  SDK_LIB_SUB     := x86_64
endif

VITURE_SDK_DIR ?= $(DEFAULT_SDK_DIR)
SDK_INC := $(VITURE_SDK_DIR)/include
SDK_LIB := $(VITURE_SDK_DIR)/$(SDK_LIB_SUB)

CXX      ?= g++
CXXFLAGS := -std=c++17 -O2 -Wall -Wextra -Wpedantic -Iinclude -I$(SDK_INC) -MMD -MP
LDFLAGS  := -L$(SDK_LIB) -Wl,--disable-new-dtags -Wl,-rpath,$(SDK_LIB) -Wl,-rpath-link,$(SDK_LIB)
LDLIBS   := -lglasses -lpthread -lm

BUILD_DIR := build
BIN_DIR   := bin
TARGETS   := $(BIN_DIR)/viture_carina_bridge $(BIN_DIR)/viture_6dof_eco
SRCS      := src/viture_carina_bridge.cpp src/viture_6dof_eco.cpp
OBJS      := $(patsubst src/%.cpp,$(BUILD_DIR)/%.o,$(SRCS))
DEPS      := $(OBJS:.o=.d)

.PHONY: all clean check-sdk

all: check-sdk $(TARGETS)

check-sdk:
	@test -f "$(SDK_INC)/viture_device_carina.h" || { echo "ERROR: No se encuentra $(SDK_INC)/viture_device_carina.h (VITURE_SDK_DIR=$(VITURE_SDK_DIR))"; exit 1; }
	@test -f "$(SDK_LIB)/libglasses.so" || { echo "ERROR: No se encuentra $(SDK_LIB)/libglasses.so"; exit 1; }

$(BIN_DIR)/%: $(BUILD_DIR)/%.o | dirs
	$(CXX) $< $(LDFLAGS) $(LDLIBS) -o $@
	@echo "Compilado: $@"

$(BUILD_DIR)/%.o: src/%.cpp | dirs
	$(CXX) $(CXXFLAGS) -c $< -o $@

dirs:
	@mkdir -p $(BUILD_DIR) $(BIN_DIR)

clean:
	rm -rf $(BUILD_DIR) $(BIN_DIR)

-include $(DEPS)
