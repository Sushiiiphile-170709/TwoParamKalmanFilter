# -----------------------------------------------------------
# Compiler and flags
# -----------------------------------------------------------
CC        := gcc

# -std=c11 -Wall ...   : strict C11 with useful warnings
# -O2 -march=native    : optimize for this machine (use -march=x86-64 to share the binary)
# -ffp-contract=off    : same numeric results on every CPU
# -fstack-protector-strong -D_FORTIFY_SOURCE=3 : Arch-style hardening
CFLAGS    ?= -std=c11 -Wall -Wextra -Wpedantic -Wshadow -Wconversion \
             -O2 -march=native -ffp-contract=off \
             -fstack-protector-strong -D_FORTIFY_SOURCE=3

# -Iinclude : headers live in include/
# -MMD -MP  : auto-generate header dependency files (.d)
CPPFLAGS  := -Iinclude -D_POSIX_C_SOURCE=200809L -MMD -MP
LDFLAGS   :=
LDLIBS    := -lm

# -----------------------------------------------------------
# Project directories and files
# -----------------------------------------------------------
SRC_DIR   := src
BUILD_DIR := build
TEST_DIR  := tests
UNITY_DIR := tests/vendor/unity

TARGET    := $(BUILD_DIR)/gps_kalman
TEST_BIN  := $(BUILD_DIR)/run_tests

SRC       := $(wildcard $(SRC_DIR)/*.c)
OBJ       := $(patsubst $(SRC_DIR)/%.c,$(BUILD_DIR)/%.o,$(SRC))
LIB_OBJ   := $(filter-out $(BUILD_DIR)/main.o,$(OBJ))

TEST_SRC  := $(wildcard $(TEST_DIR)/*.c)
TEST_OBJ  := $(patsubst $(TEST_DIR)/%.c,$(BUILD_DIR)/tests/%.o,$(TEST_SRC))
UNITY_OBJ := $(BUILD_DIR)/tests/unity.o

DEPS      := $(OBJ:.o=.d) $(TEST_OBJ:.o=.d)

# -----------------------------------------------------------
# Phony targets
# -----------------------------------------------------------
.PHONY: all compile clean debug run test print-vars

# Default: run the tests, then the demo
all: run

# Just compile, nothing is run
compile: $(TARGET)

# Debug build: symbols, no optimization (run `make clean` when switching)
debug: CFLAGS += -g -O0
debug: $(TARGET)

# -----------------------------------------------------------
# Link
# -----------------------------------------------------------
$(TARGET): $(OBJ)
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $^ $(LDLIBS)

$(TEST_BIN): $(TEST_OBJ) $(UNITY_OBJ) $(LIB_OBJ)
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $^ $(LDLIBS)

# -----------------------------------------------------------
# Compile: src/foo.c -> build/foo.o
# -----------------------------------------------------------
$(BUILD_DIR)/%.o: $(SRC_DIR)/%.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -c $< -o $@

# tests/foo.c -> build/tests/foo.o (tests need Unity and the data/ path)
$(BUILD_DIR)/tests/%.o: $(TEST_DIR)/%.c | $(BUILD_DIR)/tests
	$(CC) $(CPPFLAGS) -I$(UNITY_DIR) -DUNITY_INCLUDE_DOUBLE '-DKF_TEST_DATA_DIR="$(CURDIR)/data"' $(CFLAGS) -c $< -o $@

# Unity is third-party code, so no warnings (-w)
$(UNITY_OBJ): $(UNITY_DIR)/unity.c | $(BUILD_DIR)/tests
	$(CC) -DUNITY_INCLUDE_DOUBLE $(CFLAGS) -w -c $< -o $@

$(BUILD_DIR) $(BUILD_DIR)/tests:
	@mkdir -p $@

-include $(DEPS)

# -----------------------------------------------------------
# Utility targets
# -----------------------------------------------------------
test: $(TEST_BIN)
	./$(TEST_BIN)

# Tests run first. If one fails, make stops and the demo is skipped.
run: test $(TARGET)
	./$(TARGET) --route data/default_route.csv --dropouts data/default_dropouts.csv

clean:
	rm -rf $(BUILD_DIR) output

print-vars:
	@echo "CC       = $(CC)"
	@echo "CFLAGS   = $(CFLAGS)"
	@echo "CPPFLAGS = $(CPPFLAGS)"
	@echo "SRC      = $(SRC)"
	@echo "OBJ      = $(OBJ)"
