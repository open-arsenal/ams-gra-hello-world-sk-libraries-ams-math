BUILD_DIR ?= build
CMAKE ?= cmake
CTEST ?= ctest
CPPCHECK ?= cppcheck
CLANG_TIDY ?= clang-tidy

.PHONY: all configure build test lint check gate host-gate clean

all: build

configure:
	$(CMAKE) -S . -B $(BUILD_DIR) -DCMAKE_EXPORT_COMPILE_COMMANDS=ON

build: configure
	$(CMAKE) --build $(BUILD_DIR) --parallel

test: build
	$(CTEST) --test-dir $(BUILD_DIR) --output-on-failure

lint: configure
	$(CPPCHECK) --enable=warning,style,performance,portability \
		--check-level=exhaustive \
		--suppress=objectIndex \
		--suppress=duplInheritedMember \
		--suppress=knownConditionTrueFalse \
		--suppress=variableScope \
		--suppress=shadowFunction \
		--error-exitcode=1 \
		-I include/ include/ src/
	find src -name "*.cpp" | xargs -I {} $(CLANG_TIDY) -p $(BUILD_DIR) {} -- -Iinclude -std=c++20

check: lint test

gate: check

host-gate: gate

clean:
	rm -rf $(BUILD_DIR)
